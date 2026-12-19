#include "missingpixels.h"

#include "globalimguiglglfw.h"

#include <stb_image.h>
#include <glm.hpp>
#include <gtc/matrix_transform.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <random>
#include <string>
#include <unordered_map>

#ifndef GL_SHADER_STORAGE_BUFFER
#define GL_SHADER_STORAGE_BUFFER 0x90D2
#endif
#ifndef GL_BUFFER_UPDATE_BARRIER_BIT
#define GL_BUFFER_UPDATE_BARRIER_BIT 0x00000200
#endif

struct CameraView
{
	size_t quadIndex;
	Vec3 pos;
};

static constexpr size_t QUAD_TRIANGLES[8][3] = { {0, 1, 3}, {1, 4, 3}, {1, 2, 4}, {2, 5, 4}, {3, 4, 6}, {4, 7, 6}, {4, 5, 7}, {5, 8, 7} };
static constexpr size_t TRIBLOCK_TRIANGLES[4][3] = { {0, 1, 3}, {1, 4, 3}, {1, 2, 4}, {3, 4, 6} };

static size_t GetTriangleCount(const Quadblock& quadblock) { return quadblock.IsQuadblock() ? 8 : 4; }

static std::array<Vec3, 3> GetTriangle(const Quadblock& quadblock, size_t triangle)
{
	const size_t* ids = quadblock.IsQuadblock() ? QUAD_TRIANGLES[triangle] : TRIBLOCK_TRIANGLES[triangle];
	const Vertex* vertices = quadblock.GetUnswizzledVertices();
	return { vertices[ids[0]].m_pos, vertices[ids[1]].m_pos, vertices[ids[2]].m_pos };
}

class AlphaImage
{
public:
	AlphaImage(const std::string& path)
	{
		int channels = 0;
		stbi_uc* image = stbi_load(path.c_str(), &m_width, &m_height, &channels, 4);
		if (!image) { return; }
		m_alpha.resize(static_cast<size_t>(m_width) * static_cast<size_t>(m_height));
		for (size_t i = 0; i < m_alpha.size(); i++) { m_alpha[i] = image[i * 4 + 3]; }
		stbi_image_free(image);
	}

	bool HasTransparency() const { return std::any_of(m_alpha.begin(), m_alpha.end(), [](uint8_t alpha) { return alpha != 255; }); }
	bool IsBlank() const { return std::all_of(m_alpha.begin(), m_alpha.end(), [](uint8_t alpha) { return alpha == 0; }); }

	// Only looks at the part of the texture that the face uses
	bool IsSeeThrough(const QuadUV& uvs) const
	{
		constexpr float MAX_STRAY_PIXELS = 0.02f; // Single dark pixels that were converted to transparent black
		const auto [minX, maxX] = GetPixels(uvs[0].x, uvs[1].x, uvs[2].x, uvs[3].x, m_width);
		const auto [minY, maxY] = GetPixels(uvs[0].y, uvs[1].y, uvs[2].y, uvs[3].y, m_height);
		size_t transparent = 0;
		for (int y = minY; y <= maxY; y++)
		{
			for (int x = minX; x <= maxX; x++) { transparent += m_alpha[static_cast<size_t>(y) * m_width + x] != 255 ? 1 : 0; }
		}
		return static_cast<float>(transparent) > MAX_STRAY_PIXELS * static_cast<float>((maxX - minX + 1) * (maxY - minY + 1));
	}

private:
	static std::pair<int, int> GetPixels(float a, float b, float c, float d, int size)
	{
		// Pixels whose center is covered, at least one
		const int first = std::clamp(static_cast<int>(std::ceil(std::min({ a, b, c, d }) * size - 0.5f)), 0, size - 1);
		const int last = std::clamp(static_cast<int>(std::floor(std::max({ a, b, c, d }) * size - 0.5f)), 0, size - 1);
		return { std::min(first, last), std::max(first, last) };
	}

private:
	int m_width = 0;
	int m_height = 0;
	std::vector<uint8_t> m_alpha;
};

// Semi-transparent and cut-out textures don't hide what's behind them.
static std::vector<uint8_t> FindSeeThroughQuads(const std::vector<Quadblock>& quadblocks)
{
	// The last face of a triblock isn't drawn
	auto FaceCount = [](const Quadblock& quadblock) { return quadblock.IsQuadblock() ? NUM_FACES_QUADBLOCK : NUM_FACES_QUADBLOCK - 1; };

	std::unordered_map<std::string, AlphaImage> textures;
	for (const Quadblock& quadblock : quadblocks)
	{
		for (size_t face = 0; face < FaceCount(quadblock); face++)
		{
			const std::string path = quadblock.GetTexPath(face).string();
			if (!path.empty() && !textures.contains(path)) { textures.insert({ path, AlphaImage(path) }); }
		}
	}
	// Some levels come without their textures, for example adventure hubs. All of their faces would be see-through.
	const bool texturesMissing = std::all_of(textures.begin(), textures.end(), [](const auto& texture) { return texture.second.IsBlank(); });

	std::vector<uint8_t> seeThrough(quadblocks.size(), 0);
	for (size_t i = 0; i < quadblocks.size(); i++)
	{
		for (size_t face = 0; face < FaceCount(quadblocks[i]); face++)
		{
			// The game leaves out one or both triangles of these faces. Two faces of a triblock only have one anyway.
			const uint32_t drawMode = quadblocks[i].GetFaceDrawMode(face);
			if (drawMode == FaceDrawMode::DRAW_NONE || (quadblocks[i].IsQuadblock() && drawMode != FaceDrawMode::DRAW_BOTH)) { seeThrough[i] = 1; }
		}
	}
	if (texturesMissing && !textures.empty()) { return seeThrough; }
	for (size_t i = 0; i < quadblocks.size(); i++)
	{
		const Quadblock& quadblock = quadblocks[i];
		bool textureHasTransparency = false;
		for (size_t face = 0; face < FaceCount(quadblock); face++)
		{
			const auto texture = textures.find(quadblock.GetTexPath(face).string());
			if (texture == textures.end() || !texture->second.HasTransparency()) { continue; }
			textureHasTransparency = true;
			if (texture->second.IsSeeThrough(quadblock.GetQuadUV(face))) { seeThrough[i] = 1; break; }
		}
		// Loading a level sets this flag if any pixel of the texture is transparent. Without one, the user has set it.
		if (quadblock.GetVisTreeTransparent() && !textureHasTransparency) { seeThrough[i] = 1; }
	}
	return seeThrough;
}

// Distance to the lowest opaque face above the point
static float DistanceToCeiling(const std::vector<std::array<Vec3, 3>>& triangles, const Vec3& point)
{
	constexpr float minDistance = 0.5f; // The quadblock below the camera and its neighbours
	float distance = std::numeric_limits<float>::max();
	for (const auto& [a, b, c] : triangles)
	{
		if (std::max({ a.y, b.y, c.y }) < point.y + minDistance) { continue; }
		const float det = (b.z - c.z) * (a.x - c.x) + (c.x - b.x) * (a.z - c.z);
		if (std::abs(det) < 0.001f) { continue; }
		const float u = ((b.z - c.z) * (point.x - c.x) + (c.x - b.x) * (point.z - c.z)) / det;
		const float v = ((c.z - a.z) * (point.x - c.x) + (a.x - c.x) * (point.z - c.z)) / det;
		if (u < 0.0f || v < 0.0f || u + v > 1.0f) { continue; }
		const float height = (u * a.y + v * b.y + (1.0f - u - v) * c.y) - point.y;
		if (height >= minDistance) { distance = std::min(distance, height); }
	}
	return distance;
}

// A random position above each quadblock that the game looks up the vis tree with. The same ones in every run.
static std::vector<CameraView> GenerateCameraViews(const std::vector<Quadblock>& quadblocks, const std::vector<uint8_t>& seeThrough)
{
	constexpr float ceilingMargin = 1.5f;

	std::vector<std::array<Vec3, 3>> triangles;
	std::vector<CameraView> views;
	for (size_t i = 0; i < quadblocks.size(); i++)
	{
		if (quadblocks[i].GetFlags() & QuadFlags::INVISIBLE_TRIGGER) { continue; }
		if (quadblocks[i].GetFlags() & QuadFlags::CAMERA_SEARCH) { views.push_back({ i, Vec3() }); }
		if (seeThrough[i]) { continue; }
		for (size_t triangle = 0; triangle < GetTriangleCount(quadblocks[i]); triangle++) { triangles.push_back(GetTriangle(quadblocks[i], triangle)); }
	}

#pragma omp parallel for schedule(dynamic)
	for (int i = 0; i < static_cast<int>(views.size()); i++)
	{
		const Quadblock& quadblock = quadblocks[views[i].quadIndex];
		const Vertex* vertices = quadblock.GetUnswizzledVertices();
		std::vector<Vec3> corners = { vertices[0].m_pos, vertices[2].m_pos, vertices[6].m_pos };
		if (quadblock.IsQuadblock()) { corners = { vertices[0].m_pos, vertices[2].m_pos, vertices[8].m_pos, vertices[6].m_pos }; }
		const Vec3 center = quadblock.IsQuadblock() ? vertices[4].m_pos : (corners[0] + corners[1] + corners[2]) / 3.0f;

		std::minstd_rand random(static_cast<unsigned>(views[i].quadIndex + 1));
		auto Random = [&random]() { return static_cast<float>(random() % 10000) / 10000.0f; };
		const size_t edge = random() % corners.size();
		const Vec3& corner = corners[edge];
		const Vec3 edgePoint = corner + (corners[(edge + 1) % corners.size()] - corner) * Random();
		const Vec3 point = center + (edgePoint - center) * (0.98f * std::sqrt(Random()));
		const float ceiling = DistanceToCeiling(triangles, point);
		const float height = std::min(2.0f + 8.0f * Random(), std::max(ceiling - ceilingMargin, ceiling * 0.5f));
		views[i].pos = point + Vec3(0.0f, height, 0.0f);
	}
	return views;
}

static const char* MISSING_PIXELS_VERTEX_SHADER = R"(#version 430
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 normal;
layout(location = 2) in ivec2 data; // quadblock index, double sided
uniform mat4 viewProjection;
uniform vec3 eye;
flat out int quadIndex;
out vec3 worldPosition;
void main()
{
	quadIndex = data.x;
	worldPosition = position;
	bool backface = data.y == 0 && dot(normal, eye - position) <= 0.0;
	gl_Position = backface ? vec4(2.0, 2.0, 2.0, 1.0) : viewProjection * vec4(position, 1.0);
})";

static const char* MISSING_PIXELS_FRAGMENT_SHADER = R"(#version 430
layout(early_fragment_tests) in;
layout(std430, binding = 0) buffer Result { uint quads[]; };
uniform int firstQuad;
uniform bool countPixels;
uniform vec3 eye;
uniform float maxDistance; // The far plane alone would reach further in the corners of the image
flat in int quadIndex;
in vec3 worldPosition;
void main()
{
	if (distance(worldPosition, eye) > maxDistance) { return; }
	if (countPixels) { atomicAdd(quads[firstQuad + quadIndex], 1u); }
})";

MissingPixelsRenderer::~MissingPixelsRenderer()
{
	if (m_window) { glfwDestroyWindow(m_window); }
}

bool MissingPixelsRenderer::Create()
{
	if (m_window) { return true; }
	if (!glfwInit()) { return false; }

	glfwDefaultWindowHints();
	glfwWindowHint(GLFW_VISIBLE, GLFW_FALSE);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 4);
	glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
	glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
	m_window = glfwCreateWindow(16, 16, "Vis tree", nullptr, nullptr);
	glfwDefaultWindowHints();
	if (!m_window) { return false; }

	if (!glad_glCreateShader) // Without the window of the editor, nothing has loaded the functions yet
	{
		GLFWwindow* previousContext = glfwGetCurrentContext();
		glfwMakeContextCurrent(m_window);
		const bool loaded = gladLoadGLLoader(reinterpret_cast<GLADloadproc>(glfwGetProcAddress)) != 0;
		glfwMakeContextCurrent(previousContext);
		if (!loaded) { glfwDestroyWindow(m_window); m_window = nullptr; return false; }
	}
	return true;
}

static GLuint CompileProgram()
{
	const GLuint program = glCreateProgram();
	const std::array<std::pair<GLenum, const char*>, 2> shaders = { { { GL_VERTEX_SHADER, MISSING_PIXELS_VERTEX_SHADER }, { GL_FRAGMENT_SHADER, MISSING_PIXELS_FRAGMENT_SHADER } } };
	for (const auto& [type, source] : shaders)
	{
		const GLuint shader = glCreateShader(type);
		glShaderSource(shader, 1, &source, nullptr);
		glCompileShader(shader);
		glAttachShader(program, shader);
		glDeleteShader(shader);
	}
	glLinkProgram(program);
	GLint linked = 0;
	glGetProgramiv(program, GL_LINK_STATUS, &linked);
	if (linked) { return program; }

	char log[1024] = {};
	glGetProgramInfoLog(program, sizeof(log), nullptr, log);
	printf("ERROR : Can't compile the missing pixels shader: %s\n", log);
	glDeleteProgram(program);
	return 0;
}

float MissingPixelsRenderer::Measure(const std::vector<Quadblock>& quadblocks, const std::vector<size_t>& quadToLeaf, const BitMatrix& visTree, float maxVisibilityDist, const std::atomic<bool>& cancel) const
{
	if (!m_window) { return -1.0f; }

	const std::vector<uint8_t> seeThrough = FindSeeThroughQuads(quadblocks);
	const std::vector<CameraView> views = GenerateCameraViews(quadblocks, seeThrough);
	if (views.empty()) { return -1.0f; }

	struct RenderVertex { float position[3]; float normal[3]; int32_t quadIndex; int32_t doubleSided; };
	std::vector<RenderVertex> vertices;
	std::vector<RenderVertex> seeThroughVertices;
	for (size_t i = 0; i < quadblocks.size(); i++)
	{
		const Quadblock& quadblock = quadblocks[i];
		if (quadblock.GetFlags() & QuadFlags::INVISIBLE_TRIGGER) { continue; }
		for (size_t triangle = 0; triangle < GetTriangleCount(quadblock); triangle++)
		{
			const std::array<Vec3, 3> points = GetTriangle(quadblock, triangle);
			const Vec3 normal = (points[2] - points[0]).Cross(points[1] - points[0]); // Same side as Quadblock::ComputeNormalVector
			for (const Vec3& p : points)
			{
				(seeThrough[i] ? seeThroughVertices : vertices).push_back({ {p.x, p.y, p.z}, {normal.x, normal.y, normal.z}, static_cast<int32_t>(i), quadblock.GetDrawDoubleSided() ? 1 : 0 });
			}
		}
	}
	const GLsizei numOpaque = static_cast<GLsizei>(vertices.size());
	vertices.insert(vertices.end(), seeThroughVertices.begin(), seeThroughVertices.end());
	const GLsizei numVertices = static_cast<GLsizei>(vertices.size());
	if (numVertices == 0) { return -1.0f; }

	GLFWwindow* previousContext = glfwGetCurrentContext();
	glfwMakeContextCurrent(m_window);
	typedef void (APIENTRY* MemoryBarrierFunc)(GLbitfield);
	const MemoryBarrierFunc memoryBarrier = reinterpret_cast<MemoryBarrierFunc>(glfwGetProcAddress("glMemoryBarrier"));
	const GLuint program = memoryBarrier ? CompileProgram() : 0;
	if (!program) { glfwMakeContextCurrent(previousContext); return -1.0f; }
	while (glGetError() != GL_NO_ERROR) {}

	constexpr GLsizei resolution = 320;
	GLuint vao, vbo, framebuffer, renderbuffers[2], resultBuffer;
	glGenVertexArrays(1, &vao);
	glBindVertexArray(vao);
	glGenBuffers(1, &vbo);
	glBindBuffer(GL_ARRAY_BUFFER, vbo);
	glBufferData(GL_ARRAY_BUFFER, vertices.size() * sizeof(RenderVertex), vertices.data(), GL_STATIC_DRAW);
	glEnableVertexAttribArray(0);
	glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(RenderVertex), reinterpret_cast<void*>(offsetof(RenderVertex, position)));
	glEnableVertexAttribArray(1);
	glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(RenderVertex), reinterpret_cast<void*>(offsetof(RenderVertex, normal)));
	glEnableVertexAttribArray(2);
	glVertexAttribIPointer(2, 2, GL_INT, sizeof(RenderVertex), reinterpret_cast<void*>(offsetof(RenderVertex, quadIndex)));

	glGenFramebuffers(1, &framebuffer);
	glBindFramebuffer(GL_FRAMEBUFFER, framebuffer);
	glGenRenderbuffers(2, renderbuffers);
	glBindRenderbuffer(GL_RENDERBUFFER, renderbuffers[0]);
	glRenderbufferStorage(GL_RENDERBUFFER, GL_DEPTH_COMPONENT32F, resolution, resolution);
	glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_RENDERBUFFER, renderbuffers[0]);
	glBindRenderbuffer(GL_RENDERBUFFER, renderbuffers[1]);
	glRenderbufferStorage(GL_RENDERBUFFER, GL_RGBA8, resolution, resolution);
	glFramebufferRenderbuffer(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_RENDERBUFFER, renderbuffers[1]);
	bool success = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;

	glViewport(0, 0, resolution, resolution);
	glEnable(GL_DEPTH_TEST);
	glDisable(GL_CULL_FACE);
	glColorMask(GL_FALSE, GL_FALSE, GL_FALSE, GL_FALSE);
	glUseProgram(program);
	const GLint viewProjectionLocation = glGetUniformLocation(program, "viewProjection");
	const GLint eyeLocation = glGetUniformLocation(program, "eye");
	const GLint firstQuadLocation = glGetUniformLocation(program, "firstQuad");
	const GLint countPixelsLocation = glGetUniformLocation(program, "countPixels");

	constexpr size_t VIEWS_PER_BATCH = 256;
	const size_t numQuads = quadblocks.size();
	const std::vector<uint32_t> cleared(VIEWS_PER_BATCH * numQuads, 0);
	std::vector<uint32_t> quads(VIEWS_PER_BATCH * numQuads);
	glGenBuffers(1, &resultBuffer);
	glBindBuffer(GL_SHADER_STORAGE_BUFFER, resultBuffer);

	constexpr float nearPlane = 0.4f;
	const float maxDistance = std::max(maxVisibilityDist, 1.0f);
	glUniform1f(glGetUniformLocation(program, "maxDistance"), maxDistance);
	const glm::mat4 projection = glm::frustum(-nearPlane, nearPlane, -nearPlane, nearPlane, nearPlane, maxDistance);
	const std::array<std::pair<glm::vec3, glm::vec3>, 6> directions =
	{ {
		{ { 1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f } }, { { -1.0f, 0.0f, 0.0f }, { 0.0f, 1.0f, 0.0f } },
		{ { 0.0f, 0.0f, 1.0f }, { 0.0f, 1.0f, 0.0f } }, { { 0.0f, 0.0f, -1.0f }, { 0.0f, 1.0f, 0.0f } },
		{ { 0.0f, 1.0f, 0.0f }, { 1.0f, 0.0f, 0.0f } }, { { 0.0f, -1.0f, 0.0f }, { 1.0f, 0.0f, 0.0f } },
	} };

	uint64_t pixels = 0, missing = 0;
	for (size_t firstView = 0; success && firstView < views.size(); firstView += VIEWS_PER_BATCH)
	{
		const size_t endView = std::min(views.size(), firstView + VIEWS_PER_BATCH);
		glBufferData(GL_SHADER_STORAGE_BUFFER, cleared.size() * sizeof(uint32_t), cleared.data(), GL_DYNAMIC_READ);
		glBindBufferBase(GL_SHADER_STORAGE_BUFFER, 0, resultBuffer);
		for (size_t view = firstView; view < endView; view++)
		{
			const glm::vec3 eye(views[view].pos.x, views[view].pos.y, views[view].pos.z);
			glUniform3f(eyeLocation, eye.x, eye.y, eye.z);
			glUniform1i(firstQuadLocation, static_cast<GLint>((view - firstView) * numQuads));
			for (const auto& [forward, up] : directions)
			{
				const glm::mat4 viewProjection = projection * glm::lookAt(eye, eye + forward, up);
				glUniformMatrix4fv(viewProjectionLocation, 1, GL_FALSE, &viewProjection[0][0]);

				// Only opaque faces hide others
				glDepthMask(GL_TRUE);
				glClear(GL_DEPTH_BUFFER_BIT);
				glDepthFunc(GL_LESS);
				glUniform1i(countPixelsLocation, 0);
				glDrawArrays(GL_TRIANGLES, 0, numOpaque);
				glDepthMask(GL_FALSE);
				glDepthFunc(GL_LEQUAL);
				glUniform1i(countPixelsLocation, 1);
				glDrawArrays(GL_TRIANGLES, 0, numVertices);
			}
		}
		memoryBarrier(GL_BUFFER_UPDATE_BARRIER_BIT);
		glGetBufferSubData(GL_SHADER_STORAGE_BUFFER, 0, (endView - firstView) * numQuads * sizeof(uint32_t), quads.data());
		for (size_t view = firstView; view < endView; view++)
		{
			const uint32_t* pixelsPerQuad = quads.data() + (view - firstView) * numQuads;
			const size_t leaf = quadToLeaf[views[view].quadIndex];
			for (size_t i = 0; i < numQuads; i++)
			{
				pixels += pixelsPerQuad[i];
				if (pixelsPerQuad[i] && !visTree.Get(leaf, quadToLeaf[i])) { missing += pixelsPerQuad[i]; }
			}
		}
		success = glGetError() == GL_NO_ERROR && !cancel;
	}

	glDeleteBuffers(1, &resultBuffer);
	glDeleteBuffers(1, &vbo);
	glDeleteVertexArrays(1, &vao);
	glDeleteRenderbuffers(2, renderbuffers);
	glDeleteFramebuffers(1, &framebuffer);
	glDeleteProgram(program);
	glfwMakeContextCurrent(previousContext);
	return success && pixels > 0 ? static_cast<float>(static_cast<double>(missing) / static_cast<double>(pixels)) : -1.0f;
}
