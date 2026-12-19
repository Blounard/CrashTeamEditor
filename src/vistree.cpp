#include "settings.h"
#include "vistree.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <omp.h>
#include <unordered_map>

bool BitMatrix::Get(size_t x, size_t y) const
{
	return m_data[(x * m_width) + y] != 0;
}

size_t BitMatrix::GetWidth() const
{
	return m_width;
}

size_t BitMatrix::GetHeight() const
{
	return m_height;
}

void BitMatrix::Set(bool value, size_t x, size_t y)
{
	m_data[(x * m_width) + y] = value ? 1 : 0;
}

void BitMatrix::SetRow(const std::vector<uint8_t>& rowData, size_t y)
{
	if (rowData.size() != m_width) { return; }
	const size_t rowStart = y * m_width;
	std::copy(rowData.begin(), rowData.end(), m_data.begin() + rowStart);
}

bool BitMatrix::IsEmpty() const
{
	return m_data.empty();
}

void BitMatrix::Clear()
{
	m_width = 0;
	m_height = 0;
	m_data.clear();
}

static constexpr float FAILSAFE = 0.5f;

struct VisTreeScene::Ray
{
	Ray(const Vec3& rayOrigin, const Vec3& rayDir) : origin(rayOrigin), dir(rayDir)
	{
		constexpr float epsilon = 0.00001f;
		invDir.x = 1.0f / (std::abs(dir.x) < epsilon ? epsilon : dir.x);
		invDir.y = 1.0f / (std::abs(dir.y) < epsilon ? epsilon : dir.y);
		invDir.z = 1.0f / (std::abs(dir.z) < epsilon ? epsilon : dir.z);
	}

	Vec3 origin;
	Vec3 dir;
	Vec3 invDir;
};

static std::vector<Vec3> GenerateSamplePointLeaf(const std::vector<Quadblock>& quadblocks, const BSP& leaf, float camera_raise, bool centerOnlySamples, bool isSource)
{
	// For a leaf node, generate all the points for the vis ray test.
	std::vector<Vec3> samples;
	const std::vector<size_t>& quadIndexes = leaf.GetQuadblockIndexes();
	const Vec3 up = Vec3(0.0f, 1.0f, 0.0f);
	const float dedupeThreshold = 0.5f;
	const float dedupeThresholdSquared = dedupeThreshold * dedupeThreshold;

	// Helper to check if a point already exists in samples
	auto isDuplicate = [&samples, dedupeThresholdSquared](const Vec3& point)
		{
			for (const Vec3& existing : samples)
			{
				if ((existing - point).LengthSquared() < dedupeThresholdSquared) { return true; }
			}
			return false;
		};

	// Helper to add point if not duplicate
	auto addIfUnique = [&samples, &isDuplicate](const Vec3& point, bool end)
		{
			if (!isDuplicate(point))
			{
				if (end) { samples.push_back(point); }
				else { samples.insert(samples.begin(), point); }
			}
		};

	for (size_t quadID : quadIndexes)
	{
		const Quadblock& quad = quadblocks[quadID];
		uint16_t flags = quad.GetFlags();
		if (isSource && !(flags & QuadFlags::CAMERA_SEARCH))
			continue;
		addIfUnique(quad.GetCenter() + (up * camera_raise), false);
		if (!centerOnlySamples)
		{
			if (quad.IsQuadblock())
			{
				const Vertex* verts = quad.GetUnswizzledVertices();
				addIfUnique(verts[0].m_pos, true);
				addIfUnique(verts[2].m_pos, true);
				addIfUnique(verts[6].m_pos, true);
				addIfUnique(verts[8].m_pos, true);
			}
			else
			{
				const Vertex* verts = quad.GetUnswizzledVertices();
				addIfUnique(verts[0].m_pos, true);
				addIfUnique(verts[2].m_pos, true);
				addIfUnique(verts[6].m_pos, true);
			}
		}
	}
	return samples;
}

VisTreeScene::VisTreeScene(const std::vector<Quadblock>& quadblocks, const BSP* root)
{
	constexpr float cameraHeight = 5.0f;

	m_settings.centerOnlySamples = VisTreeSettings::centerOnlySamples;
	m_settings.commutativeRays = VisTreeSettings::commutativeRays;
	m_settings.maxDistanceSquared = VisTreeSettings::maxVisibilityDist * VisTreeSettings::maxVisibilityDist;
	m_settings.sourceRadiusSquared = VisTreeSettings::raySourceRadius > 0 ? VisTreeSettings::raySourceRadius * VisTreeSettings::raySourceRadius : -1;
	m_settings.targetRadiusSquared = VisTreeSettings::rayTargetRadius > 0 ? VisTreeSettings::rayTargetRadius * VisTreeSettings::rayTargetRadius : -1;

	const std::vector<const BSP*> tree = root->GetTree();
	std::unordered_map<const BSP*, size_t> nodeIndexes;
	for (size_t i = 0; i < tree.size(); i++) { nodeIndexes[tree[i]] = i; }
	m_nodes.resize(tree.size());
	for (size_t i = 0; i < tree.size(); i++)
	{
		const BSP* bsp = tree[i];
		Node& node = m_nodes[i];
		node.min = bsp->GetBoundingBox().min;
		node.max = bsp->GetBoundingBox().max;
		if (bsp->GetLeftChildren()) { node.left = nodeIndexes[bsp->GetLeftChildren()]; m_nodes[node.left].parent = i; }
		if (bsp->GetRightChildren()) { node.right = nodeIndexes[bsp->GetRightChildren()]; m_nodes[node.right].parent = i; }
		if (bsp->IsBranch()) { continue; }

		node.leaf = m_leaves.size();
		Leaf& leaf = m_leaves.emplace_back();
		leaf.node = i;
		leaf.quadIndexes = bsp->GetQuadblockIndexes();
		leaf.sourceSamples = GenerateSamplePointLeaf(quadblocks, *bsp, cameraHeight, m_settings.centerOnlySamples, true);
		leaf.targetSamples = GenerateSamplePointLeaf(quadblocks, *bsp, 0.0f, m_settings.centerOnlySamples, false);
		leaf.firstQuad = m_quads.size();
		for (size_t quadIndex : leaf.quadIndexes)
		{
			const Quadblock& quadblock = quadblocks[quadIndex];
			Quad& quad = m_quads.emplace_back();
			quad.normals[0] = quadblock.ComputeNormalVector(0, 2, 6);
			quad.normals[1] = quadblock.ComputeNormalVector(2, 8, 6);
			quad.leaf = node.leaf;
			quad.transparent = quadblock.GetVisTreeTransparent();
			quad.doubleSided = quadblock.GetDrawDoubleSided();
			quad.quadblock = quadblock.IsQuadblock();
			quad.firstTriangle = m_triangles.size();
			for (const std::array<size_t, 3>&ids : quadblock.GetCollTriFacesIndexes())
			{
				const std::array<Vec3, 3> tri = quadblock.GetTriFace(ids[0], ids[1], ids[2]);
				m_triangles.push_back({ tri[0], tri[1] - tri[0], tri[2] - tri[0] });
			}
			quad.endTriangle = m_triangles.size();
		}
		leaf.endQuad = m_quads.size();
	}

	size_t order = 0;
	std::vector<size_t> stack = { 0 };
	while (!stack.empty())
	{
		const Node& node = m_nodes[stack.back()];
		stack.pop_back();
		if (node.leaf != NO_INDEX) { m_leaves[node.leaf].order = order++; continue; }
		if (node.right != NO_INDEX) { stack.push_back(node.right); }
		if (node.left != NO_INDEX) { stack.push_back(node.left); }
	}
}

size_t VisTreeScene::GetLeafCount() const
{
	return m_leaves.size();
}

const std::vector<size_t>& VisTreeScene::GetLeafQuadIndexes(size_t leaf) const
{
	return m_leaves[leaf].quadIndexes;
}

size_t VisTreeScene::GetNodeCount() const
{
	return m_nodes.size();
}

// Ray-AABB intersection test using the slab method
// Returns true if the ray intersects the bounding box, and sets tmin and tmax to the distances to its near and far side
bool VisTreeScene::IntersectBox(const Ray& ray, const Node& node, float& tmin, float& tmax)
{
	const float t1 = (node.min.x - ray.origin.x) * ray.invDir.x;
	const float t2 = (node.max.x - ray.origin.x) * ray.invDir.x;
	const float t3 = (node.min.y - ray.origin.y) * ray.invDir.y;
	const float t4 = (node.max.y - ray.origin.y) * ray.invDir.y;
	const float t5 = (node.min.z - ray.origin.z) * ray.invDir.z;
	const float t6 = (node.max.z - ray.origin.z) * ray.invDir.z;

	// Find the min and max for each axis
	tmin = std::max(std::max(std::min(t1, t2), std::min(t3, t4)), std::min(t5, t6));
	tmax = std::min(std::min(std::max(t1, t2), std::max(t3, t4)), std::max(t5, t6));

	// Failsafe : if the origin is almost inside the BBox, we return true
	if (node.min.x - FAILSAFE < ray.origin.x && ray.origin.x < node.max.x + FAILSAFE
		&& node.min.y - FAILSAFE < ray.origin.y && ray.origin.y < node.max.y + FAILSAFE
		&& node.min.z - FAILSAFE < ray.origin.z && ray.origin.z < node.max.z + FAILSAFE)
	{
		tmin = -1.0f; // We fake tmin negative with a true return to say we are inside
		return true;
	}
	// No intersection if tmax < 0 (box is behind ray) or tmin > tmax (ray misses box)
	return !(tmax < 0.0f || tmin > tmax);
}

bool VisTreeScene::IntersectQuad(const Ray& ray, const Quad& quad, size_t targetLeaf, float& dist) const
{
	constexpr float barycentricTolerance = 0.5f;

	if (quad.transparent && quad.leaf != targetLeaf) { return false; }
	// Ideally, a quad has 8 normal, but I just test 2
	if (!quad.doubleSided && !(quad.normals[0].Dot(ray.dir) < 0) && !(quad.quadblock && quad.normals[1].Dot(ray.dir) < 0)) { return false; }

	for (size_t i = quad.firstTriangle; i < quad.endTriangle; i++)
	{
		// Same as TestBarycentric, but without the normal and with edges that are already known
		const Triangle& triangle = m_triangles[i];
		const Vec3 pvec = ray.dir.Cross(triangle.edge2);
		const float det = triangle.edge1.Dot(pvec);
		if (std::abs(det) < EPSILON) { continue; }
		const float invDet = 1.0f / det;
		const Vec3 tvec = ray.origin - triangle.point;
		const float u = tvec.Dot(pvec) * invDet;
		if (u < -barycentricTolerance || u > 1.0f + barycentricTolerance) { continue; }
		const Vec3 qvec = tvec.Cross(triangle.edge1);
		const float v = ray.dir.Dot(qvec) * invDet;
		if (v < -barycentricTolerance || v > 1.0f + barycentricTolerance || u + v > 1.0f + barycentricTolerance) { continue; }
		dist = triangle.edge2.Dot(qvec) * invDet;
		if (dist > -FAILSAFE) { return true; }
	}
	return false;
}

float VisTreeScene::GetLeafDistanceSquared(size_t leaf1, size_t leaf2) const
{
	// Return the closest distance between the BBox of leaf1 and leaf2.
	// Return 0.0f if they are intersecting, or one is included in the other
	const Node& a = m_nodes[m_leaves[leaf1].node];
	const Node& b = m_nodes[m_leaves[leaf2].node];

	float dx = std::max({ 0.0f, b.min.x - a.max.x, a.min.x - b.max.x });
	float dy = std::max({ 0.0f, b.min.y - a.max.y, a.min.y - b.max.y });
	float dz = std::max({ 0.0f, b.min.z - a.max.z, a.min.z - b.max.z });
	return (dx * dx + dy * dy + dz * dz);
}

// True if the ray goes through the leaf and all nodes above it
bool VisTreeScene::IsReached(const Ray& ray, size_t leaf, float maxDist) const
{
	for (size_t node = m_leaves[leaf].node; node != NO_INDEX; node = m_nodes[node].parent)
	{
		float tmin, tmax;
		if (!IntersectBox(ray, m_nodes[node], tmin, tmax) || tmin > maxDist) { return false; }
	}
	return true;
}

// The target leaf is visible if it contains the closest quadblock the ray hits, with a tolerance in its favour.
// tmin and tmax are the distances to the box of the target leaf.
bool VisTreeScene::IsTargetVisible(const Ray& ray, size_t targetLeaf, float tmin, float tmax, size_t& lastBlocker) const
{
	// Start with the target itself: without a hit there, nothing else matters.
	const Leaf& target = m_leaves[targetLeaf];
	float targetDist = std::numeric_limits<float>::max();
	float dist = 0.0f;
	for (size_t i = target.firstQuad; i < target.endQuad; i++)
	{
		if (IntersectQuad(ray, m_quads[i], targetLeaf, dist)) { targetDist = std::min(targetDist, dist - FAILSAFE); }
	}
	if (targetDist == std::numeric_limits<float>::max() || !IsReached(ray, targetLeaf, tmax)) { return false; }

	auto Blocks = [&](size_t quad, float leafTmax)
		{
			if (!IntersectQuad(ray, m_quads[quad], targetLeaf, dist)) { return false; }
			if (dist + FAILSAFE < tmin || dist < targetDist) { return true; }
			if (dist != targetDist) { return false; }
			// At the same distance, the leaf with the closer far side wins
			return leafTmax != tmax ? leafTmax < tmax : m_leaves[m_quads[quad].leaf].order < target.order;
		};

	// The quadblock that blocked the previous ray often blocks this one too
	if (lastBlocker != NO_INDEX && m_quads[lastBlocker].leaf != targetLeaf && IsReached(ray, m_quads[lastBlocker].leaf, tmax))
	{
		float blockerTmin, blockerTmax;
		IntersectBox(ray, m_nodes[m_leaves[m_quads[lastBlocker].leaf].node], blockerTmin, blockerTmax);
		if (Blocks(lastBlocker, blockerTmax)) { return false; }
	}

	struct Entry { size_t node; float tmax; };
	thread_local std::vector<Entry> stack;
	stack.clear();
	auto Push = [&](size_t node)
		{
			float nodeTmin, nodeTmax;
			if (node != NO_INDEX && IntersectBox(ray, m_nodes[node], nodeTmin, nodeTmax) && !(nodeTmin > tmax)) { stack.push_back({ node, nodeTmax }); }
		};
	Push(0);
	while (!stack.empty())
	{
		const Entry entry = stack.back();
		stack.pop_back();
		const Node& node = m_nodes[entry.node];
		if (node.leaf == NO_INDEX)
		{
			// Close quadblocks are more likely to block the ray
			const size_t first = stack.size();
			Push(node.right);
			Push(node.left);
			if (stack.size() == first + 2 && stack[first].tmax < stack[first + 1].tmax) { std::swap(stack[first], stack[first + 1]); }
			continue;
		}
		if (node.leaf == targetLeaf) { continue; }
		const Leaf& leaf = m_leaves[node.leaf];
		for (size_t i = leaf.firstQuad; i < leaf.endQuad; i++)
		{
			if (Blocks(i, entry.tmax)) { lastBlocker = i; return false; }
		}
	}
	return true;
}

bool VisTreeScene::IsLeafVisible(size_t sourceLeaf, size_t targetLeaf, size_t& lastBlocker) const
{
	if (sourceLeaf == targetLeaf) { return true; }
	const float leafDistanceSquared = GetLeafDistanceSquared(sourceLeaf, targetLeaf);
	if (m_settings.sourceRadiusSquared > leafDistanceSquared || m_settings.targetRadiusSquared > leafDistanceSquared) { return true; }

	const Node& targetNode = m_nodes[m_leaves[targetLeaf].node];
	for (const Vec3& pointA : m_leaves[sourceLeaf].sourceSamples)
	{
		for (const Vec3& pointB : m_leaves[targetLeaf].targetSamples)
		{
			Vec3 directionVector = pointB - pointA;
			if (directionVector.LengthSquared() > m_settings.maxDistanceSquared) { continue; }
			directionVector.Normalize();

			const Ray ray(pointA, directionVector);
			float tmin, tmax;
			if (!IntersectBox(ray, targetNode, tmin, tmax)) { continue; } // Weird edge case that shouldn't happen, but still does...
			if (tmin < 0.0f) { return true; } // We are inside the Bbox.
			if (std::abs(directionVector.LengthSquared() - 1.0f) > EPSILON) { continue; }
			if (IsTargetVisible(ray, targetLeaf, tmin, tmax, lastBlocker)) { return true; }
		}
	}
	return false;
}

void VisTreeScene::FillBlindLeaves(BitMatrix& vizMatrix) const
{
	// Extra Step : So far, a leaf with no Camera Search Flag is blind. However, a quad with no Camera Search Flag can be used for PVS
	// if no quads with Camera Search are found nearby (the game default to driver->underDriver->pvs). This is rare but can happen, like when jumping off a cliff, over some OOB
	// We give those leaves the visibility of the closest non blind leaf (and stays blind if none)
	std::vector<BoundingBox> boxes;
	for (const Leaf& leaf : m_leaves)
	{
		BoundingBox box;
		box.min = m_nodes[leaf.node].min;
		box.max = m_nodes[leaf.node].max;
		boxes.push_back(box);
	}
	std::vector<bool> blindLeaves;
	for (size_t leafA = 0; leafA < m_leaves.size(); leafA++)
	{
		bool blind = true;
		for (size_t leafB = 0; leafB < m_leaves.size(); leafB++)
		{
			if (vizMatrix.Get(leafA, leafB))
				blind = false;
		}
		blindLeaves.push_back(blind);
	}
	for (size_t leafA = 0; leafA < m_leaves.size(); leafA++)
	{
		if (blindLeaves[leafA])
		{
			constexpr size_t INVALID = std::numeric_limits<size_t>::max();
			float closestDist = std::numeric_limits<float>::max();
			size_t closestValid = INVALID;
			for (size_t leafB = 0; leafB < m_leaves.size(); leafB++)
			{
				float otherDist = boxes[leafA].Distance(boxes[leafB]);
				if (!blindLeaves[leafB] && otherDist < closestDist)
				{
					closestDist = otherDist;
					closestValid = leafB;
				}
			}
			if (closestValid != INVALID)
			{
				for (size_t leafB = 0; leafB < m_leaves.size(); leafB++)
				{
					vizMatrix.Set(vizMatrix.Get(closestValid, leafB), leafA, leafB);
				}
			}
		}
	}
}

BitMatrix VisTreeScene::GenerateVisTree(VisTreeProgress* progress) const
{
	const int leafCount = static_cast<int>(m_leaves.size());

	// Each thread only writes to the rows of its own source leaves
	std::vector<std::vector<uint8_t>> hits(m_leaves.size(), std::vector<uint8_t>(m_leaves.size(), 0));
	std::atomic<int> finishedLeaves = 0;
	// In the background, one thread stays free for the editor
	const int threadCount = std::max(1, progress ? omp_get_num_procs() - 1 : omp_get_max_threads());
#pragma omp parallel for schedule(dynamic) num_threads(threadCount)
	for (int leafA = 0; leafA < leafCount; leafA++)
	{
		if (!m_leaves[leafA].sourceSamples.empty()) // Happen when the source leaf only has non camera search quads. Avoid setting a visibility to it.
		{
			size_t lastBlocker = NO_INDEX;
			for (int leafB = 0; leafB < leafCount; leafB++)
			{
				if (progress && progress->cancel) { break; }
				hits[leafA][leafB] = IsLeafVisible(leafA, leafB, lastBlocker) ? 1 : 0;
			}
		}
		if (progress) { progress->progress = static_cast<float>(++finishedLeaves) / static_cast<float>(leafCount); }
	}
	if (progress && progress->cancel) { return BitMatrix(); }

	std::vector<std::vector<size_t>> sourceNeighbours(m_leaves.size());
	std::vector<std::vector<size_t>> targetNeighbours(m_leaves.size());
	for (size_t a = 0; a < m_leaves.size(); a++)
	{
		for (size_t b = 0; b < m_leaves.size(); b++)
		{
			const float distanceSquared = GetLeafDistanceSquared(a, b);
			if (distanceSquared < m_settings.sourceRadiusSquared && !m_leaves[b].sourceSamples.empty()) { sourceNeighbours[a].push_back(b); }
			if (distanceSquared < m_settings.targetRadiusSquared) { targetNeighbours[a].push_back(b); }
		}
	}

	BitMatrix vizMatrix = BitMatrix(m_leaves.size(), m_leaves.size());
	auto SetVisible = [&](size_t source, size_t target)
		{
			vizMatrix.Set(true, source, target);
			if (m_settings.commutativeRays) { vizMatrix.Set(true, target, source); }
		};
	for (size_t leafA = 0; leafA < m_leaves.size(); leafA++)
	{
		for (size_t leafB = 0; leafB < m_leaves.size(); leafB++)
		{
			if (!hits[leafA][leafB]) { continue; }
			SetVisible(leafA, leafB);
			for (size_t neighbour : sourceNeighbours[leafA]) { SetVisible(neighbour, leafB); }
			for (size_t neighbour : targetNeighbours[leafB]) { SetVisible(leafA, neighbour); }
		}
	}
	FillBlindLeaves(vizMatrix);
	return vizMatrix;
}

BitMatrix GenerateVisTree(const std::vector<Quadblock>& quadblocks, const BSP* root)
{
	auto start_time = std::chrono::high_resolution_clock::now();

	const VisTreeScene scene(quadblocks, root);
	const BitMatrix vizMatrix = scene.GenerateVisTree();
	const size_t leafCount = scene.GetLeafCount();

	int count = 0;
	for (size_t leafA = 0; leafA < leafCount; leafA++)
	{
		for (size_t leafB = 0; leafB < leafCount; leafB++)
		{
			if (vizMatrix.Get(leafA, leafB)) { count++; }
		}
	}
	int max = static_cast<int>(leafCount * leafCount);
	float ratio = 100.0f * static_cast<float>(count) / static_cast<float>(max);
	printf("Visibility: %d/%d,  %f%%\n", count, max, ratio);

	auto elapsed = std::chrono::high_resolution_clock::now() - start_time;
	long long total_seconds = std::chrono::duration_cast<std::chrono::seconds>(elapsed).count();
	long long mins = total_seconds / 60;
	long long secs = total_seconds % 60;

	printf("Runtime %lldmin %lldsec\n", mins, secs);
	return vizMatrix;
}
