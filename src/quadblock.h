#pragma once

#include "geo.h"
#include "vertex.h"
#include "psx_types.h"

#include <string>
#include <unordered_map>
#include <cstdint>
#include <array>
#include <filesystem>
#include <limits>
#include <functional>
#include <nlohmann/json.hpp>

static constexpr size_t NUM_FACES_QUADBLOCK = 4;
static constexpr size_t TURBO_PAD_INDEX_NONE = 0;
static constexpr float TURBO_PAD_QUADBLOCK_TRANSLATION = 0.5f;
static constexpr size_t RENDER_INDEX_NONE = std::numeric_limits<size_t>::max();

struct QuadFlags
{
	static constexpr uint16_t REFLECTION_2 = 1 << 0;
	static constexpr uint16_t MOON_GRAVITY = 1 << 1;
	static constexpr uint16_t REFLECTION_1 = 1 << 2;
	static constexpr uint16_t KICKERS = 1 << 3;
	static constexpr uint16_t OUT_OF_BOUNDS = 1 << 4;
	static constexpr uint16_t NEVER_USED = 1 << 5;
	static constexpr uint16_t TRIGGER_SCRIPT = 1 << 6;
	static constexpr uint16_t REVERB = 1 << 7;
	static constexpr uint16_t KICKERS_TWO = 1 << 8;
	static constexpr uint16_t MASK_GRAB = 1 << 9;
	static constexpr uint16_t TIGER_TEMPLE_DOOR = 1 << 10;
	static constexpr uint16_t CAMERA_SEARCH = 1 << 11;
	static constexpr uint16_t GROUND = 1 << 12;
	static constexpr uint16_t WALL = 1 << 13;
	static constexpr uint16_t NO_COLLISION = 1 << 14;
	static constexpr uint16_t INVISIBLE_TRIGGER = 1 << 15;
	static constexpr uint16_t DEFAULT = GROUND | CAMERA_SEARCH;
	static inline const std::unordered_map<std::string, uint16_t> LABELS = {
		{"Reflection 2", REFLECTION_2}, {"Moon Gravity", MOON_GRAVITY}, {"Reflection 1", REFLECTION_1},
		{"Kickers (?)", KICKERS}, {"Out of Bounds", OUT_OF_BOUNDS}, {"Never Used (?)", NEVER_USED},
		{"Trigger Script", TRIGGER_SCRIPT }, {"Reverb", REVERB}, {"Kickers Two (?)", KICKERS_TWO},
		{"Mask Grab", MASK_GRAB }, {"Tiger Temple Door", TIGER_TEMPLE_DOOR}, {"Camera Search", CAMERA_SEARCH},
		{"Ground", GROUND}, {"Wall", WALL}, {"No Collision", NO_COLLISION}, {"Invisible Trigger", INVISIBLE_TRIGGER}
	};
};

struct TerrainType
{
	static constexpr uint8_t TURBO_PAD = 1;
	static constexpr uint8_t SUPER_TURBO_PAD = 2;
	static constexpr uint8_t ASPHALT = 0;
	static constexpr uint8_t DIRT = 1;
	static constexpr uint8_t GRASS = 2;
	static constexpr uint8_t WOOD = 3;
	static constexpr uint8_t WATER = 4;
	static constexpr uint8_t STONE = 5;
	static constexpr uint8_t ICE = 6;
	static constexpr uint8_t TRACK = 7;
	static constexpr uint8_t ICY_ROAD = 8;
	static constexpr uint8_t SNOW = 9;
	static constexpr uint8_t NONE = 10;
	static constexpr uint8_t HARD_PACK = 11;
	static constexpr uint8_t METAL = 12;
	static constexpr uint8_t FAST_WATER = 13;
	static constexpr uint8_t MUD = 14;
	static constexpr uint8_t SIDE_SLIP = 15;
	static constexpr uint8_t RIVER_ASPHALT = 16;
	static constexpr uint8_t STEAM_ASPHALT = 17;
	static constexpr uint8_t OCEAN_ASPHALT = 18;
	static constexpr uint8_t SLOW_GRASS = 19;
	static constexpr uint8_t SLOW_DIRT = 20;
	static inline const std::string DEFAULT = "Asphalt";
	static inline const std::unordered_map<std::string, uint8_t> LABELS = {
		{"Asphalt", ASPHALT}, {"Dirt", DIRT}, {"Grass", GRASS}, {"Wood", WOOD}, {"Water", WATER}, {"Stone", STONE},
		{"Ice", ICE}, {"Track (?)", TRACK}, {"Icy Road", ICY_ROAD}, {"Snow", SNOW}, {"None (?)", NONE},
		{"Hard Pack (?)", HARD_PACK}, {"Metal", METAL}, {"Fast Water", FAST_WATER}, {"Mud", MUD}, {"Side Slip", SIDE_SLIP},
		{"River Asphalt", RIVER_ASPHALT}, {"Steam Asphalt", STEAM_ASPHALT}, {"Ocean Asphalt", OCEAN_ASPHALT},
		{"Slow Grass", SLOW_GRASS}, {"Slow Dirt", SLOW_DIRT},
	};
};

struct FaceRotateFlip
{
	static constexpr uint32_t NONE = 0;
	static constexpr uint32_t ROTATE_90 = 1;
	static constexpr uint32_t ROTATE_180 = 2;
	static constexpr uint32_t ROTATE_270 = 3;
	static constexpr uint32_t FLIP_ROTATE_270 = 4;
	static constexpr uint32_t FLIP_ROTATE_180 = 5;
	static constexpr uint32_t FLIP_ROTATE_90 = 6;
	static constexpr uint32_t FLIP = 7;
};

struct FaceDrawMode
{
	static constexpr uint32_t DRAW_BOTH = 0;
	static constexpr uint32_t DRAW_LEFT = 1;
	static constexpr uint32_t DRAW_RIGHT = 2;
	static constexpr uint32_t DRAW_NONE = 3;
};

enum class QuadblockTrigger
{
	NONE, TURBO_PAD, SUPER_TURBO_PAD
};

class Quadblock;
typedef std::function<void(const Quadblock&)> UpdateFilterCallback;

class Quadblock
{
public:
	Quadblock(const std::string& name, const std::vector<Point>& points,
		std::vector<std::vector<size_t>>& faceIndices, std::vector<std::vector<Vec2>>& faceUVs, std::vector<std::string>& faceMaterials,
		bool hasUV, UpdateFilterCallback filterCallback);
	Quadblock(const PSX::Quadblock& quadblock, const std::vector<PSX::Vertex>& vertices, UpdateFilterCallback filterCallback);
	void GenerateLowLOD();
	const std::string& GetName() const;
	Vec3 GetCenter() const;
	Vec3 GetNormal() const;
	const std::vector<std::array<size_t, 3>>& GetCollTriFacesIndexes() const;
	std::vector<std::array<size_t, 3>> GetTriFacesIndexes() const;
	std::array<Vec3, 3> GetTriFace(size_t id0, size_t id1, size_t id2) const;
	uint8_t GetTerrain() const;
	uint16_t GetFlags() const;
	bool GetWater() const;
	QuadblockTrigger GetTrigger() const;
	size_t GetTurboPadIndex() const;
	size_t GetBSPID() const;
	void SetBSPID(size_t id) const;
	bool GetHide() const;
	bool GetAnimated() const;
	bool GetFilter() const;
	const Color& GetFilterColor() const;
	bool GetDrawDoubleSided() const;
	bool GetCheckpointStatus() const;
	bool GetCheckpointPathable() const;
	bool GetVisTreeTransparent() const;
	int GetDrawOrderHigh() const;
	uint32_t GetFaceRotateFlip(size_t face) const;
	uint32_t GetFaceDrawMode(size_t face) const;
	int GetWeatherIntensity() const;
	int GetWeatherVanishRate() const;
	const QuadUV& GetQuadUV(size_t quad) const;
	const std::filesystem::path& GetTexPath(size_t face) const;
	const std::array<QuadUV, NUM_FACES_QUADBLOCK + 1>& GetUVs() const;
	size_t GetRenderPrimitiveIndex() const;
	const std::string& GetMaterial(size_t face) const;
	void SetRenderPrimitiveIndex(size_t triangleIndex);
	void SetTerrain(uint8_t terrain);
	void SetFlag(uint16_t flag);
	void SetWater(bool isWater);
	void SetCheckpoint(int index);
	int GetCheckpoint() const;
	void SetDrawDoubleSided(bool active);
	void SetCheckpointStatus(bool active);
	void SetCheckpointPathable(bool pathable);
	void SetVisTreeTransparent(bool transparent);
	void SetDrawOrderHigh(int drawOrderHigh);
	void SetName(const std::string& name);
	void SetTurboPadIndex(size_t index);
	void SetHide(bool active);
	void SetTextureID(int id, size_t quad);
	void SetAnimTextureOffset(int offset, size_t quad);
	bool IsQuadblock() const;
	void SetTrigger(QuadblockTrigger trigger);
	void SetTexPath(size_t face, const std::filesystem::path& path);
	void SetMaterial(size_t face, const std::string& material);
	void SetAnimated(bool animated);
	void SetFilter(bool filter);
	void SetFilterColor(const Color& color);
	void SetSpeedImpact(int speed);
	void SetFaceUVs(size_t faceIndex, const QuadUV& uvs);
	void SetOceanVertex(PSX::OceanVertex overt, size_t vertId);
	PSX::OceanVertex GetOceanVertex(size_t vertId) const;
	void SetWeatherIntensity(int intensity);
	void SetWeatherVanishRate(int vanishRate);
	void Translate(float ratio, const Vec3& direction);
	const BoundingBox& GetBoundingBox() const;
	std::vector<Primitive> ToGeometry(bool filterTriangles = false, const std::array<QuadUV, NUM_FACES_QUADBLOCK + 1>* overrideUvs = nullptr, const std::array<std::filesystem::path, NUM_FACES_QUADBLOCK + 1>* overrideTexturePaths = nullptr) const;
	std::vector<Vertex> GetVertices() const;
	const Vertex* const GetUnswizzledVertices() const;
	float DistanceClosestVertex(Vec3& out, const Vec3& v) const;
	bool IntersectRay(const Vec3& point, const Vec3& projectDir, float& outdist, Vec3& outnormal, float barycentricTolerance = EPSILON) const;
	bool SnapPoint(Vec3& pos, Vec3& rot, const Vec3& projectDir, float barycentricTolerance = EPSILON) const;
	bool Neighbours(const Quadblock& quadblock, float threshold = 0.1f) const;
	std::vector<uint8_t> Serialize(size_t id, size_t offTextures, const std::vector<size_t>& vertexIndexes) const;
	bool RenderUI(size_t checkpointCount, bool& resetBsp);
	Vec3 ComputeNormalVector(size_t id0, size_t id1, size_t id2) const;
	void ToJsonMetadata(nlohmann::json& json) const;
	void FromJsonMetadata(const nlohmann::json& json);
	void ToJsonGeometry(nlohmann::json& json) const;
	void FromJsonGeometry(const nlohmann::json& json);

private:
	void ResetUVs();
	void SetDefaultValues();
	void ComputeCollTrifaces();
	void ComputeBoundingBox();

private:
	/*
		p0 -- p1 -- p2
		|  q0 |  q1 |
		p3 -- p4 -- p5
		|  q2 |  q3 |
		p6 -- p7 -- p8
	*/
	bool m_triblock;
	bool m_animated;
	bool m_filter;
	bool m_checkpointPathable;
	bool m_checkpointStatus;
	bool m_visTreeTransparent;
	int m_drawOrderHigh;
	bool m_hide;
	Vertex m_p[NUM_VERTICES_QUADBLOCK];
	PSX::OceanVertex m_oVert[NUM_VERTICES_QUADBLOCK]; // INDEXED WITH PSX QUADBLOCK VERTEX ORDER
	BoundingBox m_bbox;
	std::string m_name;
	std::array<std::string, NUM_FACES_QUADBLOCK + 1> m_materials;
	int m_checkpointIndex;
	uint32_t m_faceDrawMode[NUM_FACES_QUADBLOCK];
	uint32_t m_faceRotateFlip[NUM_FACES_QUADBLOCK];
	bool m_doubleSided;
	uint16_t m_flags;
	uint8_t m_terrain;
	QuadblockTrigger m_trigger;
	bool m_water; //water as in animated water vertices, not water terrain.
	int m_downforce;
	int m_weatherIntensity;
	int m_weatherVanishRate;
	size_t m_turboPadIndex;
	Color m_filterColor;
	mutable size_t m_bspID;
	std::vector<std::array<size_t, 3>> m_collTriFaces;
	std::array<QuadUV, NUM_FACES_QUADBLOCK + 1> m_uvs; /* Last id is reserved for low tex */
	std::array<int, NUM_FACES_QUADBLOCK + 1> m_textureIDs = { -1, -1, -1, -1, -1 }; // -1 means no tex
	std::array<int, NUM_FACES_QUADBLOCK + 1> m_animTexOffset = { -1, -1, -1, -1, -1 };
	std::array<std::filesystem::path, NUM_FACES_QUADBLOCK + 1> m_texPaths;
	bool m_hasRawNormalData; //for raw normals
	uint8_t m_triNormalVecBitshift;
	int16_t m_triNormalVecDividend[10];
	size_t m_renderPrimitiveIndex = RENDER_INDEX_NONE;
	UpdateFilterCallback m_filterCallback;
};

class QuadException : public std::exception
{
public:
  explicit QuadException(const std::string& message) : m_message(message) {};
  const char* what() const throw() { return m_message.c_str(); }
private:
  std::string m_message;
};

int SnapToClosestQuad(const std::vector<Quadblock>& quadblocks, const std::vector<size_t>quadIndexes, Vec3& outpos, Vec3& outrot, const Vec3& projectDir, float negSnapLimit, float posSnapLimit, float barycentricTolerance = EPSILON);