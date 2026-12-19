#pragma once

#include "bsp.h"
#include "geo.h"
#include "quadblock.h"

#include <atomic>
#include <cstdint>
#include <limits>
#include <nlohmann/json.hpp>
#include <vector>



class BitMatrix
{
public:
	BitMatrix() : m_width(0), m_height(0) {};
	BitMatrix(size_t width, size_t height) : m_width(width), m_height(height), m_data(width* height, 0) {}

	bool operator==(const BitMatrix& other) const = default;
	bool Get(size_t x, size_t y) const;
	size_t GetWidth() const;
	size_t GetHeight() const;
	void Set(bool value, size_t x, size_t y);
	void SetRow(const std::vector<uint8_t>& rowData, size_t y);
	bool IsEmpty() const;
	void Clear();
	void ToJson(nlohmann::json& json) const;
	void FromJson(const nlohmann::json& json);

private:
	size_t m_width;
	size_t m_height;
	std::vector<uint8_t> m_data;
};

struct VisTreeProgress
{
	std::atomic<float> progress = 0.0f;
	std::atomic<bool> cancel = false;
};

class VisTreeScene
{
public:
	VisTreeScene(const std::vector<Quadblock>& quadblocks, const BSP* root);
	bool operator==(const VisTreeScene& other) const = default;
	size_t GetLeafCount() const;
	const std::vector<size_t>& GetLeafQuadIndexes(size_t leaf) const;
	size_t GetNodeCount() const;
	BitMatrix GenerateVisTree(VisTreeProgress* progress = nullptr) const;

private:
	static constexpr size_t NO_INDEX = std::numeric_limits<size_t>::max();

	struct Node
	{
		Vec3 min;
		Vec3 max;
		size_t left = NO_INDEX;
		size_t right = NO_INDEX;
		size_t parent = NO_INDEX;
		size_t leaf = NO_INDEX;

		bool operator==(const Node& other) const { return left == other.left && right == other.right && parent == other.parent && leaf == other.leaf; }
	};

	struct Leaf
	{
		size_t node = NO_INDEX;
		size_t order = 0;
		size_t firstQuad = 0;
		size_t endQuad = 0;
		std::vector<size_t> quadIndexes;
		std::vector<Vec3> sourceSamples;
		std::vector<Vec3> targetSamples;

		bool operator==(const Leaf& other) const = default;
	};

	struct Quad
	{
		Vec3 normals[2];
		size_t firstTriangle = 0;
		size_t endTriangle = 0;
		size_t leaf = 0;
		bool transparent = false;
		bool doubleSided = false;
		bool quadblock = false;

		bool operator==(const Quad& other) const = default;
	};

	struct Triangle
	{
		Vec3 point;
		Vec3 edge1;
		Vec3 edge2;

		bool operator==(const Triangle& other) const = default;
	};

	struct Settings
	{
		bool centerOnlySamples;
		bool commutativeRays;
		float maxDistanceSquared;
		float sourceRadiusSquared;
		float targetRadiusSquared;

		bool operator==(const Settings& other) const = default;
	};

	struct Ray;

	static bool IntersectBox(const Ray& ray, const Node& node, float& tmin, float& tmax);
	bool IntersectQuad(const Ray& ray, const Quad& quad, size_t targetLeaf, float& dist) const;
	float GetLeafDistanceSquared(size_t leaf1, size_t leaf2) const;
	bool IsReached(const Ray& ray, size_t leaf, float maxDist) const;
	bool IsTargetVisible(const Ray& ray, size_t targetLeaf, float tmin, float tmax, size_t& lastBlocker) const;
	bool IsLeafVisible(size_t sourceLeaf, size_t targetLeaf, size_t& lastBlocker) const;
	void FillBlindLeaves(BitMatrix& vizMatrix) const;

private:
	Settings m_settings;
	std::vector<Node> m_nodes;
	std::vector<Leaf> m_leaves;
	std::vector<Quad> m_quads;
	std::vector<Triangle> m_triangles;
};

BitMatrix GenerateVisTree(const std::vector<Quadblock>& quadblocks, const BSP* root);
