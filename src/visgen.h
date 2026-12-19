#pragma once

#include "bsp.h"
#include "missingpixels.h"
#include "vistree.h"

#include <future>
#include <memory>
#include <vector>

struct VisTreeStats
{
	size_t leafCount = 0;
	float quadsPerLeaf = 0.0f;
	float visibleQuads = 0.0f;
	size_t dataSize = 0;
	float missingPixels = -1.0f;
	std::vector<std::pair<size_t, size_t>> expensiveQuads;
};

struct VisTreeResult
{
	BitMatrix visTree;
	bool generated = false;
	VisTreeStats stats;
};

class VisTreeGenerator
{
public:
	VisTreeGenerator() {}
	VisTreeGenerator(const VisTreeGenerator&) = delete;
	VisTreeGenerator& operator=(const VisTreeGenerator&) = delete;
	~VisTreeGenerator();
	bool Start(const std::vector<Quadblock>& quadblocks, const BSP& bsp, const BitMatrix& existingVisTree = BitMatrix());
	void Cancel();
	bool IsRunning() const;
	bool IsFinished() const;
	float GetProgress() const;
	std::unique_ptr<VisTreeResult> GetResult();
	bool MatchesLevel(const std::vector<Quadblock>& quadblocks, const BSP& bsp) const;

private:
	std::unique_ptr<VisTreeResult> Run(const BitMatrix& existingVisTree, float maxVisibilityDist);
	VisTreeStats ComputeStats(const BitMatrix& visTree) const;

private:
	MissingPixelsRenderer m_renderer;
	std::vector<Quadblock> m_quadblocks;
	std::unique_ptr<VisTreeScene> m_scene;
	VisTreeProgress m_progress;
	std::future<std::unique_ptr<VisTreeResult>> m_result;
};
