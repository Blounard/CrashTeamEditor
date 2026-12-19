#include "settings.h"
#include "visgen.h"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <exception>
#include <set>

VisTreeGenerator::~VisTreeGenerator()
{
	Cancel();
	if (m_result.valid()) { m_result.wait(); }
}

bool VisTreeGenerator::Start(const std::vector<Quadblock>& quadblocks, const BSP& bsp, const BitMatrix& existingVisTree)
{
	if (IsRunning() || quadblocks.empty() || bsp.IsEmpty() || !bsp.IsValid())
	{
		return false;
	}

	m_quadblocks = quadblocks;
	m_scene = std::make_unique<VisTreeScene>(quadblocks, &bsp);

	if (!existingVisTree.IsEmpty() && existingVisTree.GetWidth() != m_scene->GetLeafCount())
	{
		return false;
	}

	m_renderer.Create();
	m_progress.progress = 0.0f;
	m_progress.cancel = false;
	m_result = std::async(std::launch::async, &VisTreeGenerator::Run, this, existingVisTree, VisTreeSettings::maxVisibilityDist);
	return true;
}

void VisTreeGenerator::Cancel()
{
	m_progress.cancel = true;
}

bool VisTreeGenerator::IsRunning() const
{
	return m_result.valid();
}

bool VisTreeGenerator::IsFinished() const
{
	return m_result.valid() && m_result.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
}

float VisTreeGenerator::GetProgress() const
{
	return m_progress.progress;
}

std::unique_ptr<VisTreeResult> VisTreeGenerator::GetResult()
{
	return m_result.valid() ? m_result.get() : nullptr;
}

bool VisTreeGenerator::MatchesLevel(const std::vector<Quadblock>& quadblocks, const BSP& bsp) const
{
	return m_scene && quadblocks.size() == m_quadblocks.size() && *m_scene == VisTreeScene(quadblocks, &bsp);
}

std::unique_ptr<VisTreeResult> VisTreeGenerator::Run(const BitMatrix& existingVisTree, float maxVisibilityDist)
{
	try
	{
		std::unique_ptr<VisTreeResult> result = std::make_unique<VisTreeResult>();
		result->generated = existingVisTree.IsEmpty();
		result->visTree = result->generated ? m_scene->GenerateVisTree(&m_progress) : existingVisTree;

		if (m_progress.cancel)
		{
			return nullptr;
		}

		result->stats = ComputeStats(result->visTree);
		std::vector<size_t> quadToLeaf(m_quadblocks.size(), 0);

		for (size_t leaf = 0; leaf < m_scene->GetLeafCount(); leaf++)
		{
			for (size_t quadIndex : m_scene->GetLeafQuadIndexes(leaf))
			{
				quadToLeaf[quadIndex] = leaf;
			}
		}

		result->stats.missingPixels = m_renderer.Measure(m_quadblocks, quadToLeaf, result->visTree, maxVisibilityDist, m_progress.cancel);
		if (m_progress.cancel)
		{
			return nullptr;
		}

		return result;
	}
	catch (const std::exception& e)
	{
		printf("ERROR : Vis tree generation failed: %s\n", e.what());
	}

	return nullptr;
}

VisTreeStats VisTreeGenerator::ComputeStats(const BitMatrix& visTree) const
{
	constexpr size_t NUM_EXPENSIVE_QUADS = 10;
	constexpr size_t BITS_PER_SLOT = 32;
	const size_t leafCount = m_scene->GetLeafCount();
	VisTreeStats stats;
	stats.leafCount = leafCount;
	stats.quadsPerLeaf = static_cast<float>(m_quadblocks.size()) / static_cast<float>(leafCount);

	std::set<std::vector<bool>> distinctRows;
	size_t cameraLeafCount = 0;
	double visibleSum = 0.0;

	for (size_t leafA = 0; leafA < leafCount; leafA++)
	{
		std::vector<bool> row(leafCount);
		size_t visibleQuads = 0;

		for (size_t leafB = 0; leafB < leafCount; leafB++)
		{
			row[leafB] = visTree.Get(leafA, leafB);
			if (row[leafB])
			{
				visibleQuads += m_scene->GetLeafQuadIndexes(leafB).size();
			}
		}

		distinctRows.insert(row);

		const std::vector<size_t>& quadIndexes = m_scene->GetLeafQuadIndexes(leafA);
		const auto cameraQuad = std::find_if(quadIndexes.begin(), quadIndexes.end(), [&](size_t index) { return (m_quadblocks[index].GetFlags() & QuadFlags::CAMERA_SEARCH) != 0; });

		if (cameraQuad == quadIndexes.end())
		{
			continue;
		}

		cameraLeafCount++;
		visibleSum += static_cast<double>(visibleQuads) / static_cast<double>(m_quadblocks.size());
		stats.expensiveQuads.push_back({ *cameraQuad, visibleQuads });
	}

	if (cameraLeafCount > 0)
	{
		stats.visibleQuads = static_cast<float>(visibleSum / static_cast<double>(cameraLeafCount));
	}

	std::stable_sort(stats.expensiveQuads.begin(), stats.expensiveQuads.end(), [](const auto& a, const auto& b)
		{
			return a.second > b.second;
		}
	);

	if (stats.expensiveQuads.size() > NUM_EXPENSIVE_QUADS)
	{
		stats.expensiveQuads.resize(NUM_EXPENSIVE_QUADS);
	}

	stats.dataSize = distinctRows.size() * ((m_scene->GetNodeCount() + BITS_PER_SLOT - 1) / BITS_PER_SLOT) * sizeof(uint32_t);
	return stats;
}
