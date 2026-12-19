#pragma once

#include "quadblock.h"
#include "vistree.h"

#include <atomic>
#include <vector>

struct GLFWwindow;

class MissingPixelsRenderer
{
public:
	MissingPixelsRenderer() {}
	MissingPixelsRenderer(const MissingPixelsRenderer&) = delete;
	MissingPixelsRenderer& operator=(const MissingPixelsRenderer&) = delete;
	~MissingPixelsRenderer();
	bool Create();
	float Measure(const std::vector<Quadblock>& quadblocks, const std::vector<size_t>& quadToLeaf, const BitMatrix& visTree, float maxVisibilityDist, const std::atomic<bool>& cancel) const;

private:
	GLFWwindow* m_window = nullptr;
};
