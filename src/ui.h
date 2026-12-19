#pragma once

#include "level.h"
#include "visgen.h"

#include <string>

struct Settings
{
	static int w_width;
	static int w_height;
	static int w_x;
	static int w_y;
	static bool w_maximized;
	static bool w_spawn;
	static bool w_level;
	static bool w_material;
	static bool w_animtex;
	static bool w_quadblocks;
	static bool w_checkpoints;
	static bool w_bsp;
	static bool w_renderer;
	static bool w_ghost;
	static bool w_python;
	static bool w_modelImporter;
	static bool w_bot;
	static std::string m_lastOpenedFolder;
	static std::string m_lastOpenedScriptFolder;
	static std::string m_lastOpenedModelFolder;
};

class UI
{
public:
	UI();
	void Render();
private:
	void MainMenu();
	void RenderWorld();
	void VisTreeWindow();
	void ApplyVisTree();

private:
	Level m_lev;
	Renderer m_rend;
	VisTreeGenerator m_visGenerator;
	VisTreeStats m_visStats;
	BitMatrix m_visStatsTree; // The vis tree that the statistics belong to
	std::string m_visMessage;
};
