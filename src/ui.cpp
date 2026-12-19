#include "ui.h"

#include "renderer.h"
#include "settings.h"

#include <imgui.h>
#include <portable-file-dialogs.h>

#include <cmath>
#include <filesystem>

int Settings::w_width = 1024;
int Settings::w_height = 768;
int Settings::w_x = 50;
int Settings::w_y = 50;
bool Settings::w_maximized = false;
bool Settings::w_spawn = false;
bool Settings::w_level = false;
bool Settings::w_material = false;
bool Settings::w_animtex = false;
bool Settings::w_quadblocks = false;
bool Settings::w_checkpoints = false;
bool Settings::w_bsp = false;
bool Settings::w_renderer = false;
bool Settings::w_ghost = false;
bool Settings::w_python = false;
bool Settings::w_modelImporter = false;
bool Settings::w_bot = false;
std::string Settings::m_lastOpenedFolder = ".";
std::string Settings::m_lastOpenedScriptFolder = ".";
std::string Settings::m_lastOpenedModelFolder = ".";

UI::UI() : m_rend(Settings::w_width, Settings::w_height)
{
	m_lev.InitModels(m_rend);
}

void UI::Render()
{
	MainMenu();
	m_lev.RenderUI(m_rend);
	VisTreeWindow();
	if (GuiRenderSettings::showRenderer)
	{
		RenderWorld();
	}
}

void UI::MainMenu()
{
	if (ImGui::BeginMainMenuBar())
	{
		if (ImGui::BeginMenu("File"))
		{
			if (ImGui::MenuItem("Open"))
			{
				auto selection = pfd::open_file("Level File", Settings::m_lastOpenedFolder, {"Level Files", "*.obj *.lev"}, pfd::opt::force_path).result();
				if (!selection.empty())
				{
					const std::filesystem::path levPath = selection.front();
					Settings::m_lastOpenedFolder = levPath.string();
					if (!m_lev.Load(levPath, true)) { m_lev.Clear(false); }
					else { m_rend.SetCameraToLevelSpawn(m_lev.m_spawn[1].pos, m_lev.m_spawn[1].rot); }
				}
			}
			if (ImGui::MenuItem("Save LEV + VRM", nullptr, nullptr, m_lev.IsLoaded()))
			{
				auto selection = pfd::select_folder("Level Folder", m_lev.GetParentPath().string(), pfd::opt::force_path).result();
				if (!selection.empty())
				{
					const std::filesystem::path path = selection + "\\";
					m_lev.SaveLEV(path, false);
				}
			}

			if (ImGui::MenuItem("Save LEV only", nullptr, nullptr, m_lev.IsLoaded() && m_lev.HasRawTexture()))
			{
				auto selection = pfd::select_folder("Level Folder", m_lev.GetParentPath().string(), pfd::opt::force_path).result();
				if (!selection.empty())
				{
					const std::filesystem::path path = selection + "\\";
					m_lev.SaveLEV(path, true);
				}
			}

			if (ImGui::MenuItem("Save OBJ", nullptr, nullptr, m_lev.IsLoaded()))
			{
				auto selection = pfd::save_file("Level Folder", m_lev.GetParentPath().string(), { "OBJ Files", "*.obj" }, pfd::opt::force_path).result();
				if (!selection.empty())
				{
					std::filesystem::path objPath = selection;
					if (!objPath.has_extension()) { objPath.replace_extension(".obj"); }
					m_lev.SaveOBJ(objPath);
				}
			}

			if (ImGui::MenuItem("Hot Reload")) { m_lev.OpenHotReloadWindow(); }

			ImGui::BeginDisabled(!m_lev.IsLoaded());
			if (ImGui::BeginMenu("Preset"))
			{
				if (ImGui::MenuItem("Load"))
				{
					std::filesystem::path presetsFolder = m_lev.GetParentPath() / (m_lev.GetName() + "_presets");
					if (!std::filesystem::is_directory(presetsFolder)) { presetsFolder = m_lev.GetParentPath(); }
					auto selection = pfd::open_file("Preset File", presetsFolder.string(), {"Preset Files", "*.json"}, pfd::opt::multiselect | pfd::opt::force_path).result();
					for (const std::string& filename : selection)
					{
						m_lev.LoadPreset(filename, false);
					}
				}
				if (ImGui::MenuItem("Save"))
				{
					m_lev.OpenSavePresetWindow();
				}
				ImGui::EndMenu();
			}
			ImGui::EndDisabled();
			ImGui::EndMenu();
		}
		ImGui::EndMainMenuBar();
	}
}

void UI::ApplyVisTree()
{
	// Don't give a vis tree to a level or a BSP it wasn't generated for
	const bool levelUnchanged = m_visGenerator.MatchesLevel(m_lev.m_quadblocks, m_lev.m_bsp);
	const std::unique_ptr<VisTreeResult> result = m_visGenerator.GetResult();
	if (!result) { m_visMessage = "The generation was cancelled or failed."; return; }
	if (!levelUnchanged) { m_visMessage = "The level or the settings were changed in the meantime, please try again."; return; }
	if (result->generated) { m_lev.m_bspVis = result->visTree; }
	else if (result->visTree != m_lev.m_bspVis) { m_visMessage = "The vis tree was changed in the meantime, please try again."; return; }
	m_visStats = result->stats;
	m_visStatsTree = result->visTree;
	m_visMessage = "Finished successfully.";
}

void UI::VisTreeWindow()
{
	if (m_visGenerator.IsFinished()) { ApplyVisTree(); }
	if (!Settings::w_bsp) { return; }
	if (m_visStats.leafCount > 0 && m_visStatsTree != m_lev.m_bspVis) // Another level or vis tree since then
	{
		m_visStats = VisTreeStats();
		m_visStatsTree.Clear();
		m_visMessage.clear();
	}

	// Adds to the window of the level
	if (ImGui::Begin("BSP Tree", &Settings::w_bsp))
	{
		auto Start = [this](const BitMatrix& existingVisTree)
			{
				m_visStats = VisTreeStats();
				m_visMessage.clear();
				if (!m_visGenerator.Start(m_lev.m_quadblocks, m_lev.m_bsp, existingVisTree)) { m_visMessage = "Failed generating the VisTree."; }
			};
		const bool running = m_visGenerator.IsRunning();
		ImGui::BeginDisabled(running || m_lev.m_bsp.IsEmpty());
		if (ImGui::Button("Generate VisTree")) { Start(BitMatrix()); }
		ImGui::SetItemTooltip("Generating the vis tree may take several minutes, but the gameplay will be more performant.\nThe editor can be used in the meantime.");
		ImGui::EndDisabled();
		ImGui::SameLine();
		ImGui::BeginDisabled(running || m_lev.m_bsp.IsEmpty() || m_lev.m_bspVis.IsEmpty());
		if (ImGui::Button("Show Statistics")) { Start(m_lev.m_bspVis); }
		ImGui::SetItemTooltip("Calculates the statistics of the current vis tree.");
		ImGui::EndDisabled();
		if (running)
		{
			ImGui::ProgressBar(m_visGenerator.GetProgress());
			if (ImGui::Button("Cancel")) { m_visGenerator.Cancel(); }
		}
		if (!m_visMessage.empty()) { ImGui::TextWrapped("%s", m_visMessage.c_str()); }

		if (m_visStats.leafCount > 0)
		{
			ImGui::Text("Leaves: %zu (%.1f quadblocks per leaf)", m_visStats.leafCount, m_visStats.quadsPerLeaf);
			ImGui::Text("Visible on average: %.1f%% of the quadblocks", 100.0f * m_visStats.visibleQuads);
			ImGui::Text("Visibility lists: %zu KB", m_visStats.dataSize / 1024);
			if (m_visStats.missingPixels >= 0.0f)
			{
				ImGui::Text("Missing pixels: %.4f%%", 100.0f * m_visStats.missingPixels);
				ImGui::SetItemTooltip("Share of the picture that should show a face but doesn't, at random positions above the quadblocks\nwith camera search. The camera of the game may never reach some of them.");
			}
			if (ImGui::TreeNode("Most expensive positions"))
			{
				for (const auto& [quadIndex, visibleQuads] : m_visStats.expensiveQuads)
				{
					if (quadIndex >= m_lev.m_quadblocks.size()) { continue; }
					const Quadblock& quadblock = m_lev.m_quadblocks[quadIndex];
					const std::string label = quadblock.GetName() + ": " + std::to_string(visibleQuads) + " quadblocks##" + std::to_string(quadIndex);
					if (ImGui::Selectable(label.c_str()))
					{
						m_lev.m_rendererSelectedQuadblockIndexes = { quadIndex };
						m_lev.GenerateRenderSelectedBlockData(quadblock, quadblock.GetCenter());
					}
				}
				ImGui::TreePop();
			}
		}
	}
	ImGui::End();
}

void UI::RenderWorld()
{
	if (!m_lev.IsLoaded()) { return; }

	ImGuiIO& io = ImGui::GetIO();
	m_rend.SetViewportSize(io.DisplaySize.x, io.DisplaySize.y);

	if (ImGui::IsMouseClicked(ImGuiMouseButton_Left) && !io.WantCaptureMouse)
	{
		int pixelX = static_cast<int>(io.MousePos.x);
		int pixelY = static_cast<int>(io.MousePos.y);
		if (pixelX >= 0 && pixelY >= 0 && pixelX < static_cast<int>(m_rend.GetWidth()) && pixelY < static_cast<int>(m_rend.GetHeight()))
		{
			m_lev.ViewportClickHandleBlockSelection(pixelX, pixelY, ImGui::IsKeyDown(ImGuiKey_ModShift), m_rend);
		}
	}

	if (ImGui::IsKeyDown(ImGuiKey_Escape)) { m_lev.ResetRendererSelection(); }


	if (GuiRenderSettings::showAnimatedTexture)
	{
		if (m_lev.UpdateAnimTextures(m_rend.GetLastDeltaTime()))
		{
			m_lev.UpdateAnimationRenderData();
		}
	}
		
	m_rend.Render(m_lev.m_configFlags & LevConfigFlags::ENABLE_SKYBOX_GRADIENT, m_lev.m_skyGradient);

	static float rollingOneSecond = 0;
	static int FPS = -1;
	float fm = fmod(rollingOneSecond, 1.f);
	if (fm != rollingOneSecond && rollingOneSecond >= 1.f) //2nd condition prevents fps not updating if deltaTime exactly equals 1.f
	{
		FPS = static_cast<int>(1.f / m_rend.GetLastDeltaTime());
		rollingOneSecond = fm;
	}
	rollingOneSecond += m_rend.GetLastDeltaTime();
	if (FPS >= 0)
	{
		std::string fpsLabel = "FPS: " + std::to_string(FPS);
		ImVec2 textSize = ImGui::CalcTextSize(fpsLabel.c_str());
		ImVec2 pos = ImVec2(io.DisplaySize.x - textSize.x - 10.0f, 10.0f);
		ImGui::GetForegroundDrawList()->AddText(pos, ImGui::GetColorU32(ImGuiCol_Text), fpsLabel.c_str());
	}

	if (GuiRenderSettings::showSelectedQuadblockInfo)
	{
		bool atLeastOneSelected = (!m_lev.m_rendererSelectedQuadblockIndexes.empty());

		ImVec2 window_pos = ImVec2(5, io.DisplaySize.y - 5);
		ImVec2 window_pos_pivot = ImVec2(0.0f, 1.0f);
		ImGui::SetNextWindowPos(window_pos, ImGuiCond_Always, window_pos_pivot);
		ImGui::SetNextWindowBgAlpha(0.5f);
		ImGui::Begin("##RendererQueryPointerInfo", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoInputs | ImGuiWindowFlags_AlwaysAutoResize);

		if (atLeastOneSelected)
		{
			size_t idx = m_lev.m_rendererSelectedQuadblockIndexes.back();
			if (idx < m_lev.m_quadblocks.size())
			{
				const Quadblock& qb = m_lev.m_quadblocks[idx];

				ImGui::Text("Selected Quadblock: ID %zu", idx);
				ImGui::Text("Name: %s", qb.GetName().c_str());
				for (size_t face = 0; face < NUM_FACES_QUADBLOCK; face++)
				{
					ImGui::Text("Material: %s", qb.GetMaterial(face).c_str());
				}
				uint8_t terrain = qb.GetTerrain();
				std::string terrainName = "Unknown";
				for (const auto& pair : TerrainType::LABELS)
				{
					if (pair.second == terrain) { terrainName = pair.first; break; }
				}
				ImGui::Text("Terrain: %s", terrainName.c_str());

				uint16_t flags = qb.GetFlags();
				std::string flagList = "[";
				bool first = true;
				for (const auto& pair : QuadFlags::LABELS)
				{
					if (flags & pair.second)
					{
						if (!first) { flagList += ", "; }
						flagList += pair.first;
						first = false;
					}
				}
				flagList += "]";
				ImGui::Text("Quadflags: %s", flagList.c_str());
				ImGui::Text("Checkpoint Index: %d", qb.GetCheckpoint());

				ImGui::Separator();
			}
		}

		const Vec3& queryPointer = m_lev.m_rendererQueryPoint;
		ImGui::Text("Query Pointer: (%.2f, %.2f, %.2f)", queryPointer.x, queryPointer.y, queryPointer.z);

		ImGui::End();
	}

}
