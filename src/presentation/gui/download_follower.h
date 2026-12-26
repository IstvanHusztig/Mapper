#pragma once
// What the window does with the scans the Downloader has copied (change scan-downloader, D8): each one ticked for
// processing gets a Processing tab with the default settings, and its Start is pressed. Without ImGui, GLFW or OpenGL.
// Tests: tests/scan_downloader_test.cpp.

#include "gui_view_model.h"
#include "run_follower.h"
#include "tab_book.h"

#include <string>

class DownloadFollower
{
public:
    DownloadFollower(GuiViewModel &view_model, RunFollower &runs, TabBook &tabs, std::string processing_type);
    // Once a frame. True if tabs were opened: the panels then show the tab in front again.
    bool update();

private:
    GuiViewModel &view_model_;
    RunFollower &runs_;
    TabBook &tabs_;
    std::string processing_type_;
};
