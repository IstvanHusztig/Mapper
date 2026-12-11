#pragma once

// The dialog that edits the loaded settings (presentation layer): a list of them, changed in a copy until Apply.

#include "panels.h"

#include <setting_list.h>

#include <string>
#include <vector>

class SettingsEditor
{
public:
    // within an ImGui frame; open: opens it with the settings as they are
    void draw(const Look &look, GuiViewModel &view_model, bool open);

private:
    OdometryConfig edited_, loaded_;
    std::vector<SettingGroup> settings_, before_; // of these two
    char filter_[64] = "";
};
