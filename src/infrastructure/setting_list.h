#pragma once

// The settings as a list (infrastructure): as a parameter file names and groups them.

#include "odometry_config.h"

#include <string>
#include <variant>
#include <vector>

struct Setting
{
    std::string name;
    std::variant<bool *, int *, double *, std::string *> value; // in the config the list was made of
};

struct SettingGroup
{
    std::string name; // the file's section
    std::vector<Setting> settings;
};

// Every setting of a config that a parameter file can hold, without the version, the diagnostics
// (lidar_odometry_debug_info), the paths and what each run works out itself (the maps' boxes and their numbers of cells).
std::vector<SettingGroup> setting_list(OdometryConfig &config);
// what a setting is for, in a sentence or two (UTF-8)
std::string setting_description(const std::string &name);
// the names of those that differ between two
std::vector<std::string> changed_settings(OdometryConfig a, OdometryConfig b);
// sets one setting of the list from text, typed as the TOML loader types it (a bool true / false, an int a whole number,
// a double any number, a string as given). false with `why`: an unknown name, or a value of the wrong type
bool set_setting_from_text(OdometryConfig &config, const std::string &name, const std::string &text, std::string &why);
