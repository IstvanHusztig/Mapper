#pragma once

// Saves edited settings in the parameter file they came from (infrastructure).

#include "odometry_config.h"

#include <filesystem>
#include <string>

// A parameter file's text with the settings that differ between the two configs set to the second's. Everything else
// stays as it is, comments too; a setting the file doesn't have is added to its section.
std::string with_changed_settings(const std::string &text, const OdometryConfig &before, const OdometryConfig &after);
// The same in the file, which is only replaced by one that loads with exactly the settings `after`. False, with the file as
// it was, if that fails (also if the file was changed since `before` was loaded from it); why then says it.
bool save_changed_settings(const std::filesystem::path &file, const OdometryConfig &before, const OdometryConfig &after, std::string &why);
