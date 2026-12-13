#pragma once

// A window replay's final poses (per-term-probes D31, task 18.6): <prefix>window_poses.csv beside its per-term rows,
// one row per node: window (1-based), node, time_s, x, y, z and the rotation matrix's nine entries row by row and
// undetermined (1: no step of the window could be solved), all with
// 17 significant digits (a double read back exactly), so that
// two replays are compared at exact equality.

#include "replay_diff.h"

#include <filesystem>
#include <string>
#include <vector>

bool write_replay_poses(const std::filesystem::path &file, const std::vector<ReplayWindowPoses> &windows, std::string &why);
// false with `why` for a missing or malformed file
bool read_replay_poses(const std::filesystem::path &file, std::vector<ReplayWindowPoses> &windows, std::string &why);
// the windows' velocities (ReplayWindowVelocity) from a replay's window_features.csv, by window number; a window or a
// column that is not there stays without them. false with `why` only for a file that cannot be read or has no window column
bool read_replay_velocities(const std::filesystem::path &features_file, std::vector<ReplayWindowPoses> &windows, std::string &why);
