#pragma once

// The reach of a setting in a window replay (per-term-probes D31, task 18.3): what a replay of a window capture with this
// setting changed can show. A key read before the window loop changes nothing a window replay runs; a key whose effect is
// already in the captured state (the map, the carried state, the window cut) mixes the old and the new; a key of a later
// stage or of the output does nothing in the odometry. `dMapper --replay ... --set` refuses every key that is not
// replayable, with its reach, so "no effect" is never read where the replay could not show one.

#include "setting_rules.h" // SettingReach, and each setting's own

#include <optional>
#include <string>
#include <vector>

const char *setting_reach_name(SettingReach reach); // "replayable", "mixed", "needs a full run", "later stage", "no effect on the odometry"

// the reach of a TOML key (its name as in the file; the NDT grids' keys by their own names); nullopt for a key not listed
std::optional<SettingReach> setting_reach(const std::string &key);

// the keys of a list that have no reach (a test holds the TOML's keys against the table)
std::vector<std::string> keys_without_reach(const std::vector<std::string> &keys);
