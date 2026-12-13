#pragma once

// The reach of a setting in a window replay (per-term-probes D31, task 18.3): what a replay of a window capture with this
// setting changed can show. A key read before the window loop changes nothing a window replay runs; a key whose effect is
// already in the captured state (the map, the carried state, the window cut) mixes the old and the new; a key of a later
// stage or of the output does nothing in the odometry. `dMapper --replay ... --set` refuses every key that is not
// replayable, with its reach, so "no effect" is never read where the replay could not show one.

#include <optional>
#include <string>
#include <vector>

enum class SettingReach
{
    replayable,  // read in the window solve: the replay shows its effect on the captured windows
    mixed,       // its effect is partly in the captured state (map, carried state): the replay mixes old and new
    full_run,    // read before the window loop (IMU, AHRS, points, window cut) or by the clock: needs a full run
    later_stage, // loop closure, consistency, passage fit: not in the odometry (their own replays)
    no_effect    // diagnostics, output, paths, version: changes no odometry result
};

const char *setting_reach_name(SettingReach reach); // "replayable", "mixed", "needs a full run", "later stage", "no effect on the odometry"

// the reach of a TOML key (its name as in the file; the NDT grids' keys by their own names); nullopt for a key not listed
std::optional<SettingReach> setting_reach(const std::string &key);

// the keys of a list that have no reach (a test holds the TOML's keys against the table)
std::vector<std::string> keys_without_reach(const std::vector<std::string> &keys);
