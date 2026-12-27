#pragma once

// The rules about dMapper's settings, in one place (domain): one row per key of a parameter file, in the table of
// setting_rules.cpp, and the settings that were removed. The TOML reader and writer (toml_io), the settings editor's list
// (setting_list), the reach of a replay's --set (setting_reach), the odometry settings hash (odometry_snapshot_file) and
// the loop closure capture (loop_closure_capture_file) take their settings from here. A new setting: its member in
// OdometryConfig and one row here. The build stops at a row without a reach, one without a description where the settings
// editor shows it, and a second row of the same name. Not from here: the hash names the fields of the NDT grids and of
// motion_model_correction itself, so a new one of those is added there too. What two or more settings may not be together
// is in settings_refusals.

#include "odometry_config.h"

#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <variant>

enum class SettingReach
{
    replayable,  // read in the window solve: the replay shows its effect on the captured windows
    mixed,       // its effect is partly in the captured state (map, carried state): the replay mixes old and new
    full_run,    // read before the window loop (IMU, AHRS, points, window cut) or by the clock: needs a full run
    later_stage, // loop closure, consistency, passage fit: not in the odometry (their own replays)
    no_effect    // diagnostics, output, paths, version: changes no odometry result
};

struct ClearColour // [misc] clear_color: GuiPreferences' four numbers
{
};

// where a setting's value is kept
using SettingMember = std::variant<bool OdometryConfig::*, double OdometryConfig::*, int OdometryConfig::*, std::string OdometryConfig::*,
                                   double TaitBryanPose::* /* of motion_model_correction */, std::string RunPaths::*, ClearColour>;

// The odometry settings hash of files written before a setting existed must stay what it was: a setting added later counts
// only when it differs from the value it came with.
enum class SettingAdded
{
    from_the_start,
    later,                // it came with today's built-in default
    later_as_off_now_on,  // a bool that came as off; the built-in default is on since
};

// what a replay of a loop closure capture may do with a setting that differs from the capture's
enum class LoopReplay
{
    as_its_section,        // see SettingStage
    needs_registrations,   // of [loop_closure], but it changes the segments or a registration, which a capture does not hold
    with_skip_blind_edges, // of a later stage, but the loop closure reads it with loop_closure_skip_blind_edges on
};

struct SettingRule
{
    const char *name;
    SettingMember member;
    SettingReach reach;
    const char *description; // for the settings editor, a sentence or two (UTF-8)
    SettingAdded added;
    LoopReplay loop_replay;

    constexpr SettingRule(const char *name, SettingMember member, SettingReach reach, const char *description,
                          SettingAdded added = SettingAdded::from_the_start, LoopReplay loop_replay = LoopReplay::as_its_section)
        : name(name), member(member), reach(reach), description(description), added(added), loop_replay(loop_replay)
    {
    }
};

enum class SettingStage
{
    odometry,     // counts in the odometry settings hash
    loop_closure, // a replay of a loop closure capture may change it
    neither       // read by neither: a snapshot or a capture fits whatever its value
};

struct SettingSection
{
    const char *name; // as in the file
    SettingStage stage;
    bool in_editor;
    std::span<const SettingRule> settings; // in the editor's order
};

// the file's sections in the order of their names, without the two NDT grids
std::span<const SettingSection> setting_sections();
const SettingRule *find_setting(std::string_view name); // null: no such setting

// [in_out_params_indoor], [in_out_params_outdoor]: the same keys for both maps
struct GridSettingRule
{
    const char *name;
    std::variant<double NdtGridParameters::*, int NdtGridParameters::*, unsigned long long NdtGridParameters::*> member;
    std::optional<SettingReach> reach = std::nullopt; // none: worked out by each run (the map's box and its numbers of cells)
    const char *description = nullptr;                // null for those, and the editor does not show them
};
std::span<const GridSettingRule> grid_setting_rules();
const GridSettingRule *find_grid_setting(std::string_view name);

// A setting removed from dMapper. A file written before the removal still loads: the key is ignored if its value is the
// one whose behaviour remains, and refused otherwise, because the behaviour it asks for no longer exists.
struct RemovedSetting
{
    enum class Trace // what files written before the removal hold of it
    {
        none,
        in_odometry_hash,       // always hashed: it still is, with `accepted`, in its place by name
        in_loop_closure_capture // listed there: a capture made with another value than `accepted` is refused
    };
    const char *name;
    std::optional<double> accepted; // a bool as 0 / 1; none: any value, the setting only tuned a removed feature
    Trace trace = Trace::none;
};
std::span<const RemovedSetting> removed_settings();
const RemovedSetting *find_removed_setting(std::string_view name);
bool is_removed_section(std::string_view name); // a section whose every key was removed

// the built-in defaults, with the settings whose default has changed since at the value they came with: what a file that
// does not list them was written with
OdometryConfig settings_when_added();
