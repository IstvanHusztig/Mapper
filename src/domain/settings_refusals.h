#pragma once

// What a run is refused for before any data is processed: combinations of settings a stage has never run with
// (change passage-fit-stage, design D7). The CLI and the GUI's view-model both ask here, so they refuse the same.

#include "odometry_config.h"

#include <string>
#include <vector>

// Where the settings are used:
//   Run           a run from a recording (the CLI, also with --from-snapshot; the GUI)
//   PassageReplay the passage stage replayed on a loop closure capture (--replay-passages): the odometry and the IMU are
//                 the capture's, so the rests setting is whatever the capture was made with and is not asked for here
enum class SettingsUse
{
    Run,
    PassageReplay
};

// false until the load can take the gyro bias from the rests (passage-fit-stage group 3): a run with
// gyro_bias_from_rests on is then refused, also with the passage stage off
inline constexpr bool GYRO_BIAS_FROM_RESTS_BUILT = false;

// One message per refusal, each naming the setting and the reason; empty when the run may start.
std::vector<std::string> settings_refusals(const OdometryConfig &config, SettingsUse use = SettingsUse::Run);
