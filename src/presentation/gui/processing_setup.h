#pragma once

// What a Processing tab holds (design D38): its parameters and where they came from, its recording, and how its last run
// stands. No ImGui here.

#include "run_status.h"

#include <odometry_config.h>

#include <string>

struct ProcessingSetup
{
    OdometryConfig config;
    OdometryConfig file_config; // the settings as they are in parameters_file
    GuiPreferences preferences;
    RunPaths paths; // the [paths] loaded with the settings
    std::string active_parameters = "built-in defaults";
    std::string parameters_file; // the loaded file, or empty
    std::string parameters_warning;
    std::string recording;
    std::string recording_problem;
    RunStatus status; // written by the run's thread at its end: read under the view-model's lock
};
