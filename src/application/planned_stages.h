#pragma once

// The stages a run with these settings will report to its ProgressReporter, in order (application layer). A new stage of
// OdometryPipeline gets its place here; tests/gui_view_model_test.cpp holds this list against a run's reports.

#include "odometry_config.h"
#include "run_reporting.h"

#include <vector>

std::vector<RunStage> planned_stages(const OdometryConfig &config);
