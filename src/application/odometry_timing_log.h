#pragma once

// log_stage_timing: where the window loop spent its time (OdometryTiming, window_loop.h), in the log

#include "run_reporting.h"
#include "window_loop.h"

#include <cstddef>

// one line per phase, with its share of the odometry's time
void log_odometry_timing(const OdometryTiming &t, double total_s, size_t n_windows, Logger &logger);

// how often the Cholesky analyses had to be repeated
void log_solver_analyses(const ScanToMapWorkspace &workspace, Logger &logger);
