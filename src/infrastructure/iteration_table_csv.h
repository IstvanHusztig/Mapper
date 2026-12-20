#pragma once

// The iteration table of a run or a replay with log_iteration_convergence: <prefix>window_iterations.csv, one row per
// window and iteration (WindowIteration, settled_steps.h): window, iteration, duration_s, the step (step_m, step_rad,
// step_mps; empty where it was not applied), what was still to go to the window's result (to_go_m, to_go_rad, to_go_mps,
// to_go_along_m), lm_factor, delta. tools/stop_rule_table.py reads it.

#include "run_reporting.h"
#include "settled_steps.h"

#include <filesystem>
#include <string>
#include <vector>

// nothing is written without rows; a file that cannot be written is a warning
void save_iteration_table(const std::filesystem::path &folder, const std::string &prefix, const std::vector<WindowIteration> &rows, Logger &logger);
