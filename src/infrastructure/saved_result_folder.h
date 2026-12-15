#pragma once

// The adapter that reads a saved result for the result view (per-term-probes 10.2; saved_result.h): the final
// trajectory (each chunk's trajectory_lio_<n>.csv placed by session_poses.mrp), the window record of the result
// (find_window_record), the run's dMapper_params_*.toml, and each chunk's scan_lio_<n>.laz placed by its pose and
// thinned to the overview's grid. Nothing in the folder is written.

#include "run_reporting.h"
#include "saved_result.h"

#include <atomic>
#include <cstddef>
#include <filesystem>

struct SavedResultOptions
{
    double voxel_m = 0.05;             // the overview's grid (the user, 2026-12-15: 0.10 m too thin)
    std::size_t max_points = 5000000;  // points kept at most
};

// Throws std::runtime_error naming the file and what is wrong when there is no trajectory, a chunk's points are not on
// its trajectory's clock (time units), or `cancel` was set (the message says so). A result without a record, without
// its settings file or with chunk clouds missing is read, and says what it lacks (record_note, settings_read, coverage).
SavedResult read_saved_result(const std::filesystem::path &folder, const SavedResultOptions &options, const std::atomic<bool> *cancel,
                              Logger &logger);
