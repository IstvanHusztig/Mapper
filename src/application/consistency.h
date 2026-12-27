#pragma once

// Consistency passes over the whole trajectory (run after the odometry when use_consistency is set).

#include "normal_equations.h"
#include "phase_timing.h"
#include <functional>
#include <string>
#include <vector>
#include "input_ports.h"
#include "odometry_config.h"
#include "run_reporting.h"
#include "window.h"

// What stays the same between the passes of one run: the points with their nodes, split into chunks, and the Cholesky
// analysis (the pattern of the normal matrix is the same in every pass). Pass the same object to every call of a run; without
// it a call loads and analyses on its own.
struct ConsistencyData
{
    bool loaded = false;
    size_t chunk_points = 1000000;   // points of the loaded order per chunk (each chunk gets its own NDT map)
    std::vector<Point3Di> points;    // the points inside the trajectory, index_pose set
    std::vector<size_t> chunk_begin; // chunk c is points[chunk_begin[c] .. chunk_begin[c + 1])
    PatternCachedCholesky solver;
};

// one pass; false when its equations could not be solved: the poses are left as they were
bool Consistency(std::vector<Window> &windows, const OdometryConfig &params, PointStore &point_store, Logger &logger, ConsistencyTiming *timing = nullptr,
                 ConsistencyData *shared = nullptr);

// all passes of a run, with their time in the log (log_stage_timing);
// checkpoint is called before each pass: a pause waits in it, a cancelled run throws from it.
// Returns a sentence for the user when a pass could not be solved, also logged as a warning (the passes before it stand; the
// next ones would meet the same equations and are left out); empty when all were
std::string run_consistency(std::vector<Window>& windows, const OdometryConfig &params, PointStore &point_store, Logger &logger, const std::function<void()> &checkpoint = {});
