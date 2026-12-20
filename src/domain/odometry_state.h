#ifndef _ODOMETRY_STATE_H_
#define _ODOMETRY_STATE_H_

#include <Eigen/Dense>
#include <vector>
#include <structures.h>
#include "settled_steps.h"
#include "ndt_map.h"
#include "odometry_config.h"
#include "passage_fit_summary.h"
#include "window_verdict.h"

#include <optional>

// what a run produces and consumes (the settings are in OdometryConfig)
struct OdometryState
{
    Eigen::Affine3d m_g = Eigen::Affine3d::Identity(); // pose of the first trajectory node
    std::vector<Point3Di> initial_points;
    double consecutive_distance = 0.0;
    std::vector<Point3Di> reference_points;
    NDTBucketMapType reference_buckets;
    double total_length_of_calculated_trajectory = 0.0;
    NDTBucketMapType buckets_indoor;
    NDTBucketMapType buckets_outdoor;
    RunPaths paths;
    std::vector<WindowVerdict> window_verdicts; // the odometry's, which its verdict summary in the log counts (in the windows'
                                                // order; empty before the odometry's end or from a snapshot)
    std::vector<WindowIteration> window_iterations; // log_iteration_convergence: every iteration of every window
    std::optional<int> loops_closed;            // the loop edges the loop closure applied (empty: it did not run)
    PassageFitSummary passage_fit; // what the passage stage did (ran = false: not asked for)
};

#endif
