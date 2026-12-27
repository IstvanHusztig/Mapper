#ifndef _ODOMETRY_STATE_H_
#define _ODOMETRY_STATE_H_

#include <Eigen/Dense>
#include <vector>
#include <structures.h>
#include "settled_steps.h"
#include "ndt_map.h"
#include "odometry_config.h"
#include "loop_closure_summary.h"
#include "passage_fit_summary.h"
#include "window_verdict.h"

#include <cstdint>
#include <optional>
#include <string>

// one file of the recording a run read, by its content (per-term-probes 11.2): the same recording at another place has the
// same hashes, whatever its folder or its files are called
struct RecordedFile
{
    std::string role; // "lidar" or "imu"
    std::string name; // without its folder
    std::uint64_t bytes = 0;
    std::string sha256; // 64 hexadecimal digits
};

// what a run produces and consumes (the settings are in OdometryConfig)
struct OdometryState
{
    Eigen::Affine3d m_g = Eigen::Affine3d::Identity(); // pose of the first trajectory node
    std::vector<Point3Di> initial_points;
    double consecutive_distance = 0.0;
    double total_length_of_calculated_trajectory = 0.0;
    NDTBucketMapType buckets_indoor;
    NDTBucketMapType buckets_outdoor;
    RunPaths paths;
    std::vector<RecordedFile> recording; // the files read, in their order; empty where they could not be hashed
    std::vector<std::string> warnings;   // what the user has to know about this result, as sentences (part of the recording
                                         // could not be read, the consistency step stopped); each is in the log too
    std::vector<WindowVerdict> window_verdicts; // the odometry's, which its verdict summary in the log counts (in the windows'
                                                // order; empty before the odometry's end or from a snapshot)
    std::vector<WindowIteration> window_iterations; // log_iteration_convergence: every iteration of every window
    std::optional<LoopClosureSummary> loop_closure; // what the loop closure did (empty: it did not run)
    PassageFitSummary passage_fit; // what the passage stage did (ran = false: not asked for)
};

#endif
