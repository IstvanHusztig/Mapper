#pragma once

// What passes from one window of the odometry to the next, in one place: the values a run records (RecordedCarry), those
// a replay from a record rebuilds (RebuiltCarry), and what is only counted and reported (LoopReports). The steps that
// hand it on are in window_hand_off.h. Not here: the map and the distance walked (OdometryState), the windows themselves,
// and the solver's counts of skipped steps and big jumps (ScanToMapWorkspace).

#include "lost_hold.h"
#include "map_points.h"
#include "phase_timing.h"
#include "scan_to_map.h"
#include "settled_steps.h"
#include "surface_pattern.h"
#include "window.h"
#include "window_steps.h"
#include "window_verdict.h"
#include <structures.h>

#include <Eigen/Dense>

#include <chrono>
#include <cstddef>
#include <deque>
#include <tuple>
#include <utility>
#include <vector>

// The values written with every window of a run (window_record.h) and into a window capture. A new one does not compile
// until carried_values below names it, and then the two files stop at their static_assert on kCarriedValues: a reminder to
// write and read it there, which the assert itself can't check.
struct RecordedCarry
{
    GyroBiasState bias;                                       // the previous window's estimate, the prior of the next one
    Eigen::Vector3d acc_gravity = Eigen::Vector3d::Zero();    // gravity in the odometry frame [accelerometer units]
    Eigen::Matrix3d acc_offset_cov = Eigen::Matrix3d::Zero(); // prior of the next window's acceleration offset
    double acc_distance = 0.0;                                // trajectory length since the last sliding-window reset [m]
    int stationary_windows = 0;
    int map_rebuilds = 0;                                    // sliding_window_trajectory_length_threshold reached
    int acc_term_windows = 0;
    int rest_windows = 0;                                    // imu_always_on: windows at rest
    bool velocity_valid = false;                             // imu_always_on: the previous window estimated its end velocity
    Eigen::Vector3d velocity_mean = Eigen::Vector3d::Zero(); // ... the prior of the next window's start velocity
    Eigen::Matrix3d velocity_cov = Eigen::Matrix3d::Identity();
    double velocity_time_s = 0.0;                            // ... at the previous window's last node
    bool first_window_at_rest = false;
};

// Names every value of RecordedCarry, only to count them (kCarriedValues).
inline auto carried_values(RecordedCarry &carry)
{
    auto &[bias, gravity, offset_cov, distance, stationary, rebuilds, acc_term, rest, velocity_valid, velocity, velocity_cov, velocity_time,
           first_at_rest] = carry;
    return std::tie(bias, gravity, offset_cov, distance, stationary, rebuilds, acc_term, rest, velocity_valid, velocity, velocity_cov,
                    velocity_time, first_at_rest);
}
inline constexpr std::size_t kCarriedValues = std::tuple_size_v<decltype(carried_values(std::declval<RecordedCarry &>()))>;

// What a replay from a record does not read but rebuilds from the recorded poses and the points (rebuild_window_loop). A
// capture holds the map points, all of them in map_points.kept; a run that uses one of the other two can't be replayed from a capture.
struct RebuiltCarry
{
    MapPoints map_points; // the map's points since its last rebuild
    // use_surface_pattern: the points of the last windows at their solved poses, the next window's reference
    std::deque<std::vector<SurfacePoint>> surface_reference;
    LostHold lost_hold; // use_place_after_lost_hold: what was seen before a section without hold, and the run's moves
};

// log_stage_timing: where the window loop spends its time, summed over all windows
struct OdometryTiming
{
    ScanToMapTiming lm;      // inside optimize_lidar_odometry
    PhaseTime point_load;    // reading the window's points from the PointStore
    PhaseTime lm_iterations; // run_lm_iterations as a whole
    PhaseTime preview;       // send_preview
    PhaseTime add_to_map;    // add_window_to_map (update_rgd, sliding-map rebuild)
    PhaseTime window_total;  // one window, from loading its points to adding it to the map
    std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now(); // the breakdown is relative to the time since
};

// What the loop collects for its summaries; no window reads it. A capture holds none of it; the record holds each window's
// verdict in its row.
struct LoopReports
{
    std::vector<IterationConvergence> convergence; // per window, with log_iteration_convergence
    std::vector<WindowIteration> iterations;       // the same: every iteration of every window (settled_steps.h)
    std::vector<WindowVerdict> verdicts;           // per window: the window verdict
    int surface_pattern_windows = 0;               // use_surface_pattern: the windows measured
    int surface_pattern_held = 0;                  // ... and those whose travel it holds
    OdometryTiming timing;                         // with log_stage_timing
};

struct WindowLoopCarry : RecordedCarry, RebuiltCarry, LoopReports
{
};
