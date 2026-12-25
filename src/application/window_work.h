#pragma once

// One window on its way through the window loop (run_odometry.cpp): what its iterations did and the values that pass from
// step to step. In a header so that what only reads a window (its log lines, its records) stands apart from the steps.

#include "lm_solver.h"
#include "odometry_config.h"
#include "odometry_state.h"
#include "optimizer_options.h"
#include "run_reporting.h"
#include "scan_to_map.h"
#include "settled_steps.h"
#include "surface_pattern.h"
#include "window.h"
#include "window_loop.h"
#include "window_noise_model.h"
#include "window_problem.h"
#include "window_steps.h"
#include "window_term_sink.h"
#include <structures.h>

#include <Eigen/Dense>

#include <chrono>
#include <cstddef>
#include <optional>
#include <vector>

// what the iterations of one window did: the solver's result (iterations, delta, damping, rejected steps, why they
// stopped), and for the window the cost of its final state (lm_step_check) and the convergence record
struct WindowOptimization : LmResult
{
    ScanToMapCost cost;               // lm_step_check: the cost of the final state
    IterationConvergence convergence; // only with log_iteration_convergence
    std::vector<WindowIteration> iterations; // the same; their window's number is set later
    HonestyInputs honesty;            // the window problem's part of the honesty readings, taken before it goes out of scope
};

// one window's values that pass from step to step
struct WindowWork
{
    size_t window_index = 0;
    int i = 0;
    std::vector<Point3Di> intermediate_points;
    PreviousVelocity previous;                   // the previous window's final velocity
    MotionModelRotationOptions rotation_options; // this window's (bias estimation from the second window on)
    AccTerm acc_term;
    bool at_rest = false;
    Eigen::Matrix3d lidar_translation_information = Eigen::Matrix3d::Zero();
    Eigen::Vector3d acc_offset = Eigen::Vector3d::Zero();
    VelocityPrior velocity_prior;
    WindowNoiseModel noise; // every weight of the window (window_noise_model.h)
    std::chrono::time_point<std::chrono::system_clock> window_start;
    std::vector<Eigen::Affine3d> poses_before_optimization; // the guess
    Window guess;                                           // log_window_terms: the window as the first iteration finds it
    WindowOptimization optimization;
    int steps_not_applied = 0; // failed solves of this window
    int big_jump_nodes = 0;    // nodes whose step was refused (big jump)
    // log_window_terms: the state the window was prepared with and the two features (consistency-harness D9); the
    // record is completed after the hand-off and written once, at the end of finish_window
    WindowPreparedState prepared;
    std::optional<double> rotation_rate_rad_s;
    std::optional<Eigen::Vector3d> start_acceleration_mps2;
    std::optional<WindowTermRecord> record;
    std::optional<SurfacePatternMatch> surface_match; // use_surface_pattern: the surface pattern's
};

// a window as the loop has it at this moment, to be read only: for the log and the records
struct WindowView
{
    const WindowWork &work;
    const std::vector<Window> &windows;
    const OdometryState &state;
    const OdometryRunSetup &setup;
    const WindowLoopCarry &carry;
    const OdometryConfig &params;
    Logger &logger;

    const Window &window() const { return windows[work.i]; }
};
