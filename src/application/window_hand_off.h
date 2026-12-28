#pragma once

// The state before the first window, and the end of every window in the odometry's loop: its distance, where the next window starts, and what the next one is matched
// against. One code for a window just solved (finish_window) and one taken from a record (rebuild_window_loop), so that a
// replay continues from the state the run had. What is handed on: window_carry.h.

#include "input_ports.h"
#include "odometry_config.h"
#include "odometry_state.h"
#include "phase_timing.h"
#include "place_after_lost_hold.h"
#include "run_reporting.h"
#include "window.h"
#include "window_loop.h"
#include <structures.h>

#include <Eigen/Dense>

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

// the carried state before the first window (window 0 already placed)
WindowLoopCarry start_carry(const OdometryRunSetup &setup, const Window &first);

// adds the window's travelled distance to carry.acc_distance; if it is NaN, the window's poses are restored,
// ts_failure is set and false is returned (the run is cancelled)
bool add_window_distance(Window &window, const std::vector<Eigen::Affine3d> &poses_before_optimization, WindowLoopCarry &carry,
                         double &ts_failure, Logger &logger);

struct HandOff
{
    std::optional<PlaceMove> move; // the place was found again and the path moved (use_place_after_lost_hold)
    bool map_rebuilt = false;      // sliding_window_trajectory_length_threshold reached
    std::string error;             // it was reached, but the map's points could not be read again: the map stayed as it was
};

// what a hand-off works on beside the loop and the windows
struct HandOffContext
{
    const OdometryConfig &params;
    OdometryState &state;
    PointStore &point_store;
    Logger &logger;
    PhaseTime *map_timing = nullptr; // the map's part, if it is measured
};

// After add_window_distance: window i + 1 is placed at the end of window i, moved if the place was found again, and what it
// is matched against (the surface reference, the map) takes in the window's points; the run's distance grows by the step
// before this window. The windows after i + 1 are placed in their own turn, since no step reads a window's placement
// before the window before it is done.
HandOff hand_on_window(WindowLoop &loop, std::vector<Window> &windows, std::size_t i, const std::vector<Point3Di> &points,
                       const HandOffContext &context);
