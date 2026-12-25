#pragma once

// The reference map in the window loop: how it begins, how each window's points go into it, and when it is rebuilt.

#include "odometry_config.h"
#include "odometry_state.h"
#include "window.h"
#include "window_loop.h"
#include <structures.h>

#include <vector>

// the reference map before the first window: the initial points, placed with m_g
void seed_map(OdometryState &state, const OdometryConfig &params);

// the window's points go into the reference map; after sliding_window_trajectory_length_threshold metres the map
// is rebuilt from the newer half of the points since the last reset (decimated). Returns whether it was rebuilt.
bool add_window_to_map(const std::vector<Point3Di> &intermediate_points, const Window &window, WindowLoopCarry &carry,
                       OdometryState &state, const OdometryConfig &params);
