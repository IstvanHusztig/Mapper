#pragma once

// The reference map in the window loop: how it begins, how each window's points go into it, and when it is rebuilt.

#include "input_ports.h"
#include "odometry_config.h"
#include "odometry_state.h"
#include "window.h"
#include "window_loop.h"
#include <structures.h>

#include <cstddef>
#include <string>
#include <vector>

// the reference map before the first window: the initial points, placed with m_g
void seed_map(OdometryState &state, const OdometryConfig &params);

struct MapUpdate
{
    bool rebuilt = false;
    // the map was due to be rebuilt and a window's points could not be read again: this window's points went into the map
    // as it was, and the next window tries the rebuild again
    std::string error;
};

// window i's points go into the reference map; after sliding_window_trajectory_length_threshold metres the map
// is rebuilt from the newer half of the points since the last reset (decimated).
MapUpdate add_window_to_map(const std::vector<Point3Di> &intermediate_points, const Window &window, std::size_t i, WindowLoopCarry &carry,
                            OdometryState &state, const OdometryConfig &params, PointStore &point_store);
