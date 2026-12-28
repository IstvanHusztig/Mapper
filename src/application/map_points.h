#pragma once

// The points the reference map was made of since its last rebuild, for the next rebuild. They grow with the time walked,
// not with the distance, so the windows' points stay in the PointStore and only what it takes to place them again is kept
// here; in memory are the points left by the last rebuild, at most one per cell of `decimation`
// (all of them with decimation 0).

#include "input_ports.h"
#include <structures.h>

#include <Eigen/Dense>

#include <cstddef>
#include <string>
#include <vector>

// a window whose points are in the map, with the poses they were placed at (a window's own may be changed later)
struct MapWindow
{
    std::size_t window = 0;
    std::size_t points = 0;
    std::vector<Eigen::Affine3d> poses;
};

struct MapPoints
{
    std::vector<Point3Di> kept;     // in the world: what the last rebuild left (or a capture holds), before the windows
    std::vector<MapWindow> windows; // added since, in their order
    double holdout_block_s = 0.0;   // [evaluation] holdout_block_s, as the windows' points were read

    std::size_t size() const;
};

// a window's points as the odometry uses them, without the held-out ones (they stay out of the map as well); false with
// `why`: they cannot be read
bool read_window_points(PointStore &point_store, std::size_t window, double holdout_block_s, std::vector<Point3Di> &points, std::string &why);

// the points in the world at the window's poses
std::vector<Point3Di> placed_points(std::vector<Point3Di> points, const std::vector<Eigen::Affine3d> &poses);

// all points, in their order, for a capture; false with `why`: a window's cannot be read again
bool all_map_points(const MapPoints &map, PointStore &point_store, std::vector<Point3Di> &out, std::string &why);

// the newer half of the points, thinned as decimate() does (cell_m 0: all of them); false with `why`: a window's cannot
// be read again
bool newer_half_of_map_points(const MapPoints &map, PointStore &point_store, double cell_m, std::vector<Point3Di> &out, std::string &why);
