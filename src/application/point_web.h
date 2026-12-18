#pragma once

// A web between the neighbouring points of a cloud that stands on a grid (per-term-probes 10.6l, a test round; the
// user, 2026-12-18): the Gabriel graph of the points at most two grid steps apart. Two points are joined if no third
// point lies in the ball between them, so over a surface the lines form small meshes that do not cross, and none spans
// a gap wider than two steps. No point is moved or covered: a view draws the lines beside the points, so a wall is not
// looked through and every detail stays.

#include <Eigen/Core>

#include <cstdint>
#include <functional>
#include <vector>

class ParallelExecutor;

// Two indices into the points a line, the same with any executor. `stopped` is asked now and then: true ends it with
// no lines.
std::vector<std::uint32_t> gabriel_web(const std::vector<Eigen::Vector3f> &points, double grid_m, ParallelExecutor &parallel, const std::function<bool()> &stopped = {});

// The order in which the points stand next to each other along the grid (indices into them). A web is found and drawn
// from points put in this order: its lines then read the graphics card's memory a place at a time (lines sorted by
// their length instead took five times as long to draw).
// cell_m: over 0, only the first point of each cell of this size is in it (a cloud denser than the web is to be).
std::vector<std::uint32_t> web_point_order(const std::vector<Eigen::Vector3f> &points, double grid_m, double cell_m = 0.0);

// Each line's length in hundredths of a grid step, rounded up (at most 255).
std::vector<std::uint8_t> web_line_lengths(const std::vector<Eigen::Vector3f> &points, const std::vector<std::uint32_t> &lines, double grid_m);
// the lines no longer than this many grid steps, in their order
std::vector<std::uint32_t> web_lines_up_to(const std::vector<std::uint32_t> &lines, const std::vector<std::uint8_t> &lengths, double grid_steps);
