#pragma once
// Which times of the walk really measured a spot (per-term-probes 10.5, design D39), from the times of the recorded
// points around it: passes_near (place_notes.h) knows only that the walk was near.

#include <array>
#include <cstddef>
#include <vector>

// one pass over a spot: the times of its first and last point there, and how many
struct SpotPass
{
    double from_s = 0.0, to_s = 0.0;
    std::size_t points = 0;
};

struct SpotPasses
{
    std::vector<SpotPass> seen;   // in time order
    std::size_t stray_points = 0; // of groups with too few points for a pass
};

// The passes of the points around a spot, given their times in any order: a gap of gap_s or more starts another pass, a
// group of fewer than fewest_points is stray.
SpotPasses spot_passes_seen(std::vector<double> times_s, double gap_s = 2.0, std::size_t fewest_points = 5);

// the ranges of the walk near the spot (from, to) in which no pass saw it
std::vector<std::array<double, 2>> near_not_seen(const std::vector<std::array<double, 2>> &near_ranges, const std::vector<SpotPass> &seen);

// The times at which one pass gives way to the next, halfway between them: one fewer than the passes. A point belongs to
// the pass numbered by how many of them lie at or before its time, also a point outside the passes (the nearest one).
std::vector<double> pass_borders(const std::vector<SpotPass> &seen);
