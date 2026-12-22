#pragma once

// Finding the place again after a short section in which the scans held nothing (change place-after-lost-hold): what a
// window sees above the ground is laid on what was seen just before the section, at every level shift around where the
// path stands. If one place fits clearly better than that and than every other place, the path has slipped by the shift.
// The reference of this code is tools/place_after_lost_hold.py (design D1-D3).

#include "structures.h"
#include "window.h"

#include <Eigen/Dense>

#include <cstddef>
#include <string>
#include <vector>

// limits of the comparison (design D1, D3), set on recorded walks and checked with known shifts; not settings
constexpr double place_min_range_m = 1.0;     // points nearer to their node are left out
constexpr double place_max_range_m = 14.0;    // and points farther from it
constexpr double place_under_sensor_m = 0.6;  // lower points are ground, which fits at every place
constexpr double place_old_cell_m = 0.06;     // the points from before, thinned
constexpr double place_new_cell_m = 0.10;     // the window's
constexpr int place_min_new = 200;            // with fewer points the window says nothing
constexpr int place_min_old = 500;
constexpr int place_max_new = 1500;           // more are thinned evenly
constexpr double place_fits_within_m = 0.08;  // a point fits with a point from before this near
constexpr int place_reach_steps = 20;         // the search: this many steps to every side
constexpr double place_step_m = 0.10;
constexpr double place_better_by = 0.15;      // the share of fitting points has to grow by this much
constexpr double place_next_best = 1.5;       // and be this many times the best share at a place farther off than
constexpr double place_next_apart_m = 0.25;
constexpr double place_min_shift_m = 0.12;    // a smaller shift is none

enum class PlaceVerdict
{
    counts,
    too_few_points,
    at_the_edge,   // the best place lies at the edge of the search
    stands_right,  // the best place is where the path stands
    not_better,    // than where the path stands
    not_the_only,  // another place fits nearly as well
};

std::string place_verdict_text(PlaceVerdict verdict);

struct PlaceAnswer
{
    Eigen::Vector2d shift = Eigen::Vector2d::Zero(); // moves the window onto what was seen before [m]
    double stays = 0.0;                              // the share of its points that fit where the path stands
    double fits = 0.0;                               // at the shift
    double next_place = 0.0;                         // the best at any place farther off than place_next_apart_m
    int points = 0;
    PlaceVerdict verdict = PlaceVerdict::too_few_points;
};

// the points between the two ranges (in their node's frame) and above the ground, placed with these poses
std::vector<Eigen::Vector3d> points_above_ground(const std::vector<Point3Di> &points, const std::vector<Eigen::Affine3d> &poses);

// Runs over the cores; the result does not depend on their number.
PlaceAnswer compare_places(const std::vector<Eigen::Vector3d> &before, const std::vector<Eigen::Vector3d> &window);

// The path is moved by the shift: the nodes from the section's first window up to the first window that found its place
// by a share growing evenly with time from 0 to 1, the windows from there to the last one placed before the move wholly
struct PlaceMove
{
    std::size_t first_lost = 0, first_found = 0, last = 0;
    Eigen::Vector2d shift = Eigen::Vector2d::Zero();
};

// the share of the move at time_s
double moved_share(const PlaceMove &move, const std::vector<Window> &windows, double time_s);

// the windows' nodes, and the section counts as measured for the loop closure (WindowReadings::place_found_again)
void apply_place_move(std::vector<Window> &windows, const PlaceMove &move);
