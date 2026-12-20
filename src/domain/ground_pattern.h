#pragma once

// The floor's reflectivity pattern as a measurement of where a window lies (change ground-pattern-hold). Where no surface
// faces along the path, the shape of the scans says nothing about how far the sensor moved, but the floor it moves over
// carries a pattern of its own: the recorded reflectivity. A window's floor points make a picture of small cells; matched
// against the picture of the windows just before it, the best fit gives the horizontal shift that brings the window onto
// the pattern, or no answer where the fit is not clear (a floor without a pattern, too few common cells).

#include "structures.h"

#include <Eigen/Dense>

#include <vector>

struct GroundPatternOptions
{
    bool enabled = false;
    double sigma_m = 0.04;     // the measured place's sigma, each horizontal axis
    double cell_m = 0.10;      // the picture's cells
    double min_drop_m = 0.7;   // a floor point lies at least this far below the node it was seen from
    double max_range_m = 10.0; // and at most this far from it
    int reference_windows = 8; // the windows before a window whose floor points are its reference
};

// one floor point: its horizontal place in the world and its recorded reflectivity
struct GroundPoint
{
    float x = 0.0f, y = 0.0f, value = 0.0f;
};

// the limits of the match (design D2); not settings
constexpr int ground_pattern_search_cells = 15;      // every shift up to this many cells in both directions
constexpr int ground_pattern_min_common_cells = 600; // a shift counts only with this many cells in both pictures
constexpr double ground_pattern_min_peak = 0.15;     // a clear match's correlation
constexpr double ground_pattern_clear_ratio = 1.5;   // and its ratio to the best one more than three cells away
constexpr double ground_pattern_max_shift_m = 0.9;   // and its length: the solver applies no step of 1 m or more from the guess (master review 2026-12-20)

// the floor points of a window's points (in their node's frame, index_pose their node) placed with these poses
std::vector<GroundPoint> ground_points(const std::vector<Point3Di> &points, const std::vector<Eigen::Affine3d> &poses,
                                       const GroundPatternOptions &options);

struct GroundPatternMatch
{
    bool clear = false;                              // shift is a measurement
    Eigen::Vector2d shift = Eigen::Vector2d::Zero(); // moving the window by this brings its pattern onto the reference's [m]
    double peak = 0.0;                               // the best fit's correlation
    double second = 0.0;                             // the best one more than three cells away
    int common_cells = 0;                            // cells in both pictures at the best fit
};

// the window's floor picture against the reference's, over every shift within the search range
GroundPatternMatch match_ground_pattern(const std::vector<GroundPoint> &window, const std::vector<GroundPoint> &reference,
                                        const GroundPatternOptions &options);
