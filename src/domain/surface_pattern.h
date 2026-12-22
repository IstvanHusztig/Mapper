#pragma once

// The reflectivity pattern of all surfaces as a measurement of where a window lies (change surface-pattern-hold). Where the
// scans' shape says nothing about how far the sensor moved, the surfaces may still carry a pattern: the recorded
// reflectivity. A window's points make a picture of small cells in space; its agreement with the picture of the windows
// just before it, over every shift in a box, gives the place that fits best, and how sure that is in each direction: a
// place that fits almost as well elsewhere (beams that repeat, a bare wall) widens the claim that way. The reference of
// this code is tools/surface_pattern.py (design D2-D4).

#include "structures.h"

#include <Eigen/Dense>

#include <array>
#include <vector>

struct SurfacePatternOptions
{
    bool enabled = false;
    double cell_m = 0.10;       // the picture's cells
    double min_range_m = 1.7;   // points nearer to their node are left out (the Mid-360S reports them far too dark)
    double max_range_m = 10.0;  // and points farther from it
    double search_m = 0.8;      // every shift up to this far along each axis
    double floor_sigma_m = 0.015; // the best a claim can be, each axis
    int reference_windows = 8;  // the windows before a window whose points are its reference
};

// one point: its place in the world and its recorded reflectivity
struct SurfacePoint
{
    double x = 0.0, y = 0.0, z = 0.0;
    float value = 0.0f;
};

// limits of the reading (design D2-D4), set on the prototype; not settings
constexpr double surface_pattern_cut_m = 12.8;     // the picture's side, around the window's middle
constexpr double surface_pattern_log_e0 = 39.14;   // ln 1e17: the odds against chance at which a match counts half
constexpr double surface_pattern_between_from = 0.30; // from this share of the best score on a place is looked at between the cells too
constexpr double surface_pattern_rival_low = 0.60; // a place scoring less than this of the best one is no rival
constexpr double surface_pattern_rival_high = 0.85; // from here on a full one
constexpr double surface_pattern_weakest_sigma_m = 1.0; // a claim weaker than this is none

// the points between the two ranges (in their node's frame, index_pose their node) placed with these poses
std::vector<SurfacePoint> surface_points(const std::vector<Point3Di> &points, const std::vector<Eigen::Affine3d> &poses,
                                         const SurfacePatternOptions &options);

// the agreement per shift: the cells in both pictures, and the correlation of the values over them (0 where it can't be
// computed)
struct ShiftScores
{
    std::vector<int> common;
    std::vector<double> correlation;
};

// The agreement at every shift of the box: shift (i, j, k) cells is at index ((i + reach) * side + j + reach) * side + k + reach.
// at[0] is on whole cells. at[h], with h = 4 a + 2 b + c, is with the window moved half a cell further along the axes whose
// bit is set, looked at only where the place could be a rival (else 0): a pattern that repeats by no whole number of
// cells would fit worse at the one place than at the other only because of where the cells lie.
struct SurfaceScores
{
    int reach = 0;
    double cell_m = 0.0;
    std::array<ShiftScores, 8> at;

    int side() const { return 2 * reach + 1; }
    Eigen::Vector3i shift(std::size_t index) const;
    std::size_t index(const Eigen::Vector3i &shift) const; // of a shift in the box
};

// Both pictures on the world's lattice, cut around `middle` (the window's middle node). Runs over the cores; the result
// does not depend on their number (every shift is summed on its own).
SurfaceScores search_surface_pattern(const std::vector<SurfacePoint> &window, const std::vector<SurfacePoint> &reference,
                                     const Eigen::Vector3d &middle, const SurfacePatternOptions &options);

struct SurfacePatternMatch
{
    Eigen::Vector3d shift = Eigen::Vector3d::Zero();       // moving the window by this brings its pattern onto the reference's [m]
    Eigen::Matrix3d information = Eigen::Matrix3d::Zero(); // of that place [1/m^2]; zero in a direction: nothing is claimed there
    double reality = 0.0;                                  // 0-1: how far the match stands above chance (q, design D4)
    double correlation = 0.0;                              // at the best shift
    int common_cells = 0;                                  // at the best shift

    bool measured() const { return information.trace() > 0.0; }
    // the claimed sigma along a unit vector, beside a guess known to 1 m [m]: 1 m where nothing is claimed
    double sigma_along(const Eigen::Vector3d &unit) const;
};

SurfacePatternMatch read_surface_pattern(const SurfaceScores &scores, const SurfacePatternOptions &options);
