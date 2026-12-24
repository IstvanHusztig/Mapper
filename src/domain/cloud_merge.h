#pragma once

// Placing one point cloud in another one's map from two pairs of marked spots (change merge-two-clouds): the start from
// the pairs, the fit on the surfaces around them, and what the fit says about itself. Both clouds stand upright; the
// second one is moved as one rigid piece. Knows nothing of results, folders or the window.

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <array>
#include <vector>

namespace cloud_merge
{

inline constexpr double spot_radius_m = 1.5;     // a merging spot is a ball of this radius
inline constexpr double click_error_m = 0.8;     // the first cloud's balls are taken this much larger
inline constexpr double max_difference_m = 1.0;  // between the clouds, of the distance from spot to spot
inline constexpr double close_spots_m = 5.0;     // apart horizontally: under it the marks hardly give the heading
inline constexpr double min_apart_m = 1.5;       // under it they do not give it at all

// the same thing marked in both clouds, each in its own map
struct SpotPair
{
    Eigen::Vector3d first = Eigen::Vector3d::Zero();
    Eigen::Vector3d second = Eigen::Vector3d::Zero();
};
using SpotPairs = std::array<SpotPair, 2>;

enum class PairsState
{
    Good,
    Close,      // usable; the heading rests on the surfaces
    TooClose,   // no heading from the marks
    NotTheSame  // the distances differ: swapped with another pair, or not the same things
};

struct PairsCheck
{
    PairsState state = PairsState::Good;
    double first_m = 0.0, second_m = 0.0; // from spot to spot in each cloud
    bool usable() const { return state == PairsState::Good || state == PairsState::Close; }
};
PairsCheck check_pairs(const SpotPairs &pairs);

// the second cloud's place in the first one's map by the marks alone: a turn about the vertical and a shift
Eigen::Affine3d start_of(const SpotPairs &pairs);

struct MergeFit
{
    Eigen::Affine3d second_in_first = Eigen::Affine3d::Identity();
    double share_at_start = 0.0, share = 0.0; // of the second cloud's points, those on the first one's surfaces
    double median_distance_m = 0.0;           // of its points from the first one's planes; NaN without a plane
    double moved_m = 0.0, turned_deg = 0.0;   // from the start, at the middle of the spots
    // how well the shared surfaces hold the position in the direction they hold it least: 0 not at all, 1/3 in every
    // direction alike
    double weakest_hold = 0.0;
    Eigen::Vector3d weakest_direction = Eigen::Vector3d::UnitX(); // in the first one's map
};

// first: the points around both of the first cloud's spots (spot_radius_m + click_error_m), second: those around both of
// the second one's (spot_radius_m), each in its own map; fitted together, so that the spots' distance holds the heading
MergeFit fit_spots(const std::vector<Eigen::Vector3d> &first, const std::vector<Eigen::Vector3d> &second, const SpotPairs &pairs);

}
