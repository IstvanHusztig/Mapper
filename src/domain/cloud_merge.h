#pragma once

// Placing one point cloud in another one's map from two pairs of marked spots (change merge-two-clouds): the start from
// the pairs, the fit on the surfaces around them, and what the fit says about itself. Both clouds stand upright; the
// second one is moved as one rigid piece. Knows nothing of results, folders or the window.

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <array>
#include <limits>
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

// the points of both clouds the fit works on, each in its own map
struct Pieces
{
    // around both spots: the first cloud's within spot_radius_m + click_error_m, the second one's within spot_radius_m
    std::vector<Eigen::Vector3d> spots_first, spots_second;
    // what they saw there: within shared_radius_m of a spot
    std::vector<Eigen::Vector3d> shared_first, shared_second;
};
inline constexpr double shared_radius_m = 10.0;

enum class Cloud
{
    First,
    Second
};
// what the fit needs of a part of one cloud (its points in its own map), added to the pieces; the shared surroundings
// thinned, finer than the fit's own thinning
void add_points(Pieces &pieces, const std::vector<Eigen::Vector3d> &points, const SpotPairs &pairs, Cloud cloud);

struct MergeFit
{
    Eigen::Affine3d second_in_first = Eigen::Affine3d::Identity();
    // of the second cloud's points beside the first one's surfaces, those on them; at the start and after the fit
    double share_at_start = 0.0, share = 0.0;
    double share_at_spots = 0.0;              // of its points within spot_radius_m of a spot, those on the first one's, on fine cells
    double median_distance_m = 0.0;           // of its points from the first one's planes; NaN without a plane
    double moved_m = 0.0, turned_deg = 0.0;   // from the start, at the middle of the spots
    // how exactly the surfaces both clouds see fix the position in the direction they fix it least; infinite: they don't
    double held_to_m = std::numeric_limits<double>::infinity();
    Eigen::Vector3d weakest_direction = Eigen::Vector3d::UnitX(); // in the first one's map
};

// First the points around both spots together, so that the spots' distance holds the heading; then, from the best few of
// those fits, all the surfaces both clouds share there: two balls alone hold a tilt about the line between them badly, and
// the one of them that lies on the most common surface is taken.
MergeFit fit_clouds(const Pieces &pieces, const SpotPairs &pairs);

// Livox 3's walk cut in two, 13 pairs of places marked up to 0.3 m off (2026-12-24): the 12 fits that ended within 0.5 cm
// had a share of 0.66 to 0.76 and a median of 1.0 to 1.4 cm, the wrong one 0.22 and 11.6 cm. The position (2026-12-25,
// the passages of cloud_merge_test, more of them): 400 smooth ones fixed it to 5.0 cm at best, 300 round ones to 8.2 cm;
// of 60 with two rocks 57 to 0.9 cm or better, 3 got the warning, one of them rightly. The 12 fits above: under 0.1 cm.
inline constexpr double least_share = 0.45, most_distance_m = 0.05, most_held_to_m = 0.02;

enum class FitState
{
    Good,
    NotHeld, // on common surfaces, but they leave the place along weakest_direction to the marks
    Wrong    // the clouds do not lie on each other
};
FitState state_of(const MergeFit &fit);

// Whether the pairs were marked in the order given. Two spots are as far apart either way, and in a passage the walls lie on
// each other after a half turn too: only the things marked tell (design D6).
enum class Pairing
{
    AsMarked,
    Swapped, // the first spot of one cloud is the second one of the other
    Unclear  // the things marked do not tell
};
Pairing pairing_of(const MergeFit &as_marked, const MergeFit &swapped);

struct PairedFit
{
    SpotPairs pairs; // as they belong together; Unclear: as marked
    MergeFit fit;    // with them
    Pairing pairing = Pairing::AsMarked;
};
// fit_clouds with the pairs as marked and swapped, and the one that fits
PairedFit fit_either_way(const Pieces &pieces, const SpotPairs &pairs);

}
