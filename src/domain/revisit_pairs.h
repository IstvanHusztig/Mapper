#pragma once

// The revisit fit's pairs (change passage-fit-stage, design D1, D4): a port of tools/revisit_fit.py's find_pairs (raw:
// the form the fit uses), jacobian_normals, the second gate along the confirmed normal, travel_of / axis_of /
// class_counts / pair_class, the weights (the scatter with a floor, the cap per patch, the kernel) and
// held_directions. Same constants, same rules.

#include "revisit_patches.h"

#include <Eigen/Dense>

#include <array>
#include <cstdint>
#include <vector>

// one pair: the earlier patch a and the later b (group indices of RevisitPatches), the distance d of b along the
// pair's normal n, the time between them dt
struct RevisitRawPairs
{
    std::vector<std::int64_t> a, b;
    std::vector<double> d, dt;
    std::vector<Eigen::Vector3d> n;
    std::size_t size() const { return a.size(); }
};

// find_pairs(P, rule, reach, raw=True): for each patch, the patches of other times at the same place, looked for along
// its normal within `reach` (the voxels on that line), the normal within normal_deg, the in-plane offset within
// tangent_share of the voxel, at least min_gap_s later; per patch and other block the nearest, kept when it is clear
// (clear_ratio against the next in that block, or within 2 pair_sigma_m). In the Python's order (by a, then the other
// block). The patches looked from run through `parallel`.
RevisitRawPairs revisit_find_pairs(const RevisitPatches &P, const RevisitRule &rule, double reach, const RevisitParallelFor &parallel);

// jacobian_normals: the plane of the other views of the earlier patch's visit (its voxel's blocks less than
// visit_gap_s apart in a row, the pair's own patches left out) where they make one; else the pair's own normal
struct RevisitNormals
{
    std::vector<Eigen::Vector3d> normal;
    std::vector<double> var;      // the variance of the normal's direction [rad^2]
    std::vector<std::uint8_t> confirmed;
};
RevisitNormals revisit_jacobian_normals(const RevisitPatches &P, const RevisitRawPairs &pr, const RevisitRule &rule);

// the travel_of of the Python: the horizontal direction of travel at `times`, from the node positions (times t, places
// p) smoothed over 1 s; where the sensor moves slower than 0.15 m/s the last direction is kept
struct RevisitTravel
{
    std::vector<double> grid;
    std::vector<Eigen::Vector3d> direction;
    std::vector<double> path;
    Eigen::Vector3d at(double t) const;
    double path_at(double t) const;
};
RevisitTravel revisit_travel(const std::vector<double> &t, const std::vector<Eigen::Vector3d> &p);

// axis_of: 0 vertical, 1 along the travel, 2 sideways, -1 none (the normal within class_deg of the axis)
int revisit_axis_of(const Eigen::Vector3d &normal, const Eigen::Vector3d &travel, const RevisitRule &rule);

// the PAIR_CLASSES of the Python's term table
enum class RevisitPairClass : std::uint8_t
{
    within_pass = 0,
    visit_vertical = 1,
    visit_along = 2,
    visit_sideways = 3,
    visit_no_axis = 4
};

// a level's pairs as the fit uses them: confirmed, through the second gate, with their class and weight
struct RevisitPairs
{
    std::vector<std::int64_t> a, b;
    std::vector<double> d, dt, var, weight;
    std::vector<Eigen::Vector3d> normal;
    std::vector<std::uint8_t> sep;  // 0 same pass, 1 another visit, 2 between (class_counts)
    std::vector<std::uint8_t> axis; // 0..2, 3 none (class_counts, from the confirmed normal)
    std::vector<RevisitPairClass> cls;
    std::size_t raw = 0;       // find_pairs' pairs
    std::size_t confirmed = 0; // of them confirmed
    std::size_t regated = 0;   // confirmed, then out by the gates along the confirmed normal
    std::size_t size() const { return a.size(); }
};

// The level's pairs from its patches: find_pairs within `gate`, the confirmed normals, the second gate, the classes
// (the travel at the earlier patch's time), the weights (the patches' scatter with a floor, a cap of one per patch
// over its pairs, the kernel whose width follows the gate).
RevisitPairs revisit_level_pairs(const RevisitPatches &P, const RevisitTravel &travel, double gate, const RevisitRule &rule,
                                 const RevisitParallelFor &parallel);

// held_directions: per knot the projectors onto the motions the pairs hold, of the rotation and of the translation,
// each from the pairs' information at the knot (the translation's less what the normals' noise alone gives), in the
// eigen-directions that reach held_ratio of the best one
struct RevisitHeld
{
    std::vector<Eigen::Matrix3d> rotation, translation;
};
RevisitHeld revisit_held_directions(const RevisitPatches &P, const RevisitPairs &pr, const RevisitKnots &knots, const RevisitRule &rule);
