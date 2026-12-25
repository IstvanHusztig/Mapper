#pragma once

// Fitting one piece of a point cloud onto another, both in the same upright frame: a coarse search over heading and
// shift on voxel grids, then a rigid point-to-distribution alignment. Used by the loop closure for its segments; knows
// nothing of windows, segments or settings.

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <unordered_set>
#include <vector>

namespace cloud_registration
{

std::uint64_t voxel_key(const Eigen::Vector3d &p, double r);
// the first point of each voxel, in the points' order
std::vector<Eigen::Vector3d> voxel_decimate(const std::vector<Eigen::Vector3d> &points, double r);
std::unordered_set<std::uint64_t> voxel_set(const std::vector<Eigen::Vector3d> &points, double r);

// the indices (ascending) of the points of `points` whose horizontal cell (with one cell of margin) also holds points of
// `other`: the footprint two segments on different floors share, in practice the stairwell
std::vector<std::size_t> shared_footprint(const std::vector<Eigen::Vector3d> &points, const std::vector<Eigen::Vector3d> &other, double cell);
std::vector<Eigen::Vector3d> crop_to_shared_footprint(const std::vector<Eigen::Vector3d> &points, const std::vector<Eigen::Vector3d> &other, double cell);

template <typename T>
std::vector<T> take(const std::vector<T> &v, const std::vector<size_t> &indices)
{
    std::vector<T> out;
    out.reserve(indices.size());
    for (const size_t k : indices)
        out.push_back(v[k]);
    return out;
}

// how well a point set constrains every direction: smallest over largest eigenvalue of sum(n n^T) over the normals of
// its planar cells (cells of `cell` m with at least 8 points, smallest spread under a fifth of the next)
double information_ratio(const std::vector<Eigen::Vector3d> &points, double cell);

// the share of the source's points, moved by T, that fall into a voxel of the target (voxel_set with the same r)
double overlap(const std::vector<Eigen::Vector3d> &source, const Eigen::Affine3d &T, const std::unordered_set<std::uint64_t> &target, double r);

// coarse registration: best overlap over yaw (+-12 deg) and translation (horizontally +-range_m) on voxel grids (source
// moved onto target)
Eigen::Affine3d coarse_search(const std::vector<Eigen::Vector3d> &source, const std::vector<Eigen::Vector3d> &target, double range_m);

// fine registration: rigid point-to-distribution alignment of the source to NDT cells of the target
// information: the undamped normal matrix of the last iteration (at the finest resolution), over T's Tait-Bryan parameters
// window_information (with source_slot, one slot per source point, below window_information->size()): the translation
// block of each point's contribution summed per slot, from the iteration whose matrix `information` receives; summed
// beside AtPA, which stays as it is
Eigen::Affine3d ndt_refine(const std::vector<Eigen::Vector3d> &source, const std::vector<Eigen::Vector3d> &target, Eigen::Affine3d T,
                           bool exact_ndt_statistics, Eigen::Matrix<double, 6, 6> *information = nullptr,
                           const std::vector<int> *source_slot = nullptr, std::vector<Eigen::Matrix3d> *window_information = nullptr);

}
