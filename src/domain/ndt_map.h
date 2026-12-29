#ifndef _NDT_MAP_H_
#define _NDT_MAP_H_

// the regular-grid NDT maps the odometry registers against: cell index, decimation and the map update

#include <Eigen/Dense>
#include <algorithm>
#include <cstdint>
#include <unordered_map>
#include <vector>
#include <ndt_types.h>
#include <structures.h>

using NDTBucketMapType = std::unordered_map<uint64_t, NdtBucket>;

// The inverse covariance of a cell as the point loops use it, and whether the cell may be used at all (an entry of the
// inverse beyond +-100000 means a nearly flat cell and the cell is skipped). update_rgd stores both in the cell once, so
// the loops don't invert the same 3x3 matrix for every point in every iteration; a cell that wasn't through update_rgd
// is inverted on the spot, with the same expression, so the values are the same either way.
inline bool ndt_inverse_usable(const Eigen::Matrix3d &infm)
{
    const double threshold = 100000.0;
    return (infm.array().abs() <= threshold).all(); // an entry that is not a number is not usable either
}

inline void refresh_cell_inverse(NdtBucket &bucket)
{
    bucket.cov_inverse = bucket.cov.inverse();
    bucket.inverse_usable = ndt_inverse_usable(bucket.cov_inverse);
    bucket.inverse_computed = true;
}

// nullptr if the cell must be skipped; otherwise the inverse (the cell's own or `scratch`)
inline const Eigen::Matrix3d *ndt_cell_inverse(const NdtBucket &bucket, Eigen::Matrix3d &scratch)
{
    if (bucket.inverse_computed)
        return bucket.inverse_usable ? &bucket.cov_inverse : nullptr;
    scratch = bucket.cov.inverse();
    return ndt_inverse_usable(scratch) ? &scratch : nullptr;
}

unsigned long long int ndt_cell_key(const int16_t x, const int16_t y, const int16_t z);
unsigned long long int ndt_cell_index(const Eigen::Vector3d p, const Eigen::Vector3d b);

// What a cell must have to be compared with a point, beyond a usable inverse. The users differ on purpose: the odometry
// asks for the side seen (use_view_point_and_normal_vectors), the registration of two clouds for 3 points, the
// consistency for neither. How far from the sensor a point may lie is each user's own test, before the point is placed.
struct NdtCellRule
{
    const Eigen::Vector3d *seen_from = nullptr; // the cell's normal must not face away from here; a zero normal passes
    unsigned long long int min_points = 1;
};
struct NdtCellMatch
{
    const NdtBucket *cell = nullptr; // nullptr: no cell the point may be compared with
    const Eigen::Matrix3d *inverse = nullptr;
};

// The cell a placed point falls into, if it may be compared with it: the one place of this rule for the odometry, the
// consistency and the registrations. scratch: as in ndt_cell_inverse
inline NdtCellMatch match_ndt_cell(const NDTBucketMapType &buckets, const Eigen::Vector3d &cell_size, const Eigen::Vector3d &point,
                                   const NdtCellRule &rule, Eigen::Matrix3d &scratch)
{
    const auto it = buckets.find(ndt_cell_index(point, cell_size));
    if (it == buckets.end() || it->second.number_of_points < rule.min_points)
        return {};
    const NdtBucket &cell = it->second;
    const Eigen::Matrix3d *inverse = ndt_cell_inverse(cell, scratch);
    if (inverse == nullptr)
        return {};
    if (rule.seen_from && cell.normal_vector.dot(*rule.seen_from - cell.mean) < 0)
        return {};
    return {&cell, inverse};
}

// a point's number and its cell
struct PointBucketIndex
{
    int index_of_point = 0;
    long long unsigned int index_of_bucket = 0;
};
// decimate()'s choice from the points' cells alone: the points that stay, one per cell, in the order it returns them
std::vector<int> first_of_each_cell(std::vector<PointBucketIndex> cells);

// this function reduces number of points by preserving only first point for each bucket {bucket_x, bucket_y, bucket_z}
std::vector<Point3Di> decimate(const std::vector<Point3Di> &points, double bucket_x, double bucket_y, double bucket_z);

// adds points to the cells of a regular-grid NDT map (mean, covariance, normal oriented towards viewport);
// exact = OdometryConfig::use_exact_ndt_bucket_statistics: true uses the statistics of all of a cell's points,
// false the previous ones
void update_rgd(const NdtGridParameters &rgd_params, NDTBucketMapType &buckets,
                std::vector<Point3Di> &points_global, Eigen::Vector3d viewport, bool exact);

#endif
