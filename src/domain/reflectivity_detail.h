#pragma once

// What reflectivity.cpp and reflectivity_response.cpp share: the voxel key, the parallel loop and the median.

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <execution>
#include <vector>

namespace reflectivity_detail
{
constexpr int KEY_BITS = 21;
constexpr std::int64_t KEY_HALF = std::int64_t(1) << (KEY_BITS - 1);
constexpr std::int64_t KEY_LIMIT = std::int64_t(1) << KEY_BITS;

// the cell (grid origin 0, edge `size`) of p, offset into [0, 2^21) per axis; false outside that range
inline bool cell_of(const Eigen::Vector3d &p, double size, std::int64_t q[3])
{
    for (int a = 0; a < 3; a++)
    {
        const double f = std::floor(p[a] / size);
        if (!(f >= -double(KEY_HALF) && f < double(KEY_HALF))) // also false for NaN
            return false;
        q[a] = std::int64_t(f) + KEY_HALF;
    }
    return true;
}

inline std::uint64_t pack(const std::int64_t q[3])
{
    return (std::uint64_t(q[0]) << (2 * KEY_BITS)) | (std::uint64_t(q[1]) << KEY_BITS) | std::uint64_t(q[2]);
}

// runs body(begin, end) over [0, n) in blocks, in parallel; every index is handled by exactly one call
template <typename Body>
void parallel_blocks(std::size_t n, std::size_t block, Body body)
{
    std::vector<std::size_t> starts;
    for (std::size_t b = 0; b < n; b += block)
        starts.push_back(b);
    std::for_each(std::execution::par, starts.begin(), starts.end(),
                  [&](std::size_t b) { body(b, std::min(n, b + block)); });
}

// np.median: the middle value, or the mean of the two middle values; reorders v, which must not be empty
template <typename T>
double median(std::vector<T> &v)
{
    const std::size_t n = v.size();
    const auto mid = v.begin() + n / 2;
    std::nth_element(v.begin(), mid, v.end());
    const double hi = double(*mid);
    if (n % 2)
        return hi;
    const double lo = double(*std::max_element(v.begin(), mid));
    return (lo + hi) / 2.0;
}
} // namespace reflectivity_detail
