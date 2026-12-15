#include "saved_result.h"

#include <cmath>
#include <stdexcept>

bool VoxelThinning::add(const SavedPoint &point, std::vector<SavedPoint> &out)
{
    if (capped_)
        return false;
    // 21 bits a coordinate: +-1048576 voxels (+-52 km at 0.05 m) around the origin
    const auto cell = [&](float v) { return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(v / voxel_m_)) + (1 << 20)) & 0x1FFFFF; };
    const std::uint64_t key = cell(point.position.x()) | cell(point.position.y()) << 21 | cell(point.position.z()) << 42;
    if (!voxels_.insert(key).second)
        return false;
    out.push_back(point);
    if (out.size() >= max_points_)
        capped_ = true;
    return true;
}

double thin_to_cap(std::vector<SavedPoint> &points, double voxel_m, std::size_t max_points, const std::atomic<bool> *cancel)
{
    if (max_points == 0)
    {
        points.clear();
        return voxel_m;
    }
    double used = voxel_m;
    while (points.size() > max_points)
    {
        if (cancel && cancel->load())
            throw std::runtime_error("reading the result was cancelled");
        used *= 1.25;
        std::vector<SavedPoint> coarser;
        VoxelThinning thin(used, points.size());
        for (const SavedPoint &p : points)
            thin.add(p, coarser);
        points.swap(coarser);
    }
    return used;
}

std::vector<std::size_t> windows_of_nodes(const std::vector<ResultNode> &trajectory, const std::vector<SavedWindow> &windows)
{
    std::vector<std::size_t> of(trajectory.size(), windows.size());
    std::size_t w = 0;
    for (std::size_t n = 0; n < trajectory.size(); n++)
    {
        // the trajectory files hold whole nanoseconds, and a clock in epoch seconds loses about 0.2 us more to the
        // double: a node within a microsecond of a window's last node is that node (master review)
        while (w < windows.size() && windows[w].last_time_s + 1e-6 < trajectory[n].time_s)
            w++;
        of[n] = w;
    }
    return of;
}

bool cloud_times_fit(double cloud_first_s, double cloud_last_s, double nodes_first_s, double nodes_last_s, double margin_s)
{
    return cloud_first_s >= nodes_first_s - margin_s && cloud_last_s <= nodes_last_s + margin_s;
}
