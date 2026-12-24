#include "saved_result.h"

#include "window_record.h"

#include <cmath>

std::uint64_t voxel_key(std::int64_t x, std::int64_t y, std::int64_t z)
{
    const auto bits = [](std::int64_t v) { return static_cast<std::uint64_t>(v + (1 << 20)) & 0x1FFFFF; };
    return bits(x) | bits(y) << 21 | bits(z) << 42;
}

std::uint64_t voxel_key(const Eigen::Vector3f &p, double grid_m)
{
    const auto cell = [&](float v) { return static_cast<std::int64_t>(std::floor(v / grid_m)); };
    return voxel_key(cell(p.x()), cell(p.y()), cell(p.z()));
}

bool VoxelThinning::add(const SavedPoint &point, std::vector<SavedPoint> &out)
{
    if (capped_)
        return false;
    if (!voxels_.insert(voxel_key(point.position, voxel_m_)).second)
        return false;
    out.push_back(point);
    if (out.size() >= max_points_)
        capped_ = true;
    return true;
}

std::vector<SavedWindow> saved_windows_of(const WindowRecord &record)
{
    std::vector<SavedWindow> out;
    out.reserve(record.rows.size());
    for (const WindowRecordRow &row : record.rows)
        out.push_back({static_cast<int>(row.window) + 1, row.first_time_s, row.last_time_s, row.verdict, row.readings,
                       row.poses.empty() ? std::nullopt : std::optional<Eigen::Vector3d>(row.poses.back().translation())});
    return out;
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

bool overview_serves(const OverviewKey &saved, std::size_t saved_points, bool saved_capped, const OverviewKey &asked)
{
    OverviewKey same_cap = saved;
    same_cap.max_points = asked.max_points;
    if (!(same_cap == asked) || saved_points > asked.max_points)
        return false;
    return !saved_capped || saved.max_points >= asked.max_points;
}
