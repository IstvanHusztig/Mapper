#include "run_view.h"

#include "gui_view_model.h"

#include <algorithm>
#include <cmath>

namespace
{
    std::uint64_t voxel_key(const Eigen::Vector3d &p)
    {
        // 21 bits per axis around 0: +-104 km at 0.1 m
        auto cell = [](double v) { return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(v / PreviewCloud::voxel_m)) + (1ll << 20)) & 0x1FFFFF; };
        return (cell(p.x()) << 42) | (cell(p.y()) << 21) | cell(p.z());
    }
}

void PreviewCloud::clear()
{
    vertices_.clear();
    voxels_.clear();
    next_window_ = 0;
    z_min_ = std::numeric_limits<float>::max();
    z_max_ = std::numeric_limits<float>::lowest();
    capped_ = false;
    revision_++;
}

void PreviewCloud::add_windows(const OdometryPipeline &run, std::size_t limit, Logger &logger)
{
    limit = std::min(limit, run.windows.size());
    bool added = false;
    for (std::size_t n = 0; n < windows_per_frame && next_window_ < limit && !capped_; n++)
        added |= add_window(run, next_window_++, logger);
    if (added)
    {
        recolor();
        revision_++;
    }
}

bool PreviewCloud::add_window(const OdometryPipeline &run, std::size_t window, Logger &logger)
{
    std::vector<Point3Di> points;
    if (!run.load_window_points(window, points))
        return false;
    const auto &trajectory = run.windows[window].poses;
    bool added = false;
    for (const auto &p : points)
    {
        if (p.index_pose < 0 || p.index_pose >= static_cast<int>(trajectory.size()))
            continue;
        const Eigen::Vector3d g = trajectory[p.index_pose] * p.point;
        if (!voxels_.insert(voxel_key(g)).second)
            continue;
        if (vertices_.size() >= max_points)
        {
            capped_ = true;
            log_info(logger) << "point cloud preview: limit of " << max_points << " points reached";
            break;
        }
        vertices_.push_back({g.cast<float>(), Eigen::Vector3f::Zero()});
        z_min_ = std::min(z_min_, static_cast<float>(g.z()));
        z_max_ = std::max(z_max_, static_cast<float>(g.z()));
        added = true;
    }
    return added;
}

// height ramp blue -> cyan -> green -> yellow -> red over the preview's z range
void PreviewCloud::recolor()
{
    const float range = (z_max_ - z_min_) > 1e-3f ? (z_max_ - z_min_) : 1.0f;
    for (Vertex &v : vertices_)
    {
        const float t = (v.position.z() - z_min_) / range;
        v.colour.x() = std::clamp(1.5f - std::fabs(4.0f * t - 3.0f), 0.0f, 1.0f);
        v.colour.y() = std::clamp(1.5f - std::fabs(4.0f * t - 2.0f), 0.0f, 1.0f);
        v.colour.z() = std::clamp(1.5f - std::fabs(4.0f * t - 1.0f), 0.0f, 1.0f);
    }
}

void TrajectoryCopy::clear()
{
    vertices_.clear();
    next_window_ = 0;
}

void TrajectoryCopy::add_windows(const OdometryPipeline &run, std::size_t limit)
{
    const Eigen::Vector3f cyan(0.0f, 1.0f, 1.0f);
    limit = std::min(limit, run.windows.size());
    for (; next_window_ < limit; next_window_++)
        for (const auto &pose : run.windows[next_window_].poses)
            vertices_.push_back({pose.translation().cast<float>(), cyan});
}

void RunView::clear()
{
    cloud_.clear();
    trajectory_.clear();
    final_pending_ = false;
}

bool RunView::update(GuiViewModel &view_model)
{
    const bool running = view_model.running();
    const OdometryPipeline &run = view_model.run();
    Logger &console = view_model.console();
    if (was_running_ && !running)
    {
        // the run has saved: rebuild from the final (post-processed) trajectory
        cloud_.clear();
        final_pending_ = true;
        trajectory_.clear();
        trajectory_.add_windows(run, run.windows.size());
    }
    was_running_ = running;

    bool more = false;
    if (running)
    {
        // only windows the odometry has finished, and only while it runs (no stage change meanwhile)
        view_model.progress().read_finished_windows([&](std::size_t windows_done) {
            trajectory_.add_windows(run, windows_done);
            const std::size_t before = cloud_.next_window();
            cloud_.add_windows(run, windows_done, console);
            if (before < run.windows.size() && cloud_.next_window() >= run.windows.size())
                log_info(console) << "point cloud preview: " << cloud_.vertices().size() << " points after the odometry";
            more = cloud_.next_window() < std::min(windows_done, run.windows.size()) && cloud_.next_window() > before;
        });
    }
    else if (final_pending_)
    {
        const std::size_t before = cloud_.next_window();
        cloud_.add_windows(run, run.windows.size(), console);
        if (cloud_.next_window() >= run.windows.size())
        {
            final_pending_ = false;
            log_info(console) << "point cloud preview: " << cloud_.vertices().size() << " points (final)";
        }
        more = final_pending_ && cloud_.next_window() > before;
    }
    return more;
}
