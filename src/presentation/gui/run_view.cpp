#include "run_view.h"

#include "gui_view_model.h"

#include <algorithm>
#include <cmath>
#include <vector>

namespace
{
    std::uint64_t voxel_key(const Eigen::Vector3d &p)
    {
        // 21 bits per axis around 0: +-104 km at 0.1 m
        auto cell = [](double v) { return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(v / PreviewCloud::voxel_m)) + (1ll << 20)) & 0x1FFFFF; };
        return (cell(p.x()) << 42) | (cell(p.y()) << 21) | cell(p.z());
    }
}

void PreviewCloud::clear(Session &session)
{
    session.clear_cloud();
    voxels_.clear();
    next_window_ = 0;
    capped_ = false;
}

void PreviewCloud::add_windows(Session &session, const OdometryPipeline &run, std::size_t limit, Logger &logger)
{
    limit = std::min(limit, run.windows.size());
    for (std::size_t n = 0; n < windows_per_frame && next_window_ < limit && !capped_; n++)
        add_window(session, run, next_window_++, logger);
}

void PreviewCloud::add_window(Session &session, const OdometryPipeline &run, std::size_t window, Logger &logger)
{
    std::vector<Point3Di> points;
    if (!run.load_window_points(window, points))
        return;
    const auto &trajectory = run.windows[window].poses;
    const double start = run.windows.front().timestamps.empty() ? 0.0 : run.windows.front().timestamps.front().first;
    for (const auto &p : points)
    {
        if (p.index_pose < 0 || p.index_pose >= static_cast<int>(trajectory.size()))
            continue;
        const Eigen::Vector3d g = trajectory[p.index_pose] * p.point;
        if (!voxels_.insert(voxel_key(g)).second)
            continue;
        if (session.points() >= max_points)
        {
            capped_ = true;
            log_info(logger) << "point cloud preview: limit of " << max_points << " points reached";
            break;
        }
        session.add_point({g.cast<float>(), p.intensity, static_cast<float>(p.timestamp - start)});
    }
}

void TrajectoryCopy::clear(Session &session)
{
    session.clear_nodes();
    next_window_ = 0;
}

void TrajectoryCopy::add_windows(Session &session, const OdometryPipeline &run, std::size_t limit)
{
    limit = std::min(limit, run.windows.size());
    for (; next_window_ < limit; next_window_++)
        for (const auto &pose : run.windows[next_window_].poses)
            session.add_node({pose.translation().cast<float>(), next_window_});
}

void RunView::clear(const std::string &recording)
{
    session().name = recording;
    cloud_.clear(session());
    trajectory_.clear(session());
    final_pending_ = false;
}

bool RunView::update(GuiViewModel &view_model)
{
    const bool running = view_model.running();
    const OdometryPipeline &run = view_model.run();
    Logger &console = view_model.log();
    if (was_running_ && !running)
    {
        // the run has saved: rebuild from the final (post-processed) trajectory
        cloud_.clear(session());
        final_pending_ = true;
        trajectory_.clear(session());
        trajectory_.add_windows(session(), run, run.windows.size());
    }
    was_running_ = running;

    bool more = false;
    if (running)
    {
        // only windows the odometry has finished, and only while it runs (no stage change meanwhile)
        view_model.progress().read_finished_windows([&](std::size_t windows_done) {
            trajectory_.add_windows(session(), run, windows_done);
            const std::size_t before = cloud_.next_window();
            cloud_.add_windows(session(), run, windows_done, console);
            if (before < run.windows.size() && cloud_.next_window() >= run.windows.size())
                log_info(console) << "point cloud preview: " << session().points() << " points after the odometry";
            more = cloud_.next_window() < std::min(windows_done, run.windows.size()) && cloud_.next_window() > before;
        });
    }
    else if (final_pending_)
    {
        const std::size_t before = cloud_.next_window();
        cloud_.add_windows(session(), run, run.windows.size(), console);
        if (cloud_.next_window() >= run.windows.size())
        {
            final_pending_ = false;
            log_info(console) << "point cloud preview: " << session().points() << " points (final)";
        }
        more = final_pending_ && cloud_.next_window() > before;
    }
    return more;
}
