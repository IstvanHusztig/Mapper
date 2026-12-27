#include "loop_edge_reading.h"

#include <algorithm>
#include <cmath>
#include <limits>

const LoopClosureTry *loop_edge_try(const LoopEdgeTries &tries, const LoopClosureEdge &e)
{
    const auto it = tries.find(std::make_tuple(e.i, e.j, e.cross_floor));
    return it != tries.end() ? it->second : nullptr;
}

std::string loop_edge_name(const LoopClosureEdge &e, const char *space)
{
    return std::to_string(e.i) + space + (e.cross_floor ? "=>" : "->") + space + std::to_string(e.j);
}

WindowPoses window_poses(const std::vector<Window> &windows)
{
    WindowPoses out;
    for (const Window &w : windows)
        out.push_back(w.poses);
    return out;
}

bool windows_have_node_times(const std::vector<Window> &windows)
{
    return std::none_of(windows.begin(), windows.end(), [](const Window &w) { return w.poses.empty() || w.timestamps.size() != w.poses.size(); });
}

LoopEdgeTimeSupport loop_edge_time_support(const std::vector<Eigen::Matrix3d> &window_information, const Eigen::Vector3d &axis_odometry,
                                           const Eigen::Vector3d &axis, const Eigen::Affine3d &target_correction, const Eigen::Affine3d &registration,
                                           const Eigen::Vector3d &first_before, const Eigen::Vector3d &first_after,
                                           const std::vector<Eigen::Vector3d> &middle_before, const std::vector<Eigen::Vector3d> &middle_after)
{
    LoopEdgeTimeSupport s;
    const Eigen::Affine3d predict = target_correction * registration;
    const auto residual = [&](const Eigen::Vector3d &before, const Eigen::Vector3d &after) { return axis.dot(after - predict * before); };
    s.first_pose_residual_m = residual(first_before, first_after);
    std::vector<double> along;
    double sum = 0.0;
    for (const Eigen::Matrix3d &h : window_information)
    {
        along.push_back(axis_odometry.dot(h * axis_odometry));
        sum += along.back();
    }
    if (!(sum > 0.0) || middle_before.size() != along.size() || middle_after.size() != along.size())
        return s;
    s.along_axis = true;
    s.residual_m = 0.0;
    for (size_t w = 0; w < along.size(); w++)
    {
        s.shares.push_back(along[w] / sum);
        s.residual_m += s.shares[w] * residual(middle_before[w], middle_after[w]);
    }
    return s;
}

double loop_edge_sigma_along(const LoopClosureEdge &edge, const Eigen::Affine3d &pose_i, const Eigen::Vector3d &axis_odometry,
                             const OdometryConfig &params)
{
    const Eigen::Matrix3d W =
        edge.information ? Eigen::Matrix3d(edge.omega.topLeftCorner<3, 3>())
                         : Eigen::Matrix3d(Eigen::Matrix3d::Identity() / (params.loop_closure_edge_sigma_m * params.loop_closure_edge_sigma_m));
    const Eigen::Vector3d u = pose_i.linear().transpose() * axis_odometry;
    double h = 0.0;
    for (int c = 0; c < 3; c++)
        h += ((u(0) * W(0, c) + u(1) * W(1, c)) + u(2) * W(2, c)) * u(c);
    return h > 0.0 ? std::pow(h, -0.5) : std::numeric_limits<double>::infinity();
}

double loop_edge_time_support_limit(double sigma_along_m, const OdometryConfig &params)
{
    return sigma_along_m * params.loop_closure_max_residual_m / params.loop_closure_edge_sigma_m;
}

namespace
{
    std::size_t first_node_at_or_after(const Window &w, double t)
    {
        const auto it = std::lower_bound(w.timestamps.begin(), w.timestamps.end(), t,
                                         [](const std::pair<double, double> &s, double v) { return s.first < v; });
        return std::min(static_cast<std::size_t>(it - w.timestamps.begin()), w.timestamps.size() - 1);
    }

    bool overlap(const LoopClosureSegment &s, const LoopOdometryRun &r)
    {
        return s.first_window <= r.last_window && r.first_window <= s.last_window;
    }
} // namespace

LoopWindowTimes loop_window_times(const std::vector<Window> &windows)
{
    LoopWindowTimes t;
    const std::size_t n = windows.size();
    for (std::size_t w = 0; w < n; w++)
        t.start.push_back(windows[w].timestamps.front().first);
    for (std::size_t w = 0; w < n; w++)
    {
        t.end.push_back(w + 1 < n ? t.start[w + 1] : windows[w].timestamps.back().first);
        t.middle.push_back((t.start[w] + t.end[w]) / 2.0);
        t.middle_node.push_back(first_node_at_or_after(windows[w], t.middle[w]));
    }
    return t;
}

LoopEdgeReader::LoopEdgeReader(const std::vector<Window> &windows, const std::vector<LoopClosureSegment> &segments, const WindowPoses &before,
                               const WindowPoses &after)
    : windows_(windows), segments_(segments), before_(before), after_(after), times_(loop_window_times(windows))
{
}

Eigen::Vector3d LoopEdgeReader::turned_axis(const LoopOdometryRun &run) const
{
    const double t = (times_.start[run.first_window] + times_.end[run.last_window]) / 2.0;
    std::size_t w = 0;
    while (w + 1 < windows_.size() && windows_[w].timestamps.back().first < t)
        w++;
    const std::size_t n = first_node_at_or_after(windows_[w], t);
    return (after_[w][n] * before_[w][n].inverse()).linear() * run.axis;
}

bool LoopEdgeReader::has_window_information(const LoopClosureEdge &e, const LoopClosureTry *t) const
{
    const LoopClosureSegment &source = segments_[e.j];
    return t && static_cast<int>(t->window_information.size()) == source.last_window - source.first_window + 1;
}

LoopEdgeTimeSupport LoopEdgeReader::read(const LoopClosureEdge &e, const LoopClosureTry *t, const Eigen::Vector3d &axis_odometry,
                                         const Eigen::Vector3d &axis, const std::vector<std::vector<Eigen::Vector3d>> *placed) const
{
    const LoopClosureSegment &source = segments_[e.j];
    const auto position = [&](int w, std::size_t n) -> Eigen::Vector3d { return placed ? (*placed)[w][n] : after_[w][n].translation(); };
    const int target = segments_[e.i].first_window;
    Eigen::Affine3d target_after = after_[target][0];
    target_after.translation() = position(target, 0);
    std::vector<Eigen::Vector3d> middle_before, middle_after;
    for (int w = source.first_window; w <= source.last_window; w++)
    {
        const std::size_t n = times_.middle_node[w];
        middle_before.push_back(before_[w][n].translation());
        middle_after.push_back(position(w, n));
    }
    static const std::vector<Eigen::Matrix3d> none;
    return loop_edge_time_support(has_window_information(e, t) ? t->window_information : none, axis_odometry, axis,
                                  target_after * before_[target][0].inverse(), e.correction, before_[source.first_window][0].translation(),
                                  position(source.first_window, 0), middle_before, middle_after);
}

std::vector<LoopEdgeTimeSupportReading> edge_time_support_readings(const WindowPoses &before, const WindowPoses &after, const std::vector<Window> &windows,
                                                                   const std::vector<LoopClosureSegment> &segments, const std::vector<LoopClosureEdge> &loops,
                                                                   const LoopEdgeTries &edge_tries, const std::vector<LoopOdometryRun> &runs)
{
    std::vector<LoopEdgeTimeSupportReading> out;
    if (runs.empty() || !windows_have_node_times(windows))
        return out;
    const LoopEdgeReader reader(windows, segments, before, after);
    std::vector<Eigen::Vector3d> axes;
    for (const LoopOdometryRun &r : runs)
        axes.push_back(reader.turned_axis(r));
    for (const LoopClosureEdge &e : loops)
    {
        const LoopClosureSegment &source = segments[e.j];
        const LoopClosureTry *t = loop_edge_try(edge_tries, e);
        for (std::size_t r = 0; r < runs.size(); r++)
        {
            if (!overlap(source, runs[r]))
                continue;
            LoopEdgeTimeSupportReading reading;
            reading.i = e.i;
            reading.j = e.j;
            reading.cross_floor = e.cross_floor;
            reading.run = static_cast<int>(r);
            reading.first_window = source.first_window;
            reading.last_window = source.last_window;
            reading.axis = axes[r];
            reading.window_information = reader.has_window_information(e, t);
            reading.support = reader.read(e, t, runs[r].axis, axes[r]);
            out.push_back(reading);
        }
    }
    return out;
}
