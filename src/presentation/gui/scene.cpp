#include "scene.h"

#include <algorithm>

void Session::add_point(const CloudPoint &point)
{
    if (chunks_.empty() || chunks_.back().points.size() >= chunk_points)
        chunks_.emplace_back();
    chunks_.back().points.push_back(point);
    chunks_.back().revision = ++revision_;

    times_ = points_ == 0 ? ValueRange{point.time_s, point.time_s} : ValueRange{std::min(times_.low, point.time_s), std::max(times_.high, point.time_s)};
    box_.extend(point.position);
    const std::size_t value = static_cast<std::size_t>(std::clamp(point.reflectivity, 0.0f, 65535.0f));
    if (value >= reflectivities_.size())
        reflectivities_.resize(value + 1, 0);
    reflectivities_[value]++;
    points_++;
}

void Session::clear_cloud()
{
    chunks_.clear();
    points_ = 0;
    box_.setEmpty();
    reflectivities_.clear();
}

ValueRange Session::range(ColourMode mode) const
{
    if (points_ == 0)
        return {};
    ValueRange range;
    switch (mode)
    {
    case ColourMode::Height:
    {
        Eigen::AlignedBox3f placed;
        for (int k = 0; k < 8; k++)
            placed.extend(placement * box_.corner(static_cast<Eigen::AlignedBox3f::CornerType>(k)));
        range = {placed.min().z(), placed.max().z()};
        break;
    }
    case ColourMode::Reflectivity:
    {
        // the value with so many points below it
        const auto value_at = [&](std::size_t rank) {
            std::size_t below = 0, value = 0;
            for (; value + 1 < reflectivities_.size() && below + reflectivities_[value] <= rank; value++)
                below += reflectivities_[value];
            return static_cast<float>(value);
        };
        range = {value_at(points_ / 50), value_at(points_ - 1 - points_ / 50)};
        break;
    }
    case ColourMode::Time:
        range = times_;
        break;
    }
    if (range.high - range.low < 1e-3f)
        range.high = range.low + 1.0f;
    return range;
}

void Session::add_node(const TrajectoryNode &node)
{
    nodes_.push_back(node);
    nodes_revision_++;
}

void Session::clear_nodes()
{
    nodes_.clear();
    nodes_revision_++;
}

WindowState window_state(const SessionWindow &window)
{
    if (window.verdict && window.verdict->bent_severely == Check::trigger)
        return WindowState::Bad;
    if ((window.verdict && window.verdict->any()) || window.lidar == LidarHold::NotHeld)
        return WindowState::Warning;
    return window.verdict ? WindowState::Good : WindowState::NotJudged;
}

const Session *Scene::picked_session() const
{
    if (!pick || pick->session >= sessions.size())
        return nullptr;
    const Session &session = sessions[pick->session];
    return session.shown && pick->node < session.nodes().size() ? &session : nullptr;
}

std::size_t Scene::points() const
{
    std::size_t n = 0;
    for (const Session &session : sessions)
        if (session.shown)
            n += session.points();
    return n;
}

ValueRange Scene::range(ColourMode mode) const
{
    ValueRange all;
    bool first = true;
    for (const Session &session : sessions)
    {
        if (!session.shown || session.points() == 0)
            continue;
        const ValueRange r = session.range(mode);
        all = first ? r : ValueRange{std::min(all.low, r.low), std::max(all.high, r.high)};
        first = false;
    }
    return all;
}

std::vector<Eigen::Vector3f> Scene::shown_points() const
{
    std::vector<Eigen::Vector3f> out;
    for (const Session &session : sessions)
        if (session.shown)
            for (const CloudChunk &chunk : session.cloud())
                for (const CloudPoint &point : chunk.points)
                    out.push_back(session.placement * point.position);
    return out;
}

std::vector<Eigen::Vector3f> Scene::shown_nodes() const
{
    std::vector<Eigen::Vector3f> out;
    for (const Session &session : sessions)
        if (session.shown)
            for (const TrajectoryNode &node : session.nodes())
                out.push_back(session.placement * node.position);
    return out;
}
