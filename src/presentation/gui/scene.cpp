#include "scene.h"

#include "clock_text.h"

#include <algorithm>
#include <cmath>
#include <unordered_set>

namespace
{
    constexpr float distance_step_m = 0.1f;
    // places are counted from place_start_m on: +-4 km
    constexpr float place_step_m = 0.125f, place_start_m = -4096.0f;

    // one more point of this value, a whole number from 0
    void count(std::vector<std::uint32_t> &points_by_value, float value)
    {
        const std::size_t k = static_cast<std::size_t>(std::clamp(value, 0.0f, 65535.0f));
        if (k >= points_by_value.size())
            points_by_value.resize(k + 1, 0);
        points_by_value[k]++;
    }

    // the values without the lowest and the highest 2 % of the points
    ValueRange middle(const std::vector<std::uint32_t> &points_by_value, std::size_t points)
    {
        // the value with so many points below it
        const auto value_at = [&](std::size_t rank) {
            std::size_t below = 0, value = 0;
            for (; value + 1 < points_by_value.size() && below + points_by_value[value] <= rank; value++)
                below += points_by_value[value];
            return static_cast<float>(value);
        };
        return {value_at(points / 50), value_at(points - 1 - points / 50)};
    }
}

void Session::add_point(const CloudPoint &point)
{
    // a run that failed may place points nowhere
    if (!point.position.allFinite() || !std::isfinite(point.distance_m))
        return;
    bool hidden = false;
    for (const SectionCloud &s : sections_)
        hidden = hidden || s.covers(point); // in the ball too, as hide_inside (master review of eee39258)
    if (hidden)
        hidden_.push_back(point);
    else
        append_to_chunks(point);

    times_ = points_ == 0 ? ValueRange{point.time_s, point.time_s} : ValueRange{std::min(times_.low, point.time_s), std::max(times_.high, point.time_s)};
    for (int axis = 0; axis < 3; axis++)
        count(places_[axis], (point.position[axis] - place_start_m) / place_step_m);
    count(reflectivities_, point.reflectivity);
    count(normalized_, point.normalized);
    count(distances_, point.distance_m / distance_step_m);
    points_++;
    content_++;
}

namespace
{
    void add_positions(const std::vector<CloudPoint> &points, std::size_t n, std::vector<Eigen::Vector3f> &positions)
    {
        for (std::size_t k = 0; k < points.size(); k += std::max<std::size_t>(n, 1))
            positions.push_back(points[k].position);
    }
}

std::vector<Eigen::Vector3f> positions_of(const std::vector<CloudPoint> &points, std::size_t n)
{
    std::vector<Eigen::Vector3f> positions;
    positions.reserve(points.size() / std::max<std::size_t>(n, 1) + 1);
    add_positions(points, n, positions);
    return positions;
}

std::vector<Eigen::Vector3f> Session::cloud_positions(std::size_t n) const
{
    std::vector<Eigen::Vector3f> positions;
    positions.reserve(points_ / std::max<std::size_t>(n, 1) + chunks_.size() + 1);
    for (const CloudChunk &chunk : chunks_)
        add_positions(chunk.points, n, positions);
    add_positions(hidden_, n, positions);
    return positions;
}

std::vector<CloudPoint> Session::cloud_points() const
{
    std::vector<CloudPoint> points;
    points.reserve(points_);
    for (const CloudChunk &chunk : chunks_)
        points.insert(points.end(), chunk.points.begin(), chunk.points.end());
    points.insert(points.end(), hidden_.begin(), hidden_.end());
    return points;
}

void Session::append_to_chunks(const CloudPoint &point)
{
    if (chunks_.empty() || chunks_.back().points.size() >= chunk_points)
        chunks_.emplace_back();
    chunks_.back().points.push_back(point);
    chunks_.back().revision = ++revision_;
    chunks_.back().cubes.clear();
}

void CubedPoints::set_cubes(std::vector<CloudCube> of_points)
{
    cubes = std::move(of_points);
    box.setEmpty();
    for (const CloudCube &cube : cubes)
        box.extend(cube.box);
}

void CubedPoints::cut()
{
    std::vector<Eigen::Vector3f> positions;
    std::vector<std::uint8_t> levels;
    positions.reserve(points.size());
    levels.reserve(points.size());
    for (const CloudPoint &p : points)
    {
        positions.push_back(p.position);
        levels.push_back(p.coarser);
    }
    CutCloud laid = cut_into_cubes(positions, levels);
    std::vector<CloudPoint> ordered;
    ordered.reserve(points.size());
    for (const std::uint32_t k : laid.order)
        ordered.push_back(points[k]);
    points.swap(ordered);
    set_cubes(std::move(laid.cubes));
}

void Session::cut_cloud(ParallelExecutor &parallel)
{
    std::vector<CloudChunk *> changed;
    for (CloudChunk &chunk : chunks_)
        if (!chunk.is_cut())
            changed.push_back(&chunk);
    parallel.for_each_index(changed.size(), [&](std::size_t k) { changed[k]->cut(); });
}

void Session::hide_inside(const SectionCloud &section)
{
    for (CloudChunk &chunk : chunks_)
    {
        const auto inside = [&](const CloudPoint &p) { return section.covers(p); };
        const auto first = std::stable_partition(chunk.points.begin(), chunk.points.end(), [&](const CloudPoint &p) { return !inside(p); });
        if (first == chunk.points.end())
            continue;
        hidden_.insert(hidden_.end(), first, chunk.points.end());
        chunk.points.erase(first, chunk.points.end());
        chunk.revision = ++revision_;
        chunk.cubes.clear();
    }
}

void Session::restore_outside_sections()
{
    std::vector<CloudPoint> still;
    for (const CloudPoint &p : hidden_)
    {
        bool inside = false;
        for (const SectionCloud &s : sections_)
            inside = inside || (s.shown && s.covers(p));
        if (inside)
            still.push_back(p);
        else
            append_to_chunks(p);
    }
    hidden_.swap(still);
}

void Session::add_section(SectionCloud section)
{
    drop_section(section.id);
    if (section.shown)
        hide_inside(section);
    sections_.push_back(std::move(section));
}

void Session::set_section_shown(std::uint64_t id, bool shown)
{
    const auto it = std::find_if(sections_.begin(), sections_.end(), [&](const SectionCloud &s) { return s.id == id; });
    if (it == sections_.end() || it->shown == shown)
        return;
    it->shown = shown;
    if (shown)
        hide_inside(*it);
    else
        restore_outside_sections();
}

void Session::drop_section(std::uint64_t id)
{
    const auto it = std::find_if(sections_.begin(), sections_.end(), [&](const SectionCloud &s) { return s.id == id; });
    if (it == sections_.end())
        return;
    sections_.erase(it);
    restore_outside_sections();
}

std::size_t Session::section_points() const
{
    std::size_t n = 0;
    for (const SectionCloud &s : sections_)
        n += s.shown ? s.points.size() : 0;
    return n;
}

std::size_t Session::shown_cloud_points() const
{
    return points_ - hidden_.size();
}

void Session::thin_cloud(float grid_m)
{
    std::vector<CloudPoint> all;
    all.reserve(points_);
    for (const CloudChunk &chunk : chunks_)
        all.insert(all.end(), chunk.points.begin(), chunk.points.end());
    clear_cloud();
    std::unordered_set<std::uint64_t> voxels;
    voxels.reserve(all.size());
    const auto cell = [&](float v) { return static_cast<std::uint64_t>(static_cast<std::int64_t>(std::floor(v / grid_m)) + (1ll << 20)) & 0x1FFFFF; };
    for (const CloudPoint &p : all)
        if (voxels.insert((cell(p.position.x()) << 42) | (cell(p.position.y()) << 21) | cell(p.position.z())).second)
            add_point(p);
}

void Session::clear_cloud()
{
    chunks_.clear();
    sections_.clear();
    hidden_.clear();
    points_ = 0;
    content_++;
    for (std::vector<std::uint32_t> &places : places_)
        places.clear();
    reflectivities_.clear();
    normalized_.clear();
    normalized_reflectivity = false;
    distances_.clear();
}

ValueRange Session::range(ColourMode mode) const
{
    if (points_ == 0)
        return {};
    ValueRange range;
    switch (mode)
    {
    case ColourMode::Height:
    case ColourMode::X:
    case ColourMode::Y:
    {
        Eigen::AlignedBox3f box, placed;
        for (int k = 0; k < 3; k++)
        {
            const ValueRange r = middle(places_[k], points_);
            box.min()[k] = place_start_m + r.low * place_step_m;
            box.max()[k] = place_start_m + r.high * place_step_m;
        }
        for (int k = 0; k < 8; k++)
            placed.extend(placement * box.corner(static_cast<Eigen::AlignedBox3f::CornerType>(k)));
        const int axis = mode == ColourMode::X ? 0 : mode == ColourMode::Y ? 1 : 2;
        range = {placed.min()[axis], placed.max()[axis]};
        break;
    }
    case ColourMode::Reflectivity:
        range = middle(reflectivities_, points_);
        break;
    case ColourMode::NormalizedReflectivity:
        range = middle(normalized_, points_);
        break;
    case ColourMode::Distance:
        range = middle(distances_, points_);
        range = {range.low * distance_step_m, range.high * distance_step_m};
        break;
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

ColourMode Scene::shown_mode(ColourMode chosen) const
{
    const auto without = [](const Session &s) { return s.shown && s.points() > 0 && !s.normalized_reflectivity; };
    if (chosen == ColourMode::NormalizedReflectivity && std::any_of(sessions.begin(), sessions.end(), without))
        return ColourMode::Reflectivity;
    return chosen;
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

std::string from_to(const Session &session, double from_s, double to_s)
{
    return clock_text(from_s - session.start_s) + " to " + clock_text(to_s - session.start_s);
}
