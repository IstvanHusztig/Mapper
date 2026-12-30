#include "session_places.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <span>
#include <utility>

std::optional<std::size_t> nearest_node(const Session &session, double time_s)
{
    const std::vector<TrajectoryNode> &nodes = session.nodes();
    std::optional<std::size_t> at;
    const double t = time_s - session.start_s;
    for (std::size_t k = 0; k < nodes.size(); k++)
        if (!at || std::abs(nodes[k].time_s - t) < std::abs(nodes[*at].time_s - t))
            at = k;
    return at;
}

namespace
{
    // the middle of a part of the walk, on it (the user, 2026-12-23: the mean lies beside a bend), and the largest distance
    // from it
    void middle_and_radius(std::span<const Eigen::Vector3f> walk, Eigen::Vector3f &middle, float &radius_m)
    {
        middle = walk[(walk.size() - 1) / 2];
        radius_m = 0.0f;
        for (const Eigen::Vector3f &position : walk)
            radius_m = std::max(radius_m, (position - middle).norm());
    }
}

void locate_section(const Session &session, std::size_t a, std::size_t b, ScenePlace &place)
{
    const std::vector<TrajectoryNode> &nodes = session.nodes();
    if (a > b || b >= nodes.size())
        return;
    place.located = true;
    std::vector<Eigen::Vector3f> walk;
    for (std::size_t k = a; k <= b; k++)
        walk.push_back(nodes[k].position);
    middle_and_radius(walk, place.centre, place.radius_m);
    place.first_node = a;
    place.last_node = b;
    place.first_window = nodes[a].window;
    place.last_window = nodes[b].window;
}

namespace
{
    // a note as a place of the scene, not yet located
    ScenePlace place_of_note(const PlaceNote &note)
    {
        ScenePlace place;
        place.id = note.id;
        place.title = note.title;
        place.words = note.text;
        place.first_number = note.first_window;
        place.last_number = note.last_window;
        place.added = note.added;
        place.time_s = note.time_s;
        place.end_time_s = note.end_time_s;
        place.symptom = note.symptom;
        if (note.spot)
            place.spot = Eigen::Vector3f(static_cast<float>((*note.spot)[0]), static_cast<float>((*note.spot)[1]), static_cast<float>((*note.spot)[2]));
        place.analysis = note.analysis;
        return place;
    }

    // a spot (10.4): at its position, on the node and window that measured it
    void locate_spot(const Session &session, std::size_t node, ScenePlace &place)
    {
        const TrajectoryNode &n = session.nodes()[node];
        place.located = true;
        place.centre = *place.spot;
        place.radius_m = added_place_radius_m;
        place.first_node = place.last_node = node;
        place.first_window = place.last_window = n.window;
        place.first_number = place.last_number = n.window < session.window_numbers.size() ? session.window_numbers[n.window] : static_cast<int>(n.window) + 1;
    }

    // an added place: at the node nearest its time
    void locate_added(const Session &session, double time_s, ScenePlace &place)
    {
        const std::optional<std::size_t> at = nearest_node(session, time_s);
        if (!at)
            return;
        place.located = true;
        place.centre = session.nodes()[*at].position;
        place.radius_m = added_place_radius_m;
    }

    // the nodes a test picks: their middle one and the largest distance from it; false: none
    template <typename Inside> bool centre_and_radius(const Session &session, Inside inside, Eigen::Vector3f &centre, float &radius_m)
    {
        std::vector<Eigen::Vector3f> walk;
        for (const TrajectoryNode &n : session.nodes())
            if (inside(n))
                walk.push_back(n.position);
        if (walk.empty())
            return false;
        middle_and_radius(walk, centre, radius_m);
        return true;
    }

    // a found place: the middle of its windows' nodes, wide enough to hold them
    void locate_windows(const Session &session, ScenePlace &place)
    {
        const auto inside = [&](const TrajectoryNode &n) { return n.window >= place.first_window && n.window <= place.last_window; };
        place.located = centre_and_radius(session, inside, place.centre, place.radius_m) || place.located;
    }

    // a section the user marked (10.4): the nodes from the one nearest its first time to the one nearest its last
    void locate_marked_section(const Session &session, double from_s, double to_s, ScenePlace &place)
    {
        const std::optional<std::size_t> a = nearest_node(session, from_s), b = nearest_node(session, to_s);
        if (a && b)
            locate_section(session, std::min(*a, *b), std::max(*a, *b), place);
    }
}

std::vector<ScenePlace> scene_places(const Session &session, const PlaceNotes &notes, PlaceNotes *left_out)
{
    const auto leave_out = [&](const PlaceNote &note)
    {
        if (left_out)
            left_out->places.push_back(note);
    };
    std::map<int, std::size_t> index_of; // the record's window number -> index into session.windows
    for (std::size_t k = 0; k < session.windows.size(); k++)
        index_of[k < session.window_numbers.size() ? session.window_numbers[k] : static_cast<int>(k) + 1] = k;
    std::vector<ScenePlace> places;
    for (const PlaceNote &note : notes.places)
    {
        ScenePlace place = place_of_note(note);
        const auto first = index_of.find(note.first_window), last = index_of.find(note.last_window);
        const bool windows_here = first != index_of.end() && last != index_of.end();
        if (windows_here)
        {
            place.first_window = first->second;
            place.last_window = last->second;
        }
        if (place.spot && note.time_s)
        {
            const std::optional<std::size_t> node = node_at_time(session, *note.time_s);
            if (!node)
            {
                leave_out(note);
                continue;
            }
            locate_spot(session, *node, place);
        }
        else if (note.time_s && note.end_time_s)
            locate_marked_section(session, *note.time_s, *note.end_time_s, place);
        else if (note.time_s)
            locate_added(session, *note.time_s, place);
        else if (windows_here)
            locate_windows(session, place);
        else
        {
            leave_out(note); // its windows are not in this result
            continue;
        }
        places.push_back(std::move(place));
    }
    return places;
}

PlaceNotes place_notes_of(const Session &session)
{
    PlaceNotes notes;
    for (const ScenePlace &place : session.places)
    {
        PlaceNote note;
        note.id = place.id;
        note.title = place.title;
        note.text = place.words;
        note.first_window = place.first_number;
        note.last_window = place.last_number;
        note.added = place.added;
        note.time_s = place.time_s;
        note.end_time_s = place.end_time_s;
        note.symptom = place.symptom;
        if (place.spot)
            note.spot = std::array<double, 3>{place.spot->x(), place.spot->y(), place.spot->z()};
        note.analysis = place.analysis;
        notes.places.push_back(std::move(note));
    }
    notes.places.insert(notes.places.end(), session.places_not_here.places.begin(), session.places_not_here.places.end());
    return notes;
}

int missing_found_places(const Session &session)
{
    int missing = 0;
    for (const ScenePlace &found : session.found_places)
        if (std::none_of(session.places.begin(), session.places.end(), [&](const ScenePlace &p) { return p.id == found.id; }))
            missing++;
    return missing;
}

int restore_found_places(Session &session)
{
    int restored = 0;
    for (const ScenePlace &found : session.found_places)
        if (std::none_of(session.places.begin(), session.places.end(), [&](const ScenePlace &p) { return p.id == found.id; }))
        {
            session.places.push_back(found);
            restored++;
        }
    return restored;
}

bool add_place_at(Session &session, std::size_t node, const std::string &title)
{
    if (node >= session.nodes().size())
        return false;
    const TrajectoryNode &n = session.nodes()[node];
    ScenePlace place;
    place.id = next_added_id(place_notes_of(session));
    place.title = title;
    place.first_window = place.last_window = n.window;
    place.first_number = place.last_number = n.window < session.window_numbers.size() ? session.window_numbers[n.window] : static_cast<int>(n.window) + 1;
    place.added = true;
    place.time_s = session.start_s + static_cast<double>(n.time_s);
    place.located = true;
    place.centre = n.position;
    place.radius_m = added_place_radius_m;
    session.places.push_back(std::move(place));
    return true;
}

std::optional<std::size_t> node_at_time(const Session &session, double time_s)
{
    const std::vector<TrajectoryNode> &nodes = session.nodes();
    if (nodes.empty())
        return std::nullopt;
    const double t = time_s - session.start_s;
    const auto after = std::upper_bound(nodes.begin(), nodes.end(), t, [](double v, const TrajectoryNode &n) { return v < static_cast<double>(n.time_s); });
    return after == nodes.begin() ? 0 : static_cast<std::size_t>(after - nodes.begin()) - 1;
}

std::vector<std::array<double, 2>> spot_passes(const Session &session, const Eigen::Vector3f &position, double time_s, double near_m)
{
    const std::vector<TrajectoryNode> &nodes = session.nodes();
    std::vector<Eigen::Vector3f> positions;
    std::vector<double> times;
    positions.reserve(nodes.size());
    times.reserve(nodes.size());
    for (const TrajectoryNode &n : nodes)
    {
        positions.push_back(n.position);
        times.push_back(session.start_s + static_cast<double>(n.time_s));
    }
    std::vector<std::array<double, 2>> passes = passes_near(positions, times, position, near_m, 2.0);
    const std::optional<std::size_t> node = node_at_time(session, time_s);
    if (!node || std::any_of(passes.begin(), passes.end(), [&](const std::array<double, 2> &p) { return time_s >= p[0] && time_s <= p[1]; }))
        return passes;
    // the window that measured it, from farther than near_m: its nodes' times
    std::array<double, 2> measured{times[*node], times[*node]};
    for (std::size_t k = 0; k < nodes.size(); k++)
        if (nodes[k].window == nodes[*node].window)
        {
            measured[0] = std::min(measured[0], times[k]);
            measured[1] = std::max(measured[1], times[k]);
        }
    passes.insert(std::upper_bound(passes.begin(), passes.end(), measured, [](const auto &a, const auto &b) { return a[0] < b[0]; }), measured);
    return passes;
}

bool add_merging_spot_at(Session &session, const Eigen::Vector3f &position, double time_s, const std::string &title)
{
    const std::optional<std::size_t> node = node_at_time(session, time_s);
    if (!node)
        return false;
    ScenePlace place;
    place.id = next_added_id(place_notes_of(session));
    place.title = title;
    place.added = true;
    place.time_s = time_s;
    place.spot = position;
    locate_spot(session, *node, place);
    session.places.push_back(std::move(place));
    return true;
}

bool add_spot_at(Session &session, const Eigen::Vector3f &position, double time_s, const std::string &title, double near_m)
{
    if (!add_merging_spot_at(session, position, time_s, title)) // the base of both
        return false;
    session.places.back().analysis.emplace().passes = spot_passes(session, position, time_s, near_m);
    return true;
}

bool locate_range(const Session &session, double from_s, double to_s, Eigen::Vector3f &centre, float &radius_m)
{
    const auto inside = [&](const TrajectoryNode &n) {
        const double t = session.start_s + static_cast<double>(n.time_s);
        return t >= from_s && t <= to_s;
    };
    return centre_and_radius(session, inside, centre, radius_m);
}

std::vector<std::array<double, 2>> section_ranges(const ScenePlace &place)
{
    if (place.spot)
        return place.analysis ? place.analysis->passes : std::vector<std::array<double, 2>>();
    if (place.time_s && place.end_time_s)
        return {{*place.time_s, *place.end_time_s}};
    return {};
}

bool add_section(Session &session, std::size_t from_node, std::size_t to_node, const std::string &title)
{
    const std::vector<TrajectoryNode> &nodes = session.nodes();
    if (from_node >= nodes.size() || to_node >= nodes.size() || from_node == to_node)
        return false;
    const std::size_t a = std::min(from_node, to_node), b = std::max(from_node, to_node);
    const auto number = [&](std::size_t window) {
        return window < session.window_numbers.size() ? session.window_numbers[window] : static_cast<int>(window) + 1;
    };
    ScenePlace place;
    place.id = next_added_id(place_notes_of(session));
    place.title = title;
    place.added = true;
    place.time_s = session.start_s + static_cast<double>(nodes[a].time_s);
    place.end_time_s = session.start_s + static_cast<double>(nodes[b].time_s);
    locate_section(session, a, b, place);
    place.first_number = number(place.first_window);
    place.last_number = number(place.last_window);
    session.places.push_back(std::move(place));
    return true;
}

std::optional<std::size_t> section_at_node(const Session &session, std::size_t node)
{
    std::optional<std::size_t> found;
    for (std::size_t k = 0; k < session.places.size(); k++)
    {
        const ScenePlace &p = session.places[k];
        if (p.end_time_s && p.located && node >= p.first_node && node <= p.last_node)
            found = k; // the last one marked, drawn on top
    }
    return found;
}
