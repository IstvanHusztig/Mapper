#include "report_later.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <regex>
#include <set>
#include <tuple>

std::string term_source_group(const std::string &source)
{
    if (source.rfind("ndt", 0) == 0)
        return "LiDAR";
    if (source == "edge_position" || source == "edge_rotation")
        return "gyro and motion edges";
    if (source == "accelerometer" || source == "zero_velocity" || source == "end_velocity_tie")
        return "accelerometer";
    if (source == "velocity_prior" || source == "velocity_continuity" || source == "offset_prior" || source == "gyro_bias_prior")
        return "carried priors";
    return "other";
}

PlaceTerms place_terms(const std::vector<ProbeRow> &rows, const ReportPlace &place)
{
    PlaceTerms out;
    out.place = place.id;
    for (const char *unknown : {"along", "side", "up"})
    {
        TermFilter f;
        f.windows = std::make_pair(place.first_window, place.last_window);
        f.state = "result";
        f.motion = "stretch"; // what holds the window's travel; a shift of the whole window is held by the origin fix
        f.unknown = unknown;
        const std::vector<TermMoment> moments = term_moments(rows, f);
        PlaceDirectionTerms d;
        d.unknown = unknown;
        d.moments = int(moments.size());
        if (!moments.empty())
        {
            out.recorded = true;
            d.by_stiffness = term_who(moments, TermQuantity::Stiffness);
            d.by_contribution = term_who(moments, TermQuantity::Contribution);
            std::map<std::string, int> leads;
            for (const TermMoment &m : moments)
            {
                const SourceReading *best = nullptr;
                for (const SourceReading &s : m.sources)
                    if (s.stiffness && (!best || *s.stiffness > *best->stiffness))
                        best = &s;
                if (best)
                    leads[best->source]++;
            }
            d.largest_holder.assign(leads.begin(), leads.end());
            std::stable_sort(d.largest_holder.begin(), d.largest_holder.end(), [](const auto &a, const auto &b) { return a.second > b.second; });
            const std::vector<FightLine> fights = term_fights(moments);
            d.fighting = int(fights.size());
            const auto largest =
                std::max_element(fights.begin(), fights.end(), [](const FightLine &a, const FightLine &b) { return a.fight < b.fight; });
            if (largest != fights.end())
            {
                d.largest_fight = *largest;
                if (largest->moment && largest->moment->window)
                    d.largest_fight_window = "w" + std::to_string(*largest->moment->window);
                d.largest_fight->moment = nullptr; // the moments go out of scope here
            }
        }
        out.directions.push_back(d);
    }
    return out;
}

std::vector<WindowMoved> hand_off_to_final(const RunResult &result, std::string &not_measured)
{
    std::vector<WindowMoved> out;
    for (const ResultWindow &w : result.windows)
        out.push_back({w.window, std::nullopt});
    if (result.trajectory.empty())
    {
        not_measured = "no final trajectory in the result";
        return out;
    }
    std::vector<WindowNodes> nodes;
    try
    {
        nodes = match_windows_to_nodes(result.windows, result.trajectory);
    }
    catch (const std::exception &e)
    {
        not_measured = std::string("the windows do not match the final trajectory's nodes: ") + e.what();
        return out;
    }
    int measured = 0;
    for (size_t k = 0; k < result.windows.size() && k < nodes.size(); k++)
    {
        const ResultWindow &w = result.windows[k];
        if (w.text("handoff") != "done")
            continue;
        const auto x = w.value("handed_last_x_m"), y = w.value("handed_last_y_m"), z = w.value("handed_last_z_m");
        if (!x || !y || !z)
            continue;
        out[k].distance_m = (Eigen::Vector3d(*x, *y, *z) - result.trajectory[nodes[k].last].pose.translation()).norm();
        measured++;
    }
    if (measured == 0)
        not_measured = "no window has a handed-on last node (handed_last_*_m with handoff done)";
    return out;
}

PlaceMoved place_moved(const LaterStages &later, const ReportPlace &place)
{
    std::map<int, double> d;
    for (const WindowMoved &m : later.moved)
        if (m.distance_m)
            d[m.window] = *m.distance_m;
    PlaceMoved out;
    const auto at = [&](int w) -> std::optional<double>
    {
        const auto it = d.find(w);
        return it == d.end() ? std::nullopt : std::optional<double>(it->second);
    };
    out.before_m = at(place.first_window - 1);
    out.after_m = at(place.last_window + 1);
    for (int w = place.first_window; w <= place.last_window + 1; w++)
    {
        const auto a = at(w - 1), b = at(w);
        if (a && b && (!out.largest_step_m || std::abs(*b - *a) > *out.largest_step_m))
        {
            out.largest_step_m = std::abs(*b - *a);
            out.step_window = w;
        }
        if (w <= place.last_window && b && (!out.peak_m || *b > *out.peak_m))
        {
            out.peak_m = *b;
            out.peak_window = w;
        }
    }
    return out;
}

std::vector<WindowStep> moved_steps(const LaterStages &later)
{
    std::vector<WindowStep> out;
    for (size_t k = 1; k < later.moved.size(); k++)
    {
        const WindowMoved &a = later.moved[k - 1], &b = later.moved[k];
        if (a.distance_m && b.distance_m && b.window == a.window + 1)
            out.push_back({b.window, std::abs(*b.distance_m - *a.distance_m)});
    }
    std::stable_sort(out.begin(), out.end(), [](const WindowStep &a, const WindowStep &b) { return a.step_m > b.step_m; });
    return out;
}

namespace
{
    LoopEdgeApplied applied_edge(int segment_i, int segment_j, bool cross_floor, int segment_windows, int n_windows)
    {
        const int n = std::max(1, segment_windows);
        const auto last_of = [&](int segment) { return std::min(n_windows, segment * n + n); };
        return {segment_i, segment_j, cross_floor, segment_i * n + 1, last_of(segment_i), segment_j * n + 1, last_of(segment_j)};
    }

    // the log's line of the level by gravity; a fine-time step that can't run puts the poses from before it back
    bool levelled_in_log(const std::vector<std::string> &log_lines)
    {
        const auto says = [&](const char *text)
        { return std::any_of(log_lines.begin(), log_lines.end(), [&](const std::string &line) { return line.find(text) != std::string::npos; }); };
        return says("loop closure level: the walk's largest lean") && !says("loop closure: the fine-time step can't run");
    }
}

void loop_edges_from_summary(const LoopClosureSummary &summary, int segment_windows, int n_windows, LaterStages &out)
{
    out.loop_from_results = true;
    out.loop_outcome = !summary.started() ? "not run" : summary.applied() ? "applied" : "not applied";
    out.held_level = summary.held_level;
    out.applied.clear();
    for (const LoopClosureLink &e : summary.edges)
        out.applied.push_back(applied_edge(e.segment_i, e.segment_j, e.cross_floor, segment_windows, n_windows));
    out.edges_consistent = true;
}

void loop_edges_from_log(const std::vector<std::string> &log_lines, int segment_windows, int n_windows, LaterStages &out)
{
    using Key = std::tuple<int, int, bool>;
    std::vector<Key> accepted;
    std::set<Key> removed;
    bool started = false, not_applied = false;
    // An accepted registration is not always an edge: on the same floor revisit_slots keeps some of a segment's accepted
    // tries and logs each kept one ("loop edge i -> j kept"); a cross-floor try is an edge once ACCEPTED unless its shared
    // region lies outside or its information is unusable. The drop lines after them are subtracted.
    const std::regex kept(R"(loop edge (\d+) -> (\d+) kept)");
    // or a height drift edge: refused as a cross-floor try, then an edge after all
    const std::regex candidate(R"((?:cross-floor loop candidate segments|height drift edge) (\d+) -> (\d+) (?:.*ACCEPTED|\(overlap .*move ))");
    const std::regex cross_unused(R"(cross-floor edge (\d+) -> (\d+)(: registration information unusable, edge not used| not used: shared region outside))");
    const std::regex dropped(R"((cross-floor )?loop segments (\d+) -> (\d+) dropped)");
    const std::regex match_drop(R"(loop closure match check drops (\d+)(->|=>)(\d+))");
    const std::regex time_support(R"(time-support limit: loop edge (\d+)(->|=>)(\d+) not used)");
    const std::regex blind(R"((cross-floor )?loop edge (\d+) -> (\d+) not used: blind stretch)");
    const std::regex count(R"(loop closure: (\d+) loop\(s\) accepted)");
    std::smatch m;
    for (const std::string &line : log_lines)
    {
        if (line.find("loop closure START") != std::string::npos)
            started = true;
        const auto add = [&](const Key &k)
        {
            if (std::find(accepted.begin(), accepted.end(), k) == accepted.end())
                accepted.push_back(k);
        };
        if (line.find("cross-floor") == std::string::npos && std::regex_search(line, m, kept))
            add({std::stoi(m[1]), std::stoi(m[2]), false});
        else if (std::regex_search(line, m, candidate))
            add({std::stoi(m[1]), std::stoi(m[2]), true});
        else if (std::regex_search(line, m, cross_unused))
        {
            // the try is not an edge; a later accepted candidate of the same pair would be listed again
            const Key k{std::stoi(m[1]), std::stoi(m[2]), true};
            accepted.erase(std::remove(accepted.begin(), accepted.end(), k), accepted.end());
        }
        else if (std::regex_search(line, m, dropped) || std::regex_search(line, m, blind))
            removed.insert({std::stoi(m[2]), std::stoi(m[3]), m[1].matched});
        else if (std::regex_search(line, m, match_drop) || std::regex_search(line, m, time_support))
            removed.insert({std::stoi(m[1]), std::stoi(m[3]), m[2] == "=>"});
        else if (std::regex_search(line, m, count))
            out.logged_count = std::stoi(m[1]);
        if (line.find("loop closure: no loops") != std::string::npos || line.find("loop closure not applied") != std::string::npos ||
            line.find("loop closure not run") != std::string::npos)
            not_applied = true;
        const auto p = line.find("passage fit summary: ");
        if (p != std::string::npos)
            out.passage_summary = line.substr(p + 21);
    }
    out.held_level = levelled_in_log(log_lines);
    out.loop_outcome = !started ? "not run" : (not_applied || !out.logged_count) ? "not applied" : "applied";
    if (out.loop_outcome == "applied")
        for (const Key &k : accepted)
        {
            const auto &[i, j, cross_floor] = k;
            if (!removed.count(k))
                out.applied.push_back(applied_edge(i, j, cross_floor, segment_windows, n_windows));
        }
    out.edges_consistent = out.logged_count && int(out.applied.size()) == *out.logged_count;
}

LaterStages later_stages(const RunResult &result)
{
    LaterStages out;
    out.moved = hand_off_to_final(result, out.moved_not_measured);
    if (result.log_given)
    {
        out.log_read = true;
        loop_edges_from_log(result.log_lines, result.settings.loop_closure_segment_windows, int(result.windows.size()), out);
    }
    if (result.loop_closure)
        loop_edges_from_summary(*result.loop_closure, result.settings.loop_closure_segment_windows, int(result.windows.size()), out);
    return out;
}

std::vector<LoopEdgeApplied> edges_at(const LaterStages &later, const ReportPlace &place)
{
    std::vector<LoopEdgeApplied> out;
    const auto overlaps = [&](int a, int b) { return a <= place.last_window && b >= place.first_window; };
    for (const LoopEdgeApplied &e : later.applied)
        if (overlaps(e.first_i, e.last_i) || overlaps(e.first_j, e.last_j))
            out.push_back(e);
    return out;
}
