#include "loop_edge_search.h"

#include "passage_stations.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <sstream>
#include <string>

namespace
{
    // the path walked between two segments and their horizontal centre distance, for the candidate log line
    std::string path_note(const LoopClosureSegment &earlier, const LoopClosureSegment &later)
    {
        const double walked = later.path_begin - earlier.path_end;
        const double distance = (later.center - earlier.center).head<2>().norm();
        std::ostringstream s;
        s << std::fixed << std::setprecision(1) << ", path " << walked << " m, distance " << distance << " m, ratio " << std::setprecision(2)
          << (walked > 0.0 ? distance / walked : 0.0);
        return s.str();
    }

    void log_cross_floor_move(const LoopClosureEdge &e, const Eigen::Vector3d &centre, Logger &logger)
    {
        const Eigen::Vector3d move = e.correction * centre - centre;
        log_info(logger) << "  cross-floor edge " << e.i << " -> " << e.j << ": shared region centre " << std::fixed << std::setprecision(2)
                         << centre.x() << " " << centre.y() << " " << centre.z() << ", its move " << move.x() << " " << move.y() << " " << move.z()
                         << " m";
    }

    // the sigmas of a cross-floor edge at the shared region; a direction it does not hold is "free"
    void log_cross_floor_sigmas(const LoopClosureEdge &e, const Eigen::Matrix<double, 6, 1> &s, Logger &logger)
    {
        auto line = log_info(logger);
        const auto put = [&](double v, double scale, double free_above)
        {
            if (v > free_above)
                line << " free";
            else
                line << " " << v * scale;
        };
        line << "  cross-floor edge " << e.i << " -> " << e.j << ": information sigmas at the shared region, move x y z [cm]" << std::fixed
             << std::setprecision(1);
        for (int k = 0; k < 3; k++)
            put(s(k), 100.0, 10.0);
        line << ", rotation roll pitch yaw [deg]";
        for (int k = 3; k < 6; k++)
            put(s(k), 1.0, 90.0);
    }

    // an accepted registration as a loop edge, weighted by what the registration determines; without usable information
    // (e.information false) a same-floor edge keeps the fixed sigmas loop_closure_edge_sigma_m / _deg
    LoopClosureEdge edge_from(const LoopClosureTry &t, const std::vector<LoopClosureSegment> &segments, const OdometryConfig &params)
    {
        LoopClosureEdge e;
        e.i = t.i;
        e.j = t.j;
        e.correction = t.correction;
        e.fitness = t.overlap_after;
        e.cross_floor = t.cross_floor;
        e.shift_m = t.shift_m;
        e.angle_deg = t.angle_deg;
        // a cross-floor edge carries no height: a shaft fixes neither its height nor the turn about its axis
        e.omega = loop_edge_information(segments[e.i].pose, segments[e.j].pose, e.correction, t.information, e.cross_floor,
                                        params.loop_closure_edge_sigma_m, e.information);
        return e;
    }
} // namespace

LoopEdgeSearch::LoopEdgeSearch(const std::vector<LoopClosureSegment> &segments, LoopClosureRegistrations &registrations, const OdometryConfig &params,
                               Logger &logger, LoopClosureReport &report)
    : segments_(segments), registrations_(registrations), params_(params), logger_(logger), report_(report),
      drift_rule_(loop_height_drift_rule(params))
{
    std::sscanf(params.loop_closure_cross_floor_only_near.c_str(), "%lf %lf %lf", &near_x_, &near_y_, &near_r_);
    for (const auto &s : segments)
        revisit_segments_.push_back({s.center, s.path_begin, s.path_end});
}

void LoopEdgeSearch::protect_portions(const std::vector<Window> &windows)
{
    {
        auto line = log_info(logger_);
        line << "loop closure: blind stretches of the passage stage (windows):";
        for (const PassageStretch &s : passage_blind_stretches(windows, PassageRule{}))
        {
            report_.blind_stretches.emplace_back(s.first, s.last);
            line << " " << s.first << "-" << s.last;
        }
        if (report_.blind_stretches.empty())
            line << " none";
    }
    report_.protected_ranges = passage_protected_ranges(windows, passage_portion_rule(params_.passage_fit_margin_s));
    auto line = log_info(logger_);
    line << "loop closure: protected ranges (portions to be fitted, windows):";
    for (const PassageProtectedRange &p : *report_.protected_ranges)
    {
        protected_windows_.emplace_back(p.first_window, p.last_window);
        line << " " << p.first_window << "-" << p.last_window << " (portion " << p.portion << ", " << std::fixed << std::setprecision(1) << p.t0 << "-"
             << p.t1 << " s)";
    }
    if (report_.protected_ranges->empty())
        line << " none: every accepted edge is used";
}

void LoopEdgeSearch::run()
{
    int group_end = 0;
    for (int j = 0; j < static_cast<int>(segments_.size()); j++)
    {
        if (j == group_end)
            group_end = prepare_group(j);
        search_same_floor(j);
        if (use_cross_floor())
            search_cross_floor(j);
    }
    add_height_drift_edges();
    if (use_cross_floor())
        log_info(logger_) << "loop closure: " << cross_floor_accepted_ << " of " << cross_floor_tries_ << " cross-floor registrations accepted";
}

bool LoopEdgeSearch::use_cross_floor() const
{
    return params_.loop_closure_cross_floor_max_vertical_m > params_.loop_closure_max_vertical_offset_m;
}

int LoopEdgeSearch::prepare_group(int j)
{
    // enough registrations for the cores of a PC; a pause waits for the group being computed, so it is no larger
    constexpr std::size_t group_pairs = 32;
    std::vector<LoopPair> group;
    for (; j < static_cast<int>(segments_.size()) && group.size() < group_pairs; j++)
    {
        const std::vector<LoopPair> pairs = pairs_of(j);
        group.insert(group.end(), pairs.begin(), pairs.end());
    }
    registrations_.prepare(group);
    return j;
}

std::vector<LoopPair> LoopEdgeSearch::pairs_of(int j) const
{
    std::vector<LoopPair> pairs;
    for (const RevisitTry &c : same_floor_candidates(j))
        pairs.push_back({c.i, j, false});
    for (const int i : cross_floor_candidates(j))
        pairs.push_back({i, j, true});
    return pairs;
}

std::vector<RevisitTry> LoopEdgeSearch::same_floor_candidates(int j) const
{
    std::vector<RevisitTry> candidates = revisit_tries(revisit_segments_, j, params_);
    candidates.resize(tries_of(candidates.size()));
    return candidates;
}

std::vector<int> LoopEdgeSearch::cross_floor_candidates(int j) const
{
    std::vector<int> candidates = cross_floor_revisits(segments_, j, params_); // empty when cross-floor loops are off
    candidates.resize(tries_of(candidates.size()));
    return candidates;
}

// the first loop_closure_candidates of the candidates are tried, at least one
std::size_t LoopEdgeSearch::tries_of(std::size_t candidates) const
{
    return std::min(candidates, static_cast<std::size_t>(std::max(1, params_.loop_closure_candidates)));
}

// the same floor: every try of revisit_tries is registered, the edges are chosen afterwards (revisit_slots)
void LoopEdgeSearch::search_same_floor(int j)
{
    std::vector<AcceptedRevisit> accepted;
    for (const RevisitTry &c : same_floor_candidates(j))
        if (const LoopClosureTry *t = accepted_try(c.i, j, false))
            accepted.push_back({edge_from(*t, segments_, params_), c.near, c.far});
    for (const LoopClosureEdge &e : revisit_slots(accepted, params_.loop_closure_edges_per_segment))
        if (use_edge(e))
        {
            log_info(logger_) << "  loop edge " << e.i << " -> " << j << " kept (overlap " << std::fixed << std::setprecision(2) << e.fitness << ")";
            edges_.push_back(e);
        }
}

// cross-floor loops: the floors above and below, nearest first, the next one tried when a registration is rejected or its
// edge can't be used, as one more edge. An accepted one ends the search, used or not, as with the setting
// loop_closure_skip_blind_edges off
void LoopEdgeSearch::search_cross_floor(int j)
{
    for (const int i : cross_floor_candidates(j))
    {
        const LoopClosureTry *t = accepted_try(i, j, true);
        const std::optional<LoopClosureEdge> e = t ? cross_floor_edge(*t) : std::nullopt;
        if (!e)
            continue;
        if (use_edge(*e))
            edges_.push_back(*e);
        cross_floor_accepted_++;
        return;
    }
}

// the registration of segment j against i if it is accepted, else nullptr; each one registered is logged
const LoopClosureTry *LoopEdgeSearch::accepted_try(int i, int j, bool cross_floor)
{
    const LoopClosureTry *t = registrations_.registration(i, j, cross_floor);
    if (!t || !t->registered)
        return nullptr;
    const bool named = registrations_.rejected(i, j, cross_floor);
    const bool accepted = !named && loop_try_accepted(*t, params_);
    if (cross_floor)
        cross_floor_tries_++;
    log_info(logger_) << (cross_floor ? "cross-floor " : "") << "loop candidate segments " << i << " -> " << j << " (t " << std::fixed
                      << std::setprecision(1) << segments_[i].t_begin - segments_[0].t_begin << " s / "
                      << segments_[j].t_begin - segments_[0].t_begin << " s): overlap " << std::setprecision(2) << t->overlap_before << " -> "
                      << t->overlap_after << ", correction " << t->shift_m << " m " << std::setprecision(1) << t->angle_deg << " deg"
                      << (cross_floor ? ", information ratio " + std::to_string(t->information_ratio) : path_note(segments_[i], segments_[j]))
                      << (accepted ? " ACCEPTED" : named ? " rejected (named for rejection)" : " rejected");
    // a cross-floor registration neither accepted nor named for rejection may agree with others on a height drift
    if (!accepted && !named && loop_height_drift_candidate(*t, segments_[t->j].path_begin - segments_[t->i].path_end, params_, drift_rule_))
        drift_candidates_.push_back(make_loop_height_drift_candidate(*t));
    if (!accepted)
        return nullptr;
    tries_[std::make_tuple(i, j, cross_floor)] = t;
    return t;
}

bool LoopEdgeSearch::outside_named_place(const LoopClosureTry &t) const
{
    return near_r_ >= 0.0 && std::hypot(t.centre.x() - near_x_, t.centre.y() - near_y_) > near_r_;
}

// the edge of an accepted cross-floor registration; none (logged) when its shared region lies outside the place named by
// loop_closure_cross_floor_only_near or its information is unusable
std::optional<LoopClosureEdge> LoopEdgeSearch::cross_floor_edge(const LoopClosureTry &t)
{
    if (outside_named_place(t))
    {
        log_info(logger_) << "  cross-floor edge " << t.i << " -> " << t.j << " not used: shared region outside "
                          << params_.loop_closure_cross_floor_only_near;
        return std::nullopt;
    }
    const LoopClosureEdge e = edge_from(t, segments_, params_);
    log_cross_floor_move(e, t.centre, logger_);
    if (!e.information)
    {
        log_info(logger_) << "  cross-floor edge " << e.i << " -> " << e.j << ": registration information unusable, edge not used";
        return std::nullopt;
    }
    log_cross_floor_sigmas(e, loop_edge_region_sigmas(segments_[e.i].pose, segments_[e.j].pose, e, t.centre), logger_);
    return e;
}

// whether an accepted edge becomes a loop edge: not when it touches a blind stretch inside a portion to be fitted
bool LoopEdgeSearch::use_edge(const LoopClosureEdge &e)
{
    if (!params_.loop_closure_skip_blind_edges)
        return true;
    const std::optional<LoopBlindTouch> touch = loop_blind_touch(e, segments_, report_.odometry_runs, report_.blind_stretches, protected_windows_);
    if (!touch)
        return true;
    auto line = log_info(logger_);
    line << "  " << (e.cross_floor ? "cross-floor " : "") << "loop edge " << e.i << " -> " << e.j << " not used: blind stretch (segment "
         << touch->segment << ", windows " << touch->first_window << "-" << touch->last_window << " of the " << loop_blind_kind_name(touch->kind) << " ";
    if (touch->kind == LoopBlindKind::WeakRun)
    {
        const LoopOdometryRun &run = report_.odometry_runs[touch->index];
        line << run.first_window << "-" << run.last_window << ", " << std::fixed << std::setprecision(1) << run.duration_s << " s)";
    }
    else
        line << report_.blind_stretches[touch->index].first << "-" << report_.blind_stretches[touch->index].second << ")";
    const PassageProtectedRange &range = (*report_.protected_ranges)[touch->protected_range];
    line << " in the protected range " << range.first_window << "-" << range.last_window << " (portion " << range.portion << ")";
    report_.not_used_blind.push_back({e, *touch});
    return false;
}

// loop_closure_height_drift_max_m (loop_height_drift.h): the refused cross-floor registrations that agree become edges
void LoopEdgeSearch::add_height_drift_edges()
{
    if (!(drift_rule_.max_m > 0.0) || !params_.loop_closure_cross_floor_only_near.empty()) // cross-floor edges of one place only
        return;
    const std::vector<LoopHeightDriftCandidate> agreeing = agreeing_height_drifts(drift_candidates_, drift_rule_);
    log_info(logger_) << "loop closure height drift: " << drift_candidates_.size() << " refused cross-floor registration(s) within the limits, "
                      << agreeing.size() << " later segment(s) where they agree on the move";
    for (const LoopHeightDriftCandidate &c : agreeing)
    {
        const std::optional<LoopClosureEdge> e = loop_height_drift_edge(c, segments_, params_);
        const bool has_edge = std::any_of(edges_.begin(), edges_.end(), [&](const LoopClosureEdge &l) { return l.cross_floor && l.j == c.registration->j; });
        if (!e || has_edge || !use_edge(*e)) // one cross-floor edge per segment, as in the search
            continue;
        log_info(logger_) << "  height drift edge " << e->i << " -> " << e->j << " (overlap " << std::fixed << std::setprecision(2)
                          << c.registration->overlap_before << " -> " << e->fitness << "), move " << c.move.x() << " " << c.move.y() << " " << c.move.z()
                          << " m";
        tries_[std::make_tuple(e->i, e->j, true)] = c.registration;
        edges_.push_back(*e);
    }
}
