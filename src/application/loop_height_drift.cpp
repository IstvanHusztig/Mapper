#include "loop_height_drift.h"

#include <algorithm>
#include <map>
#include <set>

LoopHeightDriftRule loop_height_drift_rule(const OdometryConfig &params)
{
    LoopHeightDriftRule rule;
    rule.max_m = params.loop_closure_height_drift_max_m;
    return rule;
}

bool loop_height_drift_candidate(const LoopClosureTry &t, double path_m, const OdometryConfig &params, const LoopHeightDriftRule &rule)
{
    if (!(rule.max_m > 0.0) || !t.registered || !t.cross_floor)
        return false;
    const bool size = t.shift_m > loop_cross_floor_max_shift_m && t.shift_m <= std::min(rule.max_m, rule.max_share_of_path * path_m);
    return size && t.overlap_after >= params.loop_closure_cross_floor_min_fitness && t.overlap_after - t.overlap_before >= rule.min_overlap_gain &&
           t.angle_deg <= params.loop_closure_cross_floor_max_angle_deg;
}

LoopHeightDriftCandidate make_loop_height_drift_candidate(const LoopClosureTry &t)
{
    return {&t, t.correction * t.centre - t.centre};
}

namespace
{
    std::size_t later_segments_near(const std::vector<LoopHeightDriftCandidate> &candidates, const Eigen::Vector3d &move, double agree_m)
    {
        std::set<int> segments;
        for (const LoopHeightDriftCandidate &c : candidates)
            if ((c.move - move).norm() <= agree_m)
                segments.insert(c.registration->j);
        return segments.size();
    }
}

std::vector<LoopHeightDriftCandidate> agreeing_height_drifts(std::vector<LoopHeightDriftCandidate> candidates, const LoopHeightDriftRule &rule)
{
    std::map<int, LoopHeightDriftCandidate> chosen; // per later segment; a smaller group never replaces a larger one's
    while (!candidates.empty())
    {
        std::size_t most = 0;
        Eigen::Vector3d move = Eigen::Vector3d::Zero();
        for (const LoopHeightDriftCandidate &c : candidates)
            if (const std::size_t n = later_segments_near(candidates, c.move, rule.agree_m); n > most)
            {
                most = n;
                move = c.move;
            }
        if (most < static_cast<std::size_t>(rule.min_segments))
            break;
        const auto rest = std::stable_partition(candidates.begin(), candidates.end(),
                                                [&](const LoopHeightDriftCandidate &c) { return (c.move - move).norm() <= rule.agree_m; });
        std::map<int, LoopHeightDriftCandidate> group;
        for (auto it = candidates.begin(); it != rest; ++it)
        {
            const auto [at, added] = group.try_emplace(it->registration->j, *it);
            if (!added && it->registration->overlap_after > at->second.registration->overlap_after)
                at->second = *it;
        }
        chosen.merge(group); // keeps the segments already chosen
        candidates.erase(candidates.begin(), rest);
    }
    std::vector<LoopHeightDriftCandidate> out;
    for (const auto &[segment, c] : chosen)
        out.push_back(c);
    return out;
}

std::optional<LoopClosureEdge> loop_height_drift_edge(const LoopHeightDriftCandidate &c, const std::vector<LoopClosureSegment> &segments,
                                                      const OdometryConfig &params)
{
    const LoopClosureTry &t = *c.registration;
    LoopClosureEdge e;
    e.i = t.i;
    e.j = t.j;
    e.correction = t.correction;
    e.fitness = t.overlap_after;
    e.cross_floor = true;
    e.shift_m = t.shift_m;
    e.angle_deg = t.angle_deg;
    e.omega = loop_edge_information(segments[t.i].pose, segments[t.j].pose, e.correction, t.information, false, params.loop_closure_edge_sigma_m,
                                    e.information);
    return e.information ? std::optional<LoopClosureEdge>(e) : std::nullopt;
}
