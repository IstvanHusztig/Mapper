#pragma once

// Steps 2 and 3 of close_loops: which earlier segments each segment is registered against, which registrations are
// accepted, and the loop edges made from them (application layer). The pose graph over the edges is loop_closure.cpp's.

#include "loop_closure.h"
#include "loop_height_drift.h"

#include <map>
#include <tuple>
#include <utility>
#include <vector>

// each loop edge's registration, by (i, j, cross_floor)
using LoopEdgeTries = std::map<std::tuple<int, int, bool>, const LoopClosureTry *>;

class LoopEdgeSearch
{
public:
    // report: its weak runs are read, its blind stretches, protected ranges and edges not used are written
    LoopEdgeSearch(const std::vector<LoopClosureSegment> &segments, LoopClosureRegistrations &registrations, const OdometryConfig &params,
                   Logger &logger, LoopClosureReport &report);

    // loop_closure_skip_blind_edges: lists the walk's blind stretches and the portions to be fitted from the windows as they
    // come; from then on an accepted edge whose segments touch a weak run or a blind stretch inside such a portion is no loop
    // edge (logged and listed)
    void protect_portions(const std::vector<Window> &windows);

    // every segment against the earlier ones that qualify, then the height drift edges
    void run();

    const std::vector<LoopClosureEdge> &edges() const { return edges_; }
    const LoopEdgeTries &tries() const { return tries_; }

private:
    void search_same_floor(int j);
    void search_cross_floor(int j);
    const LoopClosureTry *accepted_try(int i, int j, bool cross_floor);
    std::optional<LoopClosureEdge> cross_floor_edge(const LoopClosureTry &t);
    bool outside_named_place(const LoopClosureTry &t) const;
    bool use_edge(const LoopClosureEdge &e);
    void add_height_drift_edges();
    std::size_t tries_of(std::size_t candidates) const;

    const std::vector<LoopClosureSegment> &segments_;
    LoopClosureRegistrations &registrations_;
    const OdometryConfig &params_;
    Logger &logger_;
    LoopClosureReport &report_;
    LoopHeightDriftRule drift_rule_;
    std::vector<LoopHeightDriftCandidate> drift_candidates_; // loop_closure_height_drift_max_m
    std::vector<RevisitSegment> revisit_segments_;
    std::vector<std::pair<int, int>> protected_windows_;
    double near_x_ = 0.0, near_y_ = 0.0, near_r_ = -1.0; // loop_closure_cross_floor_only_near, r < 0: off
    int cross_floor_tries_ = 0, cross_floor_accepted_ = 0;
    std::vector<LoopClosureEdge> edges_;
    LoopEdgeTries tries_;
};
