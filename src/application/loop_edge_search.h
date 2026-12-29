#pragma once

// Steps 2 and 3 of close_loops: which earlier segments each segment is registered against, which registrations are
// accepted, and the loop edges made from them (application layer). The pose graph over the edges is loop_closure.cpp's.

#include "loop_closure.h"
#include "loop_edge_reading.h"
#include "loop_height_drift.h"

#include <utility>
#include <vector>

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
    // segment j's pairs, in the order the search asks for them: same floor (all of them), then cross-floor (it stops at the
    // first one used, the further ones may not be asked for)
    std::vector<LoopPair> pairs_of(int j) const;
    // hands the pairs of the segments from j on to the registrations, whole segments until the group is full; returns the
    // first segment after the group
    int prepare_group(int j);
    bool use_cross_floor() const;
    // the candidates tried for segment j, both by the search and by pairs_of
    std::vector<RevisitTry> same_floor_candidates(int j) const;
    std::vector<int> cross_floor_candidates(int j) const;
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
