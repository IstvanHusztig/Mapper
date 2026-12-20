#pragma once

// Passes of one place that the walk's drift lifted apart (loop_closure_height_drift_max_m, change loop-height-drift). Two passes of one
// place that lie further apart in height than loop_closure_max_vertical_offset_m are tried as two floors, where a
// correction above 1 m is refused and the height is left out of the edge. When many such refused registrations ask for
// the same move, the passes are one place and the walk drifted: they become loop edges that hold the height too.

#include "loop_closure.h"

#include <vector>

// The rule's constants: set on one recording (forest, 2026-12-20), not validated on a second one.
struct LoopHeightDriftRule
{
    double max_m = 0.0;              // loop_closure_height_drift_max_m: the largest correction; 0: off
    double max_share_of_path = 0.01; // ... and at most this share of the path walked between the passes (two floors of a
                                     // building are further apart than that: a storey after a short way)
    double min_overlap_gain = 0.2;   // the registration brings the scans together
    double agree_m = 0.3;            // registrations asking for the same move
    int min_segments = 5;            // ... from at least this many later segments
};
LoopHeightDriftRule loop_height_drift_rule(const OdometryConfig &params);

struct LoopHeightDriftCandidate
{
    const LoopClosureTry *registration = nullptr;
    Eigen::Vector3d move = Eigen::Vector3d::Zero(); // of the registered points' centre, world frame
};

// whether a cross-floor registration the acceptance rule refused may be a drifted revisit: registered, above the 1 m the
// acceptance rule takes, within the rule's limits, with the overlap and the angle a cross-floor edge needs
bool loop_height_drift_candidate(const LoopClosureTry &t, double path_m, const OdometryConfig &params, const LoopHeightDriftRule &rule);
LoopHeightDriftCandidate make_loop_height_drift_candidate(const LoopClosureTry &t);

// The candidates that agree: around the one with the most later segments within agree_m, then again among the rest, while
// a group has min_segments of them. One per later segment, the one with the highest overlap of the largest group that has
// the segment; in the order of the segments.
std::vector<LoopHeightDriftCandidate> agreeing_height_drifts(std::vector<LoopHeightDriftCandidate> candidates, const LoopHeightDriftRule &rule);

// the loop edge of a drifted revisit, the height held; nothing where the registration's information is unusable
std::optional<LoopClosureEdge> loop_height_drift_edge(const LoopHeightDriftCandidate &c, const std::vector<LoopClosureSegment> &segments,
                                                      const OdometryConfig &params);
