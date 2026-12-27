#pragma once

// Loop edges read at the times of their information (application layer): where a registration's information lies in time,
// and how far the corrected walk is from the edge there. One reading for the time-support limit (loop_closure_time_support_limit),
// the report's readings and the fine-time step (its rule 7); the arithmetic of one edge is loop_edge_time_support.

#include "loop_closure.h"

#include <map>
#include <string>
#include <tuple>
#include <vector>

// each loop edge's registration, by (i, j, cross_floor)
using LoopEdgeTries = std::map<std::tuple<int, int, bool>, const LoopClosureTry *>;
// the registration of an edge; nullptr when it has none
const LoopClosureTry *loop_edge_try(const LoopEdgeTries &tries, const LoopClosureEdge &e);

// "i->j", "i=>j" across floors, with `space` on either side of the arrow. The report reads these names back from the log
// (loop_edges_from_log), without spaces
std::string loop_edge_name(const LoopClosureEdge &e, const char *space = "");

// every window's node poses
using WindowPoses = std::vector<std::vector<Eigen::Affine3d>>;
WindowPoses window_poses(const std::vector<Window> &windows);
// every window has nodes, and one time for each
bool windows_have_node_times(const std::vector<Window> &windows);

// a window's start (its first node's time), end (the next window's start; the last window: its last node's time), middle
// time, and middle node (its first node at or after the middle time; its last node if none)
struct LoopWindowTimes
{
    std::vector<double> start, end, middle;
    std::vector<std::size_t> middle_node;
};
LoopWindowTimes loop_window_times(const std::vector<Window> &windows); // windows_have_node_times

class LoopEdgeReader
{
public:
    // before / after: the poses before and after the node correction; of the windows (windows_have_node_times) only the
    // times are read. All of them are kept by reference.
    LoopEdgeReader(const std::vector<Window> &windows, const std::vector<LoopClosureSegment> &segments, const WindowPoses &before,
                   const WindowPoses &after);

    const LoopWindowTimes &times() const { return times_; }

    // a run's axis turned by the rotation of the correction (pose after times the inverse of the pose before) at the first
    // node at or after the run's middle time (the last node if none)
    Eigen::Vector3d turned_axis(const LoopOdometryRun &run) const;

    // the edge along `axis` (the run's axis in the odometry's frame, and turned); t: its registration, without per-window
    // information (or nullptr) only the first pose's residual is read. placed: node positions to read instead of `after`'s
    LoopEdgeTimeSupport read(const LoopClosureEdge &e, const LoopClosureTry *t, const Eigen::Vector3d &axis_odometry, const Eigen::Vector3d &axis,
                             const std::vector<std::vector<Eigen::Vector3d>> *placed = nullptr) const;

    // whether the registration carries its information per window of the edge's source segment
    bool has_window_information(const LoopClosureEdge &e, const LoopClosureTry *t) const;

private:
    const std::vector<Window> &windows_;
    const std::vector<LoopClosureSegment> &segments_;
    const WindowPoses &before_, &after_;
    LoopWindowTimes times_;
};

// the kept edges read along each weak run's axis (RULE.md section 7, the source side), edges in kept order, runs in order;
// nothing without a run or with a window without node times
std::vector<LoopEdgeTimeSupportReading> edge_time_support_readings(const WindowPoses &before, const WindowPoses &after, const std::vector<Window> &windows,
                                                                   const std::vector<LoopClosureSegment> &segments, const std::vector<LoopClosureEdge> &loops,
                                                                   const LoopEdgeTries &edge_tries, const std::vector<LoopOdometryRun> &runs);
