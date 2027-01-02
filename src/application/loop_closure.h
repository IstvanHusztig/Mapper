#pragma once

#include <functional>
#include <Eigen/Dense>
#include <limits>
#include <optional>
#include <string>
#include <utility>
#include <vector>
#include "input_ports.h"
#include "loop_closure_summary.h"
#include "loop_fine_time.h"
#include "loop_level.h"
#include "odometry_config.h"
#include "passage_portions.h"
#include "run_reporting.h"
#include "window.h"

// Automatic loop closure on the finished odometry (before the consistency pass and the export):
//  1. the windows are grouped into segments of loop_closure_segment_windows windows,
//  2. revisits are segment pairs with a long path walked between them but close in space,
//  3. each revisit is registered against the map around the earlier visit (coarse voxel search,
//     then point-to-distribution refinement) and accepted only if the overlap is high,
//  4. a pose graph over the segment poses (odometry edges + accepted loop edges) is optimized,
//  5. the correction is interpolated onto every trajectory node of every window.
// Returns the number of accepted loop edges.
// The registrations (step 3, the only step that reads points) are made by a LoopClosureRegistrations source; everything
// else is close_loops, which the run and the loop closure replay (loop_closure_replay.h) share. With a capture sink the
// run hands it what close_loops worked from (loop_closure_capture.h); the results are the same with and without it.
// With `report` the run's LoopClosureReport is handed back (the pipeline hands its protected ranges to the passage stage,
// change blind-edges-in-fitted-portions D3). With `parallel` the registrations the search will ask for are computed ahead,
// several at a time (LoopClosureRegistrations::prepare); the result is the one without it, bit for bit. checkpoint is called
// before each segment's points and before each group of registrations (without `parallel`: before each registration), on
// the calling thread: a pause waits in it, a cancelled run throws from it. One log line gives the time of the parts.
class LoopClosureCaptureSink;
class ParallelExecutor;
struct LoopClosureReport;
int run_loop_closure(std::vector<Window> &windows, const OdometryConfig &params, PointStore &point_store, Logger &logger,
                     LoopClosureCaptureSink *capture = nullptr, LoopClosureReport *report = nullptr, const std::function<void()> &checkpoint = {},
                     ParallelExecutor *parallel = nullptr);

// Step 1 without the points: the windows grouped into segments of loop_closure_segment_windows windows (the last one may be
// shorter), with the path walked (path_at_windows) and times
struct LoopClosureSegment
{
    int first_window = 0;
    int last_window = 0;                                  // inclusive
    Eigen::Affine3d pose = Eigen::Affine3d::Identity();   // world pose of the first node
    Eigen::Vector3d center = Eigen::Vector3d::Zero();     // mean node position
    double path_begin = 0.0;                              // path walked up to the first window's first node [m]
    double path_end = 0.0;                                // ... up to the next segment's first node
    double t_begin = 0.0;
    double t_end = 0.0;
};
std::vector<LoopClosureSegment> loop_closure_segments(const std::vector<Window> &windows, const OdometryConfig &params);

// One registration of step 3: segment j registered against segment i with its neighbours (cross_floor: only the
// footprint both share). registered is false when either side had fewer than 500 points (nothing else is set then).
struct LoopClosureTry
{
    int i = 0;
    int j = 0;
    bool cross_floor = false;
    bool registered = false;
    double overlap_before = 0.0; // share of the source points in occupied 0.2 m target voxels, before / after
    double overlap_after = 0.0;
    Eigen::Affine3d correction = Eigen::Affine3d::Identity();            // world transform moving segment j onto i
    Eigen::Matrix<double, 6, 6> information = Eigen::Matrix<double, 6, 6>::Zero(); // the refinement's normal matrix
    double shift_m = 0.0;   // the move of the registered points' centre
    double angle_deg = 0.0; // the correction's rotation angle
    double information_ratio = 1.0; // cross-floor tries: information_ratio of the target; 1 for same-floor tries (not computed)
    Eigen::Vector3d centre = Eigen::Vector3d::Zero(); // centre of the registered (source) points
    // the translation block of `information` summed per window of source segment j (first_window .. last_window, in window
    // order), from the same refinement iteration: where in time the registration's information lies. Their sum is
    // information's top-left 3 x 3 to rounding. Empty when not registered, and in a capture of format 1 or 2.
    std::vector<Eigen::Matrix3d> window_information;
};

// between floors a correction is no larger than the drift between floors can be
inline constexpr double loop_cross_floor_max_shift_m = 1.0;
// whether a registration passes the acceptance rule of its kind (loop_closure_min_fitness, ..._cross_floor_*)
bool loop_try_accepted(const LoopClosureTry &t, const OdometryConfig &params);

// A registration the search may ask for: segment j against the earlier segment i
struct LoopPair
{
    int i = 0;
    int j = 0;
    bool cross_floor = false;
};

// Where close_loops gets its registrations from: the run registers the points, a replay looks them up in a capture
class LoopClosureRegistrations
{
public:
    virtual ~LoopClosureRegistrations() = default;
    // the pairs the search may ask for next, for a source that computes them ahead; what it asks for, and in which order,
    // does not depend on it
    virtual void prepare(const std::vector<LoopPair> &) {}
    // segment j registered against segment i; nullptr if this source can't give it (a capture that doesn't hold it)
    virtual const LoopClosureTry *registration(int i, int j, bool cross_floor) = 0;
    // true: this try counts as rejected whatever its acceptance rule says (a replay's --reject-tries)
    virtual bool rejected(int, int, bool) { return false; }
};

// What close_loops did with the edges: the edges kept, those dropped (in the order dropped, with the residual that dropped
// them), and the outcome
struct LoopClosureReport;

// Steps 2, 4 and 5 on the segments: the tries chosen and accepted, the edges, the pose graph with its pruning, and the
// correction of every node of `windows` (from which `segments` were made). Returns the number of loop edges applied.
// With loop_closure_odometry_from_readings and no window with readings (a file written before them) an error is logged and
// nothing is registered or applied (outcome readings_missing), never the fixed sigmas instead; when only some windows lack
// them (a run the odometry stopped early) a warning names them and the rule treats them as unreadable. loop_closure_match_check without
// loop_closure_odometry_from_readings is refused the same way (outcome match_check_without_readings): on uniform steps the
// match check rates true edges across a blind stretch as false. loop_closure_fine_time_placement without
// loop_closure_odometry_from_readings is refused likewise (outcome fine_time_without_readings), and so is
// loop_closure_skip_blind_edges (outcome skip_blind_edges_without_readings) and loop_closure_time_support_limit (outcome
// time_support_without_readings). With loop_closure_skip_blind_edges the walk's
// portions are listed from the windows as they come (passage_protected_ranges: the passage stage's rule, the whole walk as
// the bound), the range of every portion to be fitted is protected, and an accepted registration whose segments touch a weak
// run or a blind stretch inside a protected range (loop_blind_touch) is no loop edge: logged, counted, listed in
// LoopClosureReport::not_used_blind; with no protected range every edge is used, as with the setting off; it counts as accepted, not rejected, so the further tries are those with the setting
// off (a cross-floor search stops at it as at any accepted edge, and the same-floor slots are chosen before it). With
// loop_closure_time_support_limit, after solve_and_prune_loop_pose_graph the kept edge whose time-support residual
// (LoopEdgeTimeSupportReading) is the most beyond its limit (loop_edge_time_support_limit) is taken out and the graph solved
// again (no new pruning or match check) until none is beyond its limit (logged, listed in
// LoopClosureReport::not_used_time_support; no edge left: outcome all_dropped); a kept edge with a source window in a weak run
// whose registration has no per-window information is an error and nothing is applied (outcome
// time_support_information_missing). With
// loop_closure_fine_time_placement, after the node correction the eligible runs are placed by loop_fine_time_step with the
// curves of fine_time_scores; when that source can't give them (null, or a capture without the curves of this pose graph
// result and these eligible runs) an error names the cause and nothing is applied (outcome fine_time_curves_unavailable).
int close_loops(std::vector<Window> &windows, const std::vector<LoopClosureSegment> &segments, LoopClosureRegistrations &registrations,
                const OdometryConfig &params, Logger &logger, LoopClosureReport *report = nullptr, LoopFineTimeScores *fine_time_scores = nullptr);

// The earlier segments that qualify as cross-floor revisits of segment j, nearest (horizontally) first: at least
// loop_closure_cross_floor_min_time_gap_s apart, neither in loop_closure_cross_floor_exclude_segments, a vertical offset
// above loop_closure_max_vertical_offset_m and at most loop_closure_cross_floor_max_vertical_m, horizontally within
// loop_closure_search_radius_m. Empty when cross-floor loops are off.
std::vector<int> cross_floor_revisits(const std::vector<LoopClosureSegment> &segments, int j, const OdometryConfig &params);

// Step 2, the path walked: for each window, the path [m] from the first window to its first node, summed over the
// windows' first nodes; a step counts only once the position has moved at least 0.1 m from the last counted one, so that
// the pose jitter of a person standing still adds nothing
std::vector<double> path_at_windows(const std::vector<Window> &windows);

// A segment as step 2 sees it: its mean node position and the path walked up to its begin and its end
struct RevisitSegment
{
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    double path_begin = 0.0;
    double path_end = 0.0;
};

// Step 2 on the same floor: the earlier segments that qualify as revisits of segment j, longest path between first (so
// that a near revisit does not take the place of a far one). A segment i qualifies when at least loop_closure_min_path_m
// was walked from its end to j's begin, its centre lies within min(loop_closure_search_radius_m,
// loop_closure_radius_per_path * that path) horizontally and within loop_closure_max_vertical_offset_m vertically.
std::vector<int> same_floor_revisits(const std::vector<RevisitSegment> &segments, int j, const OdometryConfig &params);

// The same-floor revisits registered for segment j: of the qualifying ones (same_floor_revisits), in this order, the
// nearest, the longest-path one, the nearest at least 3 segments away from the nearest, and the longest-path one at
// least 3 segments away from the longest-path one; distinct, the first loop_closure_candidates of them (a cap below 4
// keeps both classes). near / far: chosen as one of the two nearest / longest-path ones.
struct RevisitTry
{
    int i = 0;
    bool near = false;
    bool far = false;
};
std::vector<RevisitTry> revisit_tries(const std::vector<RevisitSegment> &segments, int j, const OdometryConfig &params);

// Step 4 on its own, for tests: the segment poses, the accepted loop edges, and the check of the result.
struct LoopClosureEdge
{
    int i = 0;                                                // earlier segment
    int j = 0;                                                // later segment
    Eigen::Affine3d correction = Eigen::Affine3d::Identity(); // world transform moving segment j onto i
    double fitness = 0.0;
    bool cross_floor = false; // between floors (loop_closure_cross_floor_*); such an edge is information-weighted
    // an information-weighted edge: omega weights its relative-pose residual in place of the fixed sigmas
    // (see loop_edge_information)
    bool information = false;
    Eigen::Matrix<double, 6, 6> omega = Eigen::Matrix<double, 6, 6>::Zero();
    double shift_m = 0.0;   // its registration's shift_m and angle_deg (for the report; the pose graph doesn't read them)
    double angle_deg = 0.0;
};

// The information matrix of a loop edge's relative-pose residual from its registration's information H (the normal matrix
// over the Tait-Bryan parameters of correction, the world transform moving segment j onto i): H mapped through the
// Jacobian G of the edge's measurement rel(pose_i, correction * pose_j) with respect to those parameters (G^-T H G^-1),
// with free_height the world-vertical shift eliminated as a free parameter, and scaled so that the best-determined
// translation direction has the sigma sigma_m. ok is false (and the result zero) if G or H can't be used.
Eigen::Matrix<double, 6, 6> loop_edge_information(const Eigen::Affine3d &pose_i, const Eigen::Affine3d &pose_j, const Eigen::Affine3d &correction,
                                                  const Eigen::Matrix<double, 6, 6> &H, bool free_height, double sigma_m, bool &ok);

// An information-weighted edge's sigmas in the frame of its shared region: the move of the region's centre (x, y, z, in
// metres) and the rotation about it (roll, pitch, yaw about world axes, in degrees); a direction the edge leaves free
// comes out very large.
Eigen::Matrix<double, 6, 1> loop_edge_region_sigmas(const Eigen::Affine3d &pose_i, const Eigen::Affine3d &pose_j, const LoopClosureEdge &edge,
                                                    const Eigen::Vector3d &centre);

// G2b, the same-floor edges kept for one segment from its accepted registrations: with edges_per_segment >= 2 the best near
// one and the best far one by overlap after the refinement (fitness), both only when their earlier segments are at least 3
// apart (otherwise the better one); with 1 the best one.
struct AcceptedRevisit
{
    LoopClosureEdge edge;
    bool near = false;
    bool far = false;
};
std::vector<LoopClosureEdge> revisit_slots(const std::vector<AcceptedRevisit> &accepted, int edges_per_segment);

// The odometry steps' information from the windows' readings (loop_closure_odometry_from_readings; the rule frozen on
// 2026-11-24, ported from the prototype odo_step_cov.py, mode "readings"). Step k joins segment k to segment k + 1 and
// covers segment k's windows.
//  1. A window is weak when its information ratio is below weak_ratio and it is not at rest (and it is "readable": it has
//     readings, every value the rule reads is finite, and its duration is positive).
//  2. A run starts at a weak window and takes the next window while it is weak with a weak axis within axis_tolerance_deg of
//     the run's first window's axis (sign ignored); one readable window between two such windows is bridged (it belongs to
//     the run; its axis counts only if it is weak). Axis: the mean of the weak windows' axes (signs aligned with the first), unit,
//     pointing along the run's placed travel; T: the sum of its windows' durations.
//  3. sigma = sqrt(S1^2 + S2^2 + pattern^2) (pattern: below), S1 = 1/2 accelerometer_error T^2, S2 = sum over the run's windows of |v - v_ref| duration,
//     v the placed speed along the axis, v_ref the line (by the window's mid time within the run) from the pace before the
//     run to the pace after it; pace = median of |placed move| / duration over the 3 nearest readable non-weak windows on
//     that side (one side missing: the other's; both: the run's mean v).
//     Where the travel of windows of the run was measured otherwise (WindowReadings::travel_measured: the surface pattern, or
//     the place found again; weak-means-unmeasured, 2026-12-20) S1 and S2 are taken over each unbroken gap of windows without, the gaps added as squares, and
//     pattern_drift_share of the distance placed in the measured windows is added the same way. The pattern is counted on only
//     for the horizontal (set with the floor's pattern, 2026-12-20; not measured since for that of all surfaces):
//     that is the axis's horizontal part h = |axis_xy|; its vertical part |axis_z| keeps S1 and S2 over the whole run, and S1 = hypot(h S1_gaps, |axis_z| S1_run), S2 likewise, pattern h pattern (master review 2026-12-21; with no
//     measured window or a level axis the sigma above, bit for bit).
//  4. sigma^2 is shared among the steps by the run's time in each step's segment, and added along the axis, expressed in
//     segment k's frame (the residual's translation frame), to sigma_m^2 I; rotation 1 / sigma_deg^2. The share in the last
//     segment is covered by no step and is not added anywhere (share_after_last_step).
struct LoopOdometryRule
{
    double weak_ratio = 0.05;
    double axis_tolerance_deg = 30.0;
    double accelerometer_error_mps2 = 0.05;
    double sigma_m = 0.1;   // every step's base translation sigma, per direction
    double sigma_deg = 0.5; // every step's rotation sigma
    double pattern_drift_share = 0.05; // what the surface pattern may be off by, of the distance (forest: steps 49 m, result 52 m; not validated)
};
LoopOdometryRule loop_odometry_rule(const OdometryConfig &params);
// its step 1: the LiDAR did not hold the window's travel
bool loop_window_weak(const std::optional<WindowReadings> &readings, const LoopOdometryRule &rule);

struct LoopOdometryRun
{
    int first_window = 0; // inclusive, bridged windows included
    int last_window = 0;
    int weak_windows = 0;
    int travel_measured_windows = 0;                 // weak windows whose travel was measured otherwise (WindowReadings::travel_measured)
    double duration_s = 0.0;                         // T
    Eigen::Vector3d axis = Eigen::Vector3d::UnitX(); // world frame, unit
    double pace_before_mps = 0.0;
    double pace_after_mps = 0.0;
    double s1_m = 0.0;
    double s2_m = 0.0;
    double pattern_m = 0.0; // the surface pattern's part: pattern_drift_share of the distance it measured
    double sigma_m = 0.0;
    std::vector<std::pair<int, double>> step_shares; // (step k, the share of T in segment k), steps in order
    double share_after_last_step = 0.0;              // the share of T in the last segment (no step covers it)
    double largest_axis_angle_deg = 0.0;             // the largest angle between a weak window's weak axis and the run's axis
};

// the surface pattern, or the place found again, measured the run's travel: at least this share of its weak windows (forest, 2026-12-20; not validated)
constexpr double pattern_held_share = 0.8;
// and only a run whose axis is within this of level: the surface pattern does not measure height (master review 2026-12-21)
constexpr double pattern_held_max_slope_deg = 30.0;
bool held_by_pattern(const LoopOdometryRun &run);

struct LoopOdometryInformation
{
    std::vector<Eigen::Matrix<double, 6, 6>> information; // per step (segments.size() - 1), in the residual of relative_measurement
    std::vector<LoopOdometryRun> runs;
};
// readings: one per window, in window order (the segments' window indices index it); a window without readings (not
// solved by the odometry) is not readable: never weak, never bridged, never a pace reference
LoopOdometryInformation loop_odometry_step_information(const std::vector<std::optional<WindowReadings>> &readings,
                                                       const std::vector<LoopClosureSegment> &segments, const LoopOdometryRule &rule);

// Levenberg-Marquardt on the segment poses: odometry edges between consecutive segments, loop edges, first pose fixed.
// A step is kept only if the cost falls (a plain Gauss-Newton step first, damping only when it fails).
// odometry_information: null for the fixed sigmas loop_closure_odometry_sigma_m / _deg on every odometry edge, else one
// information per odometry edge (LoopOdometryInformation::information)
using LoopOdometryEdgeInformation = std::vector<Eigen::Matrix<double, 6, 6>>;
// What the pose graph takes besides the loop edges: the odometry edges' information (null: the fixed sigmas) and the walk's
// level (null: without it, loop_closure_hold_level off)
struct LoopGraphWeights
{
    LoopGraphWeights(const LoopOdometryEdgeInformation *odometry_information = nullptr, const LoopLevel *walk_level = nullptr)
        : odometry(odometry_information), level(walk_level)
    {
    }
    const LoopOdometryEdgeInformation *odometry;
    const LoopLevel *level;
};
std::vector<Eigen::Affine3d> optimize_loop_pose_graph(const std::vector<Eigen::Affine3d> &initial, const std::vector<LoopClosureEdge> &loops,
                                                      const OdometryConfig &params, const LoopGraphWeights &weights = {});

// How far the optimized poses are from each loop edge's measurement: (initial_i^-1 correction initial_j)^-1 (optimized_i^-1 optimized_j).
struct LoopEdgeResidual
{
    double translation_m = 0.0;
    double angle_deg = 0.0;
    double weighted = -1.0; // information-weighted edges: sqrt(r^T omega r), the residual in edge sigmas; -1 otherwise
};
std::vector<LoopEdgeResidual> loop_edge_residuals(const std::vector<Eigen::Affine3d> &initial, const std::vector<Eigen::Affine3d> &optimized,
                                                  const std::vector<LoopClosureEdge> &loops);

// How far a loop edge's residual is beyond the drop limits (loop_closure_max_residual_m / _deg); above 1 it is a candidate
// for dropping. An information-weighted edge is judged by its weighted residual in metres of loop_closure_edge_sigma_m
// (free directions don't count).
double loop_edge_drop_ratio(const LoopClosureEdge &edge, const LoopEdgeResidual &residual, const OdometryConfig &params);

// The least-squares cost of a pose-graph solution (odometry edges with the fixed sigmas or odometry_information, loop edges
// with their fixed sigmas or information)
double loop_pose_graph_cost(const std::vector<Eigen::Affine3d> &initial, const std::vector<Eigen::Affine3d> &optimized,
                            const std::vector<LoopClosureEdge> &loops, const OdometryConfig &params,
                            const LoopGraphWeights &weights = {});

// Which loop edge to drop after a solve (change loop-closure-fixes, G2a): of the edges beyond the drop limits
// (loop_edge_drop_ratio > 1), the one whose removal lowers the cost of the re-solved graph the most (leave one out); a
// false edge strains the others, so removing it frees the most cost, while a right edge near the limit leaves the
// strain in place. Returns loops.size() when no edge is beyond the limits.
size_t loop_edge_to_drop(const std::vector<Eigen::Affine3d> &initial, const std::vector<Eigen::Affine3d> &optimized,
                         const std::vector<LoopClosureEdge> &loops, const OdometryConfig &params,
                         const LoopGraphWeights &weights = {});

// The match check (loop_closure_match_check, the rule frozen on 2026-11-24, ported from the prototype match_check.py).
// Two loop edges share scans when they reuse a segment's points in either role: the same source segment (j' = j), a target
// within 2 segments (a target cloud is segments i-1..i+1), or one's source within 1 segment of the other's target
// (|j' - i| <= 1 or |j - i'| <= 1).
bool loop_edges_share_scans(const LoopClosureEdge &e, const LoopClosureEdge &f);

// the rank of the edge's information (its omega for an information edge, rank 1e-6 of its largest entry; 6 for the fixed
// sigmas): the degrees of freedom of its test value
int loop_edge_dof(const LoopClosureEdge &e);

// One edge's test: T = cost(graph without the edge and those sharing its scans, plus the edge) - cost(that graph without
// it), each solved to its own minimum (optimize_loop_pose_graph, loop_pose_graph_cost), with the odometry information
// given; limit = the chi-square quantile loop_closure_match_check_quantile for dof; innovation_m = the translation of the
// edge's residual in the graph without it.
struct LoopMatchTest
{
    double t = 0.0;
    double limit = 0.0;
    int dof = 0;
    int held_out = 0; // the edges sharing its scans, left out with it
    double innovation_m = 0.0;
};
// one test per loop edge, in the order of `loops`
std::vector<LoopMatchTest> loop_match_tests(const std::vector<Eigen::Affine3d> &initial, const std::vector<LoopClosureEdge> &loops,
                                            const OdometryConfig &params, const LoopGraphWeights &weights);

// Why the match check settings can't run (outcome, message), nothing with loop_closure_match_check off:
// match_check_bad_quantile (loop_closure_match_check_quantile not in (0, 1)),
// match_check_without_readings (loop_closure_odometry_from_readings off), checked in that order. close_loops then registers and applies nothing.
std::optional<std::pair<std::string, std::string>> loop_match_check_refusal(const OdometryConfig &params);

// Edges that touch a blind stretch inside a portion to be fitted (loop_closure_skip_blind_edges; change
// loop-edges-blind-stretch, design D1, narrowed by change blind-edges-in-fitted-portions, design D2, the user's decision of
// 2026-12-08): where a window of segment i or of segment j lies (a) in a weak run of the readings rule (its windows first
// to last, bridged ones included, whatever its length) or (b) in a blind stretch of the passage stage
// (passage_blind_stretches on the windows, passage_stations.h: its windows first to last, the not-weak windows it joins
// included), and those windows of the segment overlap a protected range (protected_windows: each range's first and last
// window, passage_protected_ranges). The first such touch: the weak runs first (segment i before j, runs in order), then
// the blind stretches (likewise), the protected ranges in order; its kind, the segment, the run's or the stretch's index,
// the segment's windows inside it and the protected range's index. Nothing when neither segment touches either inside a
// protected range (always nothing without one). stretches: each blind stretch's first and last window.
enum class LoopBlindKind
{
    WeakRun,
    BlindStretch
};
struct LoopBlindTouch
{
    LoopBlindKind kind = LoopBlindKind::WeakRun;
    int segment = 0;
    int index = 0;        // into the runs (WeakRun) or the stretches (BlindStretch)
    int first_window = 0; // the segment's windows inside it (inclusive)
    int last_window = 0;
    int protected_range = 0; // into protected_windows
};
std::optional<LoopBlindTouch> loop_blind_touch(const LoopClosureEdge &e, const std::vector<LoopClosureSegment> &segments,
                                               const std::vector<LoopOdometryRun> &runs, const std::vector<std::pair<int, int>> &stretches,
                                               const std::vector<std::pair<int, int>> &protected_windows);
// "weak run" or "blind stretch"
const char *loop_blind_kind_name(LoopBlindKind kind);
// An accepted registration that close_loops did not use as a loop edge, with its touch
struct LoopBlindEdge
{
    LoopClosureEdge edge;
    LoopBlindTouch touch;
};

// (outcome skip_blind_edges_without_readings, message) when loop_closure_skip_blind_edges is on without
// loop_closure_odometry_from_readings (the weak runs come from it); nothing otherwise. close_loops then registers and
// applies nothing.
std::optional<std::pair<std::string, std::string>> loop_skip_blind_edges_refusal(const OdometryConfig &params);

struct LoopClosureReport;
// Step 4 of close_loops on the segment poses `initial`: the pose graph solved, the loop edge loop_edge_to_drop names dropped
// and the graph solved again until none is beyond the limits; then, with loop_closure_match_check, while the largest
// loop_match_tests value is beyond its limit (largest T / limit), that edge dropped and the pruning run again. An edge
// without a degree of freedom or a finite test value is not tested (kept, named in the log). A refusal
// (loop_match_check_refusal) returns false at once with that outcome. `loops` keeps
// the edges left; optimized and residuals are the last solve's. false: no edge left (outcome all_dropped).
bool solve_and_prune_loop_pose_graph(const std::vector<Eigen::Affine3d> &initial, std::vector<LoopClosureEdge> &loops, const OdometryConfig &params,
                                     const LoopGraphWeights &weights, Logger &logger, LoopClosureReport &rep,
                                     std::vector<Eigen::Affine3d> &optimized, std::vector<LoopEdgeResidual> &residuals);

// The optimized poses may be applied: all finite, and no segment moved further than loop_closure_max_correction_m plus
// the largest accepted loop correction (a pose graph that ran away). max_shift_m receives the largest segment correction.
// without_loops: the walk as it is without the loops, when that is not `initial` (held level, both upright: what the level
// moves is no loop's correction)
bool loop_pose_graph_plausible(const std::vector<Eigen::Affine3d> &initial, const std::vector<Eigen::Affine3d> &optimized,
                               const std::vector<LoopClosureEdge> &loops, const OdometryConfig &params, double &max_shift_m,
                               const std::vector<Eigen::Affine3d> *without_loops = nullptr);

// A loop edge read at the times of its information along an axis (change loop-closure-fine-time-guard, design D6, rule
// RULE.md section 7). window_information: the registration's per-window blocks (LoopClosureTry::window_information) of
// source segment j; axis_odometry: the axis in the odometry's world frame (the blocks' frame), axis: the same axis turned
// into the corrected frame; target_correction K_i: the correction at target segment i's first node (pose after times the
// inverse of the pose before); registration C: the try's correction. The residual of a node is
// axis . (position after - K_i C position before); first: segment j's first node, middle: each source window's middle node
// (its first node at or after the middle of its start and the next window's start), one per block.
//  s_w = a0' H_w a0 / sum_w a0' H_w a0 (a0 = axis_odometry); residual_m = sum_w s_w * residual(middle node of w).
// A sum of 0 (or less): no information along the axis; along_axis false, residual_m NaN, shares empty.
struct LoopEdgeTimeSupport
{
    double first_pose_residual_m = 0.0;
    bool along_axis = false;
    double residual_m = std::numeric_limits<double>::quiet_NaN(); // the time-support residual
    std::vector<double> shares;                                    // s_w, per source window
};
LoopEdgeTimeSupport loop_edge_time_support(const std::vector<Eigen::Matrix3d> &window_information, const Eigen::Vector3d &axis_odometry,
                                           const Eigen::Vector3d &axis, const Eigen::Affine3d &target_correction, const Eigen::Affine3d &registration,
                                           const Eigen::Vector3d &first_before, const Eigen::Vector3d &first_after,
                                           const std::vector<Eigen::Vector3d> &middle_before, const std::vector<Eigen::Vector3d> &middle_after);

// One kept loop edge with a source window among the windows of one weak run of the readings rule, read along that run's
// axis after the node correction (close_loops, a report only: it moves nothing)
struct LoopEdgeTimeSupportReading
{
    int i = 0;
    int j = 0;
    bool cross_floor = false;
    int run = 0;                                     // index into LoopClosureReport::odometry_runs
    int first_window = 0;                            // segment j's windows (inclusive), the shares' order
    int last_window = 0;
    Eigen::Vector3d axis = Eigen::Vector3d::UnitX(); // the run's axis turned into the corrected frame (at the run's middle)
    bool window_information = false;                // the registration carries per-window blocks (false: a capture of format 1 or 2;
                                                     // then only the first-pose residual is given)
    LoopEdgeTimeSupport support;
};

// The sigma of an edge's translation along an axis with its other components held: (u' W u)^(-1/2), W the translation block
// of its information as the pose graph uses it (1 / loop_closure_edge_sigma_m^2 for the fixed sigmas), u the axis (odometry
// frame) in segment i's frame (pose_i: its odometry pose); infinite when it holds nothing along the axis.
double loop_edge_sigma_along(const LoopClosureEdge &edge, const Eigen::Affine3d &pose_i, const Eigen::Vector3d &axis_odometry,
                             const OdometryConfig &params);
// The limit of a time-support residual: sigma_along * loop_closure_max_residual_m / loop_closure_edge_sigma_m
double loop_edge_time_support_limit(double sigma_along_m, const OdometryConfig &params);

// (outcome level_bad_sigma, message) when loop_closure_hold_level is on with a sigma that is not above zero
std::optional<std::pair<std::string, std::string>> loop_level_refusal(const OdometryConfig &params);

// (outcome time_support_without_readings, message) when loop_closure_time_support_limit is on without
// loop_closure_odometry_from_readings (the weak runs come from it); nothing otherwise. close_loops then registers and
// applies nothing.
std::optional<std::pair<std::string, std::string>> loop_time_support_refusal(const OdometryConfig &params);

// A kept loop edge not used because its time-support residual lies beyond its limit (loop_closure_time_support_limit,
// change loop-edge-time-support-limit), with the reading that took it out
struct LoopTimeSupportRemoval
{
    LoopClosureEdge edge;
    LoopEdgeTimeSupportReading reading;
    double limit_m = 0.0;
};

struct LoopClosureReport
{
    // too_few_windows, readings_missing (loop_closure_odometry_from_readings with a window without readings: nothing
    // registered or applied), match_check_without_readings, match_check_bad_quantile
    // (loop_match_check_refusal: nothing registered or applied), skip_blind_edges_without_readings
    // (loop_skip_blind_edges_refusal: likewise), time_support_without_readings (loop_time_support_refusal: likewise),
    // time_support_information_missing (nothing applied), no_loops, all_dropped, implausible, applied
    std::string outcome = "too_few_windows";
    double search_s = 0.0; // the time the search for loops took, its registrations included (for the log only)
    // loop_closure_skip_blind_edges: the accepted registrations not used as loop edges (loop_blind_touch), in the order met,
    // the passage stage's blind stretches they were read against (first and last window), and the protected ranges (the
    // portions to be fitted, passage_protected_ranges; none before the rule is read: a refusal or too few windows)
    std::vector<LoopBlindEdge> not_used_blind;
    std::vector<std::pair<int, int>> blind_stretches;
    std::optional<std::vector<PassageProtectedRange>> protected_ranges;
    std::vector<LoopOdometryRun> odometry_runs; // loop_closure_odometry_from_readings: the runs found
    int windows_without_readings = 0;           // loop_closure_odometry_from_readings: windows the rule could not read
    std::vector<LoopClosureEdge> kept;
    std::vector<LoopEdgeResidual> kept_residuals;
    std::vector<LoopClosureEdge> dropped; // in the order dropped
    std::vector<LoopEdgeResidual> dropped_residuals;
    std::vector<std::optional<LoopMatchTest>> dropped_match_tests; // per dropped edge: its test if the match check dropped it
    std::vector<LoopMatchTest> kept_match_tests;                    // the match check's last tests of the kept edges (else empty)
    std::vector<LoopClosureEdge> first_solve; // every edge of the first solve, before any was dropped, with its residual there
    std::vector<LoopEdgeResidual> first_solve_residuals;
    double largest_segment_correction_m = 0.0; // by the loops, of the last solve (also when implausible)
    bool held_level = false; // loop_closure_hold_level: the walk was levelled, with its loops or without any
    std::vector<LoopTimeSupportRemoval> not_used_time_support; // loop_closure_time_support_limit: in the order taken out
    // outcome applied with loop_closure_odometry_from_readings: every kept edge with a source window in a weak run, per such
    // run (edges in kept order, runs in order)
    std::vector<LoopEdgeTimeSupportReading> edge_time_support;
    // loop_closure_fine_time_placement: what the fine-time step did (loop_fine_time_step)
    LoopFineTimeReport fine_time;
};

// the report as the run keeps it: the outcome, and the kept edges when they were applied
LoopClosureSummary loop_closure_summary(const LoopClosureReport &report);

// ---- the fine-time step (change loop-closure-fine-time-guard; the rule and its pure parts: loop_fine_time.h) ----

// the rule's constants with min_sigma_m = loop_closure_fine_time_min_sigma_m and flank_windows the segments' window count
LoopFineTimeRule loop_fine_time_rule(const OdometryConfig &params);

// (outcome fine_time_without_readings, message) when loop_closure_fine_time_placement is on without
// loop_closure_odometry_from_readings; nothing otherwise
std::optional<std::pair<std::string, std::string>> loop_fine_time_refusal(const OdometryConfig &params);

// A window's points as the loop closure uses them (held-out blocks removed, range within min_distance_lidar ..
// max_distance_lidar, a valid node index), in file order: each point in its node's frame and its node index. false: the
// store can't give them (none then)
bool loop_window_points(const Window &window, int w, const OdometryConfig &params, PointStore &point_store, std::vector<Eigen::Vector3d> &local,
                        std::vector<int> &node);

// A segment's points as the loop closure holds them: its windows' points (loop_window_points) placed with the odometry's
// poses and thinned to 0.1 m voxels (the first point of each voxel kept, in input order), each with its window and node;
// with keep_local also each kept point in its node's frame (the fine-time step's reference)
struct LoopSegmentPoints
{
    std::vector<Eigen::Vector3d> points;
    std::vector<Eigen::Vector3d> local; // only with keep_local
    std::vector<int> window;            // absolute window index
    std::vector<int> node;              // node index in its window (index_pose)
    int first_window = 0;
    int windows = 0; // the segment's window count
    std::vector<int> unread; // its windows whose points the store can't give: they are missing here
};
LoopSegmentPoints loop_segment_points(const std::vector<Window> &windows, const LoopClosureSegment &s, const OdometryConfig &params,
                                      PointStore &point_store, bool keep_local);

// The score curves of every eligible run's support from the points (rules 4 and 5): the reference from the segments'
// points of the qualifying windows (loop_segment_points with keep_local), placed with the corrected poses; the source
// windows from the point store (loop_window_points), placed likewise. false (and `why`) if the segments' points lack their
// local coordinates.
bool loop_fine_time_curves_from_points(const LoopFineTimeQuery &query, const std::vector<LoopSegmentPoints> &segment_points,
                                       const std::vector<LoopClosureSegment> &segments, PointStore &point_store, const OdometryConfig &params,
                                       std::vector<LoopFineTimeCurves> &out, std::string &why);

// the run's source: the curves from the points; it keeps what it computed for the capture
class PointFineTimeScores : public LoopFineTimeScores
{
public:
    PointFineTimeScores(const std::vector<LoopSegmentPoints> &segment_points, const std::vector<LoopClosureSegment> &segments, PointStore &point_store,
                        const OdometryConfig &params)
        : segment_points_(segment_points), segments_(segments), point_store_(point_store), params_(params)
    {
    }
    bool curves(const LoopFineTimeQuery &query, std::vector<LoopFineTimeCurves> &out, std::string &why) override;
    // the curves of the last call with the pose graph result and the eligible runs they belong to (none before a call)
    const std::optional<LoopFineTimeCapture> &captured() const { return captured_; }

private:
    const std::vector<LoopSegmentPoints> &segment_points_;
    const std::vector<LoopClosureSegment> &segments_;
    PointStore &point_store_;
    const OdometryConfig &params_;
    std::optional<LoopFineTimeCapture> captured_;
};

// The step on the windows after the node correction (`windows`; odometry_poses: each window's poses before it). runs: the
// readings rule's runs; kept / kept_tries: the kept loop edges and their registrations (null where none); segment_poses:
// the pose graph's result. Rule 2 picks the eligible runs; their curves come from `scores`; rules 5 and 6 give each run's
// profile and rule 8 (with rule 7's reading of every kept edge that touches a run) decides which are applied; the nodes of
// an applied run's support move along its axis by the profile (positions only), motion_model_poses follow the poses.
// One log line per eligible run and one per edge of the table. false (and `why`, nothing moved) when `scores` can't give
// the curves.
bool loop_fine_time_step(std::vector<Window> &windows, const std::vector<std::vector<Eigen::Affine3d>> &odometry_poses,
                         const std::vector<LoopClosureSegment> &segments, const std::vector<LoopOdometryRun> &runs,
                         const std::vector<LoopClosureEdge> &kept, const std::vector<const LoopClosureTry *> &kept_tries,
                         const std::vector<Eigen::Affine3d> &segment_poses, const OdometryConfig &params, LoopFineTimeScores &scores, Logger &logger,
                         LoopFineTimeReport &report, std::string &why);
