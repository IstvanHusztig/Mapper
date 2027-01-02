#pragma once

// The report of one run, parts 4 and 5 (per-term-probes, design D26, task 9.4).
// Part 4: what held and what pushed at a place, from the per-term tool's own queries (term_who, term_fights; design
// D30), with the sources grouped for reading. Part 5: what the later stages did: per window the distance between the
// odometry's hand-off and the final trajectory; the loop edges applied, from the results file (from the log for a result
// of a build that did not write them there, labelled so); and the passage fit's outcome, from the log.

#include "report_places.h"
#include "run_result.h"
#include "term_queries.h"

#include <optional>
#include <string>
#include <vector>

// ---- part 4 ----

// The reading group of a per-term source: "LiDAR", "gyro and motion edges", "accelerometer", "carried priors", "other".
std::string term_source_group(const std::string &source);

struct PlaceDirectionTerms
{
    std::string unknown;               // along, side, up (the stretch's translation directions)
    int moments = 0;                   // windows of the place with rows for it
    std::vector<WhoLine> by_stiffness; // term_who's lines, in its order
    std::vector<WhoLine> by_contribution; // contributions summed over the place's windows
    // per source, in how many of the place's windows it is the largest holder by stiffness (most windows first); the
    // pooled share above adds the weights up, so a few windows with a strong source outvote the others
    std::vector<std::pair<std::string, int>> largest_holder;
    int fighting = 0;                  // moments with a fight (term_fights)
    std::optional<FightLine> largest_fight; // its moment pointer is not kept (cleared)
    std::string largest_fight_window;       // "w<number>"
};

struct PlaceTerms
{
    std::string place;
    bool recorded = false; // the place's windows have per-term rows
    std::vector<PlaceDirectionTerms> directions;
};

// The per-term answers at the place's windows, the result state, the stretch along / side / up.
PlaceTerms place_terms(const std::vector<ProbeRow> &rows, const ReportPlace &place);

// ---- part 5 ----

struct WindowMoved
{
    int window = 0;
    std::optional<double> distance_m; // handed-on last node to the final trajectory's node at the same time
};

struct LoopEdgeApplied
{
    int segment_i = 0, segment_j = 0;
    bool cross_floor = false;
    int first_i = 0, last_i = 0, first_j = 0, last_j = 0; // window numbers (1-based) of the two segments
};
using LoopEdgeFromLog = LoopEdgeApplied; // its name while only the log gave them (tests/report_later_test.cpp)

struct LaterStages
{
    std::vector<WindowMoved> moved;   // one per window, in window order
    std::string moved_not_measured;   // why no distance at all, empty otherwise
    bool log_read = false;            // a log was there: the passage fit's part, and the loop closure's without a results file's
    bool loop_from_results = false;   // the loop closure's part comes from the results file, not from the log
    std::string loop_outcome;         // "applied", "not applied", "not run"; empty: nothing to read it from
    bool held_level = false;          // the walk was levelled by gravity, also where no loop was applied
    std::vector<LoopEdgeApplied> applied; // the edges applied
    std::optional<int> logged_count;  // the count of the log's "N loop(s) accepted" line
    bool edges_consistent = false;    // from the log: applied.size() equals logged_count; true from the results file
    std::string passage_summary;      // the text after "passage fit summary: ", empty without
};

// How the distance changes across a place: the distance just before it (window first - 1) and just after it (last + 1),
// the largest change from one window to the next inside it (up to the window after it), and its peak. A distance that
// is the same before and after was carried in from earlier; the place itself was not moved.
struct PlaceMoved
{
    std::optional<double> before_m, after_m;
    std::optional<double> largest_step_m;
    int step_window = 0; // the window the largest step arrives at
    std::optional<double> peak_m;
    int peak_window = 0;
};
PlaceMoved place_moved(const LaterStages &later, const ReportPlace &place);

struct WindowStep
{
    int window = 0;      // the step from window - 1 to window
    double step_m = 0.0; // |distance(window) - distance(window - 1)|
};
// the run's changes from one window to the next, largest first (both windows measured)
std::vector<WindowStep> moved_steps(const LaterStages &later);

// The distance per window: the feature table's handed_last_{x,y,z}_m (where handoff is done) against the final
// trajectory's node at the window's last node (match_windows_to_nodes).
std::vector<WindowMoved> hand_off_to_final(const RunResult &result, std::string &not_measured);

// The loop closure's edges as the log leaves them: accepted candidates less those the pruning dropped, the match check
// dropped, the time-support limit took out and the blind-edge rule did not use; segments of segment_windows windows.
// For results whose results file has no loop closure block; it also reads the passage fit's summary line. A log line whose text changes breaks it.
void loop_edges_from_log(const std::vector<std::string> &log_lines, int segment_windows, int n_windows, LaterStages &out);

// The same from the results file's summary; it leaves the passage fit's part alone.
void loop_edges_from_summary(const LoopClosureSummary &summary, int segment_windows, int n_windows, LaterStages &out);

LaterStages later_stages(const RunResult &result);

// the applied edges with a segment overlapping the place's windows
std::vector<LoopEdgeApplied> edges_at(const LaterStages &later, const ReportPlace &place);
