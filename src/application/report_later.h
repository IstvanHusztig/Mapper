#pragma once

// The report of one run, parts 4 and 5 (per-term-probes, design D26, task 9.4).
// Part 4: what held and what pushed at a place, from the per-term tool's own queries (term_who, term_fights; design
// D30), with the sources grouped for reading. Part 5: what the later stages did: per window the distance between the
// odometry's hand-off and the final trajectory, and, from a log named on the command line, the loop edges applied and
// the passage fit's outcome, labelled as read from the log.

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
    std::string unknown;               // along, side, up (the translation directions of the stretch motion)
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

// The per-term answers at the place's windows, the result state, the stretch motion along / side / up.
PlaceTerms place_terms(const std::vector<ProbeRow> &rows, const ReportPlace &place);

// ---- part 5 ----

struct WindowMoved
{
    int window = 0;
    std::optional<double> distance_m; // handed-on last node to the final trajectory's node at the same time
};

struct LoopEdgeFromLog
{
    int segment_i = 0, segment_j = 0;
    bool cross_floor = false;
    int first_i = 0, last_i = 0, first_j = 0, last_j = 0; // window numbers (1-based) of the two segments
};

struct LaterStages
{
    std::vector<WindowMoved> moved;   // one per window, in window order
    std::string moved_not_measured;   // why no distance at all, empty otherwise
    bool log_read = false;            // the parts below come from a log named on the command line
    std::string loop_outcome;         // "applied", "not applied", "not run" (as read from the log)
    std::vector<LoopEdgeFromLog> applied; // the edges the log leaves applied
    std::optional<int> logged_count;  // the count of the log's "N loop(s) accepted" line
    bool edges_consistent = false;    // applied.size() equals logged_count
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
void loop_edges_from_log(const std::vector<std::string> &log_lines, int segment_windows, int n_windows, LaterStages &out);

LaterStages later_stages(const RunResult &result);

// the applied edges with a segment overlapping the place's windows
std::vector<LoopEdgeFromLog> edges_at(const LaterStages &later, const ReportPlace &place);
