#pragma once

// Replay of a window capture (window_capture.h): windows first..last run again from the captured loop state, with the
// given settings. With the settings of the captured run, the iterations end where they ended there (the time limit is
// not checked), so every window must come out bit for bit as captured; with other settings the replay shows what they do
// in that stretch, starting from the run's own map and state (a full run confirms).

#include "settled_steps.h"
#include "odometry_config.h"
#include "run_reporting.h"
#include "window_capture.h"
#include "solve_snapshot_sink.h"
#include "window_term_sink.h"

#include <cstddef>
#include <string>
#include <vector>

struct WindowReplayResult
{
    std::vector<WindowOutcome> outcomes;    // per window first..last; fewer if the replay was cancelled
    bool cancelled = false;                 // a window's distance was not a number (as in the run, the replay stops)
    std::size_t identical = 0;              // windows whose poses equal the captured ones bit for bit
    double largest_position_difference_m = 0.0; // over all nodes of the replayed windows, against the captured poses
    double largest_rotation_difference_deg = 0.0;
    int first_different_window = -1;        // index of the first window that differs; -1 if none
    std::vector<int> iteration_differences; // per window: replayed last iteration minus the captured one
    std::vector<WindowIteration> iterations; // log_iteration_convergence: every iteration of every window
};

// how a replay differs from a plain one (per-term-probes D31): clock-free, and one term scaled
struct ReplayOptions
{
    bool clock_free = false;  // the iterations end by the settings' count or by convergence, never by time; not forced
    std::string scale_source; // --term-scale: this source's weights times scale_k in every window (empty: none)
    double scale_k = 1.0;
};

// same_settings: the capture was made with these odometry settings, so the captured iteration counts are forced (not in
// a clock-free replay). terms: log_window_terms' tables of the replayed windows (optional); snapshots: probe_snapshot_*'s
// solve snapshots (optional)
WindowReplayResult replay_window_capture(const WindowCapture &capture, const OdometryConfig &params, bool same_settings, Logger &logger,
                                         WindowTermSink *terms = nullptr, SolveSnapshotSink *snapshots = nullptr,
                                         const ReplayOptions &options = {});

// a window none of whose steps could be solved (a singular system: the change took away what determined it): its poses
// are the guess, not an answer. A window where only some failed moved by the others (partly_unsolved). Steps refused as a
// big jump are not counted here (master review 2026-12-13, a known flaw of the verification region)
inline bool window_undetermined(const WindowOutcome &o) { return o.steps_not_applied > 0 && o.steps_not_applied >= o.last_iteration + 1; }
inline bool window_partly_unsolved(const WindowOutcome &o) { return o.steps_not_applied > 0 && !window_undetermined(o); }

// the replayed outcomes (result.outcomes) against reference ones, a capture's or a record's: the identical windows, the
// largest differences, the first window that differs and the iteration differences; `first`: the window of outcome 0
void compare_replayed(WindowReplayResult &result, const std::vector<WindowOutcome> &reference, std::size_t first);
