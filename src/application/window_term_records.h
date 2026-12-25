#pragma once

// What the window loop writes down about one window: its row of the per-term table (log_window_terms) with the state it was
// prepared with and what it handed on, and its solve snapshots (probe_snapshot_*). Only reads the window, the maps and the
// loop's state.

#include "solve_snapshot_sink.h"
#include "window_work.h"

#include <optional>

// what the window was prepared with (taken at the end of its preparation, on its own row)
void record_prepared_state(const Window &window, const WindowLoopCarry &carry, WindowWork &w);

// the per-term table at the guess and at the result, one log line, and the record for the sink; empty with log_window_terms
// off. last_along: the travel direction of the previous window, used when this one moves less than 1 cm, and updated
std::optional<WindowTermRecord> record_window_terms(const WindowView &view, Eigen::Vector3d &last_along);

// the solve snapshots of a window in the probe range, at the guess and at the result, from the same inputs as the per-term
// table; last_along as there, kept apart
void record_solve_snapshots(const WindowView &view, Eigen::Vector3d &last_along, SolveSnapshotSink &sink);

// what is handed on: after the bias and the offset are carried on (the offset is folded into gravity by then) and before the
// tail is re-propagated
void record_handed_on_state(const WindowView &view, WindowHandedOnState &handed);

// the last node once the tail is re-propagated
void record_handed_on_node(const std::vector<Window> &windows, int i, WindowHandedOnState &handed);
