#pragma once

// What one window did, for the log and for its verdict: read from the window loop's work (window_work.h) after the solve
// and before its tail is re-propagated. Only reads: nothing here changes the window, the maps or the loop's state.

#include "window_verdict.h"
#include "window_work.h"

#include <cstddef>

// the window's line in every run's log: its iterations, the distance since the last map rebuild and the time it took
void log_window_result(int i, size_t n_windows, const WindowOptimization &optimization, double acc_distance, double elapsed_s,
                       const OdometryConfig &params, Logger &logger);

// log_window_diagnostics and log_weak_axis_diagnostics: the moves, the accelerometer's fit, what holds the window along its
// weakest direction and what holds its heading; nothing with both settings off
void log_window_details(const WindowView &view);

// what the run knows about the window for its verdict (window_verdict.h); record: its per-term table, or null. A reading
// the window doesn't have stays empty: speed and chi2 without the accelerometer term, the bias without its estimation
WindowEvidence window_evidence(const WindowView &view, const WindowTermRecord *record);
