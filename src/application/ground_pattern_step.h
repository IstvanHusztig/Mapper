#pragma once

// The floor pattern's part in the window loop (ground_pattern.h, change ground-pattern-hold): the measurement of a window
// at its guess, the floor of the last windows it is matched against, and the diagnostics line.

#include "ground_pattern.h"
#include "window.h"
#include "window_loop.h"
#include "window_noise_model.h"

#include <optional>
#include <vector>

GroundPatternOptions get_ground_pattern_options(const OdometryConfig &params);

// The window's floor, placed with its guess, against the floor of the windows before it; a clear match holds the window's
// middle node at the place the pattern gives (hold_ground_pattern). Counted in the carry. Empty: not measured (the
// setting off, no window before it, or at_rest: known to be at rest, which only imu_always_on tells)
std::optional<GroundPatternMatch> measure_ground_pattern(const GroundPatternOptions &options, const std::vector<Point3Di> &points,
                                                         const Window &window, bool at_rest, WindowLoopCarry &carry, WindowNoiseModel &noise);

// the window's floor points at its solved poses become part of the next windows' reference (the last reference_windows)
void keep_ground_reference(const GroundPatternOptions &options, const std::vector<Point3Di> &points, const Window &window, WindowLoopCarry &carry);

// log_window_diagnostics: the pattern's answer at the guess and, matched once more against the same reference, at the
// result; nothing for a window that was not measured
void log_ground_pattern(int window_number, const OdometryConfig &params, const std::vector<Point3Di> &points, const Window &window,
                        const std::optional<GroundPatternMatch> &at_guess, const WindowLoopCarry &carry, Logger &logger);

// the run's counts, with the setting on
void log_ground_pattern_summary(const GroundPatternOptions &options, const WindowLoopCarry &carry, std::size_t windows, Logger &logger);
