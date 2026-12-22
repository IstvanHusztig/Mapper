#pragma once

// The surface pattern's part in the window loop (surface_pattern.h, change surface-pattern-hold): the measurement of a
// window at its guess, the points of the last windows it is matched against, and the log lines.

#include "surface_pattern.h"
#include "window.h"
#include "window_loop.h"
#include "window_noise_model.h"

#include <optional>
#include <vector>

// a window whose travel the pattern claims this well along its weak axis counts as measured for the loop closure's
// weak runs (WindowReadings::pattern_measured, design D10)
constexpr double surface_pattern_measured_sigma_m = 0.10;

SurfacePatternOptions get_surface_pattern_options(const OdometryConfig &params);

// The window's points, placed with its guess, against those of the windows before it; what the pattern claims holds the
// window's middle node (hold_surface_pattern). Counted in the carry. Empty: not measured (the setting off, no window
// before it, or at_rest: known to be at rest, which only imu_always_on tells)
std::optional<SurfacePatternMatch> measure_surface_pattern(const SurfacePatternOptions &options, const std::vector<Point3Di> &points,
                                                           const Window &window, bool at_rest, WindowLoopCarry &carry, WindowNoiseModel &noise);

// the pattern measured the window's travel along this unit axis (surface_pattern_measured_sigma_m)
bool surface_pattern_measured(const std::optional<SurfacePatternMatch> &match, const Eigen::Vector3d &axis);

// the window's points at its solved poses become part of the next windows' reference (the last reference_windows)
void keep_surface_reference(const SurfacePatternOptions &options, const std::vector<Point3Di> &points, const Window &window, WindowLoopCarry &carry);

// log_window_diagnostics: the pattern's answer at the guess and, matched once more against the same reference, at the
// result; nothing for a window that was not measured
void log_surface_pattern(int window_number, const OdometryConfig &params, const std::vector<Point3Di> &points, const Window &window,
                         const std::optional<SurfacePatternMatch> &at_guess, const WindowLoopCarry &carry, Logger &logger);

// the run's counts, with the setting on
void log_surface_pattern_summary(const SurfacePatternOptions &options, const WindowLoopCarry &carry, std::size_t windows, Logger &logger);
