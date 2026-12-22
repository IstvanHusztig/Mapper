#include "surface_pattern_step.h"

#include <algorithm>
#include <iomanip>
#include <sstream>
#include <string>

namespace
{
    // the solver applies no step of 1 m or more from the guess, so a place farther off can't be held
    constexpr double farthest_place_m = 0.9;

    SurfacePatternMatch match_window(const SurfacePatternOptions &options, const std::vector<Point3Di> &points, const Window &window, const WindowLoopCarry &carry)
    {
        std::vector<SurfacePoint> reference;
        for (const std::vector<SurfacePoint> &kept : carry.surface_reference)
            reference.insert(reference.end(), kept.begin(), kept.end());
        const Eigen::Vector3d middle = window.poses[window.poses.size() / 2].translation();
        SurfacePatternMatch match = read_surface_pattern(search_surface_pattern(surface_points(points, window.poses, options), reference, middle, options), options);
        if (match.shift.norm() >= farthest_place_m)
            match.information.setZero();
        return match;
    }

    Eigen::Vector3d travel_of(const Window &window)
    {
        const Eigen::Vector3d move = window.poses.back().translation() - window.poses.front().translation();
        return move.norm() > 0.0 ? Eigen::Vector3d(move.normalized()) : Eigen::Vector3d::UnitX();
    }

    std::string match_text(const SurfacePatternMatch &m, const Window &window)
    {
        std::ostringstream o;
        o << std::fixed << std::setprecision(3) << m.shift.x() << " " << m.shift.y() << " " << m.shift.z() << " m, sigma along travel "
          << m.sigma_along(travel_of(window)) << " m, correlation " << m.correlation << ", cells " << m.common_cells << ", reality " << m.reality;
        return o.str();
    }
}

SurfacePatternOptions get_surface_pattern_options(const OdometryConfig &params)
{
    SurfacePatternOptions o;
    o.enabled = params.use_surface_pattern;
    o.cell_m = params.surface_pattern_cell_m;
    o.min_range_m = params.surface_pattern_min_range_m;
    o.max_range_m = params.surface_pattern_max_range_m;
    o.search_m = params.surface_pattern_search_m;
    o.floor_sigma_m = params.surface_pattern_floor_sigma_m;
    o.reference_windows = params.surface_pattern_reference_windows;
    return o;
}

std::optional<SurfacePatternMatch> measure_surface_pattern(const SurfacePatternOptions &options, const std::vector<Point3Di> &points,
                                                           const Window &window, bool at_rest, WindowLoopCarry &carry, WindowNoiseModel &noise)
{
    if (!options.enabled || at_rest || carry.surface_reference.empty() || window.poses.size() < 2)
        return std::nullopt;
    const SurfacePatternMatch match = match_window(options, points, window, carry);
    carry.surface_pattern_windows++;
    if (surface_pattern_measured(match, travel_of(window)))
        carry.surface_pattern_held++;
    if (match.measured())
    {
        const std::size_t node = window.poses.size() / 2;
        hold_surface_pattern(noise, static_cast<int>(node), window.poses[node].translation() + match.shift, match.information);
    }
    return match;
}

bool surface_pattern_measured(const std::optional<SurfacePatternMatch> &match, const Eigen::Vector3d &axis)
{
    return match && match->measured() && match->sigma_along(axis) <= surface_pattern_measured_sigma_m;
}

void keep_surface_reference(const SurfacePatternOptions &options, const std::vector<Point3Di> &points, const Window &window, WindowLoopCarry &carry)
{
    if (!options.enabled)
        return;
    carry.surface_reference.push_back(surface_points(points, window.poses, options));
    while (carry.surface_reference.size() > static_cast<std::size_t>(std::max(options.reference_windows, 1)))
        carry.surface_reference.pop_front();
}

void log_surface_pattern(int window_number, const OdometryConfig &params, const std::vector<Point3Di> &points, const Window &window,
                         const std::optional<SurfacePatternMatch> &at_guess, const WindowLoopCarry &carry, Logger &logger)
{
    if (!params.log_window_diagnostics || !at_guess)
        return;
    const SurfacePatternMatch at_result = match_window(get_surface_pattern_options(params), points, window, carry);
    log_info(logger) << "surface pattern " << window_number << ": at the guess " << match_text(*at_guess, window) << "; at the result "
                     << match_text(at_result, window);
}

void log_surface_pattern_summary(const SurfacePatternOptions &options, const WindowLoopCarry &carry, std::size_t windows, Logger &logger)
{
    if (options.enabled)
        log_info(logger) << "surface pattern summary: the travel held to " << surface_pattern_measured_sigma_m << " m or better in "
                         << carry.surface_pattern_held << " of the " << carry.surface_pattern_windows << " windows measured (" << windows
                         << " in all; the others at rest or without a reference)";
}
