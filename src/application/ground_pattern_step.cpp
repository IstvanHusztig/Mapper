#include "ground_pattern_step.h"

#include <algorithm>
#include <iomanip>
#include <sstream>
#include <string>

namespace
{
    std::vector<GroundPoint> whole_reference(const WindowLoopCarry &carry)
    {
        std::vector<GroundPoint> reference;
        for (const std::vector<GroundPoint> &points : carry.ground_reference)
            reference.insert(reference.end(), points.begin(), points.end());
        return reference;
    }

    std::string match_text(const GroundPatternMatch &m)
    {
        std::ostringstream o;
        o << std::fixed << std::setprecision(3) << m.shift.x() << " " << m.shift.y() << " m, peak " << m.peak << ", second " << m.second
          << ", cells " << m.common_cells << (m.clear ? ", clear" : ", not clear");
        return o.str();
    }
}

GroundPatternOptions get_ground_pattern_options(const OdometryConfig &params)
{
    GroundPatternOptions o;
    o.enabled = params.use_ground_pattern;
    o.sigma_m = params.ground_pattern_sigma_m;
    o.cell_m = params.ground_pattern_cell_m;
    o.min_drop_m = params.ground_pattern_min_drop_m;
    o.max_range_m = params.ground_pattern_max_range_m;
    o.reference_windows = params.ground_pattern_reference_windows;
    return o;
}

std::optional<GroundPatternMatch> measure_ground_pattern(const GroundPatternOptions &options, const std::vector<Point3Di> &points,
                                                         const Window &window, bool at_rest, WindowLoopCarry &carry, WindowNoiseModel &noise)
{
    if (!options.enabled || at_rest || carry.ground_reference.empty() || window.poses.size() < 2)
        return std::nullopt;
    const GroundPatternMatch match = match_ground_pattern(ground_points(points, window.poses, options), whole_reference(carry), options);
    if (!match.clear)
    {
        carry.ground_pattern_not_clear++;
        return match;
    }
    carry.ground_pattern_clear++;
    const std::size_t node = window.poses.size() / 2;
    hold_ground_pattern(noise, static_cast<int>(node), window.poses[node].translation().head<2>() + match.shift, options.sigma_m);
    return match;
}

void keep_ground_reference(const GroundPatternOptions &options, const std::vector<Point3Di> &points, const Window &window, WindowLoopCarry &carry)
{
    if (!options.enabled)
        return;
    carry.ground_reference.push_back(ground_points(points, window.poses, options));
    while (carry.ground_reference.size() > static_cast<std::size_t>(std::max(options.reference_windows, 1)))
        carry.ground_reference.pop_front();
}

void log_ground_pattern(int window_number, const OdometryConfig &params, const std::vector<Point3Di> &points, const Window &window,
                        const std::optional<GroundPatternMatch> &at_guess, const WindowLoopCarry &carry, Logger &logger)
{
    if (!params.log_window_diagnostics || !at_guess)
        return;
    const GroundPatternOptions options = get_ground_pattern_options(params);
    const GroundPatternMatch at_result = match_ground_pattern(ground_points(points, window.poses, options), whole_reference(carry), options);
    log_info(logger) << "ground pattern " << window_number << ": at the guess " << match_text(*at_guess) << "; at the result "
                     << match_text(at_result);
}

void log_ground_pattern_summary(const GroundPatternOptions &options, const WindowLoopCarry &carry, std::size_t windows, Logger &logger)
{
    if (options.enabled)
        log_info(logger) << "ground pattern summary: a clear match in " << carry.ground_pattern_clear << " windows, none in "
                         << carry.ground_pattern_not_clear << " (of " << windows << "; the others at rest or without a reference)";
}
