#include "iteration_convergence_log.h"

#include "angle_units.h"
#include "window_term_table.h"

#include <algorithm>
#include <cmath>
#include <iomanip>

namespace
{
    // limits of log_iteration_convergence: poses count as settled within these of the last result; the fast-mode threshold
    constexpr double convergence_settle_position_m = 1e-4;
    constexpr double convergence_settle_rotation_deg = 0.001;
    constexpr double convergence_fast_delta = 1e-2;

    // nearest-rank percentile (0..100) of values, which must not be empty
    template <typename T>
    T percentile(std::vector<T> values, double pct)
    {
        std::sort(values.begin(), values.end());
        const size_t rank = static_cast<size_t>(std::ceil(pct / 100.0 * values.size()));
        return values[std::clamp<size_t>(rank, 1, values.size()) - 1];
    }
}

void keep_convergence(WindowOptimization &result, const std::vector<IterationState> &after, const Window &window)
{
    std::vector<std::vector<Eigen::Affine3d>> poses_after;
    std::vector<double> deltas;
    for (const IterationState &s : after)
    {
        poses_after.push_back(s.poses);
        deltas.push_back(s.delta);
    }
    result.convergence = convergence_of(poses_after, deltas, convergence_settle_position_m, convergence_settle_rotation_deg * DEG_TO_RAD, convergence_fast_delta);
    const double duration_s = window.timestamps.empty() ? 0.0 : window.timestamps.back().first - window.timestamps.front().first;
    // a window that does not travel has no direction: its way to go along is 0
    result.iterations = window_iterations(0, duration_s, after, window_travel_direction(window.poses, Eigen::Vector3d::Zero()));
}

void log_iteration_convergence(int i, const OdometryConfig &params, const WindowOptimization &optimization, LoopReports &reports, Logger &logger)
{
    if (!params.log_iteration_convergence)
        return;
    const IterationConvergence &c = optimization.convergence;
    reports.convergence.push_back(c);
    for (WindowIteration row : optimization.iterations)
    {
        row.window = i + 1;
        reports.iterations.push_back(row);
    }
    auto msg = log_info(logger);
    msg << "convergence window " << i + 1 << ": settled after " << c.settled_after << "/" << c.iterations << " iterations ("
        << convergence_settle_position_m * 1000.0 << " mm / " << convergence_settle_rotation_deg << " deg), delta < "
        << convergence_fast_delta << " after ";
    if (c.fast_stop_after > 0)
        msg << c.fast_stop_after << ", error then " << std::fixed << std::setprecision(4) << c.fast_stop_position_error_m * 1000.0
            << " mm / " << c.fast_stop_rotation_error_rad * RAD_TO_DEG << " deg";
    else
        msg << "never";
    if (c.iterations < params.nr_iter)
        msg << " (stopped at " << c.iterations << ")";
}

void log_convergence_summary(const std::vector<IterationConvergence> &convergence, Logger &logger)
{
    std::vector<int> settled, fast;
    std::vector<double> fast_error_mm;
    for (const IterationConvergence &c : convergence)
    {
        settled.push_back(c.settled_after);
        if (c.fast_stop_after > 0)
        {
            fast.push_back(c.fast_stop_after);
            fast_error_mm.push_back(c.fast_stop_position_error_m * 1000.0);
        }
    }
    auto msg = log_info(logger);
    msg << "iteration convergence over " << convergence.size() << " windows: settled after median " << percentile(settled, 50.0)
        << ", p90 " << percentile(settled, 90.0) << ", max " << percentile(settled, 100.0);
    if (fast.empty())
    {
        msg << "; delta never below " << convergence_fast_delta;
        return;
    }
    msg << "; delta < " << convergence_fast_delta << " after median " << percentile(fast, 50.0) << ", p90 " << percentile(fast, 90.0)
        << " (in " << fast.size() << " windows); error at that point median " << std::fixed << std::setprecision(4)
        << percentile(fast_error_mm, 50.0) << " mm, p90 " << percentile(fast_error_mm, 90.0) << " mm, max "
        << percentile(fast_error_mm, 100.0) << " mm";
}
