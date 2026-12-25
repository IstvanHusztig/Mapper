#include "window_term_records.h"

#include "angle_units.h"
#include "window_term_table.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <string>
#include <utility>

namespace
{
    // log_window_terms: one motion of the table in a few words: the three terms that hold it most (as a sigma), the largest
    // pull, and the step all terms together still want (the total's pull)
    std::string motion_summary(const WindowTermTable &t, int motion, int direction, const char *unit)
    {
        std::vector<const WindowTermRow *> rows;
        const WindowTermRow *total = nullptr;
        for (const WindowTermRow &r : t.rows)
        {
            if (r.name == "total")
                total = &r;
            else if (r.in_total && r.weight[motion][direction] > 0.0)
                rows.push_back(&r);
        }
        std::sort(rows.begin(), rows.end(), [&](const WindowTermRow *a, const WindowTermRow *b)
                  { return a->weight[motion][direction] > b->weight[motion][direction]; });
        std::ostringstream o;
        o << term_motion_name(motion) << " " << term_direction_name(direction) << ": hold";
        for (size_t k = 0; k < rows.size() && k < 3; k++)
            o << " " << rows[k]->name << " " << std::scientific << std::setprecision(1) << 1.0 / std::sqrt(rows[k]->weight[motion][direction]);
        const WindowTermRow *largest = nullptr;
        for (const WindowTermRow *r : rows)
            if (std::isfinite(r->pull[motion][direction]) &&
                (largest == nullptr || std::abs(r->pull[motion][direction]) > std::abs(largest->pull[motion][direction])))
                largest = r;
        o << std::fixed << std::setprecision(4);
        if (largest)
            o << ", largest pull " << largest->name << " " << largest->pull[motion][direction];
        if (total)
            o << ", remaining " << total->pull[motion][direction];
        o << " " << unit;
        return o.str();
    }

    // log_window_terms: cost per residual of every term, guess -> result
    std::string cost_summary(const WindowTermTable &guess, const WindowTermTable &result)
    {
        std::ostringstream o;
        o << std::setprecision(3);
        for (const WindowTermRow &r : result.rows)
        {
            if (!r.in_total || r.residuals == 0)
                continue;
            double before = std::numeric_limits<double>::quiet_NaN();
            for (const WindowTermRow &g : guess.rows)
                if (g.name == r.name && g.residuals > 0)
                    before = g.cost / g.residuals;
            o << " " << r.name << " " << before << "->" << r.cost / r.residuals;
        }
        return o.str();
    }

    // the window as the first iteration found it, for the per-term table and the solve snapshots
    WindowTermInputs inputs_at_guess(const WindowView &view, const Eigen::Vector3d &along)
    {
        static const Eigen::Vector3d no_offset = Eigen::Vector3d::Zero(); // the acceleration offset starts at zero in every window
        const WindowWork &w = view.work;
        return {w.intermediate_points, w.guess, view.state.buckets_indoor, view.state.buckets_outdoor, view.setup.scan_to_map,
                view.setup.motion_model, w.rotation_options, w.acc_term.options, w.noise, no_offset,
                view.params.lm_factor_initial, along};
    }

    // the same at the result
    WindowTermInputs inputs_at_result(const WindowView &view, const Eigen::Vector3d &along)
    {
        const WindowWork &w = view.work;
        return {w.intermediate_points, view.window(), view.state.buckets_indoor, view.state.buckets_outdoor, view.setup.scan_to_map,
                view.setup.motion_model, w.rotation_options, w.acc_term.options, w.noise, w.acc_offset,
                w.optimization.lm_factor, along};
    }

    WindowNode node_of(const Window &window, const std::vector<Window> &windows)
    {
        return WindowNode{window.poses.back(), window.timestamps.back().first - windows[0].timestamps.front().first};
    }
}

void record_prepared_state(const Window &window, const WindowLoopCarry &carry, WindowWork &w)
{
    WindowPreparedState &p = w.prepared;
    if (!window.poses.empty())
        p.first_pose = window.poses.front();
    const MotionModelTranslationImuOptions &o = w.acc_term.options;
    if (o.enabled)
    {
        p.velocity_prior_mean = o.velocity_prior_mean;
        p.velocity_prior_cov = o.velocity_prior_cov;
        p.offset_prior_mean = Eigen::Vector3d::Zero(); // the offset is folded into gravity after every window
        p.offset_prior_cov = o.offset_prior_cov;
        p.gravity = o.gravity;
    }
    if (w.rotation_options.estimate_bias)
    {
        p.bias_prior_mean_rad_s = w.rotation_options.bias_prior_mean;
        p.bias_prior_cov = w.rotation_options.bias_prior_cov;
    }
    w.rotation_rate_rad_s = mean_rotation_rate(window.poses, window.timestamps);
    if (carry.acc_gravity.norm() > 0.0)
        w.start_acceleration_mps2 = start_world_acceleration(window.poses, window.timestamps, window.imu_acc, carry.acc_gravity);
}

std::optional<WindowTermRecord> record_window_terms(const WindowView &view, Eigen::Vector3d &last_along)
{
    const OdometryConfig &params = view.params;
    if (!params.log_window_terms)
        return std::nullopt;
    const WindowWork &w = view.work;
    const Window &window = view.window();
    const int i = w.i;
    last_along = window_travel_direction(window.poses, last_along);
    WindowTermRecord r;
    r.window = i + 1;
    if (!window.timestamps.empty() && !view.windows[0].timestamps.empty())
    {
        r.time_s = window.timestamps.front().first - view.windows[0].timestamps.front().first;
        r.duration_s = window.timestamps.back().first - window.timestamps.front().first;
    }
    r.iterations = w.optimization.last_iteration + 1;
    r.delta = w.optimization.delta;
    r.lm_factor = w.optimization.lm_factor;
    r.at_rest = w.at_rest;
    r.acc_term = w.acc_term.options.enabled;
    if (!window.poses.empty())
    {
        r.guess_move = w.guess.poses.back().translation() - w.guess.poses.front().translation();
        r.result_move = window.poses.back().translation() - window.poses.front().translation();
    }
    r.velocity_start = window.velocity.start;
    r.velocity_end = window.velocity.end;
    r.gyro_bias_deg_s = window.gyro_bias.mean * RAD_TO_DEG;
    r.acc_offset_mps2 = w.acc_offset;
    r.guess = window_term_table(inputs_at_guess(view, last_along));
    r.result = window_term_table(inputs_at_result(view, last_along));
    r.change = window_motion_change(w.guess, window, r.result.directions);

    for (const WindowTermTable *t : {&r.guess, &r.result})
        if (!t->failure.empty())
            log_warning(view.logger) << "window terms " << i + 1 << ": " << (t == &r.guess ? "guess" : "result") << " table not computed: " << t->failure;
    if (r.result.failure.empty())
    {
        auto line = log_info(view.logger);
        line << "window terms " << i + 1 << ": along " << std::fixed << std::setprecision(2) << last_along.x() << " " << last_along.y()
             << "; cost/n" << cost_summary(r.guess, r.result) << "; " << motion_summary(r.result, 1, 0, "m") << "; "
             << motion_summary(r.result, 2, 0, "m") << "; " << motion_summary(r.result, 2, 2, "m");
        if (r.result.turn_defined)
            line << "; " << motion_summary(r.result, 3, 2, "deg");
    }
    return r;
}

void record_solve_snapshots(const WindowView &view, Eigen::Vector3d &last_along, SolveSnapshotSink &sink)
{
    const int i = view.work.i;
    const Window &window = view.window();
    const OdometryConfig &params = view.params;
    // the travel direction as the table finds it: this window's, else the one before
    last_along = window_travel_direction(window.poses, last_along);
    if (window.timestamps.empty() || view.windows[0].timestamps.empty())
        return;
    const double origin = view.windows[0].timestamps.front().first;
    const double time_s = window.timestamps.front().first - origin;
    if (time_s < params.probe_snapshot_from_s || time_s > params.probe_snapshot_to_s)
        return;
    const WindowTermInputs at_guess = inputs_at_guess(view, last_along), at_result = inputs_at_result(view, last_along);
    for (const auto &[state, inputs] : {std::pair<const char *, const WindowTermInputs *>{"guess", &at_guess}, {"result", &at_result}})
    {
        WindowSolveSnapshotRecord r;
        r.window = i + 1;
        r.state = state;
        r.time_s = time_s;
        r.snapshot = window_solve_snapshot(*inputs, origin);
        if (!r.snapshot.failure.empty())
            log_warning(view.logger) << "solve snapshot " << i + 1 << " (" << state << "): " << r.snapshot.failure;
        sink.write(r);
    }
}

void record_handed_on_state(const WindowView &view, WindowHandedOnState &handed)
{
    const WindowLoopCarry &carry = view.carry;
    if (view.setup.rotation_options.estimate_bias)
    {
        handed.bias_mean_rad_s = carry.bias.mean;
        handed.bias_cov = carry.bias.covariance;
    }
    if (view.work.acc_term.options.enabled)
    {
        handed.velocity_end = carry.velocity_mean;
        handed.velocity_end_cov = carry.velocity_cov;
        handed.gravity = carry.acc_gravity;
        handed.to_mps2_before_fold = view.work.acc_term.options.to_mps2;
        handed.offset_cov = carry.acc_offset_cov;
    }
    if (!view.window().poses.empty() && !view.window().timestamps.empty())
        handed.last_node_solved = node_of(view.window(), view.windows);
}

void record_handed_on_node(const std::vector<Window> &windows, int i, WindowHandedOnState &handed)
{
    if (!windows[i].poses.empty() && !windows[i].timestamps.empty())
        handed.last_node_handed_on = node_of(windows[i], windows);
}
