#include "run_odometry.h"
#include "odometry_state.h"

#include "angle_units.h"
#include "surface_pattern_step.h"
#include "lost_hold_step.h"
#include "holdout.h"
#include "imu_kinematics.h"
#include "inertial_state_step.h"
#include "iteration_convergence_log.h"
#include "odometry_timing_log.h"
#include "optimizer_options.h"
#include "phase_timing.h"
#include "reference_map_step.h"
#include "scan_to_map.h"
#include "window_diagnostics.h"
#include "window_loop.h"
#include "window_record.h"
#include "window_term_records.h"
#include "window_steps.h"
#include "window_problem.h"
#include "window_verdict.h"
#include "window_work.h"
#include <point_placement.h>

#include <algorithm>
#include <iomanip>
#include <optional>
#include <string>

namespace
{
    // first: the run's first window (only its IMU data is read)
    OdometryRunSetup prepare_run(const Window &first, const OdometryConfig &params, Logger &logger)
    {
        OdometryRunSetup s;
        s.rotation_options = get_motion_model_rotation_options(params);
        s.scan_to_map = get_scan_to_map_options(params);
        s.motion_model = get_motion_model_options(params);
        s.bias_rw_rad = params.gyro_bias_rw_deg_s_sqrt_s * DEG_TO_RAD;
        s.surface_pattern = get_surface_pattern_options(params);
        s.bias_sigma0_rad = params.gyro_bias_initial_sigma_deg_s * DEG_TO_RAD;

        // IMU-aided translation prediction: raw accelerometer and AHRS orientation of every node are needed
        s.have_acc = first.imu_acc.size() == first.poses.size() && first.imu_angles.size() == first.poses.size();
        s.use_imu_pred = params.use_imu_translation_prediction && s.have_acc;
        s.use_zupt = params.use_zero_velocity_detection && s.have_acc;
        if ((params.use_imu_translation_prediction || params.use_zero_velocity_detection) && !s.have_acc)
            log_info(logger) << "no accelerometer data per node: IMU translation prediction / zero-velocity detection disabled";
        // accelerometer reading of gravity [g]: mean magnitude over the first window (the recording starts at rest)
        if (s.have_acc)
        {
            double sum = 0.0;
            for (const auto &a : first.imu_acc)
                sum += a.norm();
            s.gravity_norm = sum / double(first.imu_acc.size());
        }

        s.always_on = params.imu_always_on && s.have_acc;
        s.acc_offset_sigma0 = params.imu_acceleration_offset_initial_sigma_mps2;

        s.use_acc_prior = params.lidar_odometry_motion_model_acc_1_sigma_mps2 > 0.0;
        const bool imu_translation = s.use_imu_pred || s.use_zupt;
        s.uses_previous_velocity = s.use_acc_prior || imu_translation || s.always_on;
        s.prediction.use_imu_pred = s.use_imu_pred;
        s.prediction.use_zupt = s.use_zupt || s.always_on; // imu_always_on: a window at rest is also predicted without motion
        s.prediction.constant_velocity = s.use_acc_prior || s.always_on;
        s.prediction.gravity_norm = s.gravity_norm;
        s.prediction.acc_smoothing_half_width_s = 0.5 * params.imu_acc_smoothing_s;
        s.prediction.zupt_acc_threshold_mps2 = params.zero_velocity_acc_threshold_mps2;
        s.prediction.zupt_gyro_threshold_rad_s = params.zero_velocity_gyro_threshold_deg_s * DEG_TO_RAD;

        // spans counted in IMU samples that don't fit a full window (a setting meant for another IMU rate)
        const int kept_nodes = params.threshold_nr_poses - 1 - params.handoff_tail_nodes;
        if (params.handoff_tail_nodes > 0 && params.handoff_tail_velocity_span_nr_samples > kept_nodes)
            log_warning(logger) << "handoff_tail_velocity_span_nr_samples " << params.handoff_tail_velocity_span_nr_samples << " > "
                                << kept_nodes << " kept nodes per window: the tail is not re-propagated";
        if (s.uses_previous_velocity && params.prior_velocity_span_nr_samples > params.threshold_nr_poses - 1)
            log_warning(logger) << "prior_velocity_span_nr_samples " << params.prior_velocity_span_nr_samples
                                << " > threshold_nr_poses - 1: the previous velocity is measured over the whole window";
        return s;
    }

    // the carried state before the first window (window 0 already placed)
    WindowLoopCarry start_carry(const OdometryRunSetup &setup, const Window &first)
    {
        WindowLoopCarry c;
        c.bias.covariance = Eigen::Matrix3d::Identity() * (setup.bias_sigma0_rad * setup.bias_sigma0_rad);
        // accelerometer term: gravity in the odometry frame [accelerometer units], taken from the first window
        // (the recording starts at rest); the acceleration offset e is folded into it after every window
        if (setup.always_on)
        {
            for (size_t k = 0; k < first.imu_acc.size(); k++)
                c.acc_gravity += rotation_of(first.poses[k]) * first.imu_acc[k];
            c.acc_gravity /= double(first.imu_acc.size());
        }
        c.acc_offset_cov = Eigen::Matrix3d::Identity() * (setup.acc_offset_sigma0 * setup.acc_offset_sigma0);
        return c;
    }

    // The Levenberg-Marquardt iterations of a window: lm_solve (lm_solver.h) on the window's WindowProblem, with the run's
    // settings. forced_last_iteration >= 0 (a replay, window_replay.h): the iterations end after that one, as they did in
    // the run that was captured, and the time limit is not checked, so the result doesn't depend on the computer's speed.
    WindowOptimization run_lm_iterations(std::vector<Point3Di> &intermediate_points, Window &window, OdometryState &state,
                                         const OdometryRunSetup &setup, AccTerm &acc_term, const MotionModelRotationOptions &window_rotation_options,
                                         const WindowNoiseModel &noise, Eigen::Vector3d &acc_offset, Eigen::Matrix3d &lidar_translation_information,
                                         const OdometryConfig &params, bool debugMsg, Logger &logger, ScanToMapTiming *timing,
                                         ScanToMapWorkspace &workspace, int forced_last_iteration, bool clock_free)
    {
        const std::chrono::time_point<std::chrono::system_clock> start = std::chrono::system_clock::now();

        // log_iteration_convergence: the window after each iteration (only read, the iterations are unchanged)
        std::vector<IterationState> after;

        // the window's translation information, in every run (the window verdict's information ratio); it enters no matrix
        Eigen::Matrix3d *translation_information = &lidar_translation_information;
        WindowProblem problem(intermediate_points, window, state.buckets_indoor, state.buckets_outdoor, setup.scan_to_map, setup.motion_model,
                              window_rotation_options, acc_term.options, noise, acc_offset, acc_term.offset_cov, logger,
                              translation_information, timing, workspace);

        LmOptions options;
        options.forced = forced_last_iteration >= 0;
        options.last_iteration = options.forced ? forced_last_iteration : params.nr_iter - 1;
        options.initial_factor = params.lm_factor_initial;
        options.convergence_delta_threshold = params.convergence_delta_threshold;
        options.step_check = params.lm_step_check;
        problem.stop_when_settled(params.window_settled_step_m);
        if (!clock_free) // clock-free (a replay's --clock-free): no time limit, the count or convergence ends the iterations
            options.out_of_time = [&]()
            {
                const std::chrono::duration<double> elapsed_seconds = std::chrono::system_clock::now() - start;
                return elapsed_seconds.count() > params.real_time_threshold_seconds;
            };
        if (params.log_iteration_convergence)
            options.after_iteration = [&](double delta, double lm_factor)
            { after.push_back({window.poses, window.velocity.end, problem.last_step(), lm_factor, delta}); };
        if (debugMsg)
            options.factor_change = [&](double factor, double delta)
            { log_debug(logger) << "\nlm_factor " << factor << ", delta " << std::setprecision(10) << delta << "\n"; };

        const auto phase = [timing](PhaseTime ScanToMapTiming::*p) { return timing ? &(timing->*p) : nullptr; };
        WindowOptimization result;
        static_cast<LmResult &>(result) =
            lm_solve(problem, options, LmWorkspace{workspace.covariance, workspace.damped},
                     LmTiming{phase(&ScanToMapTiming::covariance_solve), phase(&ScanToMapTiming::solve), phase(&ScanToMapTiming::update)});
        if (params.lm_step_check)
            result.cost = problem.cost();
        result.honesty = problem.honesty_inputs();
        if (params.log_iteration_convergence)
            keep_convergence(result, after, window);
        return result;
    }

    // preview of window i's points, placed with its optimized poses
    // (window is not const: points_to_vector takes the poses by non-const reference)
    void send_preview(int i, const std::vector<Point3Di> &intermediate_points, Window &window, const OdometryConfig &params, PreviewSink &preview)
    {
        std::vector<Eigen::Vector3d> global_pointcloud;
        std::vector<unsigned short> intensity;
        std::vector<double> timestamps;
        points_to_vector(
            intermediate_points, window.poses,
            0, nullptr, global_pointcloud, intensity, timestamps, false, params.save_index_pose);
        preview.window_cloud(i, global_pointcloud, intensity, timestamps);
    }

    // adds the window's travelled distance to carry.acc_distance; if it is NaN, the window's poses are restored,
    // ts_failure is set and false is returned (the run is cancelled)
    bool add_window_distance(Window &window, const std::vector<Eigen::Affine3d> &poses_before_optimization, WindowLoopCarry &carry,
                             double &ts_failure, Logger &logger)
    {
        auto acc_distance_tmp = carry.acc_distance;
        carry.acc_distance += ((window.poses[0].inverse()) *
                         window.poses[window.poses.size() - 1])
                            .translation()
                            .norm();

        if (!(carry.acc_distance == carry.acc_distance)) // NaN check
        {
            window.poses = poses_before_optimization;
            log_info(logger) << "CHALLENGING DATA OCCURED!!!";
            carry.acc_distance = acc_distance_tmp;
            log_info(logger) << "please split data set into subsets";
            ts_failure = window.timestamps[0].first;
            log_info(logger) << "calculations canceled for TIMESTAMP: " << (long long int)window.timestamps[0].first;
            return false;
        }
        return true;
    }

    // The next window continues from the end of window i, moved if the place was found again (use_place_after_lost_hold),
    // and what it is matched against takes in the window's points. The windows after it are placed in their own turn,
    // since no step reads a window's placement before the window before it is done. The same for a window solved now and
    // for one taken from a record. Returns the move.
    std::optional<PlaceMove> continue_after(std::vector<Window> &windows, std::size_t i, const std::vector<Point3Di> &points,
                                            const OdometryRunSetup &setup, WindowLoopCarry &carry, const OdometryConfig &params, Logger &logger)
    {
        keep_surface_reference(setup.surface_pattern, points, windows[i], carry);
        std::optional<PlaceMove> move;
        if (params.use_place_after_lost_hold)
            move = follow_lost_hold(points, windows, i, carry, logger);
        if (i + 1 < windows.size())
            place_window_after(windows[i + 1], end_to_continue_from(windows, i, carry));
        return move;
    }

    // after the last window: the motion-model poses follow the result, the trajectory length and the summary
    void finish_run(std::vector<Window> &windows, const std::chrono::time_point<std::chrono::system_clock> &start,
                    const OdometryRunSetup &setup, const WindowLoopCarry &carry, OdometryState &state,
                    const OdometryConfig &params, const ScanToMapWorkspace &workspace, Logger &logger)
    {
        for (int i = 0; i < windows.size(); i++)
            windows[i].motion_model_poses = windows[i].poses;

        const auto end = std::chrono::system_clock::now();

        std::chrono::duration<double> elapsed_seconds = end - start;
        std::time_t end_time = std::chrono::system_clock::to_time_t(end);

        std::tm local_tm = *std::localtime(&end_time);
        log_info(logger) << "finished computation at " << std::put_time(&local_tm, "%Y-%m-%d %H:%M:%S")
                         << ", elapsed time: " << std::fixed << std::setprecision(2) << elapsed_seconds.count() << "s";

        state.total_length_of_calculated_trajectory = 0;
        for (int i = 1; i < windows.size(); i++)
            state.total_length_of_calculated_trajectory += (windows[i].poses[0].translation() - windows[i - 1].poses[0].translation()).norm();

        log_info(logger) << "total_length_of_calculated_trajectory: " << state.total_length_of_calculated_trajectory << " [m]";
        if (setup.use_zupt)
            log_info(logger) << "zero-velocity detection: " << carry.stationary_windows << " of " << windows.size() << " windows stationary";
        if (setup.always_on)
            log_info(logger) << "accelerometer term: active in " << carry.acc_term_windows << " of " << windows.size() << " windows";
        if (setup.always_on)
            log_info(logger) << "accelerometer always on: " << carry.rest_windows << " of " << windows.size() << " windows at rest";
        log_surface_pattern_summary(setup.surface_pattern, carry, windows.size(), logger);
        log_info(logger) << "silent events: map rebuilds " << carry.map_rebuilds << ", solver steps skipped " << workspace.steps_skipped
                         << ", big-jump nodes (their steps not applied) " << workspace.big_jump_nodes;
        if (params.log_iteration_convergence && !carry.convergence.empty())
            log_convergence_summary(carry.convergence, logger);
        log_run_verdict(summarize_run(carry.verdicts, true), VerdictLimits{}, logger);
        state.window_verdicts = carry.verdicts;
        state.window_iterations = carry.iterations;
        if (params.log_stage_timing)
        {
            log_odometry_timing(carry.timing, std::chrono::duration<double>(std::chrono::steady_clock::now() - carry.timing.start).count(), windows.size(), logger);
            log_solver_analyses(workspace, logger);
        }
    }
} // namespace

void start_window_loop(WindowLoop &loop, const Window &first, const OdometryConfig &params, Logger &logger)
{
    loop.setup = prepare_run(first, params, logger);
    log_noise_budget(params, logger);
    loop.carry = start_carry(loop.setup, first);
}

namespace
{
    // what process_windows hands to its four steps
    struct LoopContext
    {
        WindowLoop &loop;
        std::vector<Window> &windows;
        size_t first; // the range's first window (index of the forced iteration counts)
        const OdometryConfig &params;
        OdometryState &state;
        double &ts_failure;
        bool debugMsg;
        PointStore &point_store;
        PreviewSink &preview;
        Logger &logger;
        ProgressReporter &progress;
        const WindowRange &range;
        Eigen::Vector3d last_along = Eigen::Vector3d::UnitX(); // log_window_terms: the travel direction of the window before
        Eigen::Vector3d snapshot_along = Eigen::Vector3d::UnitX(); // probe_snapshot_*: the same, kept apart (as the table's)
        // probe_snapshot_*: whether this range writes odometry solve snapshots
        bool snapshots() const
        {
            return range.snapshots &&
                   probe_snapshots_wanted(params.probe_snapshot_stages, params.probe_snapshot_from_s, params.probe_snapshot_to_s, "odometry");
        }

        // log_stage_timing: the timers get a target only when the setting is on
        PhaseTime *timed(PhaseTime &t) const { return params.log_stage_timing ? &t : nullptr; }
    };

    // a window's points as the odometry uses them, without the held-out ones (they stay out of the map as well)
    bool read_window_points(PointStore &point_store, size_t window_index, const OdometryConfig &params, std::vector<Point3Di> &points,
                            std::string &why)
    {
        if (!point_store.load(PointSet::WindowIntermediate, window_index, points))
        {
            why = "window " + std::to_string(window_index + 1) + ": its points cannot be read from " + point_store.location();
            return false;
        }
        remove_held_out(points, params.holdout_block_s);
        return true;
    }

    // the window's points from the point store. Without them the window would be placed by the IMU alone and leave a hole in
    // the map, so the run stops there: the windows from this one on continue from the one before it.
    bool load_window_points(LoopContext &c, size_t window_index, std::vector<Point3Di> &points)
    {
        PhaseTimer point_load_timer(c.timed(c.loop.carry.timing.point_load));
        std::string why;
        if (read_window_points(c.point_store, window_index, c.params, points, why))
            return true;
        log_error(c.logger) << why << "; the odometry stops here";
        // the first window has none before it: it keeps its place, and the others follow it
        if (window_index > 0)
            place_window_after(c.windows[window_index], end_to_continue_from(c.windows, window_index - 1, c.loop.carry));
        place_windows_after(c.windows, window_index + 1);
        return false;
    }

    // the previous window's velocity and the guess continued from the previous window's end
    void predict_from_previous(LoopContext &c, WindowWork &w)
    {
        OdometryRunSetup &setup = c.loop.setup;
        const int i = w.i;
        c.progress.checkpoint();

        // final world-frame velocity of the previous window (for the velocity-continuity prior)
        if (setup.uses_previous_velocity && i > 0)
        {
            w.previous = estimate_previous_velocity(c.windows[i - 1], c.params.prior_velocity_span_nr_samples, c.params.max_prior_velocity_mps);
            if (w.previous.dropped)
                log_info(c.logger) << "window " << i + 1 << ": previous window velocity " << w.previous.speed
                                   << " m/s > max_prior_velocity_mps " << c.params.max_prior_velocity_mps << ": not used as prior";
        }

        // initial guess: continue from the previous window's end
        if ((i > 1 || (setup.uses_previous_velocity && i > 0)) && c.params.use_motion_from_previous_step)
        {
            const Eigen::Affine3d start = end_to_continue_from(c.windows, i - 1, c.loop.carry);
            const PosePrediction prediction = predict_window_poses(c.windows[i], c.windows[i - 1], window_before_previous(c.windows, i, c.loop.carry),
                                                                   w.previous.velocity, setup.prediction, &start);
            if (prediction.mean_shift_dropped)
                log_info(c.logger) << "!!!mean_shift.norm() > 1.0!!!";
            if (prediction.stationary)
            {
                c.loop.carry.stationary_windows++;
                if (c.debugMsg)
                    log_debug(c.logger) << "window " << i + 1 << " stationary (zero-velocity detection)\n";
            }
        }
    }

    // gravity is the first window's mean accelerometer reading, so the sensor should rest there
    void note_first_window_rest(LoopContext &c, bool at_rest)
    {
        c.loop.carry.first_window_at_rest = at_rest;
        if (!at_rest)
            log_warning(c.logger) << "the sensor does not rest in the first window: gravity is taken from it, so the start may be tilted";
    }

    // step 1: everything the iterations start from: the points, the guess, the gyro-bias prior, this window's rotation
    // options, the accelerometer term and the velocity state; the window's motion model is the guess
    WindowWork prepare_window(LoopContext &c, size_t window_index, std::vector<Point3Di> points)
    {
        OdometryRunSetup &setup = c.loop.setup;
        WindowLoopCarry &carry = c.loop.carry;
        const OdometryConfig &params = c.params;
        WindowWork w;
        w.window_index = window_index;
        w.i = static_cast<int>(window_index);
        const int i = w.i;
        Window &window = c.windows[i];
        w.intermediate_points = std::move(points);
        predict_from_previous(c, w);

        // gyro bias: prior from the previous window, grown by the bias random walk over this window
        if (setup.rotation_options.estimate_bias)
        {
            const GyroBiasState prior = apply_gyro_bias_prior(window, carry.bias, setup.bias_rw_rad);
            setup.rotation_options.bias_prior_mean = prior.mean;
            setup.rotation_options.bias_prior_cov = prior.covariance;
        }

        // the first window is registered against the initial map, which is built from not yet optimized points
        // (motion during the first threshold_initial_points is not compensated): its misfit must not enter the bias,
        // so the bias is only estimated from the second window on
        w.rotation_options = setup.rotation_options;
        w.rotation_options.estimate_bias = setup.rotation_options.estimate_bias && i > 0;

        // accelerometer term (from the second window on, like the bias) and the window's translation sigmas
        w.acc_term = prepare_acc_term(window, i > 0, setup, carry, params);
        if (setup.always_on)
        {
            w.at_rest = window_at_rest(window, setup, params);
            if (w.at_rest)
                carry.rest_windows++;
            if (i == 0)
                note_first_window_rest(c, w.at_rest);
            prepare_velocity_state(window, w.previous, w.at_rest, setup, carry, w.acc_term, params);
            // the guess (and so the motion model) follows the accelerometer from the start velocity prior; a window at rest
            // keeps its motionless guess
            if (w.acc_term.options.enabled && !w.at_rest)
            {
                w.acc_term.options.velocity_guess = window.velocity.start;
                w.acc_term.options.guess_integrated =
                    integrate_window_translations(window, window.velocity.start, carry.acc_gravity, w.acc_term.options.to_mps2);
            }
        }
        w.velocity_prior = VelocityPrior{w.previous.use, w.previous.velocity};

        w.window_start = std::chrono::system_clock::now();
        w.poses_before_optimization = window.poses;

        window.motion_model_poses = window.poses;
        if (params.log_window_terms || c.snapshots())
            w.guess = window;
        w.noise = build_window_noise_model(window, setup.scan_to_map, setup.motion_model, w.rotation_options, w.acc_term.options, w.velocity_prior);
        w.surface_match = measure_surface_pattern(setup.surface_pattern, w.intermediate_points, window, w.at_rest, carry, w.noise);
        if (!c.range.scale_source.empty()) // a replay's --term-scale: where the weights are made, so the solve and the table see it
            scale_window_noise(w.noise, c.range.scale_source, c.range.scale_k);
        if (params.log_window_terms)
            record_prepared_state(window, carry, w);
        return w;
    }

    // faults that must never happen and would otherwise pass unseen (an assert does not exist in Release)
    void warn_about_solver_faults(LoopContext &c, const WindowWork &w, long long dropped_writes)
    {
        if (dropped_writes > 0)
            log_warning(c.logger) << "window " << w.i + 1 << ": " << dropped_writes
                                  << " matrix entries outside the solver's band were dropped (a fault in dMapper)";
        if (w.optimization.covariance_failed)
            log_warning(c.logger) << "window " << w.i + 1
                                  << ": no covariance of its velocity, bias and offset (the solve failed): what it hands to the next window keeps its uncertainty from before the solve";
    }

    // step 2: the iterations, and the warnings about steps the solver could not take
    void solve_window(LoopContext &c, WindowWork &w)
    {
        WindowLoopCarry &carry = c.loop.carry;
        ScanToMapWorkspace &workspace = c.loop.workspace;
        PhaseTimer lm_timer(c.timed(carry.timing.lm_iterations));
        const int steps_skipped_before = workspace.steps_skipped;
        const int big_jump_nodes_before = workspace.big_jump_nodes;
        const long long dropped_writes_before = workspace.dropped_writes;
        const int forced = c.range.forced_last_iteration ? (*c.range.forced_last_iteration)[w.window_index - c.first] : -1;
        w.optimization = run_lm_iterations(w.intermediate_points, c.windows[w.i], c.state, c.loop.setup, w.acc_term, w.rotation_options,
                                           w.noise, w.acc_offset, w.lidar_translation_information, c.params, c.debugMsg, c.logger,
                                           c.params.log_stage_timing ? &carry.timing.lm : nullptr, workspace, forced, c.range.clock_free);
        lm_timer.stop();
        w.steps_not_applied = workspace.steps_skipped - steps_skipped_before;
        w.big_jump_nodes = workspace.big_jump_nodes - big_jump_nodes_before;
        if (workspace.steps_skipped > steps_skipped_before)
            log_warning(c.logger) << "window " << w.i + 1 << ": " << workspace.steps_skipped - steps_skipped_before
                                  << " solver step(s) not applied (the solve failed)";
        if (workspace.big_jump_nodes > big_jump_nodes_before)
            log_warning(c.logger) << "window " << w.i + 1 << ": " << workspace.big_jump_nodes - big_jump_nodes_before
                                  << " node(s) would have moved 1 m or more from their guess: those steps were not applied (big jump)";
        warn_about_solver_faults(c, w, workspace.dropped_writes - dropped_writes_before);
    }

    WindowView view_of(const LoopContext &c, const WindowWork &w)
    {
        return WindowView{w, c.windows, c.state, c.loop.setup, c.loop.carry, c.params, c.logger};
    }

    // step 3: what the window did, in the log (and the per-term table); reads the window before its tail is re-propagated
    void report_window(LoopContext &c, WindowWork &w)
    {
        const OdometryConfig &params = c.params;
        WindowLoopCarry &carry = c.loop.carry;
        const int i = w.i;
        const WindowView view = view_of(c, w);
        const std::chrono::duration<double> window_seconds = std::chrono::system_clock::now() - w.window_start;
        log_window_result(i, c.windows.size(), w.optimization, carry.acc_distance, window_seconds.count(), params, c.logger);
        log_iteration_convergence(i, params, w.optimization, carry, c.logger);
        log_window_details(view);
        std::optional<WindowTermRecord> record = record_window_terms(view, c.last_along);
        if (c.snapshots())
            record_solve_snapshots(view, c.snapshot_along, *c.range.snapshots);

        if (params.log_window_noise)
            log_window_noise(i + 1, window_noise_sigmas(w.noise), c.logger);
        c.windows[i].readings = window_readings(c.windows[i], w.lidar_translation_information, w.at_rest); // for the loop closure
        c.windows[i].readings->pattern_measured =
            surface_pattern_measured(w.surface_match, c.windows[i].readings->weak_axis);
        const WindowVerdict verdict = judge_window(window_evidence(view, record ? &*record : nullptr));
        carry.verdicts.push_back(verdict);
        if (params.log_window_verdict && verdict.any())
            log_window_verdict(verdict, c.logger);
        if (record && c.range.terms)
        {
            record->verdict = verdict;
            record->noise = window_noise_sigmas(w.noise);
            record->prepared = w.prepared;
            record->rotation_rate_rad_s = w.rotation_rate_rad_s;
            record->start_acceleration_mps2 = w.start_acceleration_mps2;
            w.record = std::move(record); // completed and written at the end of finish_window
        }
    }

    // the record's handed-on part, and the record written (consistency-harness D9); nothing here changes the odometry
    void write_window_record(LoopContext &c, WindowWork &w, WindowHandOff handoff)
    {
        if (!w.record || !c.range.terms)
            return;
        w.record->handoff = handoff;
        c.range.terms->write(*w.record);
        w.record.reset();
    }

    // write_window_record: the window's row as the loop leaves it (per-term-probes D14, D32); nothing here changes the odometry
    void append_record_row(LoopContext &c, const WindowWork &w, bool handoff_done, bool map_rebuilt)
    {
        if (!c.range.record)
            return;
        WindowRecordRow row = window_record_row(c.windows[w.i], w.window_index, c.loop.carry, c.state.consecutive_distance);
        row.last_iteration = w.optimization.last_iteration;
        row.stop = w.optimization.stop;
        row.rejected_steps = w.optimization.rejected_steps;
        row.steps_not_applied = w.steps_not_applied;
        row.big_jump_nodes = w.big_jump_nodes;
        row.handoff_done = handoff_done;
        row.map_rebuilt = map_rebuilt;
        // the verdict report_window judged this window by (record schema 3)
        const std::vector<WindowVerdict> &verdicts = c.loop.carry.verdicts;
        if (!verdicts.empty() && verdicts.back().evidence.window == static_cast<int>(w.i) + 1)
            row.verdict = verdicts.back();
        c.range.record->push_back(std::move(row));
    }

    // step 4: the hand-off (bias and offset carried, the tail re-propagated), the distance check, the next window placed
    // and this one added to the map. false: the run is cancelled (the window's distance was not a number)
    bool finish_window(LoopContext &c, WindowWork &w)
    {
        const OdometryConfig &params = c.params;
        OdometryRunSetup &setup = c.loop.setup;
        WindowLoopCarry &carry = c.loop.carry;
        std::vector<Window> &windows = c.windows;
        const int i = w.i;
        update_gyro_bias_after_window(windows[i], i, setup, carry, params, c.logger);
        update_acc_term_after_window(windows[i], i, w.acc_term, w.acc_offset, carry, c.logger);

        if (w.record) // log_window_terms
            record_handed_on_state(view_of(c, w), w.record->handed_on);

        // window hand-off; the initial guess was corrected with the prior bias, so the tail gets the update estimated in this window
        const Eigen::Vector3d bias_update = setup.rotation_options.estimate_bias
                                                ? Eigen::Vector3d(windows[i].gyro_bias.mean - setup.rotation_options.bias_prior_mean)
                                                : Eigen::Vector3d::Zero();
        repropagate_window_tail(windows[i], params.handoff_tail_nodes, params.handoff_tail_velocity_span_nr_samples, bias_update);
        if (w.record)
            record_handed_on_node(windows, i, w.record->handed_on);

        if (i % 100 == 0)
        {
            PhaseTimer preview_timer(c.timed(carry.timing.preview));
            send_preview(i, w.intermediate_points, windows[i], params, c.preview);
        }

        if (!add_window_distance(windows[i], w.poses_before_optimization, carry, c.ts_failure, c.logger))
        {
            // the run stops here but is still saved: the remaining windows continue from this one's restored end
            windows[i].readings.reset(); // they describe the discarded solve; the loop closure then counts this window as unread
            place_windows_after(windows, i + 1);
            write_window_record(c, w, WindowHandOff::cancelled);
            append_record_row(c, w, false, false);
            return false;
        }

        if (c.range.outcomes)
            c.range.outcomes->push_back(WindowOutcome{w.optimization.last_iteration, windows[i].poses, w.optimization.rejected_steps, w.steps_not_applied});

        log_surface_pattern(i + 1, params, w.intermediate_points, windows[i], w.surface_match, carry, c.logger);
        continue_after(windows, i, w.intermediate_points, setup, carry, params, c.logger);
        PhaseTimer add_to_map_timer(c.timed(carry.timing.add_to_map));
        const bool map_rebuilt = add_window_to_map(w.intermediate_points, windows[i], carry, c.state, params);
        if (map_rebuilt)
            log_warning(c.logger) << "window " << i + 1 << ": reference map rebuilt from the newer half of its points "
                                  << "(sliding_window_trajectory_length_threshold " << params.sliding_window_trajectory_length_threshold << " m reached)";
        add_to_map_timer.stop();

        if (i > 1)
        {
            double translation = (windows[i - 1].poses[0].translation() -
                                  windows[i - 2].poses[0].translation())
                                     .norm();
            c.state.consecutive_distance += translation;
        }
        write_window_record(c, w, WindowHandOff::done);
        append_record_row(c, w, true, map_rebuilt);

        // reported only now, after its row (per-term-probes D14): from here on the odometry doesn't change this window
        // again (a viewer may read it)
        c.progress.progress(i + 1, windows.size());
        return true;
    }
}

bool process_windows(WindowLoop &loop, std::vector<Window> &windows, size_t first, size_t last, const OdometryConfig &params,
                     OdometryState &state, double &ts_failure, bool debugMsg, PointStore &point_store, PreviewSink &preview, Logger &logger,
                     ProgressReporter &progress, const WindowRange &range)
{
    LoopContext c{loop, windows, first, params, state, ts_failure, debugMsg, point_store, preview, logger, progress, range};
    for (size_t window_index = first; window_index <= last; window_index++)
    {
        PhaseTimer window_timer(c.timed(loop.carry.timing.window_total));
        std::vector<Point3Di> points;
        if (!load_window_points(c, window_index, points))
            return false;
        WindowWork w = prepare_window(c, window_index, std::move(points));
        solve_window(c, w);
        report_window(c, w);
        if (!finish_window(c, w))
            return false;
    }
    return true;
}

namespace
{
    // whether the record is of these windows and reaches the first one to run; if not, why
    bool record_reaches(const WindowRecord &record, const std::vector<Window> &windows, std::size_t first, std::string &why)
    {
        if (windows.empty() || first >= windows.size())
        {
            why = "window " + std::to_string(first + 1) + " is not a window of the recording (" + std::to_string(windows.size()) + " windows)";
            return false;
        }
        if (record.n_windows != windows.size())
        {
            why = "the record is of a run with " + std::to_string(record.n_windows) + " windows, the recording has " +
                  std::to_string(windows.size()) + " (another recording or other settings of the cut into windows)";
            return false;
        }
        if (record.rows.size() < first)
        {
            why = "the record ends at window " + std::to_string(record.rows.size()) + " (" + record_end_name(record.end) +
                  "); it does not reach window " + std::to_string(first + 1);
            return false;
        }
        return true;
    }

    // window i as the loop left it in the recorded run; false with `why` if the record does not fit or ends there
    bool take_from_record(Window &window, const WindowRecordRow &row, std::size_t i, std::string &why)
    {
        if (row.window != i || window.timestamps.empty() || row.first_time_s != window.timestamps.front().first ||
            row.last_time_s != window.timestamps.back().first || row.nodes != window.timestamps.size() || row.poses.size() != row.nodes)
        {
            why = "window " + std::to_string(i + 1) + " of the record does not fit the recording (its timestamps or node count)";
            return false;
        }
        if (!row.handoff_done)
        {
            why = "the recorded run stopped at window " + std::to_string(i + 1) + " (its distance was not a number)";
            return false;
        }
        // the window as the loop left it
        // (its motion-model poses, the guess of its own solve, are not in the record: nothing reads them after the
        // window, and they are set to the poses here as the end of the odometry sets them)
        window.poses = row.poses;
        window.motion_model_poses = row.poses;
        window.gyro_bias = row.gyro_bias;
        window.velocity = row.velocity;
        window.readings = row.readings;
        if (window.readings)
            window.readings->place_found_again = false; // the replay's own moves say it (apply_place_moves)
        return true;
    }
}

bool rebuild_window_loop(WindowLoop &loop, std::vector<Window> &windows, std::size_t first, const WindowRecord &record,
                         const OdometryConfig &params, OdometryState &state, PointStore &point_store, Logger &logger, std::string &why)
{
    if (!record_reaches(record, windows, first, why))
        return false;
    // as optimize_windows starts
    place_window_after(windows[0], state.m_g);
    windows[0].motion_model_poses = windows[0].poses;
    seed_map(state, params);
    start_window_loop(loop, windows[0], params, logger);

    WindowLoopCarry &carry = loop.carry;
    const auto differs = [&](std::size_t i, const std::string &what)
    {
        why = "window " + std::to_string(i + 1) + ": " + what + " rebuilt differs from the record's: the map would not be the run's";
        return false;
    };
    for (std::size_t i = 0; i < first; i++)
    {
        const WindowRecordRow &row = record.rows[i];
        Window &window = windows[i];
        if (!take_from_record(window, row, i, why))
            return false;

        // finish_window's distance, placement of the next window and map update, at the recorded poses
        std::vector<Point3Di> points;
        if (!read_window_points(point_store, i, params, points, why))
            return false;
        double ts_failure = 0.0;
        if (!add_window_distance(window, window.poses, carry, ts_failure, logger))
            return differs(i, "the distance (not a number)");
        const std::optional<PlaceMove> move = continue_after(windows, i, points, loop.setup, carry, params, logger);
        if (why = why_moves_differ(record.rows, i, first, move); !why.empty())
            return false;
        const bool map_rebuilt = add_window_to_map(points, window, carry, state, params);
        if (i > 1)
            state.consecutive_distance += (windows[i - 1].poses[0].translation() - windows[i - 2].poses[0].translation()).norm();

        // checked against the record: the same distances and map rebuilds, so the same map
        if (map_rebuilt != row.map_rebuilt || carry.map_rebuilds != row.carry.map_rebuilds)
            return differs(i, "the map rebuild");
        if (carry.acc_distance != row.carry.acc_distance)
            return differs(i, "the distance since the last map rebuild");
        if (state.consecutive_distance != row.consecutive_distance)
            return differs(i, "the consecutive distance");
        apply_recorded_carry(row.carry, carry);
    }
    log_info(logger) << "window loop rebuilt from the record: windows 1 to " << first << " added to the map at their recorded poses, "
                     << carry.points_global.size() << " map points since the last rebuild";
    return true;
}

bool capture_range(const std::vector<Window> &windows, double from_s, double to_s, std::size_t &first, std::size_t &last)
{
    if (windows.empty() || from_s < 0.0 || to_s < from_s)
        return false;
    const double t0 = windows[0].timestamps.front().first;
    bool found = false;
    for (std::size_t i = 0; i < windows.size(); i++)
    {
        const double t = windows[i].timestamps.front().first - t0;
        if (t < from_s || t > to_s)
            continue;
        if (!found)
            first = i;
        last = i;
        found = true;
    }
    return found;
}

namespace
{
    // the capture of windows first..last before the first of them is processed (the outcomes are added as they come)
    WindowCapture start_capture(const std::vector<Window> &windows, std::size_t first, std::size_t last, const WindowLoop &loop,
                                const OdometryState &state, PointStore &point_store)
    {
        WindowCapture c;
        c.n_windows = windows.size();
        c.first = first;
        c.last = last;
        c.first_window = windows[0];
        c.windows_begin = first >= 2 ? first - 2 : 0;
        const std::size_t end = std::min(last + 1, windows.size() - 1);
        c.windows.assign(windows.begin() + c.windows_begin, windows.begin() + end + 1);
        c.points.resize(last - first + 1);
        for (std::size_t i = first; i <= last; i++)
            point_store.load(PointSet::WindowIntermediate, i, c.points[i - first]);
        c.state.m_g = state.m_g;
        c.state.consecutive_distance = state.consecutive_distance;
        c.state.total_length_of_calculated_trajectory = state.total_length_of_calculated_trajectory;
        c.state.buckets_indoor = state.buckets_indoor;
        c.state.buckets_outdoor = state.buckets_outdoor;
        c.carry = loop.carry;
        return c;
    }
}

WindowCapture capture_of_loop(const std::vector<Window> &windows, std::size_t first, std::size_t last, const WindowLoop &loop,
                              const OdometryState &state, PointStore &point_store)
{
    return start_capture(windows, first, last, loop, state, point_store);
}

std::size_t adopt_unrecorded_model_poses(WindowCapture &rebuilt, const WindowCapture &reference)
{
    std::size_t set = 0;
    if (rebuilt.first == 0 || rebuilt.first != reference.first || rebuilt.windows_begin != reference.windows_begin)
        return set; // nothing solved before the range, or another range: the comparison names that
    rebuilt.first_window.motion_model_poses = reference.first_window.motion_model_poses;
    if (rebuilt.windows_begin > 0)
        set++; // window 1 counted once: with windows_begin 0 it is also windows[0] (master review 2026-12-14)
    for (std::size_t k = 0; k < rebuilt.windows.size() && k < reference.windows.size() && rebuilt.windows_begin + k < rebuilt.first; k++)
    {
        rebuilt.windows[k].motion_model_poses = reference.windows[k].motion_model_poses;
        set++;
    }
    return set;
}

void finish_window_loop(WindowLoop &loop, std::vector<Window> &windows, std::size_t first, OdometryState &state, const OdometryConfig &params,
                        Logger &logger, ProgressReporter &progress)
{
    // the record's verdicts (schema 3) are not taken back, and it holds no convergence rows or timing: those summaries and
    // state.window_verdicts cover the replayed windows only; the counters the carry holds (zero velocity, accelerometer
    // term, rests) and the trajectory length cover the whole run (master review 2026-12-13)
    if (first > 0)
        log_info(logger) << "replay to the end: the window verdict summary, the convergence summary and the timing below cover windows "
                         << first + 1 << " to " << windows.size()
                         << " only (the earlier windows' verdicts are not taken from the record); the zero-velocity, accelerometer-term and rest "
                            "counts and the trajectory length cover the whole run";
    apply_place_moves(windows, loop.carry, progress);
    finish_run(windows, std::chrono::system_clock::now(), loop.setup, loop.carry, state, params, loop.workspace, logger);
}

bool optimize_windows(std::vector<Window> &windows, const OdometryConfig &params, OdometryState &state, double &ts_failure, bool debugMsg, PointStore &point_store, PreviewSink &preview, Logger &logger, ProgressReporter &progress,
                      WindowCaptureSink *capture, WindowTermSink *terms, SolveSnapshotSink *snapshots, WindowRecordSink *record)
{
    if (windows.size() != 0)
    {
        const auto start = std::chrono::system_clock::now();

        place_window_after(windows[0], state.m_g);
        windows[0].motion_model_poses = windows[0].poses;
        seed_map(state, params);

        WindowLoop loop;
        start_window_loop(loop, windows[0], params, logger);
        const std::size_t n = windows.size();
        const auto run = [&](std::size_t first, std::size_t last, const WindowRange &range)
        { return first > last || process_windows(loop, windows, first, last, params, state, ts_failure, debugMsg, point_store, preview, logger, progress, range); };

        std::size_t capture_first = 0, capture_last = 0;
        const bool capturing = capture && capture_range(windows, params.capture_windows_from_s, params.capture_windows_to_s, capture_first, capture_last);
        if (capture && !capturing && params.capture_windows_from_s >= 0.0)
            log_warning(logger) << "window capture: no window starts between " << params.capture_windows_from_s << " and "
                                << params.capture_windows_to_s << " s";
        WindowRange plain; // every window outside a capture
        plain.terms = terms;
        plain.snapshots = snapshots;
        // write_window_record: the rows of every window, written after the windows (per-term-probes D14)
        WindowRecord record_rows;
        record_rows.n_windows = n;
        record_rows.recording = state.recording;
        const bool recording = record && params.write_window_record;
        if (recording)
            plain.record = &record_rows.rows;
        const auto write_record = [&](RecordEnd end)
        {
            if (!recording)
                return;
            record_rows.end = end;
            mark_moved_sections(record_rows.rows, loop.carry);
            std::string why;
            if (record->write(record_rows, why))
                log_info(logger) << "window record written: " << record_rows.rows.size() << " of " << n << " windows (" << record_end_name(end) << ")";
            else
                log_error(logger) << "window record not written: " << why;
        };
        // a cancelled run logs the verdict summary of the windows it finished
        const auto cancelled = [&]()
        {
            log_run_verdict(summarize_run(loop.carry.verdicts, false), VerdictLimits{}, logger);
            state.window_verdicts = loop.carry.verdicts;
            state.window_iterations = loop.carry.iterations;
            apply_place_moves(windows, loop.carry, progress);
            write_record(RecordEnd::cancelled);
            return false;
        };
        if (!capturing)
        {
            if (!run(0, n - 1, plain))
                return cancelled();
        }
        else
        {
            // the same windows in the same order as without the capture, in three parts: before, in and after the range
            if (capture_first > 0 && !run(0, capture_first - 1, plain))
                return cancelled();
            WindowCapture c = start_capture(windows, capture_first, capture_last, loop, state, point_store);
            WindowRange range = plain;
            range.outcomes = &c.outcomes;
            if (!run(capture_first, capture_last, range))
                return cancelled();
            std::string why;
            if (capture->write(c, why))
                log_info(logger) << "window capture written: windows " << capture_first + 1 << " to " << capture_last + 1;
            else
                log_error(logger) << "window capture not written: " << why;
            if (capture_last + 1 < n && !run(capture_last + 1, n - 1, plain))
                return cancelled();
        }

        apply_place_moves(windows, loop.carry, progress);
        finish_run(windows, start, loop.setup, loop.carry, state, params, loop.workspace, logger);
        write_record(RecordEnd::complete);
    }

    return true;
}
