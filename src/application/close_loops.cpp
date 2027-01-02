#include "loop_closure.h"
#include "loop_edge_reading.h"
#include "loop_edge_search.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <limits>
#include <optional>
#include <set>
#include <string>

// close_loops (loop_closure.h): the steps after the segments are cut, from the search of the edges to the corrected nodes
namespace
{
    Eigen::Affine3d interpolate(const Eigen::Affine3d &a, const Eigen::Affine3d &b, double f)
    {
        const Eigen::Quaterniond qa(a.linear());
        const Eigen::Quaterniond qb(b.linear());
        Eigen::Affine3d r = Eigen::Affine3d::Identity();
        r.linear() = qa.normalized().slerp(f, qb.normalized()).toRotationMatrix();
        r.translation() = (1.0 - f) * a.translation() + f * b.translation();
        return r;
    }

    // one line per run of loop_odometry_step_information (windows numbered from 0, as the segments; times from the first
    // window's first node, as time_s of window_features.csv), and a summary
    void log_loop_odometry_runs(const LoopOdometryInformation &steps, const std::vector<Window> &windows, const OdometryConfig &params, Logger &logger)
    {
        const double t0 = windows.front().timestamps.front().first;
        const LoopOdometryRun *largest = nullptr;
        int weak = 0;
        std::set<int> loosened;
        for (const LoopOdometryRun &r : steps.runs)
        {
            weak += r.weak_windows;
            if (!largest || r.sigma_m > largest->sigma_m)
                largest = &r;
            auto line = log_info(logger);
            line << "loop closure odometry run: windows " << r.first_window << "-" << r.last_window << ", t " << std::fixed << std::setprecision(2)
                 << windows[r.first_window].timestamps.front().first - t0 << "-" << windows[r.last_window].timestamps.back().first - t0 << " s, T "
                 << r.duration_s << " s, " << r.weak_windows << " weak, axis " << r.axis.x() << " " << r.axis.y() << " " << r.axis.z()
                 << ", pace before " << r.pace_before_mps << " / after " << r.pace_after_mps << " m/s, S1 " << r.s1_m << " m, S2 " << r.s2_m
                 << " m, travel measured otherwise in " << r.travel_measured_windows << " weak window(s) " << r.pattern_m << " m, sigma " << r.sigma_m << " m, steps";
            for (const auto &[k, share] : r.step_shares)
            {
                line << " " << k << " " << share;
                loosened.insert(k);
            }
            if (r.share_after_last_step > 0.0)
                line << ", after the last step " << r.share_after_last_step << " (not added)";
        }
        auto line = log_info(logger);
        line << "loop closure odometry from readings: " << steps.runs.size() << " run(s), " << weak << " weak window(s) (information ratio below "
             << params.loop_closure_odometry_weak_ratio << ", axes within " << params.loop_closure_odometry_axis_tolerance_deg
             << " deg, accelerometer error " << params.loop_closure_odometry_accelerometer_error_mps2 << " m/s^2), " << loosened.size() << " of "
             << steps.information.size() << " odometry steps loosened";
        if (largest)
            line << ", largest sigma " << std::fixed << std::setprecision(2) << largest->sigma_m << " m (windows " << largest->first_window << "-"
                 << largest->last_window << ")";
    }

    // every window's poses with the per-segment corrections (pose graph result times the inverse of the segment's pose)
    // interpolated in time between the segments' starts; the last segment takes its own correction
    std::vector<std::vector<Eigen::Affine3d>> corrected_poses(const std::vector<Window> &windows, const std::vector<LoopClosureSegment> &segments,
                                                              const std::vector<Eigen::Affine3d> &optimized)
    {
        std::vector<std::vector<Eigen::Affine3d>> out;
        for (const Window &w : windows)
            out.push_back(w.poses);
        std::vector<Eigen::Affine3d> correction(segments.size());
        for (size_t k = 0; k < segments.size(); k++)
            correction[k] = optimized[k] * segments[k].pose.inverse();
        for (size_t k = 0; k < segments.size(); k++)
        {
            const bool has_next = k + 1 < segments.size();
            const double t0 = segments[k].t_begin;
            const double t1 = has_next ? segments[k + 1].t_begin : segments[k].t_end;
            for (int w = segments[k].first_window; w <= segments[k].last_window; w++)
            {
                auto &tr = out[w];
                const auto &ts = windows[w].timestamps;
                for (size_t n = 0; n < tr.size(); n++)
                {
                    const double f = (has_next && t1 > t0) ? std::clamp((ts[n].first - t0) / (t1 - t0), 0.0, 1.0) : 0.0;
                    const Eigen::Affine3d C = has_next ? interpolate(correction[k], correction[k + 1], f) : correction[k];
                    tr[n] = C * tr[n];
                }
            }
        }
        return out;
    }

    // the ranges of windows without readings (first, last)
    std::vector<std::pair<int, int>> windows_without_readings(const std::vector<Window> &windows)
    {
        std::vector<std::pair<int, int>> without;
        for (int w = 0; w < static_cast<int>(windows.size()); w++)
        {
            if (windows[w].readings)
                continue;
            if (!without.empty() && without.back().second == w - 1)
                without.back().second = w;
            else
                without.emplace_back(w, w);
        }
        return without;
    }

    // the odometry steps' information from the windows' readings (loop_closure_odometry_from_readings); none (outcome
    // readings_missing) when no window has any
    std::optional<LoopOdometryInformation> odometry_steps_from_readings(const std::vector<Window> &windows, const std::vector<LoopClosureSegment> &segments,
                                                                        const OdometryConfig &params, Logger &logger, LoopClosureReport &rep)
    {
        const std::vector<std::pair<int, int>> without = windows_without_readings(windows);
        int missing = 0;
        for (const auto &[a, b] : without)
            missing += b - a + 1;
        rep.windows_without_readings = missing;
        if (missing == static_cast<int>(windows.size()))
        {
            rep.outcome = "readings_missing";
            log_error(logger) << "loop closure: loop_closure_odometry_from_readings is on, but none of the " << windows.size()
                              << " windows has readings (a snapshot or capture written before they were kept); loop closure not run, "
                              << "trajectory unchanged";
            return std::nullopt;
        }
        if (missing > 0)
        {
            auto line = log_warning(logger);
            line << "loop closure: " << missing << " of " << windows.size() << " windows have no readings (not solved by the odometry): windows";
            for (size_t k = 0; k < without.size(); k++)
                line << (k ? ", " : " ") << without[k].first << "-" << without[k].second;
            line << " (from 0); the rule doesn't read them, their steps keep the fixed sigmas unless a run's time lies in them";
        }
        std::vector<std::optional<WindowReadings>> readings;
        for (const Window &w : windows)
            readings.push_back(w.readings);
        LoopOdometryInformation steps = loop_odometry_step_information(readings, segments, loop_odometry_rule(params));
        log_loop_odometry_runs(steps, windows, params, logger);
        rep.odometry_runs = steps.runs;
        return steps;
    }

    // the settings that can't go together (outcome and message of the first): true when one is refused
    bool refused_settings(const OdometryConfig &params, Logger &logger, LoopClosureReport &rep)
    {
        for (const auto &refused : {loop_match_check_refusal(params), loop_fine_time_refusal(params), loop_skip_blind_edges_refusal(params),
                                    loop_time_support_refusal(params), loop_level_refusal(params)})
            if (refused)
            {
                rep.outcome = refused->first;
                log_error(logger) << "loop closure: " << refused->second << "; loop closure not run, trajectory unchanged";
                return true;
            }
        return false;
    }

    // steps 2 to 6 of close_loops, with what one step leaves for the next. A step that returns false has set the report's
    // outcome, and the windows are as they came
    class LoopCloser
    {
    public:
        LoopCloser(std::vector<Window> &windows, const std::vector<LoopClosureSegment> &segments, const OdometryConfig &params, Logger &logger,
                   LoopClosureReport &report)
            : windows_(windows), segments_(segments), params_(params), logger_(logger), report_(report)
        {
            for (const LoopClosureSegment &s : segments)
                initial_.push_back(s.pose);
        }

        bool close(LoopClosureRegistrations &registrations, LoopFineTimeScores *fine_time_scores)
        {
            if (!read_odometry_steps())
                return false;
            read_level();
            if (!find_edges(registrations) || !solve())
            {
                const bool no_usable_loop = report_.outcome == "no_loops" || report_.outcome == "all_dropped" || report_.outcome == "implausible";
                if (no_usable_loop && level_)
                    level_without_loops();
                else if (no_usable_loop)
                    log_info(logger_) << "loop closure: trajectory unchanged";
                return false;
            }
            apply();
            if (params_.loop_closure_fine_time_placement && !place_in_fine_time(fine_time_scores))
                return false;
            report_.outcome = "applied";
            log_info(logger_) << "loop closure: " << loops_.size() << " loop(s) accepted, largest segment correction " << std::fixed
                              << std::setprecision(2) << report_.largest_segment_correction_m << " m" << not_used_note();
            return true;
        }

    private:
        // an edge beyond its time-support limit
        struct BeyondLimit
        {
            size_t edge = 0; // into loops_
            LoopEdgeTimeSupportReading reading;
            double limit_m = 0.0;
            double ratio = 1.0; // the residual over the limit
        };

        bool read_odometry_steps()
        {
            if (!params_.loop_closure_odometry_from_readings)
                return true;
            odometry_steps_ = odometry_steps_from_readings(windows_, segments_, params_, logger_, report_);
            return odometry_steps_.has_value();
        }

        // what the pose graph takes besides the loop edges
        LoopGraphWeights weights() const { return {odometry_steps_ ? &odometry_steps_->information : nullptr, level_ ? &*level_ : nullptr}; }

        std::vector<LoopLevelNode> segment_starts() const
        {
            std::vector<LoopLevelNode> starts;
            for (const LoopClosureSegment &s : segments_)
                starts.push_back({s.t_begin, s.pose});
            return starts;
        }

        // loop_closure_hold_level: the segments' ups, and the walk as they alone would have it (without loops)
        void read_level()
        {
            walk_ = initial_;
            if (!params_.loop_closure_hold_level)
                return;
            LoopLevel level = walk_level(windows_, segment_starts(), params_.loop_closure_level_sigma_deg);
            if (!level.readable())
            {
                log_info(logger_) << "loop closure: loop_closure_hold_level is on, but the vertical can't be read: the walk has no accelerometer samples, or "
                                        "no section of 3 s without a gap; the walk is not levelled";
                return;
            }
            level_ = std::move(level);
            walk_ = optimize_loop_pose_graph(initial_, {}, params_, weights());
            turn_upright(*level_, walk_);
        }

        void log_level() const
        {
            double height = 0.0;
            for (size_t k = 0; k < initial_.size(); k++)
                height = std::max(height, std::abs(optimized_[k].translation().z() - initial_[k].translation().z()));
            log_info(logger_) << "loop closure level: the walk's largest lean against gravity " << std::fixed << std::setprecision(2)
                              << largest_lean_deg(*level_, initial_) << " deg before, " << largest_lean_deg(*level_, optimized_)
                              << " deg after; heights moved by up to " << height << " m";
        }

        // without usable loops the walk is still levelled; the report keeps the edges of a discarded solve, for the replay's list
        void level_without_loops()
        {
            loops_.clear();
            optimized_ = walk_;
            apply();
            log_info(logger_) << "loop closure: no loop used, the walk is levelled by gravity alone";
        }

        std::string not_used_note() const // of loop_closure_skip_blind_edges
        {
            if (!params_.loop_closure_skip_blind_edges)
                return "";
            return ", " + std::to_string(report_.not_used_blind.size()) + " accepted edge(s) not used: blind stretch";
        }

        // steps 2 and 3: revisit candidates and their registration
        bool find_edges(LoopClosureRegistrations &registrations)
        {
            LoopEdgeSearch search(segments_, registrations, params_, logger_, report_);
            if (params_.loop_closure_skip_blind_edges)
                search.protect_portions(windows_);
            const auto start = std::chrono::steady_clock::now();
            search.run();
            report_.search_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            loops_ = search.edges();
            tries_ = search.tries();
            if (!loops_.empty())
                return true;
            report_.outcome = "no_loops";
            log_info(logger_) << "loop closure: no loops accepted" << not_used_note();
            return false;
        }

        // step 4: the pose graph over the segments' poses, solved and pruned, and the check of its result
        bool solve()
        {
            if (!solve_and_prune_loop_pose_graph(initial_, loops_, params_, weights(), logger_, report_, optimized_, residuals_))
                return false;
            if (params_.loop_closure_time_support_limit && !take_out_edges_beyond_time_support())
                return false;
            if (level_)
                turn_upright(*level_, optimized_); // as one piece: the residuals stay
            report_.kept = loops_;
            report_.kept_residuals = residuals_;
            if (loop_pose_graph_plausible(initial_, optimized_, loops_, params_, report_.largest_segment_correction_m, &walk_))
                return true;
            report_.outcome = "implausible";
            log_warning(logger_) << "loop closure: the pose graph result is implausible (largest segment correction " << std::fixed
                                 << std::setprecision(2) << report_.largest_segment_correction_m << " m), discarded";
            return false;
        }

        // loop_closure_time_support_limit (change loop-edge-time-support-limit, design D1): of the edges whose time-support
        // residual is beyond its limit, the one furthest beyond it (the earlier reading on ties) taken out and the pose graph
        // solved again, until none is. false: no edge left (outcome all_dropped), or an edge that can't be read (outcome
        // time_support_information_missing)
        bool take_out_edges_beyond_time_support()
        {
            if (!report_.odometry_runs.empty() && !windows_have_node_times(windows_)) // no edge is read then
                log_warning(logger_) << "loop closure time-support limit: no loop edge can be read, a window has no poses or not one time per pose";
            const WindowPoses odometry = window_poses(windows_);
            for (;;)
            {
                const std::vector<LoopEdgeTimeSupportReading> readings = edge_time_support_readings(
                    odometry, corrected_poses(windows_, segments_, optimized_), windows_, segments_, loops_, tries_, report_.odometry_runs);
                if (!all_readable(readings))
                    return false;
                const std::optional<BeyondLimit> beyond = furthest_beyond_limit(readings);
                if (!beyond)
                    break;
                if (!take_out(*beyond))
                    return false;
                optimized_ = optimize_loop_pose_graph(initial_, loops_, params_, weights());
                residuals_ = loop_edge_residuals(initial_, optimized_, loops_);
            }
            log_info(logger_) << "loop closure time-support limit: " << report_.not_used_time_support.size() << " edge(s) not used";
            return true;
        }

        size_t edge_of(const LoopEdgeTimeSupportReading &r) const
        {
            const auto e = std::find_if(loops_.begin(), loops_.end(),
                                        [&](const LoopClosureEdge &l) { return l.i == r.i && l.j == r.j && l.cross_floor == r.cross_floor; });
            return static_cast<size_t>(e - loops_.begin());
        }

        bool all_readable(const std::vector<LoopEdgeTimeSupportReading> &readings)
        {
            for (const LoopEdgeTimeSupportReading &r : readings)
                if (!r.window_information)
                {
                    report_.outcome = "time_support_information_missing";
                    log_error(logger_) << "loop closure: loop_closure_time_support_limit needs the registrations' per-window information, which loop edge "
                                       << loop_edge_name(loops_[edge_of(r)]) << " does not have; loop closure not applied, trajectory unchanged";
                    return false;
                }
            return true;
        }

        std::optional<BeyondLimit> furthest_beyond_limit(const std::vector<LoopEdgeTimeSupportReading> &readings) const
        {
            std::optional<BeyondLimit> furthest;
            for (const LoopEdgeTimeSupportReading &r : readings)
            {
                if (!r.support.along_axis)
                    continue;
                const size_t e = edge_of(r);
                const double sigma = loop_edge_sigma_along(loops_[e], segments_[r.i].pose, report_.odometry_runs[r.run].axis, params_);
                const double limit = loop_edge_time_support_limit(sigma, params_);
                const double ratio = std::abs(r.support.residual_m) / limit;
                if (ratio > (furthest ? furthest->ratio : 1.0))
                    furthest = BeyondLimit{e, r, limit, ratio};
            }
            return furthest;
        }

        // false: no edge left
        bool take_out(const BeyondLimit &b)
        {
            const LoopOdometryRun &run = report_.odometry_runs[b.reading.run];
            log_info(logger_) << "loop closure time-support limit: loop edge " << loop_edge_name(loops_[b.edge]) << " not used: residual " << std::fixed
                              << std::setprecision(3) << b.reading.support.residual_m << " m along the weak run " << run.first_window << "-"
                              << run.last_window << " (limit " << b.limit_m << " m; " << b.reading.support.first_pose_residual_m
                              << " m at its first node)";
            report_.not_used_time_support.push_back({loops_[b.edge], b.reading, b.limit_m});
            const auto index = static_cast<std::ptrdiff_t>(b.edge);
            if (!report_.kept_match_tests.empty()) // one per kept edge
                report_.kept_match_tests.erase(report_.kept_match_tests.begin() + index);
            loops_.erase(loops_.begin() + index);
            if (!loops_.empty())
                return true;
            report_.outcome = "all_dropped";
            log_info(logger_) << "loop closure: no loops left";
            return false;
        }

        void apply()
        {
            report_.held_level = level_.has_value();
            if (level_)
                log_level();
            correct_nodes();
        }

        // step 5: the per-segment correction interpolated onto every node; the poses before it are kept
        void correct_nodes()
        {
            odometry_poses_ = window_poses(windows_);
            for (const Window &w : windows_)
                odometry_model_poses_.push_back(w.motion_model_poses);
            const WindowPoses corrected = corrected_poses(windows_, segments_, optimized_);
            for (size_t w = 0; w < windows_.size(); w++)
            {
                windows_[w].poses = corrected[w];
                windows_[w].motion_model_poses = corrected[w];
            }
            report_.edge_time_support =
                edge_time_support_readings(odometry_poses_, corrected, windows_, segments_, loops_, tries_, report_.odometry_runs);
        }

        // step 6: the fine-time placement of the eligible weak runs on the corrected windows; when it can't run, the poses
        // from before the node correction are put back
        bool place_in_fine_time(LoopFineTimeScores *scores)
        {
            std::vector<const LoopClosureTry *> kept_tries;
            for (const LoopClosureEdge &e : loops_)
                kept_tries.push_back(loop_edge_try(tries_, e));
            std::string why = "no source of score curves";
            if (scores && loop_fine_time_step(windows_, odometry_poses_, segments_, report_.odometry_runs, loops_, kept_tries, optimized_, params_, *scores,
                                              logger_, report_.fine_time, why))
                return true;
            for (size_t w = 0; w < windows_.size(); w++)
            {
                windows_[w].poses = odometry_poses_[w];
                windows_[w].motion_model_poses = odometry_model_poses_[w];
            }
            report_.held_level = false; // the level went with the correction
            report_.outcome = "fine_time_curves_unavailable";
            log_error(logger_) << "loop closure: the fine-time step can't run: " << why << "; loop closure not applied, trajectory unchanged";
            return false;
        }

        std::vector<Window> &windows_;
        const std::vector<LoopClosureSegment> &segments_;
        const OdometryConfig &params_;
        Logger &logger_;
        LoopClosureReport &report_;
        std::optional<LoopOdometryInformation> odometry_steps_; // loop_closure_odometry_from_readings
        std::vector<LoopClosureEdge> loops_;                    // the edges in use
        LoopEdgeTries tries_;
        std::optional<LoopLevel> level_;                   // loop_closure_hold_level
        std::vector<Eigen::Affine3d> initial_, optimized_; // the segments' poses before and after the pose graph
        std::vector<Eigen::Affine3d> walk_;                // ... without the loops: initial_, or held level and upright
        std::vector<LoopEdgeResidual> residuals_;          // of loops_, at optimized_
        WindowPoses odometry_poses_, odometry_model_poses_; // before the node correction
    };
} // namespace

LoopClosureSummary loop_closure_summary(const LoopClosureReport &report)
{
    LoopClosureSummary summary;
    summary.outcome = report.outcome;
    summary.held_level = report.held_level;
    if (summary.applied())
        for (const LoopClosureEdge &e : report.kept)
            summary.edges.push_back({e.i, e.j, e.cross_floor});
    return summary;
}

int close_loops(std::vector<Window> &windows, const std::vector<LoopClosureSegment> &segments, LoopClosureRegistrations &registrations,
                const OdometryConfig &params, Logger &logger, LoopClosureReport *report, LoopFineTimeScores *fine_time_scores)
{
    LoopClosureReport local;
    LoopClosureReport &rep = report ? *report : local;
    rep = LoopClosureReport{};
    if (static_cast<int>(windows.size()) < 2 * std::max(1, params.loop_closure_segment_windows))
        return 0;
    log_info(logger) << "loop closure START";
    if (refused_settings(params, logger, rep))
        return 0;
    LoopCloser closer(windows, segments, params, logger, rep);
    return closer.close(registrations, fine_time_scores) ? static_cast<int>(rep.kept.size()) : 0;
}
