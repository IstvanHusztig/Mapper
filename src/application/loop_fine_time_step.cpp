#include "loop_closure.h"
#include "loop_edge_reading.h"
#include "loop_fine_time.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <optional>
#include <string>

// The fine-time step on a run's data (loop_fine_time_step in loop_closure.h; the rules' pure parts: loop_fine_time.h)
namespace
{
    // one kept edge touching one weak run (rule 7)
    struct Touch
    {
        size_t edge = 0;
        int run = 0;       // into the readings rule's runs
        int eligible = -1; // into the eligible runs, -1 for a run that is not eligible
        bool target = false;
        Eigen::Vector3d axis = Eigen::Vector3d::UnitX(); // a
    };

    using NodePositions = std::vector<std::vector<Eigen::Vector3d>>; // per window

    // rule 2: a run uncertain enough to be placed, unless its travel was measured otherwise
    bool eligible_run(const LoopOdometryRun &run, const LoopFineTimeRule &rule, Logger &logger)
    {
        if (!(run.sigma_m >= rule.min_sigma_m))
            return false;
        if (!held_by_pattern(run))
            return true;
        log_info(logger) << "loop closure fine time: run windows " << run.first_window << "-" << run.last_window
                         << " left as the odometry placed it: the travel of " << run.travel_measured_windows << " of its " << run.weak_windows
                         << " weak windows was measured (surface pattern or place found again)";
        return false;
    }

    // the profile's readings: its largest offset, the windows without a surface of their own it moves, the longest time
    // without one
    void fill_run_statistics(LoopFineTimeRunReport &rr, const LoopWindowTimes &times)
    {
        const LoopFineTimeRun &run = rr.run;
        double gap = 0.0;
        for (int w = run.support_first; w <= run.support_last; w++)
        {
            const size_t j = static_cast<size_t>(w - run.support_first);
            const double off = rr.offsets_m[j];
            rr.largest_offset_m = std::max(rr.largest_offset_m, std::abs(off));
            if (!rr.supported[j] && off != 0.0)
            {
                rr.unsupported_moved++;
                rr.unsupported_largest_m = std::max(rr.unsupported_largest_m, std::abs(off));
            }
            if (w < run.first_window || w > run.last_window)
                continue;
            rr.run_windows++;
            rr.supported_in_run += rr.supported[j] != 0;
            gap = rr.supported[j] ? 0.0 : gap + (times.end[w] - times.start[w]);
            rr.longest_unsupported_s = std::max(rr.longest_unsupported_s, gap);
        }
    }

    // rules 5 and 6: the windows a surface across the passage supports, and the profile of offsets their curves give
    void fit_profile(LoopFineTimeRunReport &rr, const LoopFineTimeRule &rule)
    {
        const LoopFineTimeCurves &c = rr.curves;
        std::vector<std::vector<double>> E(c.windows.size(), std::vector<double>(c.grid.size(), 0.0));
        for (size_t j = 0; j < c.windows.size(); j++)
        {
            const LoopFineTimeWindowCurves &wc = c.windows[j];
            const bool supported =
                !wc.training.empty() && *std::max_element(wc.training_matched.begin(), wc.training_matched.end()) >= rule.min_matched;
            rr.supported.push_back(supported);
            if (supported)
                E[j] = wc.training;
        }
        rr.offset_index = fine_time_profile(E, c.grid, rule);
        for (const int k : rr.offset_index)
            rr.offsets_m.push_back(c.grid[k]);
    }

    // the mean score of the patches held out, without the profile and with it
    void score_held_out(LoopFineTimeRunReport &rr)
    {
        const LoopFineTimeCurves &c = rr.curves;
        const int zero = fine_time_zero_index(c.grid);
        std::vector<double> before, after;
        for (size_t j = 0; j < c.windows.size(); j++)
            if (!c.windows[j].held_out.empty())
            {
                before.push_back(c.windows[j].held_out[zero]);
                after.push_back(c.windows[j].held_out[rr.offset_index[j]]);
            }
        rr.held_out_windows = static_cast<int>(before.size());
        if (before.empty())
            return;
        rr.held_out_before = fine_time_mean(before);
        rr.held_out_after = fine_time_mean(after);
    }

    // conditions 1 to 3 of rule 8: whether the run's profile may be applied (status "candidate"), or why not
    void judge_profile(LoopFineTimeRunReport &rr)
    {
        const bool moved = std::any_of(rr.offsets_m.begin(), rr.offsets_m.end(), [](double d) { return d != 0.0; });
        if (rr.supported_in_run == 0)
            rr.cause = "no surface across the passage seen by another visit";
        else if (!moved)
        {
            rr.status = "unchanged";
            rr.cause = "the profile is zero";
        }
        else if (rr.held_out_windows == 0)
            rr.cause = "no held-out score";
        else if (!(rr.held_out_after < rr.held_out_before))
            rr.cause = "held-out not better";
        else
            rr.status = "candidate";
    }

    // an eligible run with its curves (rules 5, 6 and conditions 1 to 3 of rule 8)
    LoopFineTimeRunReport run_report(const LoopFineTimeRun &run, const LoopFineTimeCurves &curves, double largest_axis_angle_deg,
                                     const LoopWindowTimes &times, const LoopFineTimeRule &rule)
    {
        LoopFineTimeRunReport rr;
        rr.run = run;
        rr.largest_axis_angle_deg = largest_axis_angle_deg;
        rr.status = "not timed";
        for (int w = run.support_first; w <= run.support_last; w++)
        {
            rr.start_s.push_back(times.start[w]);
            rr.middle_s.push_back(times.middle[w]);
        }
        if (run.overlap)
        {
            rr.cause = "supports overlap";
            return rr;
        }
        rr.scored = true;
        rr.curves = curves;
        fit_profile(rr, rule);
        score_held_out(rr);
        fill_run_statistics(rr, times);
        judge_profile(rr);
        return rr;
    }

    // rule 7: a window is blind when it lies in an eligible run's support (any of them) and is unsupported there; a run
    // without scores (its support overlaps another's) has no supported window
    std::vector<char> blind_windows(const std::vector<LoopFineTimeRunReport> &reports, size_t windows)
    {
        std::vector<char> blind(windows, 0);
        for (const LoopFineTimeRunReport &rr : reports)
            for (int w = rr.run.support_first; w <= rr.run.support_last; w++)
                blind[w] = 1;
        for (const LoopFineTimeRunReport &rr : reports)
            for (int w = rr.run.support_first; rr.scored && w <= rr.run.support_last; w++)
                if (rr.supported[w - rr.run.support_first])
                    blind[w] = 0;
        return blind;
    }

    void log_run(const LoopFineTimeRunReport &rr, const LoopWindowTimes &times, Logger &logger)
    {
        const LoopFineTimeRun &r = rr.run;
        const double t0 = times.start[0];
        auto line = log_info(logger);
        line << "loop closure fine time: run windows " << r.first_window << "-" << r.last_window << " (t " << std::fixed << std::setprecision(2)
             << times.start[r.first_window] - t0 << "-" << times.end[r.last_window] - t0 << " s), support " << r.support_first << "-" << r.support_last
             << ", axis " << std::setprecision(3) << r.axis.x() << " " << r.axis.y() << " " << r.axis.z() << ", largest axis angle "
             << std::setprecision(1) << rr.largest_axis_angle_deg << " deg, sigma " << std::setprecision(2) << r.sigma_m << " m: " << rr.status;
        if (!rr.cause.empty())
            line << " (" << rr.cause << ")";
        if (!rr.scored)
            return;
        line << "; " << rr.curves.reference_patches << " reference patches, supported " << rr.supported_in_run << " of " << rr.run_windows
             << " run windows, longest unsupported " << rr.longest_unsupported_s << " s, largest offset " << std::setprecision(3) << rr.largest_offset_m
             << " m, " << rr.unsupported_moved << " unsupported moved (largest " << rr.unsupported_largest_m << " m), held-out ";
        if (rr.held_out_windows > 0)
            line << std::setprecision(4) << std::sqrt(rr.held_out_before) << " -> " << std::sqrt(rr.held_out_after) << " m (RMS over "
                 << rr.held_out_windows << " windows)";
        else
            line << "none";
    }

    void log_edge(const LoopFineTimeEdgeRow &row, const LoopOdometryRun &r, Logger &logger)
    {
        auto line = log_info(logger);
        line << "loop closure fine time edge " << row.i << (row.cross_floor ? " => " : " -> ") << row.j << " (" << (row.target ? "target" : "source")
             << ", run " << r.first_window << "-" << r.last_window << "): first pose " << std::fixed << std::setprecision(3) << row.first_pose_m
             << " m, time support ";
        if (std::isfinite(row.rho_before_m))
            line << row.rho_before_m << " -> " << row.rho_after_m << " m";
        else
            line << "none (no information along the axis)";
        line << ", limit " << row.limit_m << " m, informed ";
        if (std::isfinite(row.informed_share))
            line << std::setprecision(2) << row.informed_share;
        else
            line << "-";
        line << ", " << (row.cls == FineTimeEdgeClass::none ? "no class (run without scores)" : fine_time_edge_class_name(row.cls));
        if (row.stopped_run)
            line << " (it contradicted the run's profile and stopped it; read here without that profile)";
    }

    class FineTimeStep
    {
    public:
        // odometry: every window's poses before the node correction; tries: each kept edge's registration
        struct Input
        {
            std::vector<Window> &windows;
            const WindowPoses &odometry;
            const std::vector<LoopClosureSegment> &segments;
            const std::vector<LoopOdometryRun> &runs;
            const std::vector<LoopClosureEdge> &kept;
            const std::vector<const LoopClosureTry *> &tries;
            const OdometryConfig &params;
        };

        FineTimeStep(const Input &in, Logger &logger, LoopFineTimeReport &report)
            : in_(in), rule_(loop_fine_time_rule(in.params)), logger_(logger), report_(report), corrected_(window_poses(in.windows)),
              reader_(in.windows, in.segments, in.odometry, corrected_), times_(reader_.times())
        {
            report_.time_origin_s = times_.start[0];
        }

        // false (and why): the curves can't be had
        bool run(const std::vector<Eigen::Affine3d> &segment_poses, LoopFineTimeScores &scores, std::string &why)
        {
            find_eligible_runs();
            report_.ran = true;
            log_info(logger_) << "loop closure fine time: " << in_.runs.size() << " weak run(s), " << eligible_.size() << " eligible (sigma >= "
                              << rule_.min_sigma_m << " m)";
            if (eligible_.empty())
                return true;
            std::vector<LoopFineTimeCurves> curves; // rules 4 and 5
            const LoopFineTimeQuery query{in_.windows, in_.odometry, segment_poses, eligible_};
            if (!scores.curves(query, curves, why) || !fine_time_curves_fit(eligible_, curves, rule_, why))
                return false;
            for (size_t e = 0; e < eligible_.size(); e++)
                report_.runs.push_back(run_report(eligible_[e], curves[e], in_.runs[eligible_[e].run].largest_axis_angle_deg, times_, rule_));
            find_touches();
            apply_profiles(choose_profiles());
            for (const LoopFineTimeRunReport &rr : report_.runs)
                log_run(rr, times_, logger_);
            for (const LoopFineTimeEdgeRow &row : report_.edges)
                log_edge(row, in_.runs[row.run], logger_);
            return true;
        }

    private:
        // rule 2: the eligible runs, their supports and axes
        void find_eligible_runs()
        {
            eligible_of_.assign(in_.runs.size(), -1);
            std::vector<std::pair<int, int>> bounds;
            std::vector<int> of_run;
            for (size_t r = 0; r < in_.runs.size(); r++)
                if (eligible_run(in_.runs[r], rule_, logger_))
                {
                    eligible_of_[r] = static_cast<int>(of_run.size());
                    of_run.push_back(static_cast<int>(r));
                    bounds.emplace_back(in_.runs[r].first_window, in_.runs[r].last_window);
                }
            const std::vector<FineTimeSupport> supports = fine_time_supports(bounds, static_cast<int>(in_.windows.size()), rule_);
            for (size_t e = 0; e < of_run.size(); e++)
            {
                const LoopOdometryRun &r = in_.runs[of_run[e]];
                LoopFineTimeRun f;
                f.run = of_run[e];
                f.first_window = r.first_window;
                f.last_window = r.last_window;
                f.support_first = supports[e].first_window;
                f.support_last = supports[e].last_window;
                f.overlap = supports[e].overlap;
                f.sigma_m = r.sigma_m;
                f.pin_begin_s = times_.start[f.support_first];
                f.pin_end_s = times_.end[f.support_last];
                f.axis_odometry = r.axis;
                f.axis = reader_.turned_axis(r);
                eligible_.push_back(f);
            }
        }

        // rule 7: every kept edge touching a run, along that run's axis
        void find_touches()
        {
            for (size_t k = 0; k < in_.kept.size(); k++)
                for (size_t r = 0; r < in_.runs.size(); r++)
                    if (const std::optional<Touch> t = touch_of(k, r))
                        touches_.push_back(*t);
            stopped_.assign(touches_.size(), 0);
            blind_ = blind_windows(report_.runs, in_.windows.size());
        }

        std::optional<Touch> touch_of(size_t edge, size_t run) const
        {
            const LoopClosureSegment &source = in_.segments[in_.kept[edge].j];
            const int target_window = in_.segments[in_.kept[edge].i].first_window;
            const int e = eligible_of_[run];
            const int lo = e >= 0 ? eligible_[e].support_first : in_.runs[run].first_window;
            const int hi = e >= 0 ? eligible_[e].support_last : in_.runs[run].last_window;
            const bool on_source = source.first_window <= hi && lo <= source.last_window;
            const bool on_target = e >= 0 && lo <= target_window && target_window <= hi;
            if (!on_source && !on_target)
                return std::nullopt;
            return Touch{edge, static_cast<int>(run), e, !on_source, e >= 0 ? eligible_[e].axis : reader_.turned_axis(in_.runs[run])};
        }

        // the nodes' positions with the profiles of the runs in the set
        NodePositions positions_with(const std::vector<bool> &set) const
        {
            NodePositions p(in_.windows.size());
            for (size_t w = 0; w < p.size(); w++)
                for (const Eigen::Affine3d &pose : corrected_[w])
                    p[w].push_back(pose.translation());
            for (size_t e = 0; e < eligible_.size(); e++)
                if (set[e])
                    move_by_profile(report_.runs[e], p);
            return p;
        }

        void move_by_profile(const LoopFineTimeRunReport &rr, NodePositions &p) const
        {
            const Eigen::Vector3d &a = rr.run.axis;
            for (int w = rr.run.support_first; w <= rr.run.support_last; w++)
                for (size_t n = 0; n < p[w].size(); n++)
                {
                    const double d =
                        fine_time_offset_at(in_.windows[w].timestamps[n].first, rr.run.pin_begin_s, rr.run.pin_end_s, rr.middle_s, rr.offsets_m);
                    p[w][n] = Eigen::Vector3d(p[w][n].x() + d * a.x(), p[w][n].y() + d * a.y(), p[w][n].z() + d * a.z());
                }
        }

        // rule 7's table with the profiles of the runs in the set, and the readings that contradict one of them (its run and
        // the edge's name)
        std::vector<std::pair<int, std::string>> read_edges(const std::vector<bool> &set)
        {
            const NodePositions placed = positions_with(set);
            std::vector<std::pair<int, std::string>> contradicted;
            report_.edges.clear();
            for (size_t k = 0; k < touches_.size(); k++)
            {
                const Touch &t = touches_[k];
                LoopFineTimeEdgeRow row = edge_row(t, placed);
                if (row.cls == FineTimeEdgeClass::contradicted && set[t.eligible])
                {
                    contradicted.emplace_back(t.eligible, loop_edge_name(in_.kept[t.edge], " "));
                    stopped_[k] = 1;
                }
                row.stopped_run = stopped_[k] != 0;
                report_.edges.push_back(row);
            }
            return contradicted;
        }

        LoopFineTimeEdgeRow edge_row(const Touch &t, const NodePositions &placed) const
        {
            const LoopClosureEdge &e = in_.kept[t.edge];
            const LoopClosureSegment &source = in_.segments[e.j];
            const Eigen::Vector3d &a0 = in_.runs[t.run].axis;
            const LoopEdgeTimeSupport before = reader_.read(e, in_.tries[t.edge], a0, t.axis);
            LoopFineTimeEdgeRow row;
            row.i = e.i;
            row.j = e.j;
            row.cross_floor = e.cross_floor;
            row.run = t.run;
            row.eligible = t.eligible >= 0;
            row.target = t.target;
            row.first_window = source.first_window;
            row.last_window = source.last_window;
            row.first_pose_m = before.first_pose_residual_m;
            row.rho_before_m = before.residual_m;
            row.rho_after_m = reader_.read(e, in_.tries[t.edge], a0, t.axis, &placed).residual_m;
            row.shares = before.shares;
            row.sigma_a_m = loop_edge_sigma_along(e, in_.segments[e.i].pose, a0, in_.params);
            row.limit_m = loop_edge_time_support_limit(row.sigma_a_m, in_.params);
            if (t.eligible >= 0 && report_.runs[t.eligible].scored)
                classify(row);
            return row;
        }

        void classify(LoopFineTimeEdgeRow &row) const
        {
            if (row.shares.empty()) // no information along the axis
            {
                row.cls = FineTimeEdgeClass::unconfirmed;
                return;
            }
            std::vector<double> informed;
            for (int w = row.first_window; w <= row.last_window; w++)
                if (!blind_[w])
                    informed.push_back(row.shares[w - row.first_window]);
            row.informed_share = fine_time_pairwise_sum(informed.data(), informed.size());
            row.cls = fine_time_edge_class(row.informed_share, row.rho_before_m, row.rho_after_m, row.limit_m, rule_);
        }

        // rule 8: candidates leave the set while an edge contradicts them; the rest are applied
        std::vector<bool> choose_profiles()
        {
            std::vector<bool> set;
            for (const LoopFineTimeRunReport &rr : report_.runs)
                set.push_back(rr.status == "candidate");
            const std::vector<std::string> removed_by = fine_time_apply_rule(set, [this](const std::vector<bool> &s) { return read_edges(s); });
            for (size_t e = 0; e < report_.runs.size(); e++)
            {
                LoopFineTimeRunReport &rr = report_.runs[e];
                if (rr.status != "candidate")
                    continue;
                rr.status = set[e] ? "applied" : "not applied";
                rr.cause = set[e] ? "" : "edge " + removed_by[e] + " contradicted";
            }
            return set;
        }

        void apply_profiles(const std::vector<bool> &set)
        {
            const NodePositions placed = positions_with(set);
            for (size_t e = 0; e < eligible_.size(); e++)
                for (int w = eligible_[e].support_first; set[e] && w <= eligible_[e].support_last; w++)
                {
                    Window &window = in_.windows[w];
                    for (size_t n = 0; n < window.poses.size(); n++)
                        window.poses[n].translation() = placed[w][n];
                    window.motion_model_poses = window.poses;
                }
        }

        const Input in_;
        const LoopFineTimeRule rule_;
        Logger &logger_;
        LoopFineTimeReport &report_;
        const WindowPoses corrected_; // the poses the step starts from
        const LoopEdgeReader reader_;
        const LoopWindowTimes &times_;
        std::vector<int> eligible_of_; // per weak run, -1: not eligible
        std::vector<LoopFineTimeRun> eligible_;
        std::vector<Touch> touches_;
        std::vector<char> stopped_; // per touch: it contradicted a profile in some round
        std::vector<char> blind_;   // per window
    };

    // whether the step's input fits together; why: what doesn't
    bool input_fits(const FineTimeStep::Input &in, std::string &why)
    {
        if (in.windows.empty() || in.odometry.size() != in.windows.size() || in.tries.size() != in.kept.size())
        {
            why = "the windows or edges given to the fine-time step don't fit";
            return false;
        }
        for (size_t w = 0; w < in.windows.size(); w++)
        {
            const size_t nodes = in.windows[w].poses.size();
            if (nodes == 0 || in.windows[w].timestamps.size() != nodes || in.odometry[w].size() != nodes)
            {
                why = "window " + std::to_string(w) + " has no nodes or no time for each";
                return false;
            }
        }
        return true;
    }
} // namespace

bool loop_fine_time_step(std::vector<Window> &windows, const std::vector<std::vector<Eigen::Affine3d>> &odometry_poses,
                         const std::vector<LoopClosureSegment> &segments, const std::vector<LoopOdometryRun> &runs,
                         const std::vector<LoopClosureEdge> &kept, const std::vector<const LoopClosureTry *> &kept_tries,
                         const std::vector<Eigen::Affine3d> &segment_poses, const OdometryConfig &params, LoopFineTimeScores &scores, Logger &logger,
                         LoopFineTimeReport &report, std::string &why)
{
    const auto clock_start = std::chrono::steady_clock::now();
    report = LoopFineTimeReport{};
    const FineTimeStep::Input input{windows, odometry_poses, segments, runs, kept, kept_tries, params};
    if (!input_fits(input, why) || !FineTimeStep(input, logger, report).run(segment_poses, scores, why))
        return false;
    report.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - clock_start).count();
    log_info(logger) << "loop closure fine time: step " << std::fixed << std::setprecision(1) << report.seconds << " s";
    return true;
}
