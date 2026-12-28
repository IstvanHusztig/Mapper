#include "passage_stage.h"

#include "passage_checks.h"
#include "passage_inputs.h"
#include "passage_portions.h"
#include "passage_rests.h"
#include "passage_stations.h"
#include "revisit_carry.h"
#include "revisit_fit.h"
#include "revisit_witness.h"
#include "revisit_patches.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iomanip>
#include <map>
#include <new>
#include <optional>
#include <stdexcept>
#include <sstream>
#include <utility>

using namespace passage_inputs;

namespace
{
    // the one place the stage writes the windows (design D5): every node's pose from `track`, the motion-model poses with
    // them. It allocates nothing (the vectors keep their sizes), so a portion can be undone with it after a failed allocation
    void write_track(std::vector<Window> &windows, const RevisitTrack &track)
    {
        std::size_t n = 0;
        for (const Window &w : windows)
            n += w.poses.size();
        if (track.t.size() != n || track.R.size() != n || track.p.size() != n)
            throw std::logic_error("passage fit: the written trajectory has " + std::to_string(track.t.size()) + " nodes, the windows " + std::to_string(n));
        std::size_t k = 0;
        for (Window &w : windows)
        {
            for (Eigen::Affine3d &pose : w.poses)
            {
                pose.linear() = track.R[k];
                pose.translation() = track.p[k];
                k++;
            }
            w.motion_model_poses = w.poses;
        }
    }

    // what stops one portion (not the stage) other than memory: thrown inside the portion, caught at its end
    struct PortionStop
    {
        std::string reason;
    };

    // the stations' tables, the files tools/passage_stations.py writes with --out (and the joins of its log), at full
    // precision: passage_stretches (stretches.csv), passage_faces_<n> (faces_<n>.csv), passage_ties_<n> (ties_<n>.csv),
    // passage_placement_<n> (placement_<n>.csv), passage_joins_<n> (its "join view" lines), passage_stations_nodes (the
    // node positions of its trajectory folder)
    void report_stations(const PassageTrack &track, const PassageStationsResult &st, PassageReport *report, Logger &logger)
    {
        PassageReportTable stretches{"passage_stretches", {"stretch", "t_first", "t_last", "direction_x", "direction_y", "weak_windows", "placement_file"}, {}};
        for (std::size_t i = 0; i < st.placed.size(); i++)
        {
            const PassageStretchResult &r = st.placed[i];
            const std::string n = std::to_string(i);
            stretches.rows.push_back({n, num(track.start[static_cast<std::size_t>(r.stretch.first)]), num(track.end[static_cast<std::size_t>(r.stretch.last)]),
                                      num(r.stretch.direction.x()), num(r.stretch.direction.y()), std::to_string(r.stretch.weak),
                                      "passage_placement_" + n + ".csv"});

            PassageReportTable faces{"passage_faces_" + n, {"t", "d", "kind", "n", "across", "vertical", "mad"}, {}};
            for (const SliceFace &f : r.faces)
                faces.rows.push_back({num(f.t), num(f.d), f.far ? "far" : "near", std::to_string(f.n), num(f.across), num(f.vertical), num(f.mad)});
            keep(report, faces, logger);

            PassageReportTable ties{"passage_ties_" + n, {"ta", "tb", "shift", "sigma"}, {}};
            for (const StationTie &x : r.used)
                ties.rows.push_back({num(x.ta), num(x.tb), num(x.shift), num(x.sigma)});
            keep(report, ties, logger);

            PassageReportTable placement{"passage_placement_" + n, {"t", "x", "sigma", "odometry", "kind"}, {}};
            for (std::size_t k = 0; k < r.grid.size(); k++)
                placement.rows.push_back({num(r.grid[k]), num(r.x[k]), num(r.sigma[k]), num(r.along[k]),
                                          passage_step_name(r.kind[std::min(k, r.kind.size() - 1)])});
            keep(report, placement, logger);

            PassageReportTable joins{"passage_joins_" + n, {"view", "to_view", "shift", "faces", "rms", "one_closing_wall", "predicted", "sigma"}, {}};
            for (const PassageJoin &j : r.maps.joins)
                joins.rows.push_back({std::to_string(j.b), std::to_string(j.a), num(j.shift), std::to_string(j.matches), num(j.rms), j.single ? "yes" : "no",
                                      j.has_place ? num(j.predicted) : "", j.has_place ? num(j.sigma) : ""});
            keep(report, joins, logger);
        }
        keep(report, stretches, logger);

        PassageReportTable nodes{"passage_stations_nodes", {"node", "t", "x", "y", "z"}, {}};
        nodes.rows.reserve(st.positions.size());
        for (std::size_t k = 0; k < st.positions.size(); k++)
            nodes.rows.push_back({std::to_string(k), num(track.t[k]), num(st.positions[k].x()), num(st.positions[k].y()), num(st.positions[k].z())});
        keep(report, nodes, logger);
    }

    // ---- the portions' loop (design D5, D6, D7) ---------------------------------------------------------------------

    std::string fixed_text(double v, int digits)
    {
        std::ostringstream s;
        s << std::fixed << std::setprecision(digits) << v;
        return s.str();
    }

    std::string stretches_text(const std::vector<int> &stretches)
    {
        std::string s;
        for (std::size_t i = 0; i < stretches.size(); i++)
            s += (i ? " " : "") + std::to_string(stretches[i]);
        return s;
    }

    // revisit_fit.csv of the Python (write_fit), at full precision: per knot the move and the turn against the portion's
    // start in the axes vertical, along, sideways, the sigmas, and where the prior holds against the pairs
    PassageReportTable knot_table(const std::string &name, const RevisitFitResult &res, const RevisitTrack &start)
    {
        PassageReportTable t{name, {"t", "chain", "gauge", "still", "path_m"}, {}};
        for (const std::string what : {"move_", "turn_about_", "sigma_", "sigma_about_", "prior_holds_", "prior_holds_about_"})
            for (const char *a : REVISIT_AXES)
                t.columns.push_back(what + a + (what == "move_" || what == "sigma_" ? "_m" : (what == "turn_about_" || what == "sigma_about_" ? "_deg" : "")));
        const RevisitKnots &kn = res.knots;
        const Eigen::Vector3d up(0.0, 0.0, 1.0);
        for (int q = 0; q < kn.K(); q++)
        {
            const std::size_t k = static_cast<std::size_t>(q);
            const std::size_t node = std::min(passage_np::searchsorted_left(start.t, kn.time[k]), start.t.size() - 1);
            const Eigen::Vector3d moved = res.pose.p[node] - start.p[node];
            const Eigen::Vector3d turned = revisit_rot_log(res.pose.R[node] * start.R[node].transpose());
            const Eigen::Vector3d axes[3] = {up, res.travel[k], up.cross(res.travel[k])};
            std::vector<std::string> r{num(kn.time[k]), std::to_string(kn.chain[k]), q == res.gauge ? "1" : "0", res.still[k] ? "1" : "0", num(res.path[k])};
            for (const Eigen::Vector3d &e : axes)
                r.push_back(num(e.dot(moved)));
            for (const Eigen::Vector3d &e : axes)
                r.push_back(num(passage_np::degrees(e.dot(turned))));
            for (std::size_t c = 0; c < 6; c++)
                r.push_back(res.sigma.empty() ? "nan" : num(c < 3 ? res.sigma[k][c] : passage_np::degrees(res.sigma[k][c])));
            for (std::size_t c = 0; c < 6; c++)
                r.push_back(res.weak.empty() ? "" : (res.weak[k][c] ? "1" : "0"));
            t.rows.push_back(std::move(r));
        }
        return t;
    }

    // revisit_updates.csv of the Python (write_updates), at full precision, with the stage of the schedule first
    void add_update_rows(PassageReportTable &t, const char *stage, const RevisitFitResult &res)
    {
        if (t.columns.empty())
        {
            t.columns = {"stage", "level", "iteration", "scale", "factor", "knots_over_cap", "cap_m"};
            for (const char *k : {"along", "side", "up", "turn"})
                for (const char *x : {"max", "t"})
                    t.columns.push_back(std::string("wanted_") + k + "_" + x);
            for (const char *source : REVISIT_SOURCES)
            {
                std::string n;
                for (const char c : std::string(source))
                    if (c != '\'')
                        n += c == ' ' ? '_' : c;
                for (const char *x : {"before", "predicted", "after"})
                    t.columns.push_back("cost_" + n + "_" + x);
            }
            t.columns.push_back("top");
        }
        for (const RevisitUpdateReading &u : res.updates)
        {
            std::vector<std::string> r{stage, std::to_string(u.level), std::to_string(u.iteration), num(u.scale), num(u.factor), std::to_string(u.over), num(u.cap_m)};
            for (const auto &[v, at] : u.wanted)
            {
                r.push_back(num(v));
                r.push_back(num(at));
            }
            for (std::size_t s = 0; s < REVISIT_SOURCES.size(); s++)
            {
                r.push_back(num(u.cost[s].first));
                r.push_back(num(u.cost[s].second));
                const double after = s == 0 ? u.pairs_after : u.after[s];
                r.push_back(s == 0 || !std::isnan(after) ? num(after) : "");
            }
            std::string top;
            for (std::size_t i = 0; i < u.top.size(); i++)
                top += (i ? "; " : "") + revisit_py_format(u.top[i].t, ".1f") + " s x" + revisit_py_format(u.top[i].ratio, ".2f") + " " + u.top[i].what;
            r.push_back(top);
            t.rows.push_back(std::move(r));
        }
    }

    // revisit_pieces.csv of the Python (PIECE_COLUMNS), at full precision
    PassageReportTable piece_table(const std::string &name, const std::vector<RevisitPiece> &pieces)
    {
        PassageReportTable t{name,
                             {"side", "t_end", "handle_t0", "handle_t1", "handle_nodes", "nodes", "t_far", "shift_x_m", "shift_y_m", "shift_z_m", "turn_x_deg",
                              "turn_y_deg", "turn_vertical_deg", "spread_deg", "farthest_m", "lever_m", "blend_rate_deg_s", "across_x_m", "across_y_m", "across_z_m",
                              "across_rx_deg", "across_ry_deg", "across_rz_deg", "warn_move", "warn_turn"},
                             {}};
        for (const RevisitPiece &p : pieces)
        {
            std::vector<std::string> r{p.side, num(p.t_end), num(p.handle_t0), num(p.handle_t1), std::to_string(p.handle_nodes), std::to_string(p.nodes), num(p.t_far)};
            for (int c = 0; c < 3; c++)
                r.push_back(num(p.shift[c]));
            for (int c = 0; c < 3; c++)
                r.push_back(num(p.turn_deg[c]));
            for (const double v : {p.spread_deg, p.far_m, p.lever_m, p.blend_rate_deg_s})
                r.push_back(num(v));
            for (const double v : p.across)
                r.push_back(num(v));
            r.push_back(p.warn_move ? "1" : "0");
            r.push_back(p.warn_turn ? "1" : "0");
            t.rows.push_back(std::move(r));
        }
        return t;
    }

    // pieces_text of the chain
    std::vector<std::string> pieces_text(const std::vector<RevisitPiece> &pieces)
    {
        std::vector<std::string> out;
        for (const RevisitPiece &p : pieces)
        {
            const auto f = [](double v, const char *spec) { return revisit_py_format(v, spec); };
            out.push_back("the walk " + p.side + " the range (" + std::to_string(p.nodes) + " nodes) moved with the handle " + f(p.handle_t0, ".1f") + "-" +
                          f(p.handle_t1, ".1f") + " s: shift " + f(p.shift.x(), "+.3f") + " " + f(p.shift.y(), "+.3f") + " " + f(p.shift.z(), "+.3f") +
                          " m, turn about the vertical " + f(p.turn_deg.z(), "+.3f") + " deg, tilt " + f(p.turn_deg.x(), "+.3f") + " " + f(p.turn_deg.y(), "+.3f") +
                          " deg, the rotation's spread " + f(p.spread_deg, ".3f") + " deg, its lever to the farthest node (" + f(p.far_m, ".1f") + " m) " +
                          f(p.lever_m * 100, ".1f") + " cm, the blend's largest rate " + f(p.blend_rate_deg_s, ".3f") + " deg/s");
            if (p.warn_move)
                out.push_back("WARNING: the walk " + p.side + " the range is shifted beyond the fit's warning size");
            if (p.warn_turn)
                out.push_back("WARNING: the walk " + p.side + " the range is turned with a lever of " + f(p.lever_m * 100, ".1f") + " cm, beyond the fit's warning size");
        }
        return out;
    }

    // witness_text of the chain
    std::vector<std::string> witness_text(const RevisitWitness &w, const RevisitWitnessRule &rule)
    {
        std::vector<std::string> out;
        const auto cm = [](double v) { return std::isfinite(v) ? revisit_py_format(v * 100, "+.1f") : std::string("NOT MEASURED"); };
        for (const RevisitWitnessDirection &d : w.directions)
            out.push_back(d.judged ? d.axis + ": before " + cm(d.before) + " cm (sigma " + revisit_py_format(d.sigma_start * 100, ".1f") + ", " +
                                         std::to_string(d.n_start) + " pairs), after " + cm(d.after) + " cm (sigma " + revisit_py_format(d.sigma_result * 100, ".1f") +
                                         ", " + std::to_string(d.n_result) + " pairs): " + (d.worse ? "WORSE" : "not worse")
                                   : d.axis + ": not judged, " + d.why);
        std::string worse;
        for (std::size_t i = 0; i < w.worse.size(); i++)
            worse += (i ? ", " : "") + w.worse[i];
        out.push_back("witness: " + w.outcome + (worse.empty() ? "" : " in " + worse) +
                      (w.outcome == "supported"          ? " (along the travel is judged and nothing is worse)"
                       : w.outcome == "not judged along" ? " (published, not counted as support)"
                                                         : " (a judged direction's displacement grew by more than " + revisit_py_format(rule.witness_worse_m * 100, "g") +
                                                               " cm and " + revisit_py_format(rule.witness_sigmas, "g") + " sigmas): not published"));
        return out;
    }

    // what one portion came to (the chain's res of fit_portion)
    struct PortionDone
    {
        PassagePortionOutcome outcome;
        std::vector<int> stretches;
        std::string witness;                // the witness's outcome, empty where it was not read
        std::optional<double> wall_s, peak_gb;
    };

    // a portion whose outcome is final: its tables go to the report. The pieces last (code review R57): a report that fails
    // on a table can take none back, so the table handed first is the one that stays; the pieces (the walk this portion
    // wrote) must not stand for a write that is undone, while the knots and the updates are what a fit stopped on the way
    // reports anyway (design D6). The memory for the fit's state is taken before the first table: after them nothing may fail
    void hand_out_portion(int portion, const std::vector<PassageReportTable> &tables, std::optional<RevisitStateFile> &state,
                          const PassageStageOptions &options, PassageReport *report, Logger &logger)
    {
        std::string state_name;
        if (state)
        {
            state_name = "passage_fit_state_p" + std::to_string(portion);
            options.states_out->reserve(options.states_out->size() + 1);
        }
        for (const PassageReportTable &table : tables)
            keep(report, table, logger);
        if (state)
            options.states_out->emplace_back(std::move(state_name), std::move(*state));
    }

    // portion_result_text of the chain
    std::vector<std::string> result_text(const PortionDone &d)
    {
        const PassagePortionOutcome &o = d.outcome;
        const std::string head = "portion " + std::to_string(o.portion) + " (" + revisit_py_format(o.t_begin_s, ".1f") + "-" + revisit_py_format(o.t_end_s, ".1f") +
                                 " s, stretches " + stretches_text(d.stretches) + "): ";
        std::vector<std::string> out;
        if (o.status == "published")
            out.push_back(head + "published, witness: " + o.reason);
        else if (o.status == "contradicted")
            out.push_back(head + "NOT PUBLISHED, its start stands: the witness contradicts it, " + o.reason);
        else if (o.status == "stopped")
            out.push_back(head + "NOT PUBLISHED, its start stands: " + o.reason);
        else if (o.status == "refused")
            out.push_back(head + "NOT FITTED, refused for its size, its start stands: " + o.reason);
        else
            out.push_back(head + "not fitted, its start stands: " + o.reason);
        if (d.wall_s)
            out.push_back("  time " + revisit_py_format(*d.wall_s / 60.0, ".1f") + " min" +
                          (d.peak_gb ? ", peak memory " + revisit_py_format(*d.peak_gb, ".1f") + " GB" : std::string(", peak memory NOT MEASURED")));
        return out;
    }
} // namespace

std::string passage_clock_refusal(const Imu &imu, double first_node_t, double last_node_t, double limit_s)
{
    if (imu.empty())
        return "no IMU samples";
    const double imu_t0 = imu.front().timestamps.first, imu_t1 = imu.back().timestamps.first;
    std::ostringstream s;
    s << std::fixed << std::setprecision(4);
    if (std::abs(imu_t0) > limit_s)
    {
        s << "the IMU starts " << imu_t0 << " s from the windows' clock's zero, beyond " << limit_s
          << " s; the stage's times are counted from its first sample and would be shifted by that much";
        return s.str();
    }
    if (first_node_t < imu_t0 - limit_s || last_node_t > imu_t1 + limit_s)
    {
        s << "the nodes (" << first_node_t << "-" << last_node_t << " s) lie outside the IMU's samples (" << imu_t0 << "-" << imu_t1
          << " s) by more than " << limit_s << " s: the IMU's and the windows' clocks do not agree";
        return s.str();
    }
    return {};
}

PassageDecision passage_settle(std::vector<Window> &windows, RevisitTrack &current, const RevisitTrack &written,
                               const std::optional<RevisitBetween> &on_start, const std::optional<RevisitBetween> &on_result)
{
    PassageDecision d;
    const RevisitWitnessRule wrule;
    if (on_start && on_result)
        d.witness = revisit_judge_witness(revisit_witness_reading(*on_start), revisit_witness_reading(*on_result), RevisitRule{}.min_pairs, wrule);
    else
        d.witness.outcome = "not judged along";
    if (d.witness.outcome == "contradicted")
    {
        d.status = "contradicted";
        for (const RevisitWitnessDirection &x : d.witness.directions)
            if (x.worse)
                d.reason += (d.reason.empty() ? "" : "; ") + x.axis + ": the two sides' displacement " + revisit_py_format(x.before * 100, "+.1f") + " cm before, " +
                            revisit_py_format(x.after * 100, "+.1f") + " cm after the fit (sigma " +
                            revisit_py_format(std::max(x.sigma_start, x.sigma_result) * 100, ".1f") + " cm)";
        return d;
    }
    write_track(windows, written);
    d.status = "published";
    d.reason = d.witness.outcome;
    current = written;
    return d;
}

double passage_turn_at(const RevisitTrack &stations, const RevisitTrack &start, double t0)
{
    if (start.t.empty() || stations.R.size() != start.R.size())
        throw std::logic_error("passage fit: the stations' trajectory and the start differ in their nodes");
    // np.clip(np.searchsorted(track_start.t, t0), 0, n - 1): the first node at or after t0
    const std::size_t i = std::min(static_cast<std::size_t>(std::lower_bound(start.t.begin(), start.t.end(), t0) - start.t.begin()), start.t.size() - 1);
    const Eigen::Matrix3d &Ra = stations.R[i], &Rb = start.R[i];
    if (Ra == Rb)
        return 0.0;
    const Eigen::Matrix3d M = Rb * Ra.transpose();
    return std::atan2(M(1, 0) - M(0, 1), M(0, 0) + M(1, 1));
}

RevisitAlong passage_turned_along(const RevisitAlong &along, const RevisitTrack &stations, const RevisitTrack &start)
{
    RevisitAlong out = along;
    std::size_t view = 0;
    for (RevisitAlongStretch &s : out.stretches)
    {
        const double turn = passage_turn_at(stations, start, s.t0);
        if (turn != 0.0)
        {
            const Eigen::Vector3d d = s.direction;
            s.direction = Eigen::Vector3d(std::cos(turn) * d.x() - std::sin(turn) * d.y(), std::sin(turn) * d.x() + std::cos(turn) * d.y(), 0.0);
        }
        s.turn_deg = turn * (180.0 / 3.141592653589793);
        if (view + s.views > out.view_direction.size())
            throw std::logic_error("passage fit: stretch " + std::to_string(s.number) + "'s station views lie beyond the list");
        for (std::size_t v = view; v < view + s.views; v++)
            out.view_direction[v] = s.direction;
        view += s.views;
    }
    if (!out.stretches.empty())
        out.direction = out.stretches.front().direction;
    return out;
}

std::vector<PassagePortion> passage_follow_loop_closure(const std::vector<PassagePortion> &portions, const std::vector<std::pair<int, int>> &stretch_windows,
                                                        const std::optional<std::vector<PassageProtectedRange>> &protected_ranges, Logger &logger)
{
    if (!protected_ranges)
        return portions;
    std::vector<PassagePortion> out = portions;
    const auto windows_of = [&](const PassagePortion &p)
    {
        std::vector<std::pair<int, int>> w;
        for (const int n : p.stretches)
            w.push_back(stretch_windows.at(static_cast<std::size_t>(n)));
        return w;
    };
    for (PassagePortion &p : out)
    {
        if (!p.to_fit || passage_stretches_protected(windows_of(p), *protected_ranges))
            continue;
        p.to_fit = false;
        p.reason = PASSAGE_EDGES_USED_REASON;
        log_warning(logger) << "passage fit: portion " << p.n << " passes its place more than once, but its blind stretches do not all lie in a range the "
                            << "loop closure protected: " << PASSAGE_EDGES_USED_REASON << "; not fitted";
    }
    for (const PassageProtectedRange &r : *protected_ranges)
    {
        bool holds = false;
        for (const PassagePortion &p : out)
            if (p.to_fit)
                for (const auto &[first, last] : windows_of(p))
                    holds = holds || (r.first_window <= first && last <= r.last_window);
        if (!holds)
            log_warning(logger) << "passage fit: the loop closure protected windows " << r.first_window << "-" << r.last_window << " (its portion " << r.portion
                                << "), but no portion the stage fits has a stretch there: those loop edges were left out and nothing replaces them";
    }
    return out;
}

PassageFitLoop passage_fit_portions(std::vector<Window> &windows, const PassageFitPlan &plan, const OdometryConfig &config, PointStore &points,
                                    const Imu &imu, ParallelExecutor &parallel, Logger &logger, ProgressReporter &progress, PassageReport *report,
                                    const PassageStageOptions &options)
{
    PassageFitLoop loop;
    // the plan checked before anything is written: the windows stay as they came
    const auto fail = [&](const std::string &why)
    {
        loop.error = why;
        return loop;
    };
    const PassageTrack track = passage_track_of(windows);
    if (plan.start.t != track.t || plan.along.size() != plan.portions.size())
        return fail("the plan does not belong to these windows (node times, or one stations' list per portion)");
    const RevisitParallelFor revisit_parallel = [&parallel](std::size_t n, const std::function<void(std::size_t)> &body) { parallel.for_each_index(n, body); };
    const PassageWindowPoints load = [&points](std::size_t w, std::vector<Point3Di> &out) { return points.load(PointSet::WindowIntermediate, w, out); };
    const std::vector<double> node_unix_s = node_unix_seconds(windows);
    const RevisitImu rimu = revisit_imu_of(imu, track.t.front(), node_unix_s.front());

    // the schedule (the chain's three stages: coarse, settle, fit) and the progress it gives: one unit per update at most
    const int whole = config.passage_fit_updates_whole, capped = config.passage_fit_updates_capped, damped = config.passage_fit_updates_damped;
    const std::size_t budget = static_cast<std::size_t>(whole) * REVISIT_LEVELS.size() + static_cast<std::size_t>(capped) + static_cast<std::size_t>(damped);
    std::size_t total = 0, done = 0;
    for (const PassagePortion &p : plan.portions)
        total += p.to_fit ? budget : 0;
    std::vector<std::pair<int, std::pair<double, double>>> ports;
    for (const PassagePortion &p : plan.portions)
        ports.push_back({p.n, {p.range[0], p.range[1]}});

    // the stage's base (design D5, the user's decision on code review R49): the stations' trajectory is written to the
    // windows whatever the portions' outcomes; a published portion refines it
    if (plan.start.R.size() != track.t.size() || plan.start.p.size() != track.t.size())
        return fail("the plan's start has another number of poses than the windows' nodes");
    // design D4 of blind-edges-in-fitted-portions: with no portion to be fitted the stage writes nothing
    if (total > 0)
        write_track(windows, plan.start);
    RevisitTrack current = plan.start;
    std::vector<PortionDone> results;
    results.reserve(plan.portions.size());
    loop.portions.reserve(plan.portions.size());
    PassageReportTable witness_rows{"passage_witness", {"portion", "side", "axis", "n", "signed_m", "sigma_m", "voxels"}, {}};
    PassageReportTable judged_rows{"passage_witness_judged",
                                   {"portion", "axis", "judged", "worse", "n_start", "n_result", "before_m", "after_m", "sigma_start_m", "sigma_result_m", "why"},
                                   {}};
    for (std::size_t k = 0; k < plan.portions.size(); k++)
    {
        const PassagePortion &p = plan.portions[k];
        PortionDone d;
        d.outcome = {p.n, p.range[0], p.range[1], "", ""};
        d.stretches = p.stretches;
        const auto finish = [&]
        {
            for (const std::string &text : result_text(d))
                log_info(logger) << "passage fit: " << text;
            loop.portions.push_back(d.outcome);
            results.push_back(d);
        };
        if (!p.to_fit)
        {
            d.outcome.status = "not fitted";
            d.outcome.reason = p.reason;
            finish();
            continue;
        }
        const auto started = std::chrono::steady_clock::now();
        const std::size_t portion_done = done;
        // design D6 (code review R51): an allocation that fails anywhere in the portion stops that portion only; what it
        // wrote is undone (the trajectory before it, its rows of the witness tables, its state for the caller)
        const std::size_t witness_before = witness_rows.rows.size(), judged_before = judged_rows.rows.size();
        std::optional<RevisitTrack> before_portion;
        bool refused = false;
        int held_portion = 0; // the portion's knots held by the prior along, counted in loop.held_along (code review R59)
        // the portion's own tables (passage_pieces_p<n>, passage_fit_p<n>, passage_updates_p<n>): handed to the report only
        // when the portion's outcome is final, so that a portion stopped on the way leaves none of them (code review R55)
        std::vector<PassageReportTable> tables;
        std::optional<RevisitStateFile> state; // the fit's final state for the caller, handed out as the tables are
        // the portion stops (code review R54, R55): the trajectory is the one it started from (write_track allocates
        // nothing), its rows of the witness tables, its state and its tables are dropped, the portions before it stay
        const auto stop = [&](const std::string &reason)
        {
            if (before_portion)
            {
                write_track(windows, *before_portion);
                current = std::move(*before_portion);
            }
            witness_rows.rows.erase(witness_rows.rows.begin() + static_cast<std::ptrdiff_t>(witness_before), witness_rows.rows.end());
            judged_rows.rows.erase(judged_rows.rows.begin() + static_cast<std::ptrdiff_t>(judged_before), judged_rows.rows.end());
            tables.clear();
            loop.held_along -= held_portion;
            held_portion = 0;
            d.outcome.status = "stopped";
            d.outcome.reason = reason;
            d.witness.clear();
            done = portion_done + budget;
            progress.progress(done, total);
        };
        try
        {
            const std::vector<std::pair<double, double>> ranges{{p.range[0], p.range[1]}};
            RevisitRule rule;
            rule.dense_max_unknowns = config.passage_fit_dense_max_unknowns;
            // the fit's inputs from the trajectory the portion before left (tools/passage_chain.py: --trajectory <current>)
            std::string why;
            const RevisitInertial inertial = inertial_of(current, node_unix_s, rimu, imu, ranges, rule, logger, why);
            if (!why.empty())
                // every node's stamp against the IMU, whichever portion asks: the whole stage fails, as on any other error
                // (code review R54; the caller restores the loop closure's trajectory and drops the tables, R52)
                throw std::runtime_error("passage fit: portion " + std::to_string(p.n) + ": " + why);
            // the stretches' directions turned with this start (tools/revisit_fit.py stretch_along; code review R50)
            const RevisitAlong along = passage_turned_along(plan.along[k], plan.start, current);
            // design D6: the size known before any fit (the knots, the gyro bias knots over the rests, the offset)
            const RevisitKnots knots = revisit_knots(ranges, rule.knot_s);
            double b0 = knots.time.front(), b1 = knots.time.back();
            for (const RevisitRest &r : inertial.rests)
            {
                b0 = std::min(b0, r.t);
                b1 = std::max(b1, r.t);
            }
            const RevisitLayout layout{knots.K(), revisit_bias_knots(b0, b1, rule.bias_knot_s).B(), inertial.force && rule.force_window_s > 0};
            log_info(logger) << "passage fit: portion " << p.n << " (" << revisit_py_format(ranges[0].first, ".3f") << "-" << revisit_py_format(ranges[0].second, ".3f")
                             << " s, stretches " << stretches_text(p.stretches) << "): " << layout.n() << " unknowns (" << layout.K << " knots, " << layout.B
                             << " gyro bias knots" << (layout.with_force ? ", the offset" : "") << "), limit " << config.passage_fit_max_unknowns;
            if (layout.n() > config.passage_fit_max_unknowns)
            {
                d.outcome.status = "refused";
                d.outcome.reason = std::to_string(layout.n()) + " unknowns, above passage_fit_max_unknowns " + std::to_string(config.passage_fit_max_unknowns);
                done += budget;
                progress.progress(done, total);
                refused = true;
            }
            else
            {
                // the three stages of the schedule, each resuming the one before (the chain's fit_p<n>_coarse, _settle, fit_p<n>)
                struct Stage
                {
                    const char *name;
                    int first_level, iterations;
                    double local_cap_s;
                    bool damping;
                };
                const Stage stages[3] = {{"coarse", 1, whole, 0.0, false}, {"settle", static_cast<int>(REVISIT_LEVELS.size()), capped, 1.0, false},
                                         {"fit", static_cast<int>(REVISIT_LEVELS.size()), damped, 1.0, true}};
                const std::string tag = "_p" + std::to_string(p.n);
                PassageReportTable updates{"passage_updates" + tag, {}, {}};
                std::optional<RevisitFitResult> last;
                RevisitRule last_rule = rule;
                RevisitTrack written;
                std::vector<RevisitPiece> pieces;
                std::optional<PassageReportTable> pieces_table; // a published portion's, handed to the report last (code review R57)
                std::optional<RevisitBetween> on_start, on_result;
                try
                {
                    FitPoints fp;
                    if (!fit_points(track, load, ranges, fp))
                        throw PortionStop{"the points of its range could not be read"};
                    log_info(logger) << "passage fit: portion " << p.n << ": " << fp.t.size() << " points read";
                    std::size_t stage_done = done;
                    for (const Stage &s : stages)
                    {
                        RevisitRule r = rule;
                        r.max_iterations = s.iterations;
                        r.local_cap_s = s.local_cap_s;
                        r.reversal_damping = s.damping;
                        RevisitFitInputs in;
                        in.start = current;
                        in.node = &fp.node;
                        in.xyz = &fp.xyz;
                        in.t = &fp.t;
                        in.ranges = ranges;
                        in.along = &along;
                        in.inertial = &inertial;
                        RevisitResume resume;
                        RevisitFitOptions opt;
                        opt.first_level = s.first_level;
                        opt.progress = &progress;
                        opt.progress_done = stage_done;
                        opt.progress_total = total;
                        if (last)
                        {
                            resume.theta = last->theta;
                            resume.u = last->u;
                            resume.bias = last->bias;
                            resume.offset = last->offset;
                            opt.resume = &resume;
                        }
                        log_info(logger) << "passage fit: portion " << p.n << ", the " << s.name << " stage: levels " << s.first_level << "-" << REVISIT_LEVELS.size()
                                         << ", " << s.iterations << " updates per level at most" << (s.local_cap_s > 0 ? ", the cap per knot" : "")
                                         << (s.damping ? ", reversal damping" : "");
                        RevisitFitResult res = revisit_fit(in, r, opt, revisit_parallel, logger);
                        stage_done += static_cast<std::size_t>(s.iterations) * static_cast<std::size_t>(REVISIT_LEVELS.size() - static_cast<std::size_t>(s.first_level) + 1);
                        add_update_rows(updates, s.name, res);
                        if (!res.stopped.empty())
                        {
                            d.outcome.status = "stopped";
                            d.outcome.reason = std::string("the ") + s.name + " stage stopped: " + res.stopped;
                            break;
                        }
                        last = std::move(res);
                        last_rule = r;
                    }
                    if (d.outcome.status.empty() && options.states_out)
                        // the fit's final state in the form of revisit_fit.py's save_state: the Python fit resumed from it gives its
                        // cost per term at the stage's result (design D8, task 6.3)
                        state = passage_fit_state(*last, current, ranges, p.stretches, last_rule);
                    if (d.outcome.status.empty())
                    {
                        // the carry (the walk beyond the range with the handle) and the witness on the start and on the result
                        written = revisit_written_pose(current, last->pose, last->knots, ranges, last_rule, pieces, logger, why);
                        if (!why.empty())
                        {
                            d.outcome.status = "stopped";
                            d.outcome.reason = "the carry: " + why;
                        }
                        else
                        {
                            const RevisitWitnessRanges wr = revisit_witness_ranges(ports, k, plan.walk, RevisitWitnessRule{});
                            for (const std::string &note : wr.notes)
                                log_info(logger) << "passage fit:   witness: " << note;
                            if (wr.before && wr.after)
                            {
                                const std::vector<std::pair<double, double>> wranges{*wr.before, *wr.after};
                                FitPoints wp;
                                if (!fit_points(track, load, wranges, wp))
                                    throw PortionStop{"the points of its witness could not be read"};
                                on_start = witness_of(current, wp, wranges, revisit_parallel);
                                on_result = witness_of(written, wp, wranges, revisit_parallel);
                            }
                        }
                    }
                }
                catch (const std::bad_alloc &)
                {
                    // design D6: memory that could not be allocated in the fit stops the portion; its start stands (the
                    // updates and knots so far are reported)
                    d.outcome.status = "stopped";
                    d.outcome.reason = "out of memory (an allocation failed)";
                }
                if (last)
                {
                    tables.push_back(knot_table("passage_fit" + tag, *last, current));
                    // the knots the prior holds along (the pairs give it less than the rest), per stretch of the portion
                    int held = 0;
                    std::string per;
                    for (const RevisitAlongStretch &s : along.stretches)
                    {
                        int n = 0, of = 0;
                        for (int q = 0; q < last->knots.K(); q++)
                        {
                            const double tq = last->knots.time[static_cast<std::size_t>(q)];
                            if (tq < s.t0 || tq > s.t1)
                                continue;
                            of++;
                            n += !last->weak.empty() && last->weak[static_cast<std::size_t>(q)][1] ? 1 : 0;
                        }
                        per += (per.empty() ? "" : ", ") + std::string("stretch ") + std::to_string(s.number) + " " + std::to_string(n) + " of " + std::to_string(of);
                    }
                    for (const auto &w : last->weak)
                        held += w[1] ? 1 : 0;
                    loop.held_along += held;
                    held_portion = held;
                    log_info(logger) << "passage fit: portion " << p.n << ": " << held << " of " << last->knots.K() << " knots held by the prior along"
                                     << (per.empty() ? "" : " (" + per + ")");
                }
                done = portion_done + budget;
                progress.progress(done, total);
                progress.checkpoint();
                if (d.outcome.status.empty())
                {
                    before_portion = current;
                    const PassageDecision dec = passage_settle(windows, current, written, on_start, on_result);
                    d.outcome.status = dec.status;
                    d.outcome.reason = dec.reason;
                    d.witness = dec.witness.outcome;
                    for (const std::string &text : pieces_text(pieces))
                        log_info(logger) << "passage fit:   " << text;
                    for (const std::string &text : witness_text(dec.witness, RevisitWitnessRule{}))
                        log_info(logger) << "passage fit:   " << text;
                    for (const auto &[side, b] : {std::pair<const char *, const std::optional<RevisitBetween> *>{"start", &on_start}, {"result", &on_result}})
                        if (*b)
                            for (std::size_t a = 0; a < REVISIT_AXES.size(); a++)
                                witness_rows.rows.push_back({std::to_string(p.n), side, REVISIT_AXES[a], std::to_string((*b)->count[a]), num((*b)->comp[static_cast<int>(a)]),
                                                             num((*b)->sigma[static_cast<int>(a)]), std::to_string((*b)->voxels[a])});
                    for (const RevisitWitnessDirection &x : dec.witness.directions)
                        judged_rows.rows.push_back({std::to_string(p.n), x.axis, x.judged ? "1" : "0", x.worse ? "1" : "0", std::to_string(x.n_start), std::to_string(x.n_result),
                                                    num(x.before), num(x.after), num(x.sigma_start), num(x.sigma_result), x.why});
                    pieces_table = piece_table("passage_pieces" + tag, pieces);
                }
                tables.push_back(std::move(updates));
                if (pieces_table)
                    tables.push_back(std::move(*pieces_table));
            }
            hand_out_portion(p.n, tables, state, options, report, logger);
        }
        catch (const PortionStop &s)
        {
            // a portion's or its witness's points that cannot be read stop that portion (code review R54)
            stop(s.reason);
        }
        catch (const std::bad_alloc &)
        {
            // the inertial part, the knots, the layout, the decision or its report: the portion stops
            stop("out of memory (an allocation failed)");
        }
        if (!refused)
            d.wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
        if (!refused && options.peak_memory_gb)
            d.peak_gb = options.peak_memory_gb();
        finish();
    }
    PassageReportTable result{"passage_result", {"portion", "range_t0", "range_t1", "stretches", "status", "witness", "reason", "wall_s", "peak_gb"}, {}};
    for (const PortionDone &d : results)
        result.rows.push_back({std::to_string(d.outcome.portion), revisit_py_format(d.outcome.t_begin_s, ".3f"), revisit_py_format(d.outcome.t_end_s, ".3f"),
                               stretches_text(d.stretches), d.outcome.status, d.witness, d.outcome.reason, d.wall_s ? revisit_py_format(*d.wall_s, ".0f") : "",
                               d.peak_gb ? revisit_py_format(*d.peak_gb, ".2f") : ""});
    keep(report, result, logger);
    keep(report, witness_rows, logger);
    keep(report, judged_rows, logger);
    return loop;
}

PassageFitSummary run_passage_stage(std::vector<Window> &windows, const OdometryConfig &config, PointStore &points, const Imu &imu,
                                    ParallelExecutor &parallel, Logger &logger, ProgressReporter &progress, PassageReport *report,
                                    const PassageStageOptions &options)
{
    progress.checkpoint();
    PassageFitSummary summary;
    summary.ran = true;
    const auto failed = [&](const std::string &why)
    {
        summary.status = "failed";
        summary.error = why;
        log_warning(logger) << "passage fit: " << why << "; the loop closure's trajectory stands";
        log_info(logger) << "passage fit summary: failed, 0 stretches, 0 portions";
        return summary;
    };

    // the stations (design D1) on the windows as the loop closure left them; they move no window
    const PassageTrack track = passage_track_of(windows);
    const Eigen::Vector3d gyro_scale(config.gyro_scale_x, config.gyro_scale_y, config.gyro_scale_z);
    if (const std::string why = passage_state_refusal(options, track.t.size(), gyro_scale); !why.empty())
        return failed("the state " + options.state_file + " is refused: " + why);
    bool any_readings = false;
    for (const PassageWindowReading &r : track.readings)
        any_readings = any_readings || r.present;
    if (track.start.empty() || !any_readings)
        return failed("the stations cannot run: no window has readings (the blind stretches are found from them)");
    if (imu.size() < 2)
        return failed("the stations cannot run: no IMU samples (the standing reading is taken from them)");
    if (const std::string why = passage_clock_refusal(imu, track.t.front(), track.t.back()); !why.empty())
        return failed("the clocks: " + why);
    const RevisitParallelFor revisit_parallel = [&parallel](std::size_t n, const std::function<void(std::size_t)> &body)
    { parallel.for_each_index(n, body); };
    PassageStandingReader standing(imu);
    const PassageWindowPoints load = [&points](std::size_t w, std::vector<Point3Di> &out) { return points.load(PointSet::WindowIntermediate, w, out); };
    const auto start = std::chrono::steady_clock::now();
    const PassageStationsResult stations = passage_stations(
        track, PassageRule{}, [&standing](double t) { return standing.standing_at(t); }, load, logger);
    log_info(logger) << "passage fit: the stations: " << stations.stretches.size() << " blind stretch(es) in " << seconds_text(start) << " s";
    report_stations(track, stations, report, logger);
    progress.checkpoint();

    if (stations.stretches.empty())
    {
        summary.status = "no blind stretch";
        log_info(logger) << "passage fit: no blind stretch: nothing is fitted; the loop closure's trajectory stands";
        log_info(logger) << "passage fit summary: no blind stretch, 0 stretches, 0 portions";
        return summary;
    }
    if (options.parts == "stations")
        return passage_stations_only(stations, logger);
    // the portions (design D1): the stations' trajectory as the walked line, its node times as the chain reads them back
    // from the trajectory folder (whole nanoseconds), the walk between the rests (fit_range): the rests by the chain's
    // rule (passage_rests, the inertial region), found on the IMU the stage is given, times from its first sample
    const RestsFound rests = find_gyro_rests(imu, gyro_scale);
    if (!rests.failure.empty())
        return failed("the portions cannot be listed: " + rests.failure + " (the walk between the rests is the portions' bound)");
    const auto span = [](const std::optional<GyroRest> &r) { return r ? std::optional<std::pair<double, double>>({r->t0, r->t1}) : std::nullopt; };
    const std::pair<double, double> walk =
        portion_walk(span(rests.start), span(rests.end), imu.back().timestamps.first - imu.front().timestamps.first);
    std::vector<double> line_t(track.t.size());
    for (std::size_t k = 0; k < track.t.size(); k++)
        line_t[k] = static_cast<double>(std::llrint(track.t[k] * 1e9)) * 1e-9;
    std::vector<PortionStretch> stretches;
    for (std::size_t i = 0; i < stations.placed.size(); i++)
        stretches.push_back({static_cast<int>(i), track.start[static_cast<std::size_t>(stations.placed[i].stretch.first)],
                             track.end[static_cast<std::size_t>(stations.placed[i].stretch.last)]});
    const PortionLine line(line_t, stations.positions);
    const std::vector<PassagePortion> listed = passage_list_portions(stretches, line, walk, passage_portion_rule(config.passage_fit_margin_s));
    std::ostringstream walk_text;
    walk_text << std::fixed << std::setprecision(1) << walk.first << "-" << walk.second;
    log_info(logger) << "passage fit: the walk between the rests " << walk_text.str() << " s (rests "
                     << (rests.start ? std::to_string(rests.start->t0) + "-" + std::to_string(rests.start->t1) : std::string("none")) << " / "
                     << (rests.end ? std::to_string(rests.end->t0) + "-" + std::to_string(rests.end->t1) : std::string("none")) << " s)";
    for (const std::string &text : portion_text(listed))
        log_info(logger) << text;
    keep(report, PassageReportTable{"passage_portions", portion_columns(), portion_rows(listed)}, logger);
    // design D3 of blind-edges-in-fitted-portions: the stage follows the loop closure's protected ranges (the listing's
    // table above stays the stage's own rule)
    std::vector<std::pair<int, int>> stretch_windows;
    for (const PassageStretchResult &r : stations.placed)
        stretch_windows.emplace_back(r.stretch.first, r.stretch.last);
    const std::vector<PassagePortion> portions = passage_follow_loop_closure(listed, stretch_windows, options.protected_ranges, logger);
    progress.checkpoint();
    if (passage_check_asked(options))
    {
        const PassageFitSummary checked =
            run_passage_check({windows, track, stations, portions, walk, imu, gyro_scale, load, revisit_parallel}, options, report, logger);
        return checked.status == "failed" ? failed(checked.error) : checked;
    }

    // the fit of every portion in the order of the walk, each from the trajectory the one before left (design D5); the
    // start is the stations' trajectory with the placements of the to-be-fitted portions' stretches only (design D4 of
    // blind-edges-in-fitted-portions: every portion to be fitted, the stations' trajectory bit for bit; none, the windows'
    // own, and nothing is written), written to the windows as the stage's base; the stations along are each portion's
    // stretches' placements along the stations' directions (each portion turns them with its own start)
    std::vector<bool> placed(stations.placed.size(), false);
    for (const PassagePortion &p : portions)
        if (p.to_fit)
            for (const int n : p.stretches)
                placed[static_cast<std::size_t>(n)] = true;
    PassageFitPlan plan;
    plan.portions = portions;
    plan.walk = walk;
    plan.start = start_of(track, passage_placed_positions(track, stations.placed, placed));
    for (const PassagePortion &p : portions)
        plan.along.push_back(along_of(track, stations, p.stretches, RevisitRule{}));
    const PassageFitLoop loop = passage_fit_portions(windows, plan, config, points, imu, parallel, logger, progress, report, options);
    if (!loop.error.empty())
        return failed(loop.error);
    summary.status = "done";
    summary.portions = loop.portions;
    std::map<std::string, int> count;
    int not_judged = 0;
    for (const PassagePortionOutcome &o : loop.portions)
    {
        count[o.status]++;
        not_judged += o.status == "published" && o.reason == "not judged along" ? 1 : 0;
    }
    log_info(logger) << "passage fit summary: done, " << stations.stretches.size() << " stretches, " << portions.size() << " portions: " << count["published"]
                     << " published (" << not_judged << " of them not judged along), " << count["contradicted"] << " contradicted, " << count["stopped"]
                     << " stopped, " << count["refused"] << " refused, " << count["not fitted"] << " not fitted (one pass); " << loop.held_along
                     << " knots held by the prior along; " << seconds_text(start) << " s";
    return summary;
}
