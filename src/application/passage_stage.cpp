#include "passage_stage.h"

#include "passage_portions.h"
#include "passage_rests.h"
#include "passage_stations.h"
#include "revisit_pairs.h"
#include "revisit_patches.h"

#include <charconv>
#include <chrono>
#include <cmath>
#include <functional>
#include <iomanip>
#include <optional>
#include <sstream>
#include <utility>

namespace
{
    // every digit a double needs to be read back as the same double (Python's repr)
    std::string num(double x)
    {
        if (std::isnan(x))
            return "nan";
        char buf[64];
        const auto r = std::to_chars(buf, buf + sizeof(buf), x);
        return std::string(buf, r.ptr);
    }

    // the walk as the stations read it: every node's time and pose, the windows' first nodes and their readings
    PassageTrack track_of(const std::vector<Window> &windows)
    {
        std::vector<double> t;
        std::vector<Eigen::Matrix3d> R;
        std::vector<Eigen::Vector3d> pos;
        std::vector<std::size_t> first{0};
        std::vector<PassageWindowReading> readings;
        for (const Window &w : windows)
        {
            for (std::size_t k = 0; k < w.poses.size(); k++)
            {
                t.push_back(w.timestamps[k].first);
                R.push_back(w.poses[k].linear());
                pos.push_back(w.poses[k].translation());
            }
            first.push_back(t.size());
            PassageWindowReading r;
            if (w.readings)
            {
                r.present = true;
                r.rest = w.readings->at_rest;
                r.ratio = w.readings->information_ratio;
                r.weak = w.readings->weak_axis;
            }
            readings.push_back(r);
        }
        return passage_track(std::move(t), std::move(R), std::move(pos), std::move(first), std::move(readings));
    }

    void keep(PassageReport *report, const PassageReportTable &table, Logger &logger)
    {
        if (report && !report->table(table))
            log_warning(logger) << "passage fit: the table " << table.name << " could not be kept";
    }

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

    std::string seconds_text(std::chrono::steady_clock::time_point since)
    {
        std::ostringstream s;
        s << std::fixed << std::setprecision(1) << std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count();
        return s.str();
    }
    // the portion's range as the chain hands it to the fit (passage_chain.py: --range f"{t0:.3f}" f"{t1:.3f}")
    double millisecond(double t)
    {
        return std::nearbyint(t * 1000.0) / 1000.0;
    }

    // load_points of tools/revisit_fit.py: the points of the windows that reach into the ranges, with a node of their
    // window and a time inside a range; their node (global), their place in the node's frame, their time
    struct FitPoints
    {
        std::vector<std::int32_t> node;
        std::vector<Eigen::Vector3d> xyz;
        std::vector<double> t;
    };

    bool fit_points(const PassageTrack &track, const PassageWindowPoints &load, const std::vector<std::pair<double, double>> &ranges, FitPoints &out)
    {
        std::vector<Point3Di> pts;
        for (std::size_t w = 0; w + 1 < track.first.size(); w++)
        {
            bool reach = false;
            for (const auto &[a, b] : ranges)
                reach = reach || (track.end[w] > a && track.start[w] < b);
            if (!reach)
                continue;
            if (!load(w, pts))
                return false;
            const long long n_nodes = static_cast<long long>(track.first[w + 1] - track.first[w]);
            for (const Point3Di &p : pts)
            {
                bool inside = false;
                for (const auto &[a, b] : ranges)
                    inside = inside || (p.timestamp >= a && p.timestamp < b);
                if (p.index_pose < 0 || p.index_pose >= n_nodes || !inside)
                    continue;
                out.node.push_back(static_cast<std::int32_t>(track.first[w] + static_cast<std::size_t>(p.index_pose)));
                out.xyz.push_back(p.point);
                out.t.push_back(p.timestamp);
            }
        }
        return true;
    }

    // a table written in parts of this many rows (the replay writes each at once; the strings of a level's pairs at
    // once would take more than a gigabyte)
    constexpr std::size_t TABLE_PART_ROWS = 100000;

    void keep_in_parts(PassageReport *report, const std::string &name, const std::vector<std::string> &columns, std::size_t n,
                       const std::function<std::vector<std::string>(std::size_t)> &row, Logger &logger)
    {
        std::size_t part = 0;
        for (std::size_t s0 = 0; s0 < n || (n == 0 && part == 0); s0 += TABLE_PART_ROWS, part++)
        {
            PassageReportTable t{name + "_" + std::to_string(part), columns, {}};
            for (std::size_t i = s0; i < std::min(n, s0 + TABLE_PART_ROWS); i++)
                t.rows.push_back(row(i));
            keep(report, t, logger);
            if (n == 0)
                break;
        }
    }

    // Interim, until the fit is built (tasks 5.4, 5.5): the start's patches, pairs and held directions per level of a
    // portion, as tools/revisit_fit.py's first update of each level forms them from the start (no correction), for
    // tools/passage_port_check.py pairs. Tables passage_levels_p<n>, passage_patches_p<n>_l<L>_<part> (the patches),
    // passage_pairs_p<n>_l<L>_<part>, passage_held_p<n>_l<L>.
    void report_start_pairs(const PassageTrack &track, const std::vector<Eigen::Vector3d> &positions, const PassagePortion &portion,
                            const PassageWindowPoints &load, const RevisitParallelFor &parallel, PassageReport *report, Logger &logger)
    {
        const RevisitRule rule;
        const std::vector<std::pair<double, double>> ranges{{millisecond(portion.range[0]), millisecond(portion.range[1])}};
        const std::string tag = "_p" + std::to_string(portion.n);
        const auto start = std::chrono::steady_clock::now();
        FitPoints fp;
        if (!fit_points(track, load, ranges, fp))
        {
            log_warning(logger) << "passage fit: the points of portion " << portion.n << " could not be read";
            return;
        }
        RevisitPlacedPoints placed;
        placed.sensor = positions;
        placed.node = fp.node;
        placed.t = &fp.t;
        placed.X.resize(fp.xyz.size());
        for (std::size_t i = 0; i < fp.xyz.size(); i++)
        {
            const Eigen::Matrix3d &R = track.R[static_cast<std::size_t>(fp.node[i])];
            const Eigen::Vector3d &x = fp.xyz[i], &p = positions[static_cast<std::size_t>(fp.node[i])];
            placed.X[i] = Eigen::Vector3d(((R(0, 0) * x.x() + R(0, 1) * x.y()) + R(0, 2) * x.z()) + p.x(),
                                          ((R(1, 0) * x.x() + R(1, 1) * x.y()) + R(1, 2) * x.z()) + p.y(),
                                          ((R(2, 0) * x.x() + R(2, 1) * x.y()) + R(2, 2) * x.z()) + p.z());
        }
        log_info(logger) << "passage fit: portion " << portion.n << " range " << num(ranges[0].first) << "-" << num(ranges[0].second) << " s: "
                         << fp.t.size() << " points read in " << seconds_text(start) << " s";
        const RevisitKnots knots = revisit_knots(ranges, rule.knot_s);
        const RevisitTravel travel = revisit_travel(track.t, positions);
        PassageReportTable levels{"passage_levels" + tag, {"level", "voxel", "gate", "groups", "patches", "raw", "confirmed", "regated", "pairs", "within_pass",
                                                            "visit_vertical", "visit_along", "visit_sideways", "visit_no_axis", "seconds"}, {}};
        for (std::size_t li = 0; li < REVISIT_LEVELS.size(); li++)
        {
            const auto t0 = std::chrono::steady_clock::now();
            const double voxel = REVISIT_LEVELS[li].first * rule.voxel_m, gate = REVISIT_LEVELS[li].second;
            const RevisitPatches P = revisit_form_patches(placed, rule, voxel);
            const RevisitPairs pr = revisit_level_pairs(P, travel, gate, rule, parallel);
            const RevisitHeld held = revisit_held_directions(P, pr, knots, rule);
            const std::string seconds = seconds_text(t0);
            std::size_t ok = 0;
            std::vector<std::size_t> okp;
            for (std::size_t g = 0; g < P.size(); g++)
                if (P.ok[g])
                    okp.push_back(g);
            ok = okp.size();
            std::size_t classes[5] = {0, 0, 0, 0, 0};
            for (const RevisitPairClass c : pr.cls)
                classes[static_cast<std::size_t>(c)]++;
            levels.rows.push_back({std::to_string(li + 1), num(voxel), num(gate), std::to_string(P.size()), std::to_string(ok), std::to_string(pr.raw),
                                   std::to_string(pr.confirmed), std::to_string(pr.regated), std::to_string(pr.size()), std::to_string(classes[0]),
                                   std::to_string(classes[1]), std::to_string(classes[2]), std::to_string(classes[3]), std::to_string(classes[4]), seconds});
            log_info(logger) << "passage fit: portion " << portion.n << " level " << li + 1 << " at the start: " << P.size() << " groups, " << ok << " patches, "
                             << pr.raw << " pairs found, " << pr.confirmed << " confirmed, " << pr.regated << " out by the second gate, " << pr.size()
                             << " pairs; " << seconds << " s";
            const std::string lv = tag + "_l" + std::to_string(li + 1);
            const auto voxel_cells = [&](std::size_t g)
            {
                return std::vector<std::string>{std::to_string(P.block[g]), std::to_string(P.iv[g][0]), std::to_string(P.iv[g][1]), std::to_string(P.iv[g][2])};
            };
            keep_in_parts(report, "passage_patches" + lv, {"block", "ix", "iy", "iz", "cx", "cy", "cz", "nx", "ny", "nz", "sn", "spread", "cnt", "tm", "sx", "sy", "sz"},
                          okp.size(), [&](std::size_t i)
                          {
                              const std::size_t g = okp[i];
                              std::vector<std::string> r = voxel_cells(g);
                              for (const double v : {P.c[g].x(), P.c[g].y(), P.c[g].z(), P.n[g].x(), P.n[g].y(), P.n[g].z(), P.sn[g], P.spread[g], P.cnt[g], P.tm[g],
                                                     P.sensor[g].x(), P.sensor[g].y(), P.sensor[g].z()})
                                  r.push_back(num(v));
                              return r;
                          },
                          logger);
            keep_in_parts(report, "passage_pairs" + lv,
                          {"a_block", "a_ix", "a_iy", "a_iz", "b_block", "b_ix", "b_iy", "b_iz", "d", "dt", "nx", "ny", "nz", "var", "weight", "sep", "axis"}, pr.size(),
                          [&](std::size_t i)
                          {
                              std::vector<std::string> r = voxel_cells(static_cast<std::size_t>(pr.a[i]));
                              for (const std::string &x : voxel_cells(static_cast<std::size_t>(pr.b[i])))
                                  r.push_back(x);
                              for (const double v : {pr.d[i], pr.dt[i], pr.normal[i].x(), pr.normal[i].y(), pr.normal[i].z(), pr.var[i], pr.weight[i]})
                                  r.push_back(num(v));
                              r.push_back(std::to_string(pr.sep[i]));
                              r.push_back(std::to_string(pr.axis[i]));
                              return r;
                          },
                          logger);
            PassageReportTable ht{"passage_held" + lv, {"knot", "t"}, {}};
            for (const char *kind : {"r", "t"})
                for (int i = 0; i < 3; i++)
                    for (int j = 0; j < 3; j++)
                        ht.columns.push_back(std::string(kind) + std::to_string(i) + std::to_string(j));
            for (int q = 0; q < knots.K(); q++)
            {
                std::vector<std::string> r{std::to_string(q), num(knots.time[static_cast<std::size_t>(q)])};
                for (const Eigen::Matrix3d *M : {&held.rotation[static_cast<std::size_t>(q)], &held.translation[static_cast<std::size_t>(q)]})
                    for (int i = 0; i < 3; i++)
                        for (int j = 0; j < 3; j++)
                            r.push_back(num((*M)(i, j)));
                ht.rows.push_back(std::move(r));
            }
            keep(report, ht, logger);
        }
        keep(report, levels, logger);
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
    const PassageTrack track = track_of(windows);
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
    {
        summary.status = "done";
        log_info(logger) << "passage fit: stopped after the stations (--passage-parts stations); the loop closure's trajectory stands";
        log_info(logger) << "passage fit summary: stations only, " << stations.stretches.size() << " stretches, 0 portions";
        return summary;
    }
    // the portions (design D1): the stations' trajectory as the walked line, its node times as the chain reads them back
    // from the trajectory folder (whole nanoseconds), the walk between the rests (fit_range): the rests by the chain's
    // rule (passage_rests, the inertial region), found on the IMU the stage is given, times from its first sample
    const RestsFound rests = find_gyro_rests(imu, Eigen::Vector3d(config.gyro_scale_x, config.gyro_scale_y, config.gyro_scale_z));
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
    const std::vector<PassagePortion> portions = passage_list_portions(stretches, line, walk);
    std::ostringstream walk_text;
    walk_text << std::fixed << std::setprecision(1) << walk.first << "-" << walk.second;
    log_info(logger) << "passage fit: the walk between the rests " << walk_text.str() << " s (rests "
                     << (rests.start ? std::to_string(rests.start->t0) + "-" + std::to_string(rests.start->t1) : std::string("none")) << " / "
                     << (rests.end ? std::to_string(rests.end->t0) + "-" + std::to_string(rests.end->t1) : std::string("none")) << " s)";
    for (const std::string &text : portion_text(portions))
        log_info(logger) << text;
    keep(report, PassageReportTable{"passage_portions", portion_columns(), portion_rows(portions)}, logger);
    int to_fit = 0;
    for (const PassagePortion &p : portions)
    {
        to_fit += p.to_fit ? 1 : 0;
        if (!p.to_fit)
            summary.portions.push_back({p.n, p.range[0], p.range[1], "not fitted", p.reason});
    }
    progress.checkpoint();
    if (options.parts == "portions")
    {
        summary.status = "done";
        log_info(logger) << "passage fit: stopped after the portions (--passage-parts portions); the loop closure's trajectory stands";
        log_info(logger) << "passage fit summary: portions only, " << stations.stretches.size() << " stretches, " << portions.size() << " portions, " << to_fit
                         << " to be fitted";
        return summary;
    }
    if (options.parts == "fit")
        for (const PassagePortion &p : portions)
            if (p.to_fit)
                report_start_pairs(track, stations.positions, p, load, revisit_parallel, report, logger);
    summary.status = "not built";
    log_warning(logger) << "passage fit: not built in this version beyond the stations and the portions (change passage-fit-stage); the loop closure's "
                           "trajectory stands";
    log_info(logger) << "passage fit summary: not built, " << stations.stretches.size() << " stretches, " << portions.size() << " portions";
    (void)windows;
    return summary;
}
