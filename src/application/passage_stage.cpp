#include "passage_stage.h"

#include "passage_portions.h"
#include "passage_rests.h"
#include "passage_stations.h"

#include <charconv>
#include <chrono>
#include <cmath>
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
                                    Logger &logger, ProgressReporter &progress, PassageReport *report,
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
    summary.status = "not built";
    log_warning(logger) << "passage fit: not built in this version beyond the stations and the portions (change passage-fit-stage); the loop closure's "
                           "trajectory stands";
    log_info(logger) << "passage fit summary: not built, " << stations.stretches.size() << " stretches, " << portions.size() << " portions";
    (void)windows;
    return summary;
}
