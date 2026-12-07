#include "passage_stage.h"

#include "passage_portions.h"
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

    // The rests of the walk by the chain's rule (passage_chain.still_seconds and find_rests: blocks of 1 s whose gyro
    // scatters under 2 deg/s on every axis and whose force's size scatters under 2.5 % of its median, at least 10 samples;
    // runs of at least 4 s beginning within 3 s of the first sample or ending within 3 s of the last), only to give the
    // portions the walk between the rests (fit_range). A stand-in: the rests are group 3's (passage_rests, the inertial
    // region), and this goes when they are merged. Times from the first sample, as the chain's rests.csv.
    struct Rests
    {
        std::optional<std::pair<double, double>> start, end;
        double length = 0.0;
        std::string error;
    };

    Rests rests_of(const Imu &imu)
    {
        Rests out;
        const std::size_t n = imu.size();
        std::vector<double> t(n);
        const double t0 = static_cast<double>(std::llround(imu[0].timestamps.first * 1e9)) * 1e-9;
        for (std::size_t i = 0; i < n; i++)
            t[i] = static_cast<double>(std::llround(imu[i].timestamps.first * 1e9)) * 1e-9 - t0;
        out.length = t.back();
        std::vector<double> size(n);
        for (std::size_t i = 0; i < n; i++)
            size[i] = passage_np::norm3(imu[i].acc.cast<double>());
        const std::vector<double> edges = passage_np::arange(t.front(), t.back() + 1.0, 1.0);
        std::vector<std::pair<double, double>> runs;
        std::optional<std::pair<double, double>> cur;
        for (std::size_t b = 0; b + 1 < edges.size(); b++)
        {
            const std::size_t s0 = passage_np::searchsorted_left(t, edges[b]), s1 = passage_np::searchsorted_left(t, edges[b + 1]);
            bool quiet = false;
            if (s1 - s0 >= 10)
            {
                double most = 0.0;
                for (int axis = 0; axis < 3; axis++)
                {
                    std::vector<double> g;
                    for (std::size_t i = s0; i < s1; i++)
                        g.push_back(static_cast<double>(imu[i].gyro(axis)));
                    most = std::max(most, passage_np::degrees(passage_np::std_dev(g)));
                }
                const std::vector<double> part(size.begin() + static_cast<std::ptrdiff_t>(s0), size.begin() + static_cast<std::ptrdiff_t>(s1));
                quiet = most < 2.0 && passage_np::std_dev(part) < 0.025 * passage_np::median(part);
            }
            if (quiet)
                cur = cur ? std::make_pair(cur->first, edges[b + 1]) : std::make_pair(edges[b], edges[b + 1]);
            else if (cur)
            {
                runs.push_back(*cur);
                cur.reset();
            }
        }
        if (cur)
            runs.push_back(*cur);
        for (const auto &r : runs)
        {
            if (r.first <= t.front() + 3.0 && r.second - r.first >= 4.0 && (!out.start || r.second - r.first > out.start->second - out.start->first))
                out.start = r;
            if (r.second >= t.back() - 3.0 && r.second - r.first >= 4.0 && (!out.end || r.second - r.first > out.end->second - out.end->first))
                out.end = r;
        }
        if (!out.start && !out.end)
            out.error = "no rest of at least 4 s at the start or at the end";
        else if (out.start && out.end && out.start->second >= out.end->first)
            out.error = "the start and the end rest overlap: no walk between them";
        return out;
    }

    std::string seconds_text(std::chrono::steady_clock::time_point since)
    {
        std::ostringstream s;
        s << std::fixed << std::setprecision(1) << std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count();
        return s.str();
    }
} // namespace

PassageFitSummary run_passage_stage(std::vector<Window> &windows, const OdometryConfig &config, PointStore &points, const Imu &imu,
                                    Logger &logger, ProgressReporter &progress, PassageReport *report,
                                    const PassageStageOptions &options)
{
    (void)config;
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
    // from the trajectory folder (whole nanoseconds), the walk between the rests
    const Rests rests = rests_of(imu);
    if (!rests.error.empty())
        return failed("the portions cannot be listed: " + rests.error + " (the walk between the rests is the portions' bound)");
    const std::pair<double, double> walk = portion_walk(rests.start, rests.end, rests.length);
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
                     << (rests.start ? std::to_string(rests.start->first) + "-" + std::to_string(rests.start->second) : std::string("none")) << " / "
                     << (rests.end ? std::to_string(rests.end->first) + "-" + std::to_string(rests.end->second) : std::string("none")) << " s)";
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
