#include "passage_stage.h"

#include "passage_portions.h"
#include "passage_rests.h"
#include "passage_stations.h"
#include "revisit_pairs.h"
#include "revisit_carry.h"
#include "revisit_fit.h"
#include "revisit_witness.h"
#include "revisit_patches.h"

#include <charconv>
#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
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

    // ---- the fit's inputs of a portion, as tools/passage_chain.py hands them to revisit_fit.py fit (--stations
    // --stretch N --trajectory <stations>/trajectory --range T0 T1): the stations' trajectory as the start, its stretches'
    // placements as the stations along, the recording's IMU at the nodes
    RevisitTrack start_of(const PassageTrack &track, const std::vector<Eigen::Vector3d> &positions)
    {
        return RevisitTrack{track.t, track.R, positions};
    }

    // stretch_along of the Python for the portion's stretches (the start is the stations' own trajectory: turned 0)
    RevisitAlong along_of(const PassageTrack &track, const PassageStationsResult &st, const std::vector<int> &numbers, const RevisitRule &rule)
    {
        RevisitAlong along;
        for (const int n : numbers)
        {
            const PassageStretchResult &r = st.placed[static_cast<std::size_t>(n)];
            RevisitAlongStretch s;
            s.number = n;
            s.t0 = track.start[static_cast<std::size_t>(r.stretch.first)];
            s.t1 = track.end[static_cast<std::size_t>(r.stretch.last)];
            s.direction = Eigen::Vector3d(r.stretch.direction.x(), r.stretch.direction.y(), 0.0);
            along.stretches.push_back(s);
            // RECORDED FLAW (the user's decision at passage-fit-stage 5.6, 2026-12-07): the Python fit reads the
            // stations from their placement files, which print the time with 2 decimals and the sigma with 3; the
            // stage hands the fit the same rounded values (and what follows from them: which views are stations, the
            // 0.01 m floor), here only. The stations' own tables and the portions keep every digit. Both go to full
            // precision together later.
            for (std::size_t k = 0; k < r.grid.size(); k++)
            {
                if (std::isnan(r.sigma[k]))
                    continue;
                const double t = std::stod(revisit_py_format(r.grid[k], ".2f")), sigma = std::stod(revisit_py_format(r.sigma[k], ".3f"));
                along.all_t.push_back(t);
                along.all_sigma.push_back(sigma);
                if (sigma <= rule.station_sigma_max_m)
                {
                    along.t.push_back(t);
                    along.sigma.push_back(std::max(sigma, 0.01));
                    along.view_direction.push_back(s.direction);
                }
            }
        }
        if (!along.stretches.empty())
            along.direction = along.stretches.front().direction;
        return along;
    }

    // the IMU the fit reads: on the nodes' clock as gyro_rests reads it (the first node's time plus the unix stamps'
    // difference to the first node's), unix seconds, gyro and accelerometer (the floats dMapper read, widened).
    // RECORDED FLAW (the user's decision at passage-fit-stage 5.6, 2026-12-07): the Python fit reads the recording's raw
    // IMU file and never applies the measured gyro scale (`gyro_scale_*`); the stage follows it, so the scale the load
    // applied is divided out here, the one place the fit's IMU is made (its gyro and bias rows, the rests' means, the
    // bias's start value). To be fixed in the Python and the C++ together, with the gyro bias derivative. The
    // accelerometer carries no scale; the stations' standing reading and the stage's own rests (find_gyro_rests) read
    // the IMU before any of this and are unchanged.
    RevisitImu revisit_imu_of(const Imu &imu, double node_t0, double node_unix0, const Eigen::Vector3d &gyro_scale)
    {
        RevisitImu out;
        for (const ImuSample &s : imu)
        {
            out.t.push_back(node_t0 + (s.timestamps.second - node_unix0));
            out.unix_s.push_back(s.timestamps.second);
            const Eigen::Vector3d g = s.gyro.cast<double>();
            out.gyro.emplace_back(g.x() / gyro_scale.x(), g.y() / gyro_scale.y(), g.z() / gyro_scale.z());
            out.acc.push_back(s.acc.cast<double>());
        }
        return out;
    }

    // nodes_inertial and set_fit_inertial of the Python: the IMU sample of each node (the nearest by its unix stamp), the
    // still moments of the gait reading (every 0.1 s), the bias's start value (the start's rate against the gyro), the
    // rests, the accelerometer term by the time-shift guard. Empty `why` or the reason it cannot be made.
    RevisitInertial inertial_of(const RevisitTrack &start, const std::vector<double> &node_unix_s, const RevisitImu &rimu, const Imu &imu,
                                const std::vector<std::pair<double, double>> &ranges, const RevisitRule &rule, Logger &logger, std::string &why)
    {
        RevisitInertial in;
        const std::vector<double> &u = rimu.unix_s;
        for (const double x : node_unix_s)
        {
            std::size_t k = std::min(passage_np::searchsorted_left(u, x), u.size() - 1);
            if (k > 0 && std::abs(u[k - 1] - x) < std::abs(u[k] - x))
                k--;
            if (std::abs(u[k] - x) > 2.5e-3)
            {
                why = "the nodes' stamps are not IMU samples of this recording (more than 2.5 ms apart)";
                return in;
            }
            in.gyro.push_back(rimu.gyro[k]);
            in.acc.push_back(rimu.acc[k]);
        }
        PassageStandingReader reader(imu);
        std::optional<double> a;
        for (std::size_t i = 0; i < reader.readings(); i++)
        {
            const bool st = reader.standing_row(i);
            const double t = reader.time_of(i);
            if (st && !a)
                a = t;
            if (a && (!st || i + 1 == reader.readings()))
            {
                in.still.emplace_back(*a, t);
                a.reset();
            }
        }
        const std::optional<Eigen::Vector3d> rate = revisit_rate_against_gyro(start, in.gyro, ranges, rule);
        in.bias = rate ? Eigen::Vector3d(-*rate) : Eigen::Vector3d::Zero();
        in.rests = revisit_gyro_rests(rimu, start, rule);
        in.unit = REVISIT_GRAVITY / revisit_rest_size(in.acc);
        if (rule.force_window_s > 0)
        {
            const std::optional<double> best = revisit_time_shift_guard(start, node_unix_s, rimu, ranges, rule);
            in.force = !best || std::abs(*best) <= rule.force_guard_ms;
            log_info(logger) << "time-shift guard on the start: "
                             << (best ? "least at " + revisit_py_format(*best, "+.1f") + " ms" : std::string("NOT MEASURED (the mismatch does not turn inside the shifts)"))
                             << (in.force ? "" : ": beyond " + revisit_py_format(rule.force_guard_ms, "g") + " ms, the accelerometer term is OFF");
        }
        return in;
    }

    // ---- the state exchange (design D8): an update from a state the Python fit exported, and what the update gives

    // a state's arrays checked before any is read (code review R47): present, float64 or an integer type, and of the
    // size the path reads; the first failure is the reason the state is refused
    class StateCheck
    {
    public:
        static constexpr std::size_t ANY = static_cast<std::size_t>(-1);
        explicit StateCheck(const RevisitStateFile &st) : st_(st) {}
        // `size` values, or with ANY a number of values that is a multiple of `multiple`
        bool has(const char *name, bool floating, std::size_t size, std::size_t multiple = 1)
        {
            if (!why.empty())
                return false;
            const RevisitStateArray *a = st_.find(name);
            if (!a)
            {
                why = std::string("the state has no ") + name;
                return false;
            }
            if ((a->type == 'd') != floating)
            {
                why = std::string("the state's ") + name + " is stored as " + (a->type == 'd' ? "float64" : "an integer") + ", not as " +
                      (floating ? "float64" : "an integer");
                return false;
            }
            const std::size_t n = a->size();
            if (size != ANY ? n != size : n % multiple != 0)
            {
                why = std::string("the state's ") + name + " has " + std::to_string(n) + " values, not " +
                      (size != ANY ? std::to_string(size) : "a multiple of " + std::to_string(multiple));
                return false;
            }
            return true;
        }
        std::size_t size(const char *name) const { return st_.find(name)->size(); }
        std::string why;

    private:
        const RevisitStateFile &st_;
    };

    // the ranges a checked state names (pairs of times, at least one)
    std::string state_ranges(StateCheck &c, const RevisitStateFile &st, std::vector<std::pair<double, double>> &ranges)
    {
        if (!c.has("ranges", true, StateCheck::ANY, 2))
            return c.why;
        const std::vector<double> &rf = st.find("ranges")->f;
        for (std::size_t i = 0; i + 1 < rf.size(); i += 2)
            ranges.emplace_back(rf[i], rf[i + 1]);
        return ranges.empty() ? "the state names no range" : std::string();
    }

    // a state for --update carry (the carry and the witness): -> empty, or why it is refused
    std::string carry_state_refusal(const RevisitStateFile &st, std::size_t n_nodes)
    {
        StateCheck c(st);
        c.has("t", true, n_nodes);
        c.has("base_pose", true, 16 * n_nodes);
        c.has("knot_ids", false, StateCheck::ANY);
        c.has("end_handle_s", true, 1);
        std::vector<std::pair<double, double>> ranges;
        if (const std::string why = state_ranges(c, st, ranges); !why.empty())
            return why;
        const std::size_t K = static_cast<std::size_t>(revisit_knots(ranges, RevisitRule{}.knot_s).K());
        c.has("theta", true, 3 * K);
        c.has("u", true, 3 * K);
        return c.why;
    }

    // a state for one update (--update L.I), with the Python's inputs when it carries any of them
    std::string update_state_refusal(const RevisitStateFile &st, std::size_t n_nodes)
    {
        StateCheck c(st);
        c.has("level", false, 1);
        c.has("iteration", false, 1);
        c.has("t", true, n_nodes);
        c.has("base_pose", true, 16 * n_nodes);
        c.has("knot_ids", false, StateCheck::ANY);
        c.has("bias", true, StateCheck::ANY, 3);
        c.has("offset", true, 3);
        c.has("gauge", false, 1);
        c.has("factor_before", true, 1);
        c.has("last_dir", true, StateCheck::ANY);
        c.has("local_cap_s", true, 1);
        c.has("reversal_damping", false, 1);
        std::vector<std::pair<double, double>> ranges;
        if (const std::string why = state_ranges(c, st, ranges); !why.empty())
            return why;
        const std::size_t K = static_cast<std::size_t>(revisit_knots(ranges, RevisitRule{}.knot_s).K());
        c.has("theta", true, 3 * K);
        c.has("u", true, 3 * K);
        if (!c.why.empty())
            return c.why;
        if (c.size("last_dir") != 0 && c.size("last_dir") != 6 * K)
            return "the state's last_dir has " + std::to_string(c.size("last_dir")) + " values, not 0 or " + std::to_string(6 * K);
        if (st.find("gyro") || st.find("along_t"))
        {
            c.has("gyro", true, 3 * n_nodes);
            c.has("acc", true, 3 * n_nodes);
            c.has("bias0", true, 3);
            c.has("force", false, 1);
            c.has("still", true, StateCheck::ANY, 2);
            c.has("rests", true, StateCheck::ANY, 5);
            c.has("unit", true, 1);
            c.has("along_direction", true, 3);
            c.has("stretches", true, StateCheck::ANY, 6);
            if (c.has("along_t", true, StateCheck::ANY))
            {
                c.has("along_sigma", true, c.size("along_t"));
                c.has("along_view_direction", true, 3 * c.size("along_t"));
            }
            if (c.has("along_all_t", true, StateCheck::ANY))
                c.has("along_all_sigma", true, c.size("along_all_t"));
        }
        return c.why;
    }

    std::vector<Eigen::Vector3d> rows3(const RevisitStateArray &a)
    {
        std::vector<Eigen::Vector3d> out(a.f.size() / 3);
        for (std::size_t i = 0; i < out.size(); i++)
            out[i] = Eigen::Vector3d(a.f[3 * i], a.f[3 * i + 1], a.f[3 * i + 2]);
        return out;
    }

    std::vector<double> flat3(const std::vector<Eigen::Vector3d> &v)
    {
        std::vector<double> out;
        out.reserve(3 * v.size());
        for (const Eigen::Vector3d &x : v)
            for (int c = 0; c < 3; c++)
                out.push_back(x[c]);
        return out;
    }

    // the Python's inputs as the state carries them (the IMU at the nodes, the rests, the still moments, the stations)
    RevisitInertial inertial_from_state(const RevisitStateFile &st)
    {
        RevisitInertial in;
        in.gyro = rows3(*st.find("gyro"));
        in.acc = rows3(*st.find("acc"));
        const std::vector<double> &b0 = st.find("bias0")->f;
        in.bias = Eigen::Vector3d(b0[0], b0[1], b0[2]);
        in.force = st.find("force")->q[0] != 0;
        const std::vector<double> &still = st.find("still")->f;
        for (std::size_t i = 0; i + 1 < still.size(); i += 2)
            in.still.emplace_back(still[i], still[i + 1]);
        const std::vector<double> &rests = st.find("rests")->f;
        for (std::size_t i = 0; i + 5 <= rests.size(); i += 5)
            in.rests.push_back({rests[i], Eigen::Vector3d(rests[i + 1], rests[i + 2], rests[i + 3]), rests[i + 4]});
        const double unit = st.find("unit")->f[0];
        in.unit = std::isnan(unit) ? REVISIT_GRAVITY / revisit_rest_size(in.acc) : unit;
        return in;
    }

    RevisitAlong along_from_state(const RevisitStateFile &st)
    {
        RevisitAlong a;
        a.t = st.find("along_t")->f;
        a.sigma = st.find("along_sigma")->f;
        a.all_t = st.find("along_all_t")->f;
        a.all_sigma = st.find("along_all_sigma")->f;
        a.view_direction = rows3(*st.find("along_view_direction"));
        const std::vector<double> &d = st.find("along_direction")->f;
        a.direction = Eigen::Vector3d(d[0], d[1], d[2]);
        const std::vector<double> &s = st.find("stretches")->f;
        for (std::size_t i = 0; i + 6 <= s.size(); i += 6)
        {
            RevisitAlongStretch x;
            x.number = static_cast<int>(s[i]);
            x.t0 = s[i + 1];
            x.t1 = s[i + 2];
            x.direction = Eigen::Vector3d(s[i + 3], s[i + 4], s[i + 5]);
            a.stretches.push_back(x);
        }
        return a;
    }

    // what one update gives, in the names of revisit_fit.py's UpdateExport (tools/passage_port_check.py update compares)
    RevisitStateFile update_file(const RevisitFitResult &res, const RevisitResume &resume, const RevisitInertial &inertial, const RevisitAlong &along,
                                 const RevisitRule &rule, int n_unknown, bool with_force)
    {
        using U = std::vector<std::uint64_t>;
        const RevisitUpdateParts &one = *res.one;
        const std::size_t K = res.knots.ids.size();
        RevisitStateFile f;
        f.put_int("level", {1}, {one.level});
        f.put_int("iteration", {1}, {one.iteration});
        f.put("seconds", {1}, {one.seconds});
        f.put_int("knot_ids", {K}, res.knots.ids);
        f.put("theta", U{K, 3}, flat3(resume.theta));
        f.put("u", U{K, 3}, flat3(resume.u));
        f.put("bias", U{static_cast<std::uint64_t>(res.moves.bias_before.front().size()), 3}, flat3(res.moves.bias_before.front()));
        const Eigen::Vector3d off = res.moves.offset_before.front();
        f.put("offset", {3}, {off.x(), off.y(), off.z()});
        f.put_int("gauge", {1}, {res.gauge});
        f.put("factor_before", {1}, {resume.factor});
        f.put("last_dir", {resume.last_dir.size()}, resume.last_dir);
        f.put("local_cap_s", {1}, {rule.local_cap_s});
        f.put_int("reversal_damping", {1}, {rule.reversal_damping ? 1 : 0});
        f.put_int("n_unknown", {1}, {n_unknown});
        f.put_int("with_force", {1}, {with_force ? 1 : 0});
        f.put("gyro", U{inertial.gyro.size(), 3}, flat3(inertial.gyro));
        f.put("acc", U{inertial.acc.size(), 3}, flat3(inertial.acc));
        f.put("unit", {1}, {inertial.unit});
        f.put("bias0", {3}, {inertial.bias.x(), inertial.bias.y(), inertial.bias.z()});
        f.put_int("force", {1}, {inertial.force ? 1 : 0});
        std::vector<double> still, rests;
        for (const auto &[a, b] : inertial.still)
        {
            still.push_back(a);
            still.push_back(b);
        }
        for (const RevisitRest &r : inertial.rests)
            for (const double v : {r.t, r.mean.x(), r.mean.y(), r.mean.z(), r.length})
                rests.push_back(v);
        f.put("still", U{inertial.still.size(), 2}, still);
        f.put("rests", U{inertial.rests.size(), 5}, rests);
        f.put("rw", {3}, {res.rw.x(), res.rw.y(), res.rw.z()});
        f.put("along_t", {along.t.size()}, along.t);
        f.put("along_sigma", {along.sigma.size()}, along.sigma);
        f.put("along_all_t", {along.all_t.size()}, along.all_t);
        f.put("along_all_sigma", {along.all_sigma.size()}, along.all_sigma);
        f.put("directions", U{res.directions.size(), 3}, flat3(res.directions));
        std::vector<std::int64_t> pa, pb;
        for (std::size_t i = 0; i < one.pair_a.size(); i++)
            for (int c = 0; c < 4; c++)
            {
                pa.push_back(one.pair_a[i][static_cast<std::size_t>(c)]);
                pb.push_back(one.pair_b[i][static_cast<std::size_t>(c)]);
            }
        f.put_int("pair_a", U{one.pair_a.size(), 4}, pa, 'i');
        f.put_int("pair_b", U{one.pair_b.size(), 4}, pb, 'i');
        f.put("pair_d", {one.pair_d.size()}, one.pair_d);
        f.put("pair_weight", {one.pair_weight.size()}, one.pair_weight);
        std::vector<std::int64_t> outside;
        if (one.outside)
            for (const auto &o : *one.outside)
                for (const long long v : o)
                    outside.push_back(v);
        f.put_int("outside", U{outside.size() / 2, 2}, outside);
        for (std::size_t s = 0; s < one.parts.size(); s++)
        {
            const std::string key = "source" + std::to_string(s);
            const Eigen::SparseMatrix<double, Eigen::RowMajor> M = one.parts[s].sparse();
            std::vector<std::int64_t> indptr(M.outerIndexPtr(), M.outerIndexPtr() + M.outerSize() + 1), indices(M.innerIndexPtr(), M.innerIndexPtr() + M.nonZeros());
            f.put_int(key + "_indptr", {indptr.size()}, indptr);
            f.put_int(key + "_indices", {indices.size()}, indices);
            f.put(key + "_data", {static_cast<std::uint64_t>(M.nonZeros())}, std::vector<double>(M.valuePtr(), M.valuePtr() + M.nonZeros()));
            f.put(key + "_gradient", {static_cast<std::uint64_t>(one.gradients[s].size())},
                  std::vector<double>(one.gradients[s].data(), one.gradients[s].data() + one.gradients[s].size()));
            f.put(key + "_cost", {1}, {one.costs[s]});
        }
        const auto vec = [](const Eigen::VectorXd &v) { return std::vector<double>(v.data(), v.data() + v.size()); };
        f.put("delta", {static_cast<std::uint64_t>(one.delta.size())}, vec(one.delta));
        f.put("div", {static_cast<std::uint64_t>(one.div.size())}, vec(one.div));
        f.put("factor", {1}, {one.factor});
        f.put("step", {static_cast<std::uint64_t>(one.step.size())}, vec(one.step));
        return f;
    }

    // a fit's state in the names of revisit_fit.py's save_state (its load_state reads the file, and fit --resume continues
    // from it: the Python fit's cost per term at the stage's state, design D8)
    RevisitStateFile fit_state_file(const RevisitFitResult &res, const RevisitTrack &start, const std::vector<std::pair<double, double>> &ranges,
                                    const std::vector<int> &stretches, const RevisitRule &rule)
    {
        using U = std::vector<std::uint64_t>;
        RevisitStateFile f;
        const std::size_t N = start.t.size(), K = res.knots.ids.size();
        f.put("t", {N}, start.t);
        std::vector<double> pose;
        pose.reserve(16 * N);
        for (std::size_t k = 0; k < N; k++)
        {
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                    pose.push_back(start.R[k](i, j));
                pose.push_back(start.p[k][i]);
            }
            for (const double v : {0.0, 0.0, 0.0, 1.0})
                pose.push_back(v);
        }
        f.put("base_pose", U{N, 4, 4}, pose);
        f.put_int("knot_ids", {K}, res.knots.ids);
        f.put("knot_s", {1}, {res.knots.ks});
        f.put("theta", U{K, 3}, flat3(res.theta));
        f.put("u", U{K, 3}, flat3(res.u));
        f.put("bias", U{res.bias.size(), 3}, flat3(res.bias));
        f.put("bias_t", {res.bias_t.size()}, res.bias_t);
        const Eigen::Vector3d off = res.offset ? *res.offset : Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
        f.put("offset", {3}, {off.x(), off.y(), off.z()});
        f.put_int("gauge", {1}, {res.gauge});
        std::vector<double> r;
        for (const auto &[a, b] : ranges)
        {
            r.push_back(a);
            r.push_back(b);
        }
        f.put("ranges", U{ranges.size(), 2}, r);
        f.put_int("stretches", {stretches.size()}, std::vector<std::int64_t>(stretches.begin(), stretches.end()));
        f.put("end_handle_s", {1}, {rule.end_handle_s});
        return f;
    }

    // the witness's reading of one trajectory (check --between of the Python, as the chain runs it: the default rule, the
    // two witness ranges to the millisecond)
    RevisitBetween witness_of(const RevisitTrack &pose, const FitPoints &fp, const std::vector<std::pair<double, double>> &ranges,
                              const RevisitParallelFor &parallel)
    {
        const RevisitRule rule;
        const RevisitPlacedPoints placed = revisit_place(pose, fp.node, fp.xyz, fp.t);
        const RevisitPatches P = revisit_form_patches(placed, rule, rule.voxel_m);
        return revisit_between_ranges(P, revisit_travel(pose.t, pose.p), ranges, rule, parallel);
    }

    void put_between(RevisitStateFile &f, const std::string &key, const RevisitBetween &b)
    {
        f.put_int(key + "_n", {1}, {b.n});
        f.put(key + "_comp", {3}, {b.comp.x(), b.comp.y(), b.comp.z()});
        f.put(key + "_sigma", {3}, {b.sigma.x(), b.sigma.y(), b.sigma.z()});
        f.put_int(key + "_count", {3}, {b.count[0], b.count[1], b.count[2]});
        f.put_int(key + "_voxels", {3}, {b.voxels[0], b.voxels[1], b.voxels[2]});
    }

    // the carry and the witness from a fit's saved state (--passage-state F --update carry; task 5.7): the walk carried
    // with the handle from the state's corrections, the witness on the state's start and on the carried walk, judged
    std::string carry_and_witness(const PassageTrack &track, const std::vector<PassagePortion> &portions, std::pair<double, double> walk,
                                  const PassageWindowPoints &load, const RevisitParallelFor &parallel, const PassageStageOptions &options, Logger &logger)
    {
        const RevisitStateFile &st = *options.state; // checked by carry_state_refusal
        std::string why;
        const std::vector<double> &t = st.find("t")->f;
        if (t != track.t)
            return "the state's node times are not this walk's";
        const std::vector<double> &rf = st.find("ranges")->f;
        std::vector<std::pair<double, double>> ranges;
        for (std::size_t i = 0; i + 1 < rf.size(); i += 2)
            ranges.emplace_back(rf[i], rf[i + 1]);
        RevisitRule rule;
        rule.end_handle_s = st.find("end_handle_s")->f[0];
        const RevisitKnots knots = revisit_knots(ranges, rule.knot_s);
        if (knots.ids != st.find("knot_ids")->q)
            return "the state's knots are not those of its range";
        RevisitTrack start;
        start.t = t;
        const std::vector<double> &bp = st.find("base_pose")->f;
        for (std::size_t k = 0; k < t.size(); k++)
        {
            const double *m = &bp[16 * k];
            Eigen::Matrix3d R;
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    R(i, j) = m[4 * i + j];
            start.R.push_back(R);
            start.p.emplace_back(m[3], m[7], m[11]);
        }
        const RevisitTrack fitted = revisit_corrected(start, knots, rows3(*st.find("theta")), rows3(*st.find("u")), ranges);
        std::vector<RevisitPiece> pieces;
        const RevisitTrack carried = revisit_written_pose(start, fitted, knots, ranges, rule, pieces, logger, why);
        if (!why.empty())
            return why;
        // the witness: the portion whose range the state's is, its ranges as the chain cuts them
        std::vector<std::pair<int, std::pair<double, double>>> ports;
        std::size_t k = portions.size();
        for (std::size_t i = 0; i < portions.size(); i++)
        {
            ports.push_back({portions[i].n, {portions[i].range[0], portions[i].range[1]}});
            if (ranges.size() == 1 && millisecond(portions[i].range[0]) == ranges[0].first && millisecond(portions[i].range[1]) == ranges[0].second)
                k = i;
        }
        if (k == portions.size())
            return "no portion of this walk has the state's range";
        const RevisitWitnessRanges wr = revisit_witness_ranges(ports, k, walk, RevisitWitnessRule{});
        for (const std::string &note : wr.notes)
            log_info(logger) << "  witness: " << note;
        RevisitStateFile out;
        using U = std::vector<std::uint64_t>;
        std::vector<double> pose;
        for (std::size_t n = 0; n < t.size(); n++)
        {
            for (int i = 0; i < 3; i++)
            {
                for (int j = 0; j < 3; j++)
                    pose.push_back(carried.R[n](i, j));
                pose.push_back(carried.p[n][i]);
            }
            for (const double v : {0.0, 0.0, 0.0, 1.0})
                pose.push_back(v);
        }
        out.put("pose", U{t.size(), 4, 4}, pose);
        std::vector<double> pv;
        for (const RevisitPiece &p : pieces)
        {
            for (const double v : {p.side == "before" ? 0.0 : 1.0, p.t_end, p.handle_t0, p.handle_t1, static_cast<double>(p.handle_nodes),
                                   static_cast<double>(p.nodes), p.t_far, p.shift.x(), p.shift.y(), p.shift.z(), p.turn_deg.x(), p.turn_deg.y(), p.turn_deg.z(),
                                   p.spread_deg, p.far_m, p.lever_m, p.blend_rate_deg_s})
                pv.push_back(v);
            for (const double v : p.across)
                pv.push_back(v);
            pv.push_back(p.warn_move ? 1.0 : 0.0);
            pv.push_back(p.warn_turn ? 1.0 : 0.0);
        }
        out.put("pieces", U{pieces.size(), 25}, pv);
        if (wr.before && wr.after)
        {
            const std::vector<std::pair<double, double>> wranges{{millisecond(wr.before->first), millisecond(wr.before->second)},
                                                                 {millisecond(wr.after->first), millisecond(wr.after->second)}};
            FitPoints fp;
            if (!fit_points(track, load, wranges, fp))
                return "the points of the witness ranges could not be read";
            const RevisitBetween b0 = witness_of(start, fp, wranges, parallel), b1 = witness_of(carried, fp, wranges, parallel);
            const RevisitWitness w = revisit_judge_witness(revisit_witness_reading(b0), revisit_witness_reading(b1), RevisitRule{}.min_pairs, RevisitWitnessRule{});
            put_between(out, "witness_start", b0);
            put_between(out, "witness_result", b1);
            out.put("witness_ranges", U{2, 2}, {wranges[0].first, wranges[0].second, wranges[1].first, wranges[1].second});
            out.put_int("witness_outcome", {1}, {w.outcome == "supported" ? 0 : (w.outcome == "contradicted" ? 2 : 1)});
            for (const RevisitWitnessDirection &d : w.directions)
                log_info(logger) << "  witness " << d.axis << ": " << (d.judged ? "before " + revisit_py_format(d.before * 100, "+.1f") + " cm (sigma " +
                                                                                       revisit_py_format(d.sigma_start * 100, ".1f") + ", " + std::to_string(d.n_start) +
                                                                                       " pairs), after " + revisit_py_format(d.after * 100, "+.1f") + " cm (sigma " +
                                                                                       revisit_py_format(d.sigma_result * 100, ".1f") + ", " + std::to_string(d.n_result) +
                                                                                       " pairs): " + (d.worse ? "WORSE" : "not worse")
                                                                                 : "not judged, " + d.why);
            log_info(logger) << "  witness: " << w.outcome;
        }
        if (options.states_out)
            options.states_out->emplace_back("passage_carry", std::move(out));
        return {};
    }

    // one update from the state the Python fit exported (--passage-state F --update L.I), with the stage's own inputs and
    // with the Python's (the state carries them), for tools/passage_port_check.py update. -> empty, or why not
    std::string one_update(const PassageTrack &track, const std::vector<double> &node_unix_s, const PassageStationsResult &stations,
                           const std::vector<PassagePortion> &portions, const Imu &imu, const Eigen::Vector3d &gyro_scale, const PassageWindowPoints &load,
                           const RevisitParallelFor &parallel, const PassageStageOptions &options, Logger &logger)
    {
        const RevisitStateFile &st = *options.state; // checked by update_state_refusal
        const int level = static_cast<int>(st.find("level")->q[0]), iteration = static_cast<int>(st.find("iteration")->q[0]);
        if (options.update != std::to_string(level) + "." + std::to_string(iteration))
            return "the state is of update " + std::to_string(level) + "." + std::to_string(iteration) + ", not " + options.update;
        const std::vector<double> &t = st.find("t")->f;
        if (t != track.t)
            return "the state's node times are not this walk's";
        const std::vector<double> &rf = st.find("ranges")->f;
        std::vector<std::pair<double, double>> ranges;
        for (std::size_t i = 0; i + 1 < rf.size(); i += 2)
            ranges.emplace_back(rf[i], rf[i + 1]);
        const PassagePortion *portion = nullptr;
        for (const PassagePortion &p : portions)
            if (ranges.size() == 1 && millisecond(p.range[0]) == ranges[0].first && millisecond(p.range[1]) == ranges[0].second)
                portion = &p;
        if (!portion)
            return "no portion of this walk has the state's range";
        RevisitRule rule;
        rule.local_cap_s = st.find("local_cap_s")->f[0];
        rule.reversal_damping = st.find("reversal_damping")->q[0] != 0;
        rule.max_iterations = std::max(rule.max_iterations, iteration);
        const RevisitKnots knots = revisit_knots(ranges, rule.knot_s);
        if (knots.ids != st.find("knot_ids")->q)
            return "the state's knots are not those of its range";
        // the start: the state's own (the Python's trajectory, every digit)
        RevisitTrack start;
        start.t = t;
        const std::vector<double> &bp = st.find("base_pose")->f;
        for (std::size_t k = 0; k < t.size(); k++)
        {
            const double *m = &bp[16 * k];
            Eigen::Matrix3d R;
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    R(i, j) = m[4 * i + j];
            start.R.push_back(R);
            start.p.emplace_back(m[3], m[7], m[11]);
        }
        RevisitResume resume;
        resume.theta = rows3(*st.find("theta"));
        resume.u = rows3(*st.find("u"));
        resume.bias = rows3(*st.find("bias"));
        const std::vector<double> &off = st.find("offset")->f;
        resume.offset = Eigen::Vector3d(off[0], off[1], off[2]);
        resume.gauge = static_cast<int>(st.find("gauge")->q[0]);
        resume.iteration = iteration - 1;
        resume.factor = st.find("factor_before")->f[0];
        resume.last_dir = st.find("last_dir")->f;

        FitPoints fp;
        if (!fit_points(track, load, ranges, fp))
            return "the points of the state's range could not be read";
        const RevisitAlong own_along = along_of(track, stations, portion->stretches, rule);
        const RevisitImu rimu = revisit_imu_of(imu, track.t.front(), node_unix_s.front(), gyro_scale);
        std::string inertial_why;
        const RevisitInertial own_inertial = inertial_of(start, node_unix_s, rimu, imu, ranges, rule, logger, inertial_why);
        if (!inertial_why.empty())
            return inertial_why;
        const bool python_inputs = st.find("gyro") && st.find("along_t");
        for (int round = 0; round < (python_inputs ? 2 : 1); round++)
        {
            const RevisitInertial in_python = round == 1 ? inertial_from_state(st) : RevisitInertial{};
            const RevisitAlong along_python = round == 1 ? along_from_state(st) : RevisitAlong{};
            const RevisitInertial &inertial = round == 0 ? own_inertial : in_python;
            const RevisitAlong &along = round == 0 ? own_along : along_python;
            RevisitFitInputs in;
            in.start = start;
            in.node = &fp.node;
            in.xyz = &fp.xyz;
            in.t = &fp.t;
            in.ranges = ranges;
            in.along = &along;
            in.inertial = &inertial;
            RevisitFitOptions opt;
            opt.first_level = opt.last_level = level;
            opt.resume = &resume;
            opt.one_update = true;
            log_info(logger) << "passage fit: update " << options.update << " from " << options.state_file << " with "
                             << (round == 0 ? "the stage's own inputs" : "the Python's inputs (the state's IMU at the nodes, rests, still moments, stations)");
            const RevisitFitResult res = revisit_fit(in, rule, opt, parallel, logger);
            if (!res.stopped.empty())
                return "the update stopped: " + res.stopped;
            if (!res.one)
                return "the update was not reached";
            const bool with_force = inertial.force && rule.force_window_s > 0;
            const int n_unknown = static_cast<int>(res.one->delta.size());
            const std::string name = "passage_update_" + options.update + (round == 0 ? "" : "_python_inputs");
            if (options.states_out)
            {
                options.states_out->emplace_back(name, update_file(res, resume, inertial, along, rule, n_unknown, with_force));
                if (round == 0)
                    options.states_out->emplace_back(name + "_after", fit_state_file(res, start, ranges, portion->stretches, rule));
            }
            log_info(logger) << "passage fit: update " << options.update << " (" << name << "): " << res.one->pair_d.size() << " pairs, "
                             << revisit_py_format(res.one->seconds, ".1f") << " s";
        }
        return {};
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
    if (options.state)
    {
        // a state from a file is checked whole before the stations run (code review R47): a bad one is refused, not read
        const std::string why = options.update == "carry" ? carry_state_refusal(*options.state, track.t.size())
                                                          : update_state_refusal(*options.state, track.t.size());
        if (!why.empty())
            return failed("the state " + options.state_file + " is refused: " + why);
    }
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
    if (options.state && options.update == "carry")
    {
        if (const std::string why = carry_and_witness(track, portions, walk, load, revisit_parallel, options, logger); !why.empty())
            return failed("the carry and the witness from " + options.state_file + ": " + why);
        summary.status = "done";
        log_info(logger) << "passage fit summary: the carry and the witness from " << options.state_file << " (task 5.7); the loop closure's trajectory stands";
        return summary;
    }
    if (options.state)
    {
        std::vector<double> node_unix_s;
        for (const Window &w : windows)
            for (const auto &ts : w.timestamps)
                node_unix_s.push_back(ts.second);
        if (const std::string why = one_update(track, node_unix_s, stations, portions, imu,
                                                 Eigen::Vector3d(config.gyro_scale_x, config.gyro_scale_y, config.gyro_scale_z), load, revisit_parallel,
                                                 options, logger); !why.empty())
            return failed("one update from " + options.state_file + ": " + why);
        summary.status = "done";
        log_info(logger) << "passage fit: one update " << options.update << " from " << options.state_file << " (design D8); the loop closure's trajectory stands";
        log_info(logger) << "passage fit summary: one update, " << stations.stretches.size() << " stretches, " << portions.size() << " portions";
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
