#include "passage_inputs.h"

#include "passage_rests.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <iomanip>
#include <sstream>

namespace passage_inputs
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

std::string seconds_text(std::chrono::steady_clock::time_point since)
{
    std::ostringstream s;
    s << std::fixed << std::setprecision(1) << std::chrono::duration<double>(std::chrono::steady_clock::now() - since).count();
    return s.str();
}
void keep(PassageReport *report, const PassageReportTable &table, Logger &logger)
{
    if (report && !report->table(table))
        log_warning(logger) << "passage fit: the table " << table.name << " could not be kept";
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
        readings.push_back(passage_window_reading(w));
    }
    return passage_track(std::move(t), std::move(R), std::move(pos), std::move(first), std::move(readings));
}

std::vector<double> node_unix_seconds(const std::vector<Window> &windows)
{
    std::vector<double> out;
    for (const Window &w : windows)
        for (const auto &ts : w.timestamps)
            out.push_back(ts.second);
    return out;
}

// load_points of tools/revisit_fit.py: the points of the windows that reach into the ranges, with a node of their
// window and a time inside a range; their node (global), their place in the node's frame, their time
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

// ---- the fit's inputs of a portion, as tools/passage_chain.py hands them to revisit_fit.py fit (--stations
// --stretch N --trajectory <stations>/trajectory --range T0 T1): the stations' trajectory as the start, its stretches'
// placements as the stations along, the recording's IMU at the nodes
RevisitTrack start_of(const PassageTrack &track, const std::vector<Eigen::Vector3d> &positions)
{
    return RevisitTrack{track.t, track.R, positions};
}

// stretch_along of the Python for the portion's stretches, each along the stations' direction (not turned: a
// portion turns them with the trajectory it starts from, passage_turned_along)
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
        const std::size_t views_before = along.t.size();
        // the placement's times and sigmas as computed (change passage-fit-three-flaws, design D4: the Python's
        // placement files carry every digit); the 0.01 m floor of a station's sigma is the fit's rule
        for (std::size_t k = 0; k < r.grid.size(); k++)
        {
            if (std::isnan(r.sigma[k]))
                continue;
            const double t = r.grid[k], sigma = r.sigma[k];
            along.all_t.push_back(t);
            along.all_sigma.push_back(sigma);
            if (sigma <= rule.station_sigma_max_m)
            {
                along.t.push_back(t);
                along.sigma.push_back(std::max(sigma, 0.01));
                along.view_direction.push_back(s.direction);
            }
        }
        s.views = along.t.size() - views_before;
        along.stretches.push_back(s);
    }
    if (!along.stretches.empty())
        along.direction = along.stretches.front().direction;
    return along;
}

// the IMU the fit reads: on the nodes' clock as gyro_rests reads it (the first node's time plus the unix stamps'
// difference to the first node's), unix seconds, gyro and accelerometer (the floats dMapper read, widened): the gyro
// as the load scaled it (`gyro_scale_*`), as the Python fit reads it with --settings (change passage-fit-three-flaws,
// design D3)
RevisitImu revisit_imu_of(const Imu &imu, double node_t0, double node_unix0)
{
    RevisitImu out;
    for (const ImuSample &s : imu)
    {
        out.t.push_back(node_t0 + (s.timestamps.second - node_unix0));
        out.unix_s.push_back(s.timestamps.second);
        out.gyro.push_back(s.gyro.cast<double>());
        out.acc.push_back(s.acc.cast<double>());
    }
    return out;
}

namespace
{
// the IMU sample of each node, the nearest by its unix stamp; false: one is more than 2.5 ms away
bool samples_at_nodes(const std::vector<double> &node_unix_s, const RevisitImu &rimu, RevisitInertial &in)
{
    const std::vector<double> &u = rimu.unix_s;
    for (const double x : node_unix_s)
    {
        std::size_t k = std::min(passage_np::searchsorted_left(u, x), u.size() - 1);
        if (k > 0 && std::abs(u[k - 1] - x) < std::abs(u[k] - x))
            k--;
        if (std::abs(u[k] - x) > 2.5e-3)
            return false;
        in.gyro.push_back(rimu.gyro[k]);
        in.acc.push_back(rimu.acc[k]);
    }
    return true;
}

// the still moments of the gait reading (every 0.1 s): from, to
std::vector<std::pair<double, double>> still_moments(const Imu &imu)
{
    std::vector<std::pair<double, double>> still;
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
            still.emplace_back(*a, t);
            a.reset();
        }
    }
    return still;
}
} // namespace

// nodes_inertial and set_fit_inertial of the Python: the IMU sample of each node (the nearest by its unix stamp), the
// still moments of the gait reading (every 0.1 s), the bias's start value (the start's rate against the gyro), the
// rests, the accelerometer term by the time-shift guard. Empty `why` or the reason it cannot be made.
RevisitInertial inertial_of(const RevisitTrack &start, const std::vector<double> &node_unix_s, const RevisitImu &rimu, const Imu &imu,
                            const std::vector<std::pair<double, double>> &ranges, const RevisitRule &rule, Logger &logger, std::string &why)
{
    RevisitInertial in;
    if (!samples_at_nodes(node_unix_s, rimu, in))
    {
        why = "the nodes' stamps are not IMU samples of this recording (more than 2.5 ms apart)";
        return in;
    }
    in.still = still_moments(imu);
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

// the witness's reading of one trajectory (check --between of the Python, as the chain runs it: the default rule, the
// two witness ranges)
RevisitBetween witness_of(const RevisitTrack &pose, const FitPoints &fp, const std::vector<std::pair<double, double>> &ranges,
                          const RevisitParallelFor &parallel)
{
    const RevisitRule rule;
    const RevisitPlacedPoints placed = revisit_place(pose, fp.node, fp.xyz, fp.t);
    const RevisitPatches P = revisit_form_patches(placed, rule, rule.voxel_m);
    return revisit_between_ranges(P, revisit_travel(pose.t, pose.p), ranges, rule, parallel);
}
} // namespace passage_inputs
