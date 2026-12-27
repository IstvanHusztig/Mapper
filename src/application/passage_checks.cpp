#include "passage_checks.h"

#include "passage_inputs.h"
#include "revisit_carry.h"
#include "revisit_pairs.h"
#include "revisit_patches.h"
#include "revisit_witness.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>

using namespace passage_inputs;

namespace
{
using Ranges = std::vector<std::pair<double, double>>;

// whether a state's ranges are this portion's range: the chain hands the fit the range with every digit (change
// passage-fit-three-flaws, design D4), computed as the stage computes it but by another program, so the two are
// matched within a microsecond, not bit for bit
bool state_names_range(const PassagePortion &p, const std::vector<std::pair<double, double>> &ranges)
{
    return ranges.size() == 1 && std::abs(p.range[0] - ranges[0].first) <= 1e-6 && std::abs(p.range[1] - ranges[0].second) <= 1e-6;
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

// ---- the start's patches and pairs (--passage-parts fit) ------------------------------------------------------------

std::vector<std::string> voxel_cells(const RevisitPatches &P, std::size_t g)
{
    return {std::to_string(P.block[g]), std::to_string(P.iv[g][0]), std::to_string(P.iv[g][1]), std::to_string(P.iv[g][2])};
}

// one level of a portion at the start
struct StartLevel
{
    RevisitPatches patches;
    RevisitPairs pairs;
    RevisitHeld held;
    std::vector<std::size_t> ok; // the groups that are patches
};

void report_patches(const std::string &name, const StartLevel &level, PassageReport *report, Logger &logger)
{
    const RevisitPatches &P = level.patches;
    keep_in_parts(report, name, {"block", "ix", "iy", "iz", "cx", "cy", "cz", "nx", "ny", "nz", "sn", "spread", "cnt", "tm", "sx", "sy", "sz"},
                  level.ok.size(), [&](std::size_t i)
                  {
                      const std::size_t g = level.ok[i];
                      std::vector<std::string> r = voxel_cells(P, g);
                      for (const double v : {P.c[g].x(), P.c[g].y(), P.c[g].z(), P.n[g].x(), P.n[g].y(), P.n[g].z(), P.sn[g], P.spread[g], P.cnt[g], P.tm[g],
                                             P.sensor[g].x(), P.sensor[g].y(), P.sensor[g].z()})
                          r.push_back(num(v));
                      return r;
                  },
                  logger);
}

void report_pairs(const std::string &name, const StartLevel &level, PassageReport *report, Logger &logger)
{
    const RevisitPairs &pr = level.pairs;
    keep_in_parts(report, name,
                  {"a_block", "a_ix", "a_iy", "a_iz", "b_block", "b_ix", "b_iy", "b_iz", "d", "dt", "nx", "ny", "nz", "var", "weight", "sep", "axis"}, pr.size(),
                  [&](std::size_t i)
                  {
                      std::vector<std::string> r = voxel_cells(level.patches, static_cast<std::size_t>(pr.a[i]));
                      for (const std::string &x : voxel_cells(level.patches, static_cast<std::size_t>(pr.b[i])))
                          r.push_back(x);
                      for (const double v : {pr.d[i], pr.dt[i], pr.normal[i].x(), pr.normal[i].y(), pr.normal[i].z(), pr.var[i], pr.weight[i]})
                          r.push_back(num(v));
                      r.push_back(std::to_string(pr.sep[i]));
                      r.push_back(std::to_string(pr.axis[i]));
                      return r;
                  },
                  logger);
}

void report_held(const std::string &name, const RevisitHeld &held, const RevisitKnots &knots, PassageReport *report, Logger &logger)
{
    PassageReportTable table{name, {"knot", "t"}, {}};
    for (const char *kind : {"r", "t"})
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                table.columns.push_back(std::string(kind) + std::to_string(i) + std::to_string(j));
    for (int q = 0; q < knots.K(); q++)
    {
        std::vector<std::string> r{std::to_string(q), num(knots.time[static_cast<std::size_t>(q)])};
        for (const Eigen::Matrix3d *M : {&held.rotation[static_cast<std::size_t>(q)], &held.translation[static_cast<std::size_t>(q)]})
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    r.push_back(num((*M)(i, j)));
        table.rows.push_back(std::move(r));
    }
    keep(report, table, logger);
}

std::vector<std::string> level_row(std::size_t number, double voxel, double gate, const StartLevel &level, const std::string &seconds)
{
    std::size_t classes[5] = {0, 0, 0, 0, 0};
    for (const RevisitPairClass c : level.pairs.cls)
        classes[static_cast<std::size_t>(c)]++;
    const RevisitPairs &pr = level.pairs;
    std::vector<std::string> row{std::to_string(number), num(voxel), num(gate), std::to_string(level.patches.size()), std::to_string(level.ok.size()),
                                 std::to_string(pr.raw), std::to_string(pr.confirmed), std::to_string(pr.regated), std::to_string(pr.size())};
    for (const std::size_t n : classes)
        row.push_back(std::to_string(n));
    row.push_back(seconds);
    return row;
}

// the start's patches, pairs and held directions per level of a portion, as tools/revisit_fit.py's first update of each
// level forms them from the start (no correction), for tools/passage_port_check.py pairs. Tables passage_levels_p<n>,
// passage_patches_p<n>_l<L>_<part> (the patches), passage_pairs_p<n>_l<L>_<part>, passage_held_p<n>_l<L>.
void report_start_pairs(const PassageCheckInputs &inputs, const PassagePortion &portion, PassageReport *report, Logger &logger)
{
    const RevisitRule rule;
    const Ranges ranges{{portion.range[0], portion.range[1]}};
    const std::string tag = "_p" + std::to_string(portion.n);
    const auto start = std::chrono::steady_clock::now();
    FitPoints fp;
    if (!fit_points(inputs.track, inputs.load, ranges, fp))
    {
        log_warning(logger) << "passage fit: the points of portion " << portion.n << " could not be read";
        return;
    }
    const RevisitPlacedPoints placed = revisit_place(start_of(inputs.track, inputs.stations.positions), fp.node, fp.xyz, fp.t);
    log_info(logger) << "passage fit: portion " << portion.n << " range " << num(ranges[0].first) << "-" << num(ranges[0].second) << " s: "
                     << fp.t.size() << " points read in " << seconds_text(start) << " s";
    const RevisitKnots knots = revisit_knots(ranges, rule.knot_s);
    const RevisitTravel travel = revisit_travel(inputs.track.t, inputs.stations.positions);
    PassageReportTable levels{"passage_levels" + tag, {"level", "voxel", "gate", "groups", "patches", "raw", "confirmed", "regated", "pairs", "within_pass",
                                                        "visit_vertical", "visit_along", "visit_sideways", "visit_no_axis", "seconds"}, {}};
    for (std::size_t li = 0; li < REVISIT_LEVELS.size(); li++)
    {
        const auto t0 = std::chrono::steady_clock::now();
        const double voxel = REVISIT_LEVELS[li].first * rule.voxel_m, gate = REVISIT_LEVELS[li].second;
        StartLevel level;
        level.patches = revisit_form_patches(placed, rule, voxel);
        level.pairs = revisit_level_pairs(level.patches, travel, gate, rule, inputs.parallel);
        level.held = revisit_held_directions(level.patches, level.pairs, knots, rule);
        const std::string seconds = seconds_text(t0);
        for (std::size_t g = 0; g < level.patches.size(); g++)
            if (level.patches.ok[g])
                level.ok.push_back(g);
        levels.rows.push_back(level_row(li + 1, voxel, gate, level, seconds));
        log_info(logger) << "passage fit: portion " << portion.n << " level " << li + 1 << " at the start: " << level.patches.size() << " groups, "
                         << level.ok.size() << " patches, " << level.pairs.raw << " pairs found, " << level.pairs.confirmed << " confirmed, "
                         << level.pairs.regated << " out by the second gate, " << level.pairs.size() << " pairs; " << seconds << " s";
        const std::string lv = tag + "_l" + std::to_string(li + 1);
        report_patches("passage_patches" + lv, level, report, logger);
        report_pairs("passage_pairs" + lv, level, report, logger);
        report_held("passage_held" + lv, level.held, knots, report, logger);
    }
    keep(report, levels, logger);
}

// ---- the state exchange: a state the Python fit exported, and what the update gives --------------------------------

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

Ranges ranges_in(const RevisitStateFile &st)
{
    const std::vector<double> &r = st.find("ranges")->f;
    Ranges out;
    for (std::size_t i = 0; i + 1 < r.size(); i += 2)
        out.emplace_back(r[i], r[i + 1]);
    return out;
}

// the ranges a checked state names (pairs of times, at least one)
std::string state_ranges(StateCheck &c, const RevisitStateFile &st, Ranges &ranges)
{
    if (!c.has("ranges", true, StateCheck::ANY, 2))
        return c.why;
    ranges = ranges_in(st);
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
    Ranges ranges;
    if (const std::string why = state_ranges(c, st, ranges); !why.empty())
        return why;
    const std::size_t K = static_cast<std::size_t>(revisit_knots(ranges, RevisitRule{}.knot_s).K());
    c.has("theta", true, 3 * K);
    c.has("u", true, 3 * K);
    return c.why;
}

// a state for one update (--update L.I), with the Python's inputs when it carries any of them
std::string update_state_refusal(const RevisitStateFile &st, std::size_t n_nodes, const Eigen::Vector3d &gyro_scale)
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
    Ranges ranges;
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
        c.has("gyro_scale", true, 3); // a state without it is from before the gyro was scaled (passage-fit-three-flaws D3)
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
        // the state's gyro is scaled as the Python's --settings said (design D3): compared with the stage's own only
        // when the scales agree
        const RevisitStateArray *s = st.find("gyro_scale");
        if (c.why.empty() && Eigen::Vector3d(s->f[0], s->f[1], s->f[2]) != gyro_scale)
            return "the state's gyro is scaled by " + revisit_py_format(s->f[0], "g") + " " + revisit_py_format(s->f[1], "g") + " " +
                   revisit_py_format(s->f[2], "g") + ", this run's settings scale it by " + revisit_py_format(gyro_scale.x(), "g") + " " +
                   revisit_py_format(gyro_scale.y(), "g") + " " + revisit_py_format(gyro_scale.z(), "g") +
                   " (export the state with revisit_fit.py --settings and these settings)";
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

std::vector<double> flat2(const Ranges &pairs)
{
    std::vector<double> out;
    out.reserve(2 * pairs.size());
    for (const auto &[a, b] : pairs)
    {
        out.push_back(a);
        out.push_back(b);
    }
    return out;
}

// every node's pose as a 4 x 4 matrix, row by row, and back
std::vector<double> flat_poses(const RevisitTrack &track)
{
    std::vector<double> out;
    out.reserve(16 * track.t.size());
    for (std::size_t k = 0; k < track.t.size(); k++)
    {
        for (int i = 0; i < 3; i++)
        {
            for (int j = 0; j < 3; j++)
                out.push_back(track.R[k](i, j));
            out.push_back(track.p[k][i]);
        }
        for (const double v : {0.0, 0.0, 0.0, 1.0})
            out.push_back(v);
    }
    return out;
}

// the state's own start (the trajectory its fit started from, every digit)
RevisitTrack start_from_state(const RevisitStateFile &st)
{
    RevisitTrack start;
    start.t = st.find("t")->f;
    const std::vector<double> &poses = st.find("base_pose")->f;
    for (std::size_t k = 0; k < start.t.size(); k++)
    {
        const double *m = &poses[16 * k];
        Eigen::Matrix3d R;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                R(i, j) = m[4 * i + j];
        start.R.push_back(R);
        start.p.emplace_back(m[3], m[7], m[11]);
    }
    return start;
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

using U = std::vector<std::uint64_t>; // an array's sizes

void put_inertial(RevisitStateFile &f, const RevisitInertial &inertial)
{
    f.put("gyro", U{inertial.gyro.size(), 3}, flat3(inertial.gyro));
    f.put("acc", U{inertial.acc.size(), 3}, flat3(inertial.acc));
    f.put("unit", {1}, {inertial.unit});
    f.put("bias0", {3}, {inertial.bias.x(), inertial.bias.y(), inertial.bias.z()});
    f.put_int("force", {1}, {inertial.force ? 1 : 0});
    std::vector<double> rests;
    for (const RevisitRest &r : inertial.rests)
        for (const double v : {r.t, r.mean.x(), r.mean.y(), r.mean.z(), r.length})
            rests.push_back(v);
    f.put("still", U{inertial.still.size(), 2}, flat2(inertial.still));
    f.put("rests", U{inertial.rests.size(), 5}, rests);
}

void put_pairs(RevisitStateFile &f, const RevisitUpdateParts &one)
{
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
}

// each source's normal matrix (compressed rows), gradient and cost
void put_sources(RevisitStateFile &f, const RevisitUpdateParts &one)
{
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
}

// what one update gives, in the names of revisit_fit.py's UpdateExport (tools/passage_port_check.py update compares)
RevisitStateFile update_file(const RevisitFitResult &res, const RevisitResume &resume, const RevisitInertial &inertial, const RevisitAlong &along,
                             const RevisitRule &rule, int n_unknown, bool with_force, const Eigen::Vector3d &gyro_scale)
{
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
    f.put("gyro_scale", {3}, {gyro_scale.x(), gyro_scale.y(), gyro_scale.z()});
    put_inertial(f, inertial);
    f.put("rw", {3}, {res.rw.x(), res.rw.y(), res.rw.z()});
    f.put("along_t", {along.t.size()}, along.t);
    f.put("along_sigma", {along.sigma.size()}, along.sigma);
    f.put("along_all_t", {along.all_t.size()}, along.all_t);
    f.put("along_all_sigma", {along.all_sigma.size()}, along.all_sigma);
    f.put("directions", U{res.directions.size(), 3}, flat3(res.directions));
    put_pairs(f, one);
    std::vector<std::int64_t> outside;
    if (one.outside)
        for (const auto &o : *one.outside)
            for (const long long v : o)
                outside.push_back(v);
    f.put_int("outside", U{outside.size() / 2, 2}, outside);
    put_sources(f, one);
    const auto vec = [](const Eigen::VectorXd &v) { return std::vector<double>(v.data(), v.data() + v.size()); };
    f.put("delta", {static_cast<std::uint64_t>(one.delta.size())}, vec(one.delta));
    f.put("div", {static_cast<std::uint64_t>(one.div.size())}, vec(one.div));
    f.put("factor", {1}, {one.factor});
    f.put("step", {static_cast<std::uint64_t>(one.step.size())}, vec(one.step));
    return f;
}

void put_between(RevisitStateFile &f, const std::string &key, const RevisitBetween &b)
{
    f.put_int(key + "_n", {1}, {b.n});
    f.put(key + "_comp", {3}, {b.comp.x(), b.comp.y(), b.comp.z()});
    f.put(key + "_sigma", {3}, {b.sigma.x(), b.sigma.y(), b.sigma.z()});
    f.put_int(key + "_count", {3}, {b.count[0], b.count[1], b.count[2]});
    f.put_int(key + "_voxels", {3}, {b.voxels[0], b.voxels[1], b.voxels[2]});
}

void put_pieces(RevisitStateFile &f, const std::vector<RevisitPiece> &pieces)
{
    std::vector<double> values;
    for (const RevisitPiece &p : pieces)
    {
        for (const double v : {p.side == "before" ? 0.0 : 1.0, p.t_end, p.handle_t0, p.handle_t1, static_cast<double>(p.handle_nodes),
                               static_cast<double>(p.nodes), p.t_far, p.shift.x(), p.shift.y(), p.shift.z(), p.turn_deg.x(), p.turn_deg.y(), p.turn_deg.z(),
                               p.spread_deg, p.far_m, p.lever_m, p.blend_rate_deg_s})
            values.push_back(v);
        for (const double v : p.across)
            values.push_back(v);
        values.push_back(p.warn_move ? 1.0 : 0.0);
        values.push_back(p.warn_turn ? 1.0 : 0.0);
    }
    f.put("pieces", U{pieces.size(), 25}, values);
}

std::string witness_line(const RevisitWitnessDirection &d)
{
    if (!d.judged)
        return "not judged, " + d.why;
    const auto side = [](double value, double sigma, long long n)
    {
        return revisit_py_format(value * 100, "+.1f") + " cm (sigma " + revisit_py_format(sigma * 100, ".1f") + ", " + std::to_string(n) + " pairs)";
    };
    return "before " + side(d.before, d.sigma_start, d.n_start) + ", after " + side(d.after, d.sigma_result, d.n_result) + ": " + (d.worse ? "WORSE" : "not worse");
}

// the portion of this walk whose range is the state's; the portions' count: none
std::size_t portion_of_state(const std::vector<PassagePortion> &portions, const Ranges &ranges)
{
    std::size_t found = portions.size();
    for (std::size_t i = 0; i < portions.size(); i++)
        if (state_names_range(portions[i], ranges))
            found = i;
    return found;
}

// the fit a state was saved from: its start, its range and its knots
struct StateFit
{
    RevisitTrack start;
    Ranges ranges;
    RevisitKnots knots;
};

constexpr const char *OTHER_WALK = "the state's node times are not this walk's";
constexpr const char *NO_PORTION = "no portion of this walk has the state's range";

// -> empty, or why the state does not fit its own range
std::string read_state_fit(const RevisitStateFile &st, double knot_s, StateFit &fit)
{
    fit.ranges = ranges_in(st);
    fit.knots = revisit_knots(fit.ranges, knot_s);
    if (fit.knots.ids != st.find("knot_ids")->q)
        return "the state's knots are not those of its range";
    fit.start = start_from_state(st);
    return {};
}

// the carry and the witness from a fit's saved state (--passage-state F --update carry; task 5.7): the walk carried
// with the handle from the state's corrections, the witness on the state's start and on the carried walk, judged
std::string carry_and_witness(const PassageCheckInputs &inputs, const PassageStageOptions &options, Logger &logger)
{
    const RevisitStateFile &st = *options.state; // checked by carry_state_refusal
    RevisitRule rule;
    rule.end_handle_s = st.find("end_handle_s")->f[0];
    if (st.find("t")->f != inputs.track.t)
        return OTHER_WALK;
    StateFit fit;
    std::string why = read_state_fit(st, rule.knot_s, fit);
    if (!why.empty())
        return why;
    const RevisitTrack fitted = revisit_corrected(fit.start, fit.knots, rows3(*st.find("theta")), rows3(*st.find("u")), fit.ranges);
    std::vector<RevisitPiece> pieces;
    const RevisitTrack carried = revisit_written_pose(fit.start, fitted, fit.knots, fit.ranges, rule, pieces, logger, why);
    if (!why.empty())
        return why;
    // the witness: the portion whose range the state's is, its ranges as the chain cuts them
    const std::size_t portion = portion_of_state(inputs.portions, fit.ranges);
    if (portion == inputs.portions.size())
        return NO_PORTION;
    std::vector<std::pair<int, std::pair<double, double>>> ports;
    for (const PassagePortion &p : inputs.portions)
        ports.push_back({p.n, {p.range[0], p.range[1]}});
    const RevisitWitnessRanges wr = revisit_witness_ranges(ports, portion, inputs.walk, RevisitWitnessRule{});
    for (const std::string &note : wr.notes)
        log_info(logger) << "  witness: " << note;
    RevisitStateFile out;
    out.put("pose", U{carried.t.size(), 4, 4}, flat_poses(carried));
    put_pieces(out, pieces);
    if (wr.before && wr.after)
    {
        const Ranges wranges{*wr.before, *wr.after};
        FitPoints fp;
        if (!fit_points(inputs.track, inputs.load, wranges, fp))
            return "the points of the witness ranges could not be read";
        const RevisitBetween b0 = witness_of(fit.start, fp, wranges, inputs.parallel), b1 = witness_of(carried, fp, wranges, inputs.parallel);
        const RevisitWitness w = revisit_judge_witness(revisit_witness_reading(b0), revisit_witness_reading(b1), RevisitRule{}.min_pairs, RevisitWitnessRule{});
        put_between(out, "witness_start", b0);
        put_between(out, "witness_result", b1);
        out.put("witness_ranges", U{2, 2}, flat2(wranges));
        out.put_int("witness_outcome", {1}, {w.outcome == "supported" ? 0 : (w.outcome == "contradicted" ? 2 : 1)});
        for (const RevisitWitnessDirection &d : w.directions)
            log_info(logger) << "  witness " << d.axis << ": " << witness_line(d);
        log_info(logger) << "  witness: " << w.outcome;
    }
    if (options.states_out)
        options.states_out->emplace_back("passage_carry", std::move(out));
    return {};
}

RevisitResume resume_from_state(const RevisitStateFile &st)
{
    RevisitResume resume;
    resume.theta = rows3(*st.find("theta"));
    resume.u = rows3(*st.find("u"));
    resume.bias = rows3(*st.find("bias"));
    const std::vector<double> &off = st.find("offset")->f;
    resume.offset = Eigen::Vector3d(off[0], off[1], off[2]);
    resume.gauge = static_cast<int>(st.find("gauge")->q[0]);
    resume.iteration = static_cast<int>(st.find("iteration")->q[0]) - 1;
    resume.factor = st.find("factor_before")->f[0];
    resume.last_dir = st.find("last_dir")->f;
    return resume;
}

// one update from the state the Python fit exported (--passage-state F --update L.I), with the stage's own inputs and
// with the Python's (the state carries them), for tools/passage_port_check.py update. -> empty, or why not
std::string one_update(const PassageCheckInputs &inputs, const PassageStageOptions &options, Logger &logger)
{
    const RevisitStateFile &st = *options.state; // checked by update_state_refusal
    const int level = static_cast<int>(st.find("level")->q[0]), iteration = static_cast<int>(st.find("iteration")->q[0]);
    if (options.update != std::to_string(level) + "." + std::to_string(iteration))
        return "the state is of update " + std::to_string(level) + "." + std::to_string(iteration) + ", not " + options.update;
    RevisitRule rule;
    rule.local_cap_s = st.find("local_cap_s")->f[0];
    rule.reversal_damping = st.find("reversal_damping")->q[0] != 0;
    rule.max_iterations = std::max(rule.max_iterations, iteration);
    if (st.find("t")->f != inputs.track.t)
        return OTHER_WALK;
    const std::size_t portion = portion_of_state(inputs.portions, ranges_in(st));
    if (portion == inputs.portions.size())
        return NO_PORTION;
    const std::vector<int> &stretches = inputs.portions[portion].stretches;
    StateFit fit;
    if (const std::string why = read_state_fit(st, rule.knot_s, fit); !why.empty())
        return why;

    FitPoints fp;
    if (!fit_points(inputs.track, inputs.load, fit.ranges, fp))
        return "the points of the state's range could not be read";
    const std::vector<double> node_unix_s = node_unix_seconds(inputs.windows);
    const RevisitImu rimu = revisit_imu_of(inputs.imu, inputs.track.t.front(), node_unix_s.front());
    std::string why;
    const RevisitInertial own_inertial = inertial_of(fit.start, node_unix_s, rimu, inputs.imu, fit.ranges, rule, logger, why);
    if (!why.empty())
        return why;
    const RevisitAlong own_along = along_of(inputs.track, inputs.stations, stretches, rule);
    const RevisitResume resume = resume_from_state(st);

    const auto update_with = [&](const RevisitInertial &inertial, const RevisitAlong &along, const char *whose, const std::string &name, bool with_after) -> std::string
    {
        RevisitFitInputs in;
        in.start = fit.start;
        in.node = &fp.node;
        in.xyz = &fp.xyz;
        in.t = &fp.t;
        in.ranges = fit.ranges;
        in.along = &along;
        in.inertial = &inertial;
        RevisitFitOptions opt;
        opt.first_level = opt.last_level = level;
        opt.resume = &resume;
        opt.one_update = true;
        log_info(logger) << "passage fit: update " << options.update << " from " << options.state_file << " with " << whose;
        const RevisitFitResult res = revisit_fit(in, rule, opt, inputs.parallel, logger);
        if (!res.stopped.empty())
            return "the update stopped: " + res.stopped;
        if (!res.one)
            return "the update was not reached";
        if (options.states_out)
        {
            const bool with_force = inertial.force && rule.force_window_s > 0;
            const int n_unknown = static_cast<int>(res.one->delta.size());
            options.states_out->emplace_back(name, update_file(res, resume, inertial, along, rule, n_unknown, with_force, inputs.gyro_scale));
            if (with_after)
                options.states_out->emplace_back(name + "_after", passage_fit_state(res, fit.start, fit.ranges, stretches, rule));
        }
        log_info(logger) << "passage fit: update " << options.update << " (" << name << "): " << res.one->pair_d.size() << " pairs, "
                         << revisit_py_format(res.one->seconds, ".1f") << " s";
        return {};
    };
    const std::string name = "passage_update_" + options.update;
    why = update_with(own_inertial, own_along, "the stage's own inputs", name, true);
    if (why.empty() && st.find("gyro") && st.find("along_t"))
        why = update_with(inertial_from_state(st), along_from_state(st),
                          "the Python's inputs (the state's IMU at the nodes, rests, still moments, stations)", name + "_python_inputs", false);
    return why;
}

PassageFitSummary done()
{
    PassageFitSummary summary;
    summary.ran = true;
    summary.status = "done";
    return summary;
}

PassageFitSummary failed(const std::string &why)
{
    PassageFitSummary summary;
    summary.ran = true;
    summary.status = "failed";
    summary.error = why;
    return summary;
}

PassageFitSummary portions_only(const PassageCheckInputs &inputs, Logger &logger)
{
    PassageFitSummary summary = done();
    int to_fit = 0;
    for (const PassagePortion &p : inputs.portions)
    {
        to_fit += p.to_fit ? 1 : 0;
        if (!p.to_fit)
            summary.portions.push_back({p.n, p.range[0], p.range[1], "not fitted", p.reason});
    }
    log_info(logger) << "passage fit: stopped after the portions (--passage-parts portions); the loop closure's trajectory stands";
    log_info(logger) << "passage fit summary: portions only, " << inputs.stations.stretches.size() << " stretches, " << inputs.portions.size() << " portions, "
                     << to_fit << " to be fitted";
    return summary;
}

PassageFitSummary start_pairs_only(const PassageCheckInputs &inputs, PassageReport *report, Logger &logger)
{
    for (const PassagePortion &p : inputs.portions)
        if (p.to_fit)
            report_start_pairs(inputs, p, report, logger);
    log_info(logger) << "passage fit: stopped after the start's patches and pairs (--passage-parts fit); the loop closure's trajectory stands";
    log_info(logger) << "passage fit summary: the start's pairs only, " << inputs.stations.stretches.size() << " stretches, " << inputs.portions.size() << " portions";
    return done();
}

PassageFitSummary from_state(const PassageCheckInputs &inputs, const PassageStageOptions &options, Logger &logger)
{
    if (options.update == "carry")
    {
        if (const std::string why = carry_and_witness(inputs, options, logger); !why.empty())
            return failed("the carry and the witness from " + options.state_file + ": " + why);
        log_info(logger) << "passage fit summary: the carry and the witness from " << options.state_file << " (task 5.7); the loop closure's trajectory stands";
        return done();
    }
    if (const std::string why = one_update(inputs, options, logger); !why.empty())
        return failed("one update from " + options.state_file + ": " + why);
    log_info(logger) << "passage fit: one update " << options.update << " from " << options.state_file << " (design D8); the loop closure's trajectory stands";
    log_info(logger) << "passage fit summary: one update, " << inputs.stations.stretches.size() << " stretches, " << inputs.portions.size() << " portions";
    return done();
}
} // namespace

std::string passage_state_refusal(const PassageStageOptions &options, std::size_t n_nodes, const Eigen::Vector3d &gyro_scale)
{
    if (!options.state)
        return {};
    return options.update == "carry" ? carry_state_refusal(*options.state, n_nodes) : update_state_refusal(*options.state, n_nodes, gyro_scale);
}

bool passage_check_asked(const PassageStageOptions &options)
{
    return options.state || options.parts == "portions" || options.parts == "fit";
}

PassageFitSummary passage_stations_only(const PassageStationsResult &stations, Logger &logger)
{
    log_info(logger) << "passage fit: stopped after the stations (--passage-parts stations); the loop closure's trajectory stands";
    log_info(logger) << "passage fit summary: stations only, " << stations.stretches.size() << " stretches, 0 portions";
    return done();
}

PassageFitSummary run_passage_check(const PassageCheckInputs &inputs, const PassageStageOptions &options, PassageReport *report, Logger &logger)
{
    if (options.parts == "portions")
        return portions_only(inputs, logger);
    if (options.state)
        return from_state(inputs, options, logger);
    return start_pairs_only(inputs, report, logger);
}

RevisitStateFile passage_fit_state(const RevisitFitResult &res, const RevisitTrack &start, const std::vector<std::pair<double, double>> &ranges,
                                   const std::vector<int> &stretches, const RevisitRule &rule)
{
    RevisitStateFile f;
    const std::size_t N = start.t.size(), K = res.knots.ids.size();
    f.put("t", {N}, start.t);
    f.put("base_pose", U{N, 4, 4}, flat_poses(start));
    f.put_int("knot_ids", {K}, res.knots.ids);
    f.put("knot_s", {1}, {res.knots.ks});
    f.put("theta", U{K, 3}, flat3(res.theta));
    f.put("u", U{K, 3}, flat3(res.u));
    f.put("bias", U{res.bias.size(), 3}, flat3(res.bias));
    f.put("bias_t", {res.bias_t.size()}, res.bias_t);
    const Eigen::Vector3d off = res.offset ? *res.offset : Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
    f.put("offset", {3}, {off.x(), off.y(), off.z()});
    f.put_int("gauge", {1}, {res.gauge});
    f.put("ranges", U{ranges.size(), 2}, flat2(ranges));
    f.put_int("stretches", {stretches.size()}, std::vector<std::int64_t>(stretches.begin(), stretches.end()));
    f.put("end_handle_s", {1}, {rule.end_handle_s});
    return f;
}
