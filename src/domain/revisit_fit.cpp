#include "revisit_fit.h"

#include "passage_faces.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>
#include <memory>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>

using passage_np::degrees;
using passage_np::dot3;
using passage_np::norm3;
using passage_np::radians;

namespace
{
    constexpr double NaN = std::numeric_limits<double>::quiet_NaN();

    Eigen::Vector3d cross3(const Eigen::Vector3d &a, const Eigen::Vector3d &b)
    {
        return Eigen::Vector3d(a.y() * b.z() - a.z() * b.y(), a.z() * b.x() - a.x() * b.z(), a.x() * b.y() - a.y() * b.x());
    }

    // matrix products in the order numpy's matmul takes the three products of a row and column
    Eigen::Matrix3d mul(const Eigen::Matrix3d &A, const Eigen::Matrix3d &B)
    {
        Eigen::Matrix3d C;
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                C(i, j) = (A(i, 0) * B(0, j) + A(i, 1) * B(1, j)) + A(i, 2) * B(2, j);
        return C;
    }

    std::string f(double v, const char *spec)
    {
        return revisit_py_format(v, spec);
    }

    double max_abs3(const Eigen::Vector3d &v)
    {
        return std::max(std::max(std::abs(v.x()), std::abs(v.y())), std::abs(v.z()));
    }

    // the fit's own stop (FitStopped of the Python)
    struct Stopped
    {
        std::string why;
    };

    // a pair by both patches' knot interval and voxel
    std::array<std::int64_t, 4> cell_of(const RevisitPatches &P, std::int64_t g)
    {
        const std::size_t k = static_cast<std::size_t>(g);
        return {P.block[k], P.iv[k][0], P.iv[k][1], P.iv[k][2]};
    }

    // the outside probe (it == 0): per axis, the earlier patches of pairs of another visit whose nearest counterpart lies
    // within / outside the gate, from the pairs found within beyond_factor gates (each pair classed by its own normal)
    std::array<std::array<long long, 2>, 3> outside_counts(const RevisitPatches &P, const RevisitRawPairs &probe, const RevisitTravel &travel,
                                                         double gate, const RevisitRule &rule)
    {
        std::array<std::array<long long, 2>, 3> out{};
        std::vector<int> axis(probe.size()), sep(probe.size());
        for (std::size_t i = 0; i < probe.size(); i++)
        {
            const int ax = revisit_axis_of(probe.n[i], travel.at(P.tm[static_cast<std::size_t>(probe.a[i])]), rule);
            axis[i] = ax < 0 ? 3 : ax;
            sep[i] = probe.dt[i] <= rule.same_pass_s ? 0 : (probe.dt[i] >= rule.visit_gap_s ? 1 : 2);
        }
        for (int ax = 0; ax < 3; ax++)
        {
            std::map<std::int64_t, double> nearest; // the patches looked from: their nearest counterpart of another visit
            for (std::size_t i = 0; i < probe.size(); i++)
                if (sep[i] == 1 && axis[i] == ax)
                {
                    auto it = nearest.find(probe.a[i]);
                    const double d = std::abs(probe.d[i]);
                    if (it == nearest.end())
                        nearest.emplace(probe.a[i], d);
                    else
                        it->second = std::min(it->second, d);
                }
            for (const auto &[g, d] : nearest)
                out[static_cast<std::size_t>(ax)][d <= gate ? 0 : 1]++;
        }
        return out;
    }

    // np.percentile (linear) and np.median of |d|
    std::pair<double, double> median_p90_abs(const std::vector<double> &d)
    {
        std::vector<double> a(d.size());
        for (std::size_t i = 0; i < d.size(); i++)
            a[i] = std::abs(d[i]);
        return {passage_np::median(a), passage_np::percentile(a, 90.0)};
    }

    // the knot groups of a stretch of the walk (stretch_s, within a chain), in the Python's order (chains, then keys)
    std::vector<std::vector<int>> stretch_groups(const RevisitKnots &knots, double stretch_s)
    {
        std::map<std::pair<int, std::int64_t>, std::vector<int>> groups;
        for (int q = 0; q < knots.K(); q++)
            groups[{knots.chain[static_cast<std::size_t>(q)], static_cast<std::int64_t>(std::floor(knots.time[static_cast<std::size_t>(q)] / stretch_s + 1e-9))}]
                .push_back(q);
        std::vector<std::vector<int>> out;
        for (auto &[k, v] : groups)
            out.push_back(std::move(v));
        return out;
    }

    std::string reading_text(const std::string &name, const RevisitMotionReading &rd)
    {
        return "  motion reading, " + name + ": largest speed " + f(rd.speed_mps, ".2f") + " m/s at " + f(rd.speed_t, ".1f") +
               " s; largest accelerometer mismatch at the centres " + f(rd.centre_mps2, ".3f") + " m/s2 at " + f(rd.centre_t, ".1f") + " s, midway " +
               f(rd.midway_mps2, ".3f") + " m/s2 at " + f(rd.midway_t, ".1f") + " s";
    }

    std::string update_text(const RevisitUpdateReading &u)
    {
        double before = 0.0, after = 0.0;
        for (const auto &[b, a] : u.cost)
        {
            before += b;
            after += a;
        }
        std::ostringstream s;
        const auto &w = u.wanted;
        s << "    update wanted: along " << f(w[0].first * 100, ".1f") << " cm at " << f(w[0].second, ".1f") << " s, sideways " << f(w[1].first * 100, ".1f")
          << " cm at " << f(w[1].second, ".1f") << " s, up " << f(w[2].first * 100, ".1f") << " cm at " << f(w[2].second, ".1f") << " s, turn "
          << f(w[3].first, ".2f") << " deg at " << f(w[3].second, ".1f") << " s; " << u.over << " knots beyond the cap of " << f(u.cap_m * 100, ".0f")
          << " cm / 3 deg, the update divided by " << f(u.scale, ".2f");
        if (u.factor < 1.0)
            s << " and taken x" << f(u.factor, ".3g") << " (it reverses the last)";
        s << "; largest: ";
        for (std::size_t i = 0; i < u.top.size(); i++)
            s << (i ? ", " : "") << f(u.top[i].t, ".1f") << " s x" << f(u.top[i].ratio, ".1f") << " (" << u.top[i].what << ")";
        s << "\n    cost before " << f(before, ".6g") << ", predicted after the step " << f(after, ".6g") << " (";
        for (std::size_t k = 0; k < u.cost.size(); k++)
            s << (k ? ", " : "") << REVISIT_SOURCES[k] << " " << f(u.cost[k].first, ".4g") << " -> " << f(u.cost[k].second, ".4g");
        s << ")";
        return s.str();
    }

    std::string stretch_text(int level, const std::vector<RevisitStretchMove> &stretches, const RevisitRule &rule)
    {
        if (stretches.empty())
            return "  level " + std::to_string(level) + ", moves by stretch: NOT MEASURED (no update)";
        const int n = stretches.front().updates;
        std::string out = "  level " + std::to_string(level) + ", moves over its last " + std::to_string(n) + " update" + (n != 1 ? "s" : "") +
                          " by stretch of " + f(rule.stretch_s, "g") + " s (at its knot that moved farthest): ";
        const char *verdicts[3] = {"at rest", "back and forth", "still moving"};
        for (int v = 0; v < 3; v++)
        {
            std::vector<const RevisitStretchMove *> s_;
            for (const RevisitStretchMove &x : stretches)
                if (x.verdict == verdicts[v])
                    s_.push_back(&x);
            std::string txt = std::string(verdicts[v]) + " " + std::to_string(s_.size());
            if (!s_.empty() && v != 0)
            {
                std::stable_sort(s_.begin(), s_.end(), [](const RevisitStretchMove *a, const RevisitStretchMove *b) { return -a->path_m < -b->path_m; });
                txt += " (";
                for (std::size_t i = 0; i < std::min<std::size_t>(3, s_.size()); i++)
                {
                    const RevisitStretchMove &x = *s_[i];
                    txt += (i ? ", " : "") + f(x.t0, ".1f") + "-" + f(x.t1 + rule.knot_s, ".1f") + " s moved " + f(x.path_m * 100, ".1f") + " cm, net " +
                           f(x.net_m * 100, ".1f") + " cm: along " + f(x.along_m * 100, "+.1f") + ", side " + f(x.side_m * 100, "+.1f") + ", up " +
                           f(x.up_m * 100, "+.1f") + " cm, turn " + f(x.turn_deg, ".3f") + " deg";
                }
                txt += ")";
            }
            out += (v ? "; " : "") + txt;
        }
        return out;
    }

    // update_reading of the Python
    RevisitUpdateReading update_reading(const RevisitKnots &knots, const std::vector<Eigen::Vector3d> &travel, const std::vector<Eigen::Vector3d> &du,
                                        const std::vector<Eigen::Vector3d> &dth, double cap_m, double scale, const std::array<const RevisitNormal *, 6> &parts,
                                        const std::array<Eigen::VectorXd, 6> &grads, const std::array<double, 6> &costs, const Eigen::VectorXd &step)
    {
        RevisitUpdateReading out;
        const int K = knots.K();
        const Eigen::Vector3d up(0.0, 0.0, 1.0);
        std::array<std::vector<double>, 4> comp;
        for (auto &c : comp)
            c.resize(static_cast<std::size_t>(K));
        for (int q = 0; q < K; q++)
        {
            const std::size_t k = static_cast<std::size_t>(q);
            const Eigen::Vector3d side = cross3(up, travel[k]);
            comp[0][k] = dot3(du[k], travel[k]);
            comp[1][k] = dot3(du[k], side);
            comp[2][k] = du[k].z();
            comp[3][k] = degrees(max_abs3(dth[k]));
        }
        for (int c = 0; c < 4; c++)
        {
            std::size_t best = 0;
            for (std::size_t k = 1; k < comp[static_cast<std::size_t>(c)].size(); k++)
                if (std::abs(comp[static_cast<std::size_t>(c)][k]) > std::abs(comp[static_cast<std::size_t>(c)][best]))
                    best = k;
            out.wanted[static_cast<std::size_t>(c)] = {std::abs(comp[static_cast<std::size_t>(c)][best]), knots.time[best]};
        }
        std::vector<double> ratio_t(static_cast<std::size_t>(K)), ratio_r(static_cast<std::size_t>(K)), ratio(static_cast<std::size_t>(K));
        for (std::size_t k = 0; k < ratio.size(); k++)
        {
            ratio_t[k] = max_abs3(du[k]) / cap_m;
            ratio_r[k] = comp[3][k] / 3.0;
            ratio[k] = std::max(ratio_t[k], ratio_r[k]);
            out.over += ratio[k] > 1.0 ? 1 : 0;
        }
        std::vector<std::size_t> order(ratio.size());
        std::iota(order.begin(), order.end(), std::size_t{0});
        std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return -ratio[a] < -ratio[b]; });
        for (std::size_t i = 0; i < std::min<std::size_t>(5, order.size()); i++)
        {
            const std::size_t q = order[i];
            std::string what;
            if (ratio_r[q] >= ratio_t[q])
                what = "turn " + f(comp[3][q], ".2f") + " deg";
            else
            {
                int name = 0;
                for (int c = 1; c < 3; c++)
                    if (std::abs(comp[static_cast<std::size_t>(c)][q]) > std::abs(comp[static_cast<std::size_t>(name)][q]))
                        name = c;
                const char *names[3] = {"along", "side", "up"};
                what = std::string(names[name]) + " " + f(comp[static_cast<std::size_t>(name)][q] * 100, "+.1f") + " cm";
            }
            out.top.push_back({knots.time[q], ratio[q], what});
        }
        for (std::size_t s = 0; s < parts.size(); s++)
        {
            const double c0 = costs[s];
            out.cost[s] = {c0, c0 - 2.0 * grads[s].dot(step) + step.dot(parts[s]->times(step))};
        }
        out.scale = scale;
        out.cap_m = cap_m;
        out.after.fill(NaN);
        return out;
    }

    // step_limits, step_sizes, step_ratio of the Python
    std::pair<double, double> step_limits(const RevisitKnots &knots, bool with_gyro, const RevisitRule &rule)
    {
        const double rot = with_gyro ? std::sqrt(radians(rule.gyro_arw_deg_sqrt_s) * radians(rule.gyro_arw_deg_sqrt_s) * knots.ks +
                                                 radians(rule.gyro_floor_deg) * radians(rule.gyro_floor_deg))
                                     : radians(rule.step_sigma_deg);
        return {3.0 * rule.step_sigma_m, 3.0 * rot};
    }

    struct StepSizes
    {
        std::vector<int> q;
        std::vector<double> tr, rot;
    };

    StepSizes step_sizes(const RevisitKnots &knots, const std::vector<Eigen::Vector3d> &theta, const std::vector<Eigen::Vector3d> &u,
                         const std::vector<Eigen::Vector3d> *dirs)
    {
        StepSizes s;
        const Eigen::Vector3d up(0.0, 0.0, 1.0);
        for (int q = 0; q < knots.K(); q++)
        {
            if (!knots.next[static_cast<std::size_t>(q)])
                continue;
            const std::size_t k = static_cast<std::size_t>(q);
            const Eigen::Vector3d du = u[k + 1] - u[k], dth = theta[k + 1] - theta[k];
            double tr = 0.0;
            if (!dirs)
                tr = max_abs3(du);
            else
                tr = std::max(std::abs(dot3(du, up)), std::abs(dot3(du, cross3(up, (*dirs)[k]))));
            s.q.push_back(q);
            s.tr.push_back(tr);
            s.rot.push_back(max_abs3(dth));
        }
        return s;
    }

    std::vector<double> step_ratio(const RevisitKnots &knots, const std::vector<Eigen::Vector3d> &theta, const std::vector<Eigen::Vector3d> &u,
                                   const std::vector<Eigen::Vector3d> *dirs, bool with_gyro, const RevisitRule &rule)
    {
        const StepSizes s = step_sizes(knots, theta, u, dirs);
        const auto [lt, lr] = step_limits(knots, with_gyro, rule);
        std::vector<double> out(static_cast<std::size_t>(knots.K()), 0.0);
        for (std::size_t i = 0; i < s.q.size(); i++)
            out[static_cast<std::size_t>(s.q[i])] = std::max(s.tr[i] / lt, s.rot[i] / lr);
        return out;
    }

    struct ByLevel
    {
        int level;
        std::vector<double> ratio, total, changed;
    };

    std::vector<RevisitJump> jump_list(const RevisitKnots &knots, const std::vector<Eigen::Vector3d> &theta, const std::vector<Eigen::Vector3d> &u,
                                       const std::vector<Eigen::Vector3d> *dirs, bool with_gyro, const std::vector<ByLevel> &by_level, const RevisitRule &rule)
    {
        const StepSizes s = step_sizes(knots, theta, u, dirs);
        const auto [lt, lr] = step_limits(knots, with_gyro, rule);
        std::vector<RevisitJump> out;
        if (by_level.empty())
            return out;
        for (std::size_t k = 0; k < s.q.size(); k++)
        {
            if (!(s.tr[k] > lt || s.rot[k] > lr))
                continue;
            const std::size_t qq = static_cast<std::size_t>(s.q[k]);
            std::size_t li = 0;
            double best = -std::numeric_limits<double>::infinity(), prev = 0.0;
            for (std::size_t l = 0; l < by_level.size(); l++)
            {
                const double growth = by_level[l].ratio[qq] - prev;
                prev = by_level[l].ratio[qq];
                if (growth > best)
                {
                    best = growth;
                    li = l;
                }
            }
            const double n = by_level[li].total[qq] + by_level[li].total[qq + 1];
            out.push_back({0.5 * (knots.time[qq] + knots.time[qq + 1]), s.tr[k], degrees(s.rot[k]), by_level[li].level,
                           n != 0.0 ? (by_level[li].changed[qq] + by_level[li].changed[qq + 1]) / n : NaN});
        }
        return out;
    }
} // namespace

// ---- the state exchange's arrays ----------------------------------------------------------------------------------

const RevisitStateArray *RevisitStateFile::find(const std::string &name) const
{
    for (const auto &[n, a] : arrays)
        if (n == name)
            return &a;
    return nullptr;
}

void RevisitStateFile::put(const std::string &name, std::vector<std::uint64_t> shape, std::vector<double> values)
{
    RevisitStateArray a;
    a.type = 'd';
    a.shape = std::move(shape);
    a.f = std::move(values);
    arrays.emplace_back(name, std::move(a));
}

void RevisitStateFile::put_int(const std::string &name, std::vector<std::uint64_t> shape, std::vector<std::int64_t> values, char type)
{
    RevisitStateArray a;
    a.type = type;
    a.shape = std::move(shape);
    a.q = std::move(values);
    arrays.emplace_back(name, std::move(a));
}

// ---- formats --------------------------------------------------------------------------------------------------------

std::string revisit_py_format(double v, const char *spec)
{
    const bool plus = spec[0] == '+';
    if (std::isnan(v))
        return plus ? "+nan" : "nan";
    if (std::isinf(v))
        return v > 0 ? (plus ? "+inf" : "inf") : "-inf";
    char buf[64];
    std::snprintf(buf, sizeof(buf), (std::string("%") + spec).c_str(), v);
    return buf;
}

// ---- the parts --------------------------------------------------------------------------------------------------------

RevisitPlacedPoints revisit_place(const RevisitTrack &pose, const std::vector<std::int32_t> &node, const std::vector<Eigen::Vector3d> &xyz,
                                  const std::vector<double> &t)
{
    RevisitPlacedPoints placed;
    placed.sensor = pose.p;
    placed.node = node;
    placed.t = &t;
    placed.X.resize(xyz.size());
    for (std::size_t i = 0; i < xyz.size(); i++)
    {
        const std::size_t k = static_cast<std::size_t>(node[i]);
        const Eigen::Matrix3d &R = pose.R[k];
        const Eigen::Vector3d &x = xyz[i], &p = pose.p[k];
        placed.X[i] = Eigen::Vector3d(((R(0, 0) * x.x() + R(0, 1) * x.y()) + R(0, 2) * x.z()) + p.x(), ((R(1, 0) * x.x() + R(1, 1) * x.y()) + R(1, 2) * x.z()) + p.y(),
                                      ((R(2, 0) * x.x() + R(2, 1) * x.y()) + R(2, 2) * x.z()) + p.z());
    }
    return placed;
}

Eigen::VectorXd revisit_cap_scales(const RevisitKnots &knots, const std::vector<Eigen::Vector3d> &du, const std::vector<Eigen::Vector3d> &dth,
                                   double cap_m, const RevisitRule &rule)
{
    const int K = knots.K();
    Eigen::VectorXd excess(K);
    for (int q = 0; q < K; q++)
    {
        const std::size_t k = static_cast<std::size_t>(q);
        excess[q] = std::max(std::max(max_abs3(du[k]) / cap_m, degrees(max_abs3(dth[k])) / 3.0), 1.0);
    }
    if (rule.local_cap_s <= 0.0)
        return Eigen::VectorXd::Constant(K, excess.maxCoeff());
    Eigen::VectorXd out = excess;
    const int n = static_cast<int>(std::ceil(rule.local_cap_s / knots.ks));
    for (int o = 1; o <= n; o++)
    {
        const double fall = std::max(0.0, 1.0 - o * knots.ks / rule.local_cap_s);
        // out[a] from excess[b]: first a = q + o, b = q (the knot o later takes from the earlier), then a = q, b = q + o
        Eigen::VectorXd next = out;
        for (int q = 0; q + o < K; q++)
            if (knots.chain[static_cast<std::size_t>(q + o)] == knots.chain[static_cast<std::size_t>(q)])
                next[q + o] = std::max(out[q + o], 1.0 + (excess[q] - 1.0) * fall);
        out = next;
        next = out;
        for (int q = 0; q + o < K; q++)
            if (knots.chain[static_cast<std::size_t>(q)] == knots.chain[static_cast<std::size_t>(q + o)])
                next[q] = std::max(out[q], 1.0 + (excess[q + o] - 1.0) * fall);
        out = next;
    }
    return out;
}

double revisit_step_factor(double factor, const std::vector<double> &last, const std::vector<double> &now)
{
    if (last.empty())
        return factor;
    if (last.size() != now.size())
        throw std::invalid_argument("revisit_step_factor: the last direction has " + std::to_string(last.size()) + " values, this update's " +
                                    std::to_string(now.size()));
    double nn = 0.0, ll = 0.0, dot = 0.0;
    for (std::size_t i = 0; i < now.size(); i++)
    {
        nn += now[i] * now[i];
        ll += last[i] * last[i];
        dot += now[i] * last[i];
    }
    const double norm = std::sqrt(nn) * std::sqrt(ll);
    if (norm > 0.0 && dot < 0.0)
        return factor * 0.5;
    return std::min(1.0, factor * 2.0);
}

std::vector<RevisitStretchMove> revisit_stretch_reading(const RevisitKnots &knots, const std::vector<Eigen::Vector3d> &travel,
                                                        const std::vector<std::vector<std::array<float, 6>>> &applied, const RevisitRule &rule)
{
    std::vector<RevisitStretchMove> out;
    if (applied.empty())
        return out;
    const int K = knots.K();
    const double scale = rule.settle_m / radians(rule.settle_deg);
    std::vector<double> path(static_cast<std::size_t>(K), 0.0), net(static_cast<std::size_t>(K)), peak(static_cast<std::size_t>(K), 0.0);
    std::vector<std::array<double, 6>> total(static_cast<std::size_t>(K)), vsum(static_cast<std::size_t>(K));
    for (int q = 0; q < K; q++)
    {
        const std::size_t k = static_cast<std::size_t>(q);
        total[k].fill(0.0);
        vsum[k].fill(0.0);
        for (const auto &a : applied)
        {
            double len = 0.0;
            for (int c = 0; c < 6; c++)
            {
                const double x = static_cast<double>(a[k][static_cast<std::size_t>(c)]);
                const double v = c >= 3 ? x * scale : x;
                len += v * v;
                total[k][static_cast<std::size_t>(c)] += x;
                vsum[k][static_cast<std::size_t>(c)] += v;
                peak[k] = std::max(peak[k], std::abs(v));
            }
            path[k] += std::sqrt(len);
        }
        double nl = 0.0;
        for (const double v : vsum[k])
            nl += v * v;
        net[k] = std::sqrt(nl);
    }
    const Eigen::Vector3d up(0.0, 0.0, 1.0);
    for (const std::vector<int> &m : stretch_groups(knots, rule.stretch_s))
    {
        int q = m.front();
        double peak_m = 0.0;
        for (const int x : m)
        {
            if (path[static_cast<std::size_t>(x)] > path[static_cast<std::size_t>(q)])
                q = x;
            peak_m = std::max(peak_m, peak[static_cast<std::size_t>(x)]);
        }
        const std::size_t k = static_cast<std::size_t>(q);
        const double ratio = path[k] > 0 ? net[k] / path[k] : 1.0;
        std::string verdict = peak_m < rule.settle_m ? "at rest" : (ratio < rule.cycle_ratio ? "back and forth" : "still moving");
        const Eigen::Vector3d tt(total[k][0], total[k][1], total[k][2]), rr(total[k][3], total[k][4], total[k][5]);
        const Eigen::Vector3d side = cross3(up, travel[k]);
        out.push_back({knots.time[static_cast<std::size_t>(m.front())], knots.time[static_cast<std::size_t>(m.back())], knots.time[k], verdict, path[k], net[k],
                       ratio, dot3(tt, travel[k]), dot3(tt, side), tt.z(), degrees(norm3(rr)), static_cast<int>(applied.size())});
    }
    return out;
}

std::array<std::array<long long, 4>, 2> revisit_leg_counts(const RevisitPatches &P, const RevisitPairs &pr, const RevisitTravel &travel,
                                                            const RevisitRule &rule)
{
    std::array<std::array<long long, 4>, 2> out{};
    for (int leg = 0; leg < 2; leg++)
    {
        std::vector<std::int64_t> g;
        long long pairs = 0;
        for (std::size_t i = 0; i < pr.size(); i++)
        {
            if (pr.sep[i] != 1)
                continue;
            const bool same = dot3(travel.at(P.tm[static_cast<std::size_t>(pr.a[i])]), travel.at(P.tm[static_cast<std::size_t>(pr.b[i])])) >= 0.0;
            if (same != (leg == 0))
                continue;
            pairs++;
            g.push_back(pr.a[i]);
            g.push_back(pr.b[i]);
        }
        std::sort(g.begin(), g.end());
        g.erase(std::unique(g.begin(), g.end()), g.end());
        std::vector<std::array<std::int64_t, 3>> vox;
        std::vector<double> views;
        for (const std::int64_t x : g)
        {
            vox.push_back(P.iv[static_cast<std::size_t>(x)]);
            views.push_back(std::floor(P.tm[static_cast<std::size_t>(x)] / rule.region_s));
        }
        std::sort(vox.begin(), vox.end());
        vox.erase(std::unique(vox.begin(), vox.end()), vox.end());
        std::sort(views.begin(), views.end());
        views.erase(std::unique(views.begin(), views.end()), views.end());
        out[static_cast<std::size_t>(leg)] = {pairs, static_cast<long long>(g.size()), static_cast<long long>(vox.size()), static_cast<long long>(views.size())};
    }
    return out;
}

RevisitPairList revisit_pair_list(const RevisitPatches &P, const RevisitPairs &pr)
{
    RevisitPairList out;
    out.keys.reserve(pr.size());
    for (std::size_t i = 0; i < pr.size(); i++)
    {
        const auto a = cell_of(P, pr.a[i]), b = cell_of(P, pr.b[i]);
        out.keys.push_back({a[0], a[1], a[2], a[3], b[0], b[1], b[2], b[3]});
        out.ta.push_back(P.tm[static_cast<std::size_t>(pr.a[i])]);
        out.tb.push_back(P.tm[static_cast<std::size_t>(pr.b[i])]);
    }
    return out;
}

std::pair<std::vector<double>, std::vector<double>> revisit_counterpart_changes(const RevisitPairList &first, const RevisitPairList &last,
                                                                                const RevisitKnots &knots)
{
    std::vector<std::array<std::int64_t, 8>> sorted = first.keys;
    std::sort(sorted.begin(), sorted.end());
    std::vector<double> total(static_cast<std::size_t>(knots.K()), 0.0), changed(static_cast<std::size_t>(knots.K()), 0.0);
    for (std::size_t i = 0; i < last.keys.size(); i++)
    {
        const bool fresh = !std::binary_search(sorted.begin(), sorted.end(), last.keys[i]);
        for (const double tt : {last.ta[i], last.tb[i]})
        {
            const RevisitKnots::At at = knots.weights(tt);
            if (at.q0 < 0)
                continue;
            total[static_cast<std::size_t>(at.q0)] += 1.0;
            changed[static_cast<std::size_t>(at.q0)] += fresh ? 1.0 : 0.0;
        }
    }
    return {total, changed};
}

double revisit_same_pair_cost(const std::vector<Eigen::Vector3d> &X, const RevisitPatches &P, const RevisitPairs &pr)
{
    // the patches' centroids at X, summed over their points in the points' order (np.bincount)
    std::vector<Eigen::Vector3d> sum(P.size(), Eigen::Vector3d::Zero());
    for (std::size_t i = 0; i < X.size(); i++)
    {
        Eigen::Vector3d &s = sum[static_cast<std::size_t>(P.group[i])];
        s = Eigen::Vector3d(s.x() + X[i].x(), s.y() + X[i].y(), s.z() + X[i].z());
    }
    double cost = 0.0;
    for (std::size_t i = 0; i < pr.size(); i++)
    {
        const std::size_t a = static_cast<std::size_t>(pr.a[i]), b = static_cast<std::size_t>(pr.b[i]);
        const Eigen::Vector3d ca(sum[a].x() / P.cnt[a], sum[a].y() / P.cnt[a], sum[a].z() / P.cnt[a]);
        const Eigen::Vector3d cb(sum[b].x() / P.cnt[b], sum[b].y() / P.cnt[b], sum[b].z() / P.cnt[b]);
        const double d = dot3(pr.normal[i], cb - ca);
        cost += pr.weight[i] * (d * d);
    }
    return cost;
}

// ---- the fit ----------------------------------------------------------------------------------------------------------

RevisitFitResult revisit_fit(const RevisitFitInputs &in, const RevisitRule &rule, const RevisitFitOptions &options,
                             const RevisitParallelFor &parallel, Logger &logger)
{
    RevisitFitResult res;
    const RevisitTrack &track = in.start;
    const auto &ranges = in.ranges;
    const RevisitInertial *inertial = in.inertial;
    const RevisitAlong *along = in.along;
    const RevisitResume *resume = options.resume;
    if (resume)
        log_info(logger) << "resumed from a saved state at level " << options.first_level << ": its start and corrections; no coarse tie";

    res.knots = revisit_knots(ranges, rule.knot_s);
    const RevisitKnots &knots = res.knots;
    const int K = knots.K();
    std::vector<Eigen::Vector3d> dk;
    const std::vector<Eigen::Vector3d> *dirs = nullptr;
    if (along)
    {
        dk = revisit_knot_directions(knots.time, *along);
        dirs = &dk;
        if (!along->stretches.empty())
        {
            std::string text = "the direction along per stretch (design D2): ";
            for (std::size_t i = 0; i < along->stretches.size(); i++)
            {
                const RevisitAlongStretch &s_ = along->stretches[i];
                int n = 0;
                for (const Eigen::Vector3d &d : dk)
                    n += d == s_.direction ? 1 : 0;
                text += (i ? "; " : "") + std::string("stretch ") + std::to_string(s_.number) + " " + f(s_.t0, ".1f") + "-" + f(s_.t1, ".1f") + " s " +
                        f(s_.direction.x(), "+.6f") + " " + f(s_.direction.y(), "+.6f") + " (turned " + f(s_.turn_deg, "+.3f") + " deg with the start), " +
                        std::to_string(n) + " knots";
            }
            log_info(logger) << text;
        }
    }
    res.directions = dk;

    // the unknowns: per knot rotation and translation; the gyro bias per bias knot; the accelerometer offset
    const bool with_force = inertial && inertial->force && rule.force_window_s > 0;
    RevisitBiasKnots bk;
    if (inertial)
    {
        double t0 = knots.time.front(), t1 = knots.time.back();
        for (const RevisitRest &r : inertial->rests)
        {
            t0 = std::min(t0, r.t);
            t1 = std::max(t1, r.t);
        }
        bk = revisit_bias_knots(t0, t1, rule.bias_knot_s);
    }
    const int B = inertial ? bk.B() : 0;
    RevisitLayout layout{K, B, with_force};
    const int col_b = layout.col_b(), col_o = layout.col_o(), n_unknown = layout.n();
    std::vector<Eigen::Vector3d> theta(static_cast<std::size_t>(K), Eigen::Vector3d::Zero()), u = theta;
    if (resume)
    {
        if (resume->theta.size() != theta.size() || resume->u.size() != u.size())
        {
            res.stopped = "the state to resume has other knots than these ranges and knot_s";
            return res;
        }
        if (!resume->last_dir.empty() && resume->last_dir.size() != static_cast<std::size_t>(6 * K))
        {
            res.stopped = "the state to resume has a last direction of " + std::to_string(resume->last_dir.size()) + " values, not " + std::to_string(6 * K);
            return res;
        }
        theta = resume->theta;
        u = resume->u;
    }
    const Eigen::Vector3d bias0 = inertial ? inertial->bias : Eigen::Vector3d::Zero();
    std::vector<Eigen::Vector3d> bias(static_cast<std::size_t>(B), bias0);
    Eigen::Vector3d rw = Eigen::Vector3d::Zero();
    if (inertial)
    {
        if (!inertial->rests.empty())
        {
            std::vector<double> tr;
            std::array<std::vector<double>, 3> br;
            for (const RevisitRest &r : inertial->rests)
            {
                tr.push_back(r.t);
                for (int c = 0; c < 3; c++)
                    br[static_cast<std::size_t>(c)].push_back(r.mean[c]);
            }
            for (int b = 0; b < B; b++)
                for (int c = 0; c < 3; c++)
                    bias[static_cast<std::size_t>(b)][c] = passage_np::interp(bk.time[static_cast<std::size_t>(b)], tr, br[static_cast<std::size_t>(c)]);
        }
        if (resume && static_cast<int>(resume->bias.size()) == B)
            bias = resume->bias;
        rw = revisit_bias_walk(inertial->rests, rule);
        std::string text = "gyro bias: " + std::to_string(B) + " knots every " + f(bk.time[1] - bk.time[0], ".1f") + " s, random walk " + f(degrees(rw.x()), ".4f") +
                           " " + f(degrees(rw.y()), ".4f") + " " + f(degrees(rw.z()), ".4f") + " deg/s/sqrt(s); rests: ";
        if (inertial->rests.empty())
            text += "none (the start value within " + f(rule.bias_sigma_deg_s, "g") + " deg/s)";
        for (std::size_t i = 0; i < inertial->rests.size(); i++)
        {
            const RevisitRest &r = inertial->rests[i];
            text += (i ? ", " : "") + f(r.t, ".1f") + " s (" + f(r.length, ".0f") + " s) " + f(degrees(r.mean.x()), "+.3f") + " " + f(degrees(r.mean.y()), "+.3f") +
                    " " + f(degrees(r.mean.z()), "+.3f") + " deg/s";
        }
        log_info(logger) << text;
        log_info(logger) << "accelerometer term: "
                         << (with_force ? "windows of +-" + f(rule.force_window_s, "g") + " s, sigma " + f(rule.force_sigma_mps2, "g") + " m/s2, offset within " +
                                              f(rule.force_offset_sigma_mps2, "g") + " m/s2"
                                        : std::string("OFF (") + (!inertial->force ? "the time stamps failed the guard" : "force_window_s 0") +
                                              "): the tilt between rests is carried by the gyro alone; roll and pitch fixed at the gauge");
    }
    res.rw = rw;
    Eigen::Vector3d offset = Eigen::Vector3d::Zero();
    if (resume && with_force && resume->offset && resume->offset->allFinite())
        offset = *resume->offset;
    // the gauge: the first still moment of at least still_min_s inside a range, else the first knot
    double gauge_t = knots.time.front();
    if (in.gauge_t)
        gauge_t = *in.gauge_t;
    else if (inertial)
        for (const auto &[a, b] : inertial->still)
        {
            const double mid = 0.5 * (a + b);
            bool inside = false;
            for (const auto &[x, y] : ranges)
                inside = inside || (x <= mid && mid < y);
            if (b - a >= rule.still_min_s && inside)
            {
                gauge_t = mid;
                break;
            }
        }
    int gauge = 0;
    for (int q = 1; q < K; q++)
        if (std::abs(knots.time[static_cast<std::size_t>(q)] - gauge_t) < std::abs(knots.time[static_cast<std::size_t>(gauge)] - gauge_t))
            gauge = q;
    if (resume && resume->gauge)
        gauge = *resume->gauge;
    res.gauge = gauge;
    {
        bool still_gauge = false;
        if (inertial)
            for (const auto &[a, b] : inertial->still)
                still_gauge = still_gauge || (a <= knots.time[static_cast<std::size_t>(gauge)] && knots.time[static_cast<std::size_t>(gauge)] <= b);
        log_info(logger) << "fit: " << K << " knots every " << f(rule.knot_s, "g") << " s in " << knots.chain.back() + 1 << " chain(s); gauge at "
                         << f(knots.time[static_cast<std::size_t>(gauge)], ".1f") << " s" << (still_gauge ? " (a still moment)" : "") << "; stations: "
                         << (along ? along->t.size() : 0) << " views; withheld: none";
    }

    const RevisitTravel travel_start = revisit_travel(track.t, track.p);
    std::vector<Eigen::Vector3d> travel_k(static_cast<std::size_t>(K));
    for (int q = 0; q < K; q++)
        travel_k[static_cast<std::size_t>(q)] = travel_start.at(knots.time[static_cast<std::size_t>(q)]);
    std::vector<double> stay_sigma_k;
    if (rule.stay_from_stations)
    {
        stay_sigma_k = revisit_stay_along_sigma(knots, along, rule);
        int above = 0;
        for (const double s : stay_sigma_k)
            above += s > rule.stay_sigma_m ? 1 : 0;
        log_info(logger) << "the start's prior along the stations: sigma " << f(passage_np::median(stay_sigma_k), ".2f") << " m median, "
                         << f(*std::max_element(stay_sigma_k.begin(), stay_sigma_k.end()), ".2f") << " m largest (" << above << " of " << K << " knots above "
                         << f(rule.stay_sigma_m, "g") << " m)";
    }
    const std::vector<double> *stay_ptr = rule.stay_from_stations ? &stay_sigma_k : nullptr;
    res.start_reading = revisit_motion_reading(track, revisit_corrected(track, knots, theta, u, ranges), knots, ranges, with_force ? &offset : nullptr, inertial, rule);
    log_info(logger) << reading_text("the start", res.start_reading);

    // the sources other than the pairs and the start's prior, at the current state and the placement pose
    struct Sources
    {
        RevisitNormal gyro, accelerometer, stations, other;
        double gyro_max = 0.0, force_deg = NaN;
    };
    const auto source_rows = [&](const RevisitTrack &pose)
    {
        Sources s{RevisitNormal(n_unknown), RevisitNormal(n_unknown), RevisitNormal(n_unknown), RevisitNormal(n_unknown)};
        if (inertial)
        {
            s.gyro_max = revisit_gyro_rows(s.gyro, track, knots, theta, bk, bias, *inertial, rule, col_b);
            revisit_bias_rows(s.gyro, bk, bias, bias0, *inertial, rw, rule, col_b);
            if (with_force)
            {
                const RevisitForceRead fr = revisit_force_rows(&s.accelerometer, track, pose, knots, ranges, offset, *inertial, rule, col_o, &theta);
                if (!fr.residuals.empty())
                {
                    double sum = 0.0;
                    for (const Eigen::Vector3d &r : fr.residuals)
                        sum += r.x() * r.x() + r.y() * r.y();
                    s.force_deg = degrees(std::sqrt(sum / static_cast<double>(fr.residuals.size())) / REVISIT_GRAVITY);
                }
            }
        }
        revisit_prior_rows(s.other, s.stations, s.accelerometer, knots, theta, u, along, gauge, inertial != nullptr, with_force, offset, rule, col_o);
        return s;
    };

    struct Here
    {
        RevisitTrack pose;
        RevisitPlacedPoints placed;
    };
    std::optional<Here> here;
    std::unique_ptr<RevisitSolver> N;
    std::optional<RevisitNormal> last_pairs, last_stay;
    std::optional<Sources> last_src;
    std::vector<ByLevel> by_level;
    std::size_t progress_done = options.progress_done;

    try
    {
        for (int li = 0; li < static_cast<int>(REVISIT_LEVELS.size()); li++)
        {
            if (li + 1 < options.first_level || li + 1 > options.last_level)
                continue;
            const double voxel = REVISIT_LEVELS[static_cast<std::size_t>(li)].first * rule.voxel_m, gate = REVISIT_LEVELS[static_cast<std::size_t>(li)].second;
            std::optional<RevisitPairList> first, last;
            bool done = false;
            double factor = 1.0;
            std::vector<double> last_dir;
            int it_from = 0;
            if (resume && li + 1 == options.first_level)
            {
                it_from = resume->iteration;
                factor = resume->factor;
                last_dir = resume->last_dir;
            }
            const std::size_t level_from = res.moves.applied.size();
            RevisitLevelStat stat;
            int it = it_from;
            for (; it < rule.max_iterations; it++)
            {
                const auto started = std::chrono::steady_clock::now();
                if (!here)
                {
                    RevisitTrack pose = revisit_corrected(track, knots, theta, u, ranges);
                    RevisitPlacedPoints placed = revisit_place(pose, *in.node, *in.xyz, *in.t);
                    here = Here{std::move(pose), std::move(placed)};
                }
                const RevisitTrack &pose = here->pose;
                const RevisitPatches P = revisit_form_patches(here->placed, rule, voxel);
                std::optional<std::array<std::array<long long, 2>, 3>> outside;
                if (it == 0)
                {
                    // counterparts of another visit that lie outside the gate: at a coarse level the start is too far off
                    // (stop); at a fine level they are what the fit could not bring together (reported)
                    const RevisitRawPairs probe = revisit_find_pairs(P, rule, rule.beyond_factor * gate, parallel);
                    if (probe.size())
                    {
                        outside = outside_counts(P, probe, travel_start, gate, rule);
                        for (int ax = 0; ax < 3; ax++)
                        {
                            const auto &o = (*outside)[static_cast<std::size_t>(ax)];
                            if (gate >= 1.0 && o[1] >= std::max<long long>(rule.min_pairs, o[0]))
                                throw Stopped{"level " + std::to_string(li + 1) + " (voxel " + f(voxel, "g") + " m): " + std::to_string(o[1]) + " " +
                                              REVISIT_AXES[static_cast<std::size_t>(ax)] + "-facing patches have their counterpart of another visit only between " +
                                              f(gate, "g") + " and " + f(rule.beyond_factor * gate, "g") + " m away (" + std::to_string(o[0]) +
                                              " within): the start is too far off"};
                        }
                        std::string text = "  level " + std::to_string(li + 1) + ": patches whose counterpart of another visit lies within / outside the gate of " +
                                           f(gate, "g") + " m: ";
                        for (int ax = 0; ax < 3; ax++)
                            text += (ax ? ", " : "") + std::string(REVISIT_AXES[static_cast<std::size_t>(ax)]) + " " +
                                    std::to_string((*outside)[static_cast<std::size_t>(ax)][0]) + " / " + std::to_string((*outside)[static_cast<std::size_t>(ax)][1]);
                        log_info(logger) << text;
                    }
                }
                const RevisitPairs pr = revisit_level_pairs(P, travel_start, gate, rule, parallel);
                if (pr.raw == 0)
                    throw Stopped{"level " + std::to_string(li + 1) + " (voxel " + f(voxel, "g") + " m, gate " + f(gate, "g") + " m): no pairs"};
                if (pr.size() == 0)
                    throw Stopped{"level " + std::to_string(li + 1) + " (voxel " + f(voxel, "g") + " m, gate " + f(gate, "g") +
                                  " m): no pair whose plane other views confirm"};
                last = revisit_pair_list(P, pr);
                if (!first)
                    first = last;
                std::array<std::array<long long, 3>, 2> counts{};
                for (std::size_t i = 0; i < pr.size(); i++)
                    if (pr.sep[i] < 2 && pr.axis[i] < 3)
                        counts[pr.sep[i]][pr.axis[i]]++;
                const auto legs = revisit_leg_counts(P, pr, travel_start, rule);
                const RevisitHeld held = revisit_held_directions(P, pr, knots, rule);
                RevisitNormal lidar = revisit_pair_rows(P, pr, knots, held, n_unknown, parallel);
                Sources src = source_rows(pose);
                if (!res.updates.empty() && std::isnan(res.updates.back().after[1]))
                {
                    // design D30: these rows follow from the state alone, so their cost now is the last update's actual after
                    RevisitUpdateReading &prev = res.updates.back();
                    prev.after[1] = src.gyro.cost();
                    prev.after[2] = src.accelerometer.cost();
                    prev.after[3] = src.stations.cost();
                    prev.after[4] = src.other.cost();
                }
                // the start's prior, only in the motions the pairs do not hold at the knot
                RevisitNormal stay = revisit_stay_matrix(held, K, n_unknown, rule, stay_ptr, dirs);
                Eigen::VectorXd x_now = Eigen::VectorXd::Zero(n_unknown);
                for (int q = 0; q < K; q++)
                    for (int c = 0; c < 3; c++)
                    {
                        x_now[6 * q + c] = theta[static_cast<std::size_t>(q)][c];
                        x_now[6 * q + 3 + c] = u[static_cast<std::size_t>(q)][c];
                    }
                const Eigen::VectorXd Sx = stay.times(x_now);
                stay.set_gradient(-Sx);
                stay.set_cost(x_now.dot(Sx));
                const std::array<const RevisitNormal *, 6> parts{&lidar, &src.gyro, &src.accelerometer, &src.stations, &src.other, &stay};
                std::array<Eigen::VectorXd, 6> grads;
                std::array<double, 6> costs{};
                Eigen::VectorXd g = Eigen::VectorXd::Zero(n_unknown);
                for (std::size_t s = 0; s < parts.size(); s++)
                {
                    grads[s] = parts[s]->gradient();
                    costs[s] = parts[s]->cost();
                    g += grads[s];
                }
                N = std::make_unique<RevisitSolver>(std::vector<const RevisitNormal *>(parts.begin(), parts.end()), n_unknown, rule.dense_max_unknowns);
                if (!N->ok())
                    throw Stopped{"level " + std::to_string(li + 1) + " iteration " + std::to_string(it + 1) + ": the normal matrix is not positive definite"};
                const Eigen::VectorXd delta = N->solve(g).col(0);
                if (N->sparse())
                    log_info(logger) << "    sparse solve: " << n_unknown << " unknowns, the matrix " << N->matrix_entries() << " entries, its factor "
                                     << N->factor_entries() << " (" << f(static_cast<double>(N->factor_entries()) / static_cast<double>(N->matrix_entries()), ".1f")
                                     << " times)";
                std::vector<Eigen::Vector3d> dth(static_cast<std::size_t>(K)), du(static_cast<std::size_t>(K));
                for (int q = 0; q < K; q++)
                {
                    dth[static_cast<std::size_t>(q)] = delta.segment<3>(6 * q);
                    du[static_cast<std::size_t>(q)] = delta.segment<3>(6 * q + 3);
                }
                const double cap_m = std::max(gate / 3.0, 0.05);
                const Eigen::VectorXd div = revisit_cap_scales(knots, du, dth, cap_m, rule);
                const double big = div.maxCoeff();
                // design D29: the update after the cap, as one direction, against the last one applied at this level
                std::vector<double> direction(static_cast<std::size_t>(6 * K));
                const double rot_len = rule.settle_m / radians(rule.settle_deg);
                for (int q = 0; q < K; q++)
                    for (int c = 0; c < 3; c++)
                    {
                        direction[static_cast<std::size_t>(3 * q + c)] = du[static_cast<std::size_t>(q)][c] / div[q];
                        direction[static_cast<std::size_t>(3 * K + 3 * q + c)] = dth[static_cast<std::size_t>(q)][c] / div[q] * rot_len;
                    }
                factor = rule.reversal_damping ? revisit_step_factor(factor, last_dir, direction) : 1.0;
                last_dir = direction;
                const double take = factor / big;
                Eigen::VectorXd step = delta * take;
                for (int q = 0; q < K; q++)
                    step.segment<6>(6 * q) = delta.segment<6>(6 * q) * (factor / div[q]);
                double wanted_m = 0.0, wanted_deg = 0.0;
                for (int q = 0; q < K; q++)
                {
                    wanted_m = std::max(wanted_m, max_abs3(du[static_cast<std::size_t>(q)] / div[q]));
                    wanted_deg = std::max(wanted_deg, max_abs3(dth[static_cast<std::size_t>(q)] / div[q]));
                }
                wanted_deg = degrees(wanted_deg);
                if (options.one_update)
                {
                    RevisitUpdateParts one;
                    one.level = li + 1;
                    one.iteration = it + 1;
                    for (std::size_t i = 0; i < pr.size(); i++)
                    {
                        one.pair_a.push_back(cell_of(P, pr.a[i]));
                        one.pair_b.push_back(cell_of(P, pr.b[i]));
                    }
                    one.pair_d = pr.d;
                    one.pair_weight = pr.weight;
                    one.outside = outside;
                    for (std::size_t s = 0; s < parts.size(); s++)
                    {
                        one.parts[s] = *parts[s];
                        one.gradients[s] = grads[s];
                        one.costs[s] = costs[s];
                    }
                    one.delta = delta;
                    one.div = div;
                    one.factor = factor;
                    one.step = step;
                    one.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - started).count();
                    res.one = std::move(one);
                }
                RevisitUpdateReading upd = update_reading(knots, travel_k, du, dth, cap_m, big, parts, grads, costs, step);
                upd.level = li + 1;
                upd.iteration = it + 1;
                upd.factor = factor;
                if (rule.term_table && !options.one_update)
                {
                    // the term table: each term's share of the solved move per stretch (the pairs by class, then the sources)
                    RevisitTermRows tm;
                    tm.level = li + 1;
                    tm.iteration = it + 1;
                    tm.take = take;
                    Eigen::MatrixXd Bm(n_unknown, 10);
                    for (int c = 0; c < 5; c++)
                    {
                        tm.names.push_back(REVISIT_PAIR_CLASSES[static_cast<std::size_t>(c)]);
                        bool any = false;
                        for (const RevisitPairClass cl : pr.cls)
                            any = any || static_cast<int>(cl) == c;
                        Bm.col(c) = any ? revisit_pair_rows(P, pr, knots, held, n_unknown, parallel, static_cast<RevisitPairClass>(c)).gradient()
                                        : Eigen::VectorXd::Zero(n_unknown);
                    }
                    for (std::size_t s = 1; s < parts.size(); s++)
                    {
                        tm.names.push_back(REVISIT_SOURCES[s]);
                        Bm.col(static_cast<int>(4 + s)) = grads[s];
                    }
                    const Eigen::MatrixXd D = N->solve(Bm);
                    const Eigen::Vector3d up(0.0, 0.0, 1.0);
                    for (const std::vector<int> &m : stretch_groups(knots, rule.stretch_s))
                    {
                        tm.stretches.push_back({knots.time[static_cast<std::size_t>(m.front())], knots.time[static_cast<std::size_t>(m.back())]});
                        std::vector<std::array<double, 4>> row;
                        for (int j = 0; j < 10; j++)
                        {
                            Eigen::Vector3d comp = Eigen::Vector3d::Zero(), rot = Eigen::Vector3d::Zero();
                            for (const int q : m)
                            {
                                const std::size_t k = static_cast<std::size_t>(q);
                                const Eigen::Vector3d dq = D.col(j).segment<3>(6 * q + 3);
                                comp += Eigen::Vector3d(dot3(dq, travel_k[k]), dot3(dq, cross3(up, travel_k[k])), dq.z());
                                rot += D.col(j).segment<3>(6 * q);
                            }
                            const double n = static_cast<double>(m.size());
                            row.push_back({comp.x() / n, comp.y() / n, comp.z() / n, degrees(norm3(rot / n))});
                        }
                        tm.values.push_back(std::move(row));
                        double tk = 0.0;
                        for (const int q : m)
                            tk += factor / div[q];
                        tm.takes.push_back(tk / static_cast<double>(m.size()));
                    }
                    res.terms.push_back(std::move(tm));
                }
                log_info(logger) << update_text(upd);
                std::vector<std::array<float, 6>> wanted_f(static_cast<std::size_t>(K)), applied_f(static_cast<std::size_t>(K));
                for (int q = 0; q < K; q++)
                {
                    const std::size_t k = static_cast<std::size_t>(q);
                    const double pk = factor / div[q];
                    for (int c = 0; c < 3; c++)
                    {
                        wanted_f[k][static_cast<std::size_t>(c)] = static_cast<float>(du[k][c]);
                        wanted_f[k][static_cast<std::size_t>(3 + c)] = static_cast<float>(dth[k][c]);
                    }
                    dth[k] *= pk;
                    du[k] *= pk;
                    for (int c = 0; c < 3; c++)
                    {
                        applied_f[k][static_cast<std::size_t>(c)] = static_cast<float>(du[k][c]);
                        applied_f[k][static_cast<std::size_t>(3 + c)] = static_cast<float>(dth[k][c]);
                    }
                }
                res.moves.level.push_back(li + 1);
                res.moves.iteration.push_back(it + 1);
                res.moves.wanted.push_back(std::move(wanted_f));
                res.moves.applied.push_back(std::move(applied_f));
                res.moves.bias_before.push_back(bias);
                res.moves.offset_before.push_back(with_force ? offset : Eigen::Vector3d::Constant(NaN));
                for (int q = 0; q < K; q++)
                {
                    const std::size_t k = static_cast<std::size_t>(q);
                    theta[k] = revisit_rot_log(mul(revisit_rot_exp(dth[k]), revisit_rot_exp(theta[k])));
                    u[k] = u[k] + du[k];
                }
                for (int b = 0; b < B; b++)
                    bias[static_cast<std::size_t>(b)] += delta.segment<3>(col_b + 3 * b) * take;
                if (with_force)
                    offset += delta.segment<3>(col_o) * take;
                if (options.one_update)
                {
                    // the port check's update: its parts kept above, the state after it here (the poses are not placed again)
                    res.updates.push_back(std::move(upd));
                    res.updates_run++;
                    res.theta = theta;
                    res.u = u;
                    res.bias = bias;
                    res.bias_t = bk.time;
                    if (with_force)
                        res.offset = offset;
                    res.pose = revisit_corrected(track, knots, theta, u, ranges);
                    return res;
                }
                {
                    RevisitTrack pose_now = revisit_corrected(track, knots, theta, u, ranges);
                    RevisitPlacedPoints placed = revisit_place(pose_now, *in.node, *in.xyz, *in.t);
                    here = Here{std::move(pose_now), std::move(placed)};
                }
                // design D30: the update's actual effect on its own pairs (the same patches, normals and weights)
                upd.pairs_after = revisit_same_pair_cost(here->placed.X, P, pr);
                {
                    const double b_ = upd.cost[0].first, p_ = upd.cost[0].second;
                    log_info(logger) << "    pairs on the same matches: before " << f(b_, ".6g") << ", predicted " << f(p_, ".6g") << ", after " << f(upd.pairs_after, ".6g")
                                     << (b_ - p_ > 0 ? " (" + f((b_ - upd.pairs_after) / (b_ - p_) * 100, ".0f") + " % of the predicted drop)" : std::string());
                }
                res.updates.push_back(std::move(upd));
                res.updates_run++;
                const auto [median, p90] = median_p90_abs(pr.d);
                stat = RevisitLevelStat{};
                stat.level = li + 1;
                stat.voxel = voxel;
                stat.gate = gate;
                stat.iteration = it + 1;
                stat.pairs = pr.size();
                stat.counts = counts;
                stat.outside = outside;
                stat.median = median;
                stat.p90 = p90;
                for (int q = 0; q < K; q++)
                {
                    stat.step_m = std::max(stat.step_m, max_abs3(du[static_cast<std::size_t>(q)]));
                    stat.step_deg = std::max(stat.step_deg, max_abs3(dth[static_cast<std::size_t>(q)]));
                }
                stat.step_deg = degrees(stat.step_deg);
                stat.wanted_m = wanted_m;
                stat.wanted_deg = wanted_deg;
                stat.factor = factor;
                stat.gyro_deg = src.gyro_max;
                stat.force_deg = src.force_deg;
                stat.regated = pr.regated;
                stat.legs = legs;
                res.levels.push_back(stat);
                log_info(logger) << "  level " << li + 1 << " (voxel " << f(voxel, "g") << " m, gate " << f(gate, "g") << " m) iteration " << it + 1 << ": " << pr.size()
                                 << " pairs (between visits: vertical " << counts[1][0] << ", along " << counts[1][1] << ", sideways " << counts[1][2] << "; "
                                 << pr.regated << " fail the gates along the confirmed normal), distance median " << f(median * 100, ".1f") << " cm p90 "
                                 << f(p90 * 100, ".1f") << " cm; step " << f(stat.step_m * 100, ".1f") << " cm " << f(stat.step_deg, ".2f") << " deg"
                                 << (inertial ? "; gyro residual max " + f(src.gyro_max, ".2f") + " deg" : std::string())
                                 << (std::isfinite(src.force_deg) ? "; accelerometer mismatch rms " + f(src.force_deg, ".2f") + " deg, offset " + f(offset.x(), "+.3f") +
                                                                        " " + f(offset.y(), "+.3f") + " " + f(offset.z(), "+.3f") + " m/s2"
                                                                  : std::string());
                last_pairs = std::move(lidar);
                last_stay = std::move(stay);
                last_src = std::move(src);
                if (options.progress)
                {
                    options.progress->progress(++progress_done, std::max(options.progress_total, progress_done));
                    options.progress->checkpoint();
                }
                if (stat.step_m < rule.settle_m && stat.step_deg < rule.settle_deg)
                {
                    done = true;
                    break;
                }
            }
            const int iterations = done ? it + 1 : it;
            if (!res.updates.empty() && std::isnan(res.updates.back().after[1]))
            {
                // design D30, master review R4: the level's last update has no next iteration to read its actual after from
                const Sources s = source_rows(here->pose);
                RevisitUpdateReading &prev = res.updates.back();
                prev.after[1] = s.gyro.cost();
                prev.after[2] = s.accelerometer.cost();
                prev.after[3] = s.stations.cost();
                prev.after[4] = s.other.cost();
            }
            // design D29: a level the factor brought under the limits while its update still wanted more is settled by damping
            const bool damped = done && (stat.wanted_m >= rule.settle_m || stat.wanted_deg >= rule.settle_deg);
            std::vector<std::vector<std::array<float, 6>>> recent(res.moves.applied.begin() + static_cast<std::ptrdiff_t>(level_from), res.moves.applied.end());
            if (recent.size() > static_cast<std::size_t>(rule.stretch_updates))
                recent.erase(recent.begin(), recent.end() - rule.stretch_updates);
            RevisitLevelSettled st;
            st.level = li + 1;
            st.iterations = iterations;
            st.settled = done;
            st.damped = damped;
            st.step_m = stat.step_m;
            st.step_deg = stat.step_deg;
            st.wanted_m = stat.wanted_m;
            st.wanted_deg = stat.wanted_deg;
            st.factor = stat.factor;
            st.stretches = revisit_stretch_reading(knots, travel_k, recent, rule);
            st.reading = revisit_motion_reading(track, revisit_corrected(track, knots, theta, u, ranges), knots, ranges, with_force ? &offset : nullptr, inertial, rule);
            res.settled.push_back(st);
            log_info(logger) << stretch_text(li + 1, st.stretches, rule);
            log_info(logger) << reading_text("level " + std::to_string(li + 1), st.reading);
            log_info(logger) << "  level " << li + 1 << ", pairs of another visit at its last update: same leg " << stat.legs[0][0] << " on " << stat.legs[0][1]
                             << " patches, " << stat.legs[0][2] << " voxels, " << stat.legs[0][3] << " views of " << f(rule.region_s, "g") << " s; opposite legs "
                             << stat.legs[1][0] << " on " << stat.legs[1][1] << " patches, " << stat.legs[1][2] << " voxels, " << stat.legs[1][3] << " views of "
                             << f(rule.region_s, "g") << " s";
            if (!done)
                log_info(logger) << "  level " << li + 1 << " NOT SETTLED after " << iterations << " iterations: the last update " << f(stat.step_m * 100, ".2f") << " cm "
                                 << f(stat.step_deg, ".3f") << " deg (wanted " << f(stat.wanted_m * 100, ".2f") << " cm " << f(stat.wanted_deg, ".3f")
                                 << " deg, factor " << f(stat.factor, ".3g") << "; settled: under " << f(rule.settle_m * 100, "g") << " cm and "
                                 << f(rule.settle_deg, "g") << " deg)";
            else if (damped)
                log_info(logger) << "  level " << li + 1 << " settled BY DAMPING after " << iterations << " iterations: the last update " << f(stat.step_m * 100, ".2f")
                                 << " cm " << f(stat.step_deg, ".3f") << " deg, wanted " << f(stat.wanted_m * 100, ".2f") << " cm " << f(stat.wanted_deg, ".3f")
                                 << " deg (factor " << f(stat.factor, ".3g") << ")";
            ByLevel bl;
            bl.level = li + 1;
            bl.ratio = step_ratio(knots, theta, u, dirs, inertial != nullptr, rule);
            std::tie(bl.total, bl.changed) = revisit_counterpart_changes(*first, *last, knots);
            by_level.push_back(std::move(bl));
        }
    }
    catch (const Stopped &s)
    {
        res.stopped = s.why;
        log_info(logger) << "STOPPED: " << s.why;
        return res;
    }

    // what the fit knows: sigmas from the inverse of the normal matrix (dense) or its knots' blocks (sparse), and where the
    // pairs hold less than the rest
    res.theta = theta;
    res.u = u;
    res.bias = bias;
    res.bias_t = bk.time;
    if (with_force)
        res.offset = offset;
    res.pose = revisit_corrected(track, knots, theta, u, ranges);
    res.travel.resize(static_cast<std::size_t>(K));
    res.path.resize(static_cast<std::size_t>(K));
    for (int q = 0; q < K; q++)
    {
        res.travel[static_cast<std::size_t>(q)] = travel_start.at(knots.time[static_cast<std::size_t>(q)]);
        res.path[static_cast<std::size_t>(q)] = travel_start.path_at(knots.time[static_cast<std::size_t>(q)]);
    }
    res.still.assign(static_cast<std::size_t>(K), false);
    if (inertial)
        for (int q = 0; q < K; q++)
            for (const auto &[a, b] : inertial->still)
                res.still[static_cast<std::size_t>(q)] = res.still[static_cast<std::size_t>(q)] || (a <= knots.time[static_cast<std::size_t>(q)] && knots.time[static_cast<std::size_t>(q)] <= b);
    if (N && last_pairs)
    {
        const std::vector<Eigen::Matrix<double, 6, 6>> cov = N->inverse_blocks(K);
        std::array<const RevisitNormal *, 5> rest{&last_src->gyro, &last_src->accelerometer, &last_src->stations, &last_src->other, &*last_stay};
        const Eigen::Vector3d up(0.0, 0.0, 1.0);
        res.sigma.assign(static_cast<std::size_t>(K), {});
        res.weak.assign(static_cast<std::size_t>(K), {});
        for (int q = 0; q < K; q++)
        {
            const std::size_t k = static_cast<std::size_t>(q);
            const Eigen::Matrix<double, 6, 6> L = last_pairs->block_at(q, q);
            Eigen::Matrix<double, 6, 6> R = 1e-3 * Eigen::Matrix<double, 6, 6>::Identity();
            for (const RevisitNormal *p : rest)
                R += p->block_at(q, q);
            const Eigen::Vector3d axes[3] = {up, res.travel[k], cross3(up, res.travel[k])};
            for (const auto &[block, off] : {std::pair<int, int>{0, 3}, std::pair<int, int>{3, 0}})
                for (int c = 0; c < 3; c++)
                {
                    const Eigen::Vector3d &e = axes[c];
                    const Eigen::Matrix3d C = cov[k].block<3, 3>(off, off), Lb = L.block<3, 3>(off, off), Rb = R.block<3, 3>(off, off);
                    res.sigma[k][static_cast<std::size_t>(block + c)] = std::sqrt(std::max(e.dot(C * e), 0.0));
                    res.weak[k][static_cast<std::size_t>(block + c)] = e.dot(Lb * e) < rule.weak_ratio * e.dot(Rb * e);
                }
        }
    }
    res.jumps = jump_list(knots, theta, u, dirs, inertial != nullptr, by_level, rule);
    return res;
}
