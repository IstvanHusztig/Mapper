#include "revisit_witness.h"

#include "passage_faces.h"
#include "revisit_fit.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <string>
#include <tuple>

namespace
{
    constexpr double NaN = std::numeric_limits<double>::quiet_NaN();

    double cos_deg(double deg)
    {
        return std::cos(passage_np::radians(deg));
    }
} // namespace

std::pair<Eigen::Vector3d, Eigen::Vector3d> revisit_class_displacement(const std::vector<Eigen::Vector3d> &normals, const std::vector<double> &d,
                                                                       const Eigen::Matrix3d &axes,
                                                                       const std::vector<std::array<std::int64_t, 3>> &cluster, const RevisitRule &rule,
                                                                       int passes)
{
    const std::size_t n = normals.size();
    std::vector<Eigen::Vector3d> proj(n);
    std::vector<int> cls(n, -1);
    const double lim = cos_deg(rule.class_deg);
    for (std::size_t i = 0; i < n; i++)
    {
        proj[i] = Eigen::Vector3d(passage_np::dot3(normals[i], axes.row(0)), passage_np::dot3(normals[i], axes.row(1)), passage_np::dot3(normals[i], axes.row(2)));
        bool facing = false;
        int best = 0;
        for (int k = 0; k < 3; k++)
        {
            facing = facing || std::abs(proj[i][k]) >= lim;
            if (std::abs(proj[i][k]) > std::abs(proj[i][best]))
                best = k;
        }
        cls[i] = facing ? best : -1;
    }
    std::array<bool, 3> held{};
    for (int k = 0; k < 3; k++)
    {
        double s = 0.0;
        for (std::size_t i = 0; i < n; i++)
            if (cls[i] == k)
                s += proj[i][k] * proj[i][k];
        held[static_cast<std::size_t>(k)] = s >= rule.min_info;
    }
    Eigen::Vector3d comp = Eigen::Vector3d::Zero(), sigma = Eigen::Vector3d::Constant(NaN);
    std::vector<double> w(n, 1.0);
    // the other components taken off: the pair's projection on comp with the axis k left out
    const auto rest_of = [&](std::size_t i, int k)
    {
        Eigen::Vector3d c = comp;
        c[k] = 0.0;
        return d[i] - ((proj[i][0] * c[0] + proj[i][1] * c[1]) + proj[i][2] * c[2]);
    };
    for (int pass = 0; pass < passes; pass++)
        for (int k = 0; k < 3; k++)
        {
            if (!held[static_cast<std::size_t>(k)])
                continue;
            std::vector<std::size_t> m;
            for (std::size_t i = 0; i < n; i++)
                if (cls[i] == k)
                    m.push_back(i);
            std::vector<double> p(m.size()), rest(m.size()), wk(m.size(), 1.0), r(m.size());
            for (std::size_t j = 0; j < m.size(); j++)
            {
                p[j] = proj[m[j]][k];
                rest[j] = rest_of(m[j], k);
            }
            double s = 0.0;
            for (int it = 0; it < 8; it++)
            {
                double num = 0.0, den = 0.0;
                for (std::size_t j = 0; j < m.size(); j++)
                {
                    num += wk[j] * p[j] * rest[j];
                    den += wk[j] * p[j] * p[j];
                }
                s = num / den;
                std::vector<double> ar(m.size());
                for (std::size_t j = 0; j < m.size(); j++)
                {
                    r[j] = p[j] * s - rest[j];
                    ar[j] = std::abs(r[j]);
                }
                const double scale = std::max(1.4826 * passage_np::median(ar), 0.005);
                for (std::size_t j = 0; j < m.size(); j++)
                    wk[j] = ar[j] <= 2.0 * scale ? 1.0 : 2.0 * scale / std::max(ar[j], 1e-12);
            }
            comp[k] = s;
            for (std::size_t j = 0; j < m.size(); j++)
                w[m[j]] = wk[j];
        }
    for (int k = 0; k < 3; k++)
    {
        if (!held[static_cast<std::size_t>(k)])
            continue;
        std::map<std::array<std::int64_t, 3>, double> g;
        double den = 0.0;
        for (std::size_t i = 0; i < n; i++)
        {
            if (cls[i] != k)
                continue;
            const double p = proj[i][k];
            const double r = p * comp[k] - rest_of(i, k);
            g[cluster[i]] += w[i] * p * r;
            den += w[i] * p * p;
        }
        const double G = static_cast<double>(g.size());
        if (g.size() >= static_cast<std::size_t>(std::max(rule.min_voxels, 2)))
        {
            double sq = 0.0;
            for (const auto &[c, v] : g)
                sq += v * v;
            sigma[k] = std::sqrt(G / (G - 1.0) * sq) / den;
        }
    }
    for (int k = 0; k < 3; k++)
        if (!held[static_cast<std::size_t>(k)] || !std::isfinite(sigma[k]))
            comp[k] = NaN;
    return {comp, sigma};
}

RevisitBetween revisit_between_ranges(const RevisitPatches &P, const RevisitTravel &travel, const std::vector<std::pair<double, double>> &ranges,
                                      const RevisitRule &rule, const RevisitParallelFor &parallel)
{
    std::vector<std::pair<double, double>> r = ranges;
    std::sort(r.begin(), r.end());
    const auto side = [&](std::int64_t g)
    {
        const double t = P.tm[static_cast<std::size_t>(g)];
        if (t >= r[0].first && t < r[0].second)
            return 0;
        if (t >= r[1].first && t < r[1].second)
            return 1;
        return -1;
    };
    const RevisitRawPairs pr = revisit_find_pairs(P, rule, rule.reach_m, parallel);
    std::vector<std::size_t> keep;
    for (std::size_t i = 0; i < pr.size(); i++)
        if (side(pr.a[i]) == 0 && side(pr.b[i]) == 1) // a is the earlier view: in the earlier range, b in the later
            keep.push_back(i);
    RevisitBetween out;
    out.n = static_cast<long long>(keep.size());
    if (keep.size() < 3)
        return out;
    Eigen::Vector3d tr = Eigen::Vector3d::Zero();
    for (const std::size_t i : keep)
        tr += travel.at(P.tm[static_cast<std::size_t>(pr.a[i])]);
    tr /= static_cast<double>(keep.size());
    tr /= std::max(tr.norm(), 1e-9);
    const Eigen::Vector3d up(0.0, 0.0, 1.0);
    Eigen::Matrix3d axes;
    axes.row(0) = up;
    axes.row(1) = tr;
    axes.row(2) = up.cross(tr);
    std::vector<Eigen::Vector3d> normals;
    std::vector<double> d;
    std::vector<std::array<std::int64_t, 3>> cluster;
    const double lim = cos_deg(rule.class_deg);
    std::array<std::vector<std::array<std::int64_t, 3>>, 3> vox;
    for (const std::size_t i : keep)
    {
        normals.push_back(pr.n[i]);
        d.push_back(pr.d[i]);
        const std::array<std::int64_t, 3> iv = P.iv[static_cast<std::size_t>(pr.a[i])];
        cluster.push_back(iv);
        for (int k = 0; k < 3; k++)
            if (std::abs(passage_np::dot3(pr.n[i], axes.row(k))) >= lim)
            {
                out.count[static_cast<std::size_t>(k)]++;
                vox[static_cast<std::size_t>(k)].push_back(iv);
            }
    }
    for (int k = 0; k < 3; k++)
    {
        auto &v = vox[static_cast<std::size_t>(k)];
        std::sort(v.begin(), v.end());
        out.voxels[static_cast<std::size_t>(k)] = static_cast<long long>(std::unique(v.begin(), v.end()) - v.begin());
    }
    std::tie(out.comp, out.sigma) = revisit_class_displacement(normals, d, axes, cluster, rule);
    return out;
}

RevisitWitnessRanges revisit_witness_ranges(const std::vector<std::pair<int, std::pair<double, double>>> &portions, std::size_t k,
                                            std::pair<double, double> walk, const RevisitWitnessRule &rule)
{
    RevisitWitnessRanges out;
    const auto [r0, r1] = portions[k].second;
    double lo = r0 - rule.witness_s, hi = r1 + rule.witness_s;
    const auto one = [](double v) { return revisit_py_format(v, ".1f"); };
    if (lo < walk.first)
    {
        lo = walk.first;
        out.notes.push_back("before: cut at the rest (" + one(walk.first) + " s)");
    }
    if (k > 0 && lo < portions[k - 1].second.second)
    {
        lo = portions[k - 1].second.second;
        out.notes.push_back("before: cut at portion " + std::to_string(portions[k - 1].first) + " (" + one(lo) + " s)");
    }
    if (hi > walk.second)
    {
        hi = walk.second;
        out.notes.push_back("after: cut at the rest (" + one(walk.second) + " s)");
    }
    if (k + 1 < portions.size() && hi > portions[k + 1].second.first)
    {
        hi = portions[k + 1].second.first;
        out.notes.push_back("after: cut at portion " + std::to_string(portions[k + 1].first) + " (" + one(hi) + " s)");
    }
    if (r0 - lo >= rule.witness_min_s)
        out.before = std::make_pair(lo, r0);
    else
        out.notes.push_back("no witness before the range (under " + revisit_py_format(rule.witness_min_s, "g") + " s of walk)");
    if (hi - r1 >= rule.witness_min_s)
        out.after = std::make_pair(r1, hi);
    else
        out.notes.push_back("no witness after the range (under " + revisit_py_format(rule.witness_min_s, "g") + " s of walk)");
    return out;
}

RevisitWitness revisit_judge_witness(const std::array<RevisitWitnessReading, 3> &start, const std::array<RevisitWitnessReading, 3> &result,
                                     long long min_pairs, const RevisitWitnessRule &rule)
{
    RevisitWitness w;
    for (std::size_t i = 0; i < 3; i++)
    {
        RevisitWitnessDirection d;
        d.axis = REVISIT_WITNESS_AXES[i];
        d.n_start = start[i].n;
        d.n_result = result[i].n;
        d.before = start[i].comp;
        d.after = result[i].comp;
        d.sigma_start = start[i].sigma;
        d.sigma_result = result[i].sigma;
        if (std::min(d.n_start, d.n_result) < min_pairs)
            d.why = "fewer than " + std::to_string(min_pairs) + " pairs (" + std::to_string(d.n_start) + " before, " + std::to_string(d.n_result) + " after)";
        else if (!std::isfinite(d.before) || !std::isfinite(d.after) || !std::isfinite(d.sigma_start) || !std::isfinite(d.sigma_result))
            d.why = "NOT MEASURED (no displacement or sigma)";
        else
        {
            d.judged = true;
            const double grew = std::abs(d.after) - std::abs(d.before);
            d.worse = grew > rule.witness_worse_m && grew > rule.witness_sigmas * std::max(d.sigma_start, d.sigma_result);
        }
        if (d.worse)
            w.worse.push_back(d.axis);
        w.directions.push_back(d);
    }
    w.outcome = !w.worse.empty() ? "contradicted" : (w.directions[0].judged ? "supported" : "not judged along");
    return w;
}

std::array<RevisitWitnessReading, 3> revisit_witness_reading(const RevisitBetween &b)
{
    // RECORDED FLAW (as the stations' digits, the user's decision at passage-fit-stage 5.6, 2026-12-07): the chain judges
    // the witness from revisit_check.csv, which prints the displacement and the sigma with 4 decimals; the stage judges
    // the same rounded values. Both go to full precision together later.
    const auto printed = [](double v) { return std::isfinite(v) ? std::stod(revisit_py_format(v, ".4f")) : NaN; };
    const int axis[3] = {1, 2, 0}; // along, sideways, vertical in AXES order
    std::array<RevisitWitnessReading, 3> out;
    for (int i = 0; i < 3; i++)
        out[static_cast<std::size_t>(i)] = {b.count[static_cast<std::size_t>(axis[i])], printed(b.comp[axis[i]]), printed(b.sigma[axis[i]])};
    return out;
}
