#include "revisit_patches.h"

#include <algorithm>
#include <cmath>
#include <numeric>
#include <set>

RevisitParallelFor revisit_serial()
{
    return [](std::size_t n, const std::function<void(std::size_t)> &body)
    {
        for (std::size_t i = 0; i < n; i++)
            body(i);
    };
}

RevisitKnots revisit_knots(const std::vector<std::pair<double, double>> &ranges, double ks)
{
    RevisitKnots k;
    k.ks = ks;
    std::set<std::int64_t> ids;
    for (const auto &[a, b] : ranges)
    {
        const std::int64_t i0 = static_cast<std::int64_t>(std::floor(a / ks));
        const std::int64_t i1 = static_cast<std::int64_t>(std::floor((b - 1e-9) / ks)) + 2;
        for (std::int64_t i = i0; i < i1; i++)
            ids.insert(i);
    }
    k.ids.assign(ids.begin(), ids.end());
    if (k.ids.empty())
        return k;
    k.time.resize(k.ids.size());
    for (std::size_t q = 0; q < k.ids.size(); q++)
        k.time[q] = static_cast<double>(k.ids[q]) * ks;
    k.lut.assign(static_cast<std::size_t>(k.ids.back() + 2), -1);
    for (std::size_t q = 0; q < k.ids.size(); q++)
        k.lut[static_cast<std::size_t>(k.ids[q])] = static_cast<std::int64_t>(q);
    k.next.assign(k.ids.size(), false);
    k.chain.assign(k.ids.size(), 0);
    for (std::size_t q = 0; q + 1 < k.ids.size(); q++)
    {
        k.next[q] = k.ids[q + 1] - k.ids[q] == 1;
        k.chain[q + 1] = k.chain[q] + (k.next[q] ? 0 : 1);
    }
    return k;
}

RevisitKnots::At RevisitKnots::weights(double t) const
{
    const double u = t / ks;
    const double jf = std::floor(u);
    const std::int64_t j = static_cast<std::int64_t>(jf);
    At at;
    at.f = u - jf;
    const std::int64_t n = static_cast<std::int64_t>(lut.size());
    if (j >= 0 && j + 1 < n)
    {
        const std::int64_t q0 = lut[static_cast<std::size_t>(j)], q1 = lut[static_cast<std::size_t>(j + 1)];
        if (q0 >= 0 && q1 >= 0)
        {
            at.q0 = q0;
            at.q1 = q1;
        }
    }
    return at;
}

RevisitPlane revisit_plane_of(double cnt, const Eigen::Vector3d &m1, const std::array<double, 6> &m2)
{
    RevisitPlane p;
    p.mean = Eigen::Vector3d(m1.x() / cnt, m1.y() / cnt, m1.z() / cnt);
    static constexpr int I[6] = {0, 0, 0, 1, 1, 2}, J[6] = {0, 1, 2, 1, 2, 2};
    Eigen::Matrix3d C;
    for (int k = 0; k < 6; k++)
        C(I[k], J[k]) = C(J[k], I[k]) = m2[static_cast<std::size_t>(k)] / cnt - p.mean[I[k]] * p.mean[J[k]];
    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(C);
    p.normal = es.eigenvectors().col(0);
    p.sn = std::sqrt(std::max(es.eigenvalues()(0), 0.0));
    p.spread = std::sqrt(std::max(es.eigenvalues()(1), 0.0));
    return p;
}

RevisitPatches revisit_form_patches(const RevisitPlacedPoints &points, const RevisitRule &rule, double voxel)
{
    RevisitPatches P;
    P.voxel = voxel;
    const std::vector<Eigen::Vector3d> &X = points.X;
    const std::vector<double> &t = *points.t;
    const std::size_t n = X.size();
    if (n == 0)
        return P;
    // block and voxel per point (computed again where needed: the points are many); the voxel's index against the
    // smallest (np.unique's key)
    const auto voxel_of = [&](std::size_t i)
    {
        return std::array<std::int64_t, 3>{static_cast<std::int64_t>(std::floor(X[i].x() / voxel)), static_cast<std::int64_t>(std::floor(X[i].y() / voxel)),
                                           static_cast<std::int64_t>(std::floor(X[i].z() / voxel))};
    };
    const auto block_of = [&](std::size_t i) { return static_cast<std::int64_t>(std::floor(t[i] / rule.knot_s)); };
    std::array<std::int64_t, 3> lo = voxel_of(0), hi = lo;
    std::int64_t b0 = block_of(0);
    for (std::size_t i = 1; i < n; i++)
    {
        const std::array<std::int64_t, 3> v = voxel_of(i);
        for (std::size_t a = 0; a < 3; a++)
        {
            lo[a] = std::min(lo[a], v[a]);
            hi[a] = std::max(hi[a], v[a]);
        }
        b0 = std::min(b0, block_of(i));
    }
    const std::int64_t d1 = hi[1] - lo[1] + 1, d2 = hi[2] - lo[2] + 1;
    const std::int64_t nv = (hi[0] - lo[0] + 1) * d1 * d2;
    std::vector<std::int64_t> key(n);
    for (std::size_t i = 0; i < n; i++)
    {
        const std::array<std::int64_t, 3> v = voxel_of(i);
        key[i] = (block_of(i) - b0) * nv + ((v[0] - lo[0]) * d1 + (v[1] - lo[1])) * d2 + (v[2] - lo[2]);
    }
    std::vector<std::size_t> order(n);
    std::iota(order.begin(), order.end(), std::size_t{0});
    // the groups in the order of their keys, the points of a group in their own order (bincount's order of the sums)
    std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return key[a] < key[b]; });
    std::vector<std::size_t> starts;
    for (std::size_t s = 0; s < n; s++)
        if (s == 0 || key[order[s]] != key[order[s - 1]])
            starts.push_back(s);
    starts.push_back(n);
    const std::size_t G = starts.size() - 1;
    P.group.resize(n);
    for (std::size_t g = 0; g < G; g++)
        for (std::size_t k = starts[g]; k < starts[g + 1]; k++)
            P.group[order[k]] = static_cast<std::int32_t>(g);
    P.c.resize(G);
    P.n.resize(G);
    P.m1.resize(G);
    P.sensor.resize(G);
    P.m2.resize(G);
    P.sn.resize(G);
    P.spread.resize(G);
    P.tm.resize(G);
    P.cnt.resize(G);
    P.block.resize(G);
    P.iv.resize(G);
    P.ok.resize(G);
    const double min_count = rule.min_points * ((voxel / rule.voxel_m) * (voxel / rule.voxel_m));
    for (std::size_t g = 0; g < G; g++)
    {
        Eigen::Vector3d m1 = Eigen::Vector3d::Zero(), s = Eigen::Vector3d::Zero();
        std::array<double, 6> m2{};
        double tt = 0.0;
        const std::size_t first = order[starts[g]];
        const std::array<std::int64_t, 3> v = voxel_of(first);
        const Eigen::Vector3d centre((static_cast<double>(v[0]) + 0.5) * voxel, (static_cast<double>(v[1]) + 0.5) * voxel,
                                     (static_cast<double>(v[2]) + 0.5) * voxel);
        for (std::size_t k = starts[g]; k < starts[g + 1]; k++)
        {
            const std::size_t i = order[k];
            const Eigen::Vector3d q(X[i].x() - centre.x(), X[i].y() - centre.y(), X[i].z() - centre.z());
            m1 += q;
            m2[0] += q.x() * q.x();
            m2[1] += q.x() * q.y();
            m2[2] += q.x() * q.z();
            m2[3] += q.y() * q.y();
            m2[4] += q.y() * q.z();
            m2[5] += q.z() * q.z();
            tt += t[i];
            s += points.sensor[static_cast<std::size_t>(points.node[i])];
        }
        const double cnt = static_cast<double>(starts[g + 1] - starts[g]);
        const RevisitPlane pl = revisit_plane_of(cnt, m1, m2);
        const Eigen::Vector3d sensor(s.x() / cnt, s.y() / cnt, s.z() / cnt);
        const Eigen::Vector3d c(centre.x() + pl.mean.x(), centre.y() + pl.mean.y(), centre.z() + pl.mean.z());
        const Eigen::Vector3d to = sensor - c;
        const double side = (to.x() * pl.normal.x() + to.y() * pl.normal.y()) + to.z() * pl.normal.z();
        P.c[g] = c;
        P.n[g] = side < 0 ? Eigen::Vector3d(-pl.normal) : pl.normal;
        P.m1[g] = m1;
        P.m2[g] = m2;
        P.sensor[g] = sensor;
        P.sn[g] = pl.sn;
        P.spread[g] = pl.spread;
        P.tm[g] = tt / cnt;
        P.cnt[g] = cnt;
        P.block[g] = block_of(first);
        P.iv[g] = v;
        P.ok[g] = cnt >= min_count && pl.sn <= rule.planar_m && pl.spread >= rule.support_share * voxel;
    }
    return P;
}
