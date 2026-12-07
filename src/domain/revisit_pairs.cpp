#include "revisit_pairs.h"

#include "passage_faces.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <numeric>

using passage_np::dot3;
using passage_np::norm3;

namespace
{
    constexpr std::size_t PAIR_CHUNK = 4096; // patches looked from per parallel task (the result does not depend on it)

    Eigen::Vector3d cross3(const Eigen::Vector3d &a, const Eigen::Vector3d &b)
    {
        return Eigen::Vector3d(a.y() * b.z() - a.z() * b.y(), a.z() * b.x() - a.x() * b.z(), a.x() * b.y() - a.y() * b.x());
    }

    struct Candidate
    {
        std::int64_t b;
        double d, ad, dt;
        Eigen::Vector3d n;
    };
} // namespace

RevisitRawPairs revisit_find_pairs(const RevisitPatches &P, const RevisitRule &rule, double reach, const RevisitParallelFor &parallel)
{
    RevisitRawPairs out;
    const double voxel = P.voxel;
    std::vector<std::int64_t> idx;
    for (std::size_t g = 0; g < P.size(); g++)
        if (P.ok[g])
            idx.push_back(static_cast<std::int64_t>(g));
    if (idx.empty())
        return out;
    std::array<std::int64_t, 3> lo = P.iv[static_cast<std::size_t>(idx[0])], hi = lo;
    for (const std::int64_t g : idx)
        for (std::size_t a = 0; a < 3; a++)
        {
            lo[a] = std::min(lo[a], P.iv[static_cast<std::size_t>(g)][a]);
            hi[a] = std::max(hi[a], P.iv[static_cast<std::size_t>(g)][a]);
        }
    const std::array<std::int64_t, 3> dims{hi[0] - lo[0] + 1, hi[1] - lo[1] + 1, hi[2] - lo[2] + 1};
    const auto key_of = [&](const std::array<std::int64_t, 3> &v) { return (v[0] * dims[1] + v[1]) * dims[2] + v[2]; };
    const std::size_t m = idx.size();
    // the patches by voxel (np.argsort(vk, kind="stable"), np.unique)
    std::vector<std::int64_t> vk(m);
    for (std::size_t i = 0; i < m; i++)
    {
        const std::array<std::int64_t, 3> &v = P.iv[static_cast<std::size_t>(idx[i])];
        vk[i] = key_of({v[0] - lo[0], v[1] - lo[1], v[2] - lo[2]});
    }
    std::vector<std::size_t> order(m);
    std::iota(order.begin(), order.end(), std::size_t{0});
    std::stable_sort(order.begin(), order.end(), [&](std::size_t x, std::size_t y) { return vk[x] < vk[y]; });
    std::vector<std::int64_t> uv;
    std::vector<std::size_t> start, count;
    for (std::size_t s = 0; s < m; s++)
    {
        if (s == 0 || vk[order[s]] != vk[order[s - 1]])
        {
            uv.push_back(vk[order[s]]);
            start.push_back(s);
            count.push_back(0);
        }
        count.back()++;
    }
    const int K = static_cast<int>(std::ceil(reach / voxel));
    const double cos_normal = std::cos(passage_np::radians(rule.normal_deg));
    const double tangent = rule.tangent_share * voxel;
    const double near = 2.0 * rule.pair_sigma_m;

    const std::size_t chunks = (m + PAIR_CHUNK - 1) / PAIR_CHUNK;
    std::vector<RevisitRawPairs> parts(chunks);
    parallel(chunks, [&](std::size_t ch)
             {
                 RevisitRawPairs &part = parts[ch];
                 std::vector<std::size_t> bs;
                 std::vector<Candidate> cand;
                 for (std::size_t a = ch * PAIR_CHUNK; a < std::min(m, (ch + 1) * PAIR_CHUNK); a++)
                 {
                     const std::size_t ga = static_cast<std::size_t>(idx[a]);
                     const Eigen::Vector3d &ca = P.c[ga], &na = P.n[ga];
                     bs.clear();
                     for (int k = -K; k <= K; k++)
                     {
                         const double kv = static_cast<double>(k) * voxel;
                         std::array<std::int64_t, 3> tgt;
                         bool inside = true;
                         for (std::size_t c = 0; c < 3; c++)
                         {
                             tgt[c] = static_cast<std::int64_t>(std::floor((ca[static_cast<int>(c)] + kv * na[static_cast<int>(c)]) / voxel)) - lo[c];
                             inside = inside && tgt[c] >= 0 && tgt[c] < dims[c];
                         }
                         if (!inside)
                             continue;
                         const std::int64_t tk = key_of(tgt);
                         const auto it = std::lower_bound(uv.begin(), uv.end(), tk);
                         if (it == uv.end() || *it != tk)
                             continue;
                         const std::size_t u = static_cast<std::size_t>(it - uv.begin());
                         for (std::size_t s = start[u]; s < start[u] + count[u]; s++)
                             bs.push_back(order[s]);
                     }
                     // np.unique over (a, b): each b once, in the order of b
                     std::sort(bs.begin(), bs.end());
                     bs.erase(std::unique(bs.begin(), bs.end()), bs.end());
                     cand.clear();
                     for (const std::size_t b : bs)
                     {
                         const std::size_t gb = static_cast<std::size_t>(idx[b]);
                         const double dt = P.tm[gb] - P.tm[ga];
                         if (!(dt >= rule.min_gap_s))
                             continue;
                         const Eigen::Vector3d &nb0 = P.n[gb];
                         const Eigen::Vector3d sum(na.x() + nb0.x(), na.y() + nb0.y(), na.z() + nb0.z());
                         const double cosine = dot3(na, nb0);
                         const double len = std::max(norm3(sum), 1e-12);
                         const Eigen::Vector3d nb(sum.x() / len, sum.y() / len, sum.z() / len);
                         const Eigen::Vector3d delta = P.c[gb] - ca;
                         const double d = dot3(nb, delta);
                         const double tang = norm3(Eigen::Vector3d(delta.x() - d * nb.x(), delta.y() - d * nb.y(), delta.z() - d * nb.z()));
                         if (cosine >= cos_normal && tang <= tangent && std::abs(d) <= reach)
                             cand.push_back({static_cast<std::int64_t>(gb), d, std::abs(d), dt, nb});
                     }
                     // np.lexsort((|d|, blk[b], a)): by the other block, then |d|, ties in the order of b
                     std::stable_sort(cand.begin(), cand.end(), [&](const Candidate &x, const Candidate &y)
                                      {
                                          const std::int64_t bx = P.block[static_cast<std::size_t>(x.b)], by = P.block[static_cast<std::size_t>(y.b)];
                                          return bx != by ? bx < by : x.ad < y.ad;
                                      });
                     for (std::size_t i = 0; i < cand.size(); i++)
                     {
                         const bool head = i == 0 || P.block[static_cast<std::size_t>(cand[i].b)] != P.block[static_cast<std::size_t>(cand[i - 1].b)];
                         if (!head)
                             continue;
                         const bool last_of_block = i + 1 == cand.size() || P.block[static_cast<std::size_t>(cand[i + 1].b)] != P.block[static_cast<std::size_t>(cand[i].b)];
                         const double nxt = last_of_block ? std::numeric_limits<double>::infinity() : cand[i + 1].ad;
                         if (!(cand[i].ad <= std::max(rule.clear_ratio * nxt, near)))
                             continue;
                         part.a.push_back(static_cast<std::int64_t>(ga));
                         part.b.push_back(cand[i].b);
                         part.d.push_back(cand[i].d);
                         part.dt.push_back(cand[i].dt);
                         part.n.push_back(cand[i].n);
                     }
                 }
             });
    for (RevisitRawPairs &p : parts)
    {
        out.a.insert(out.a.end(), p.a.begin(), p.a.end());
        out.b.insert(out.b.end(), p.b.begin(), p.b.end());
        out.d.insert(out.d.end(), p.d.begin(), p.d.end());
        out.dt.insert(out.dt.end(), p.dt.begin(), p.dt.end());
        out.n.insert(out.n.end(), p.n.begin(), p.n.end());
        p = RevisitRawPairs{};
    }
    return out;
}

RevisitNormals revisit_jacobian_normals(const RevisitPatches &P, const RevisitRawPairs &pr, const RevisitRule &rule)
{
    const double voxel = P.voxel;
    const std::size_t G = P.size();
    // a visit of a voxel: its groups in time order, a new visit after a gap of visit_gap_s (np.lexsort((tm, vox)))
    std::vector<std::size_t> o(G);
    std::iota(o.begin(), o.end(), std::size_t{0});
    std::stable_sort(o.begin(), o.end(), [&](std::size_t x, std::size_t y)
                     { return P.iv[x] != P.iv[y] ? P.iv[x] < P.iv[y] : P.tm[x] < P.tm[y]; });
    std::vector<std::int64_t> vid(G);
    std::int64_t V = 0;
    for (std::size_t s = 0; s < G; s++)
    {
        const bool fresh = s == 0 || P.iv[o[s]] != P.iv[o[s - 1]] || P.tm[o[s]] - P.tm[o[s - 1]] >= rule.visit_gap_s;
        if (fresh)
            V++;
        vid[o[s]] = V - 1;
    }
    // the sums per visit, over every group in the order of the groups (np.bincount)
    std::vector<double> cnt(static_cast<std::size_t>(V), 0.0), blocks(static_cast<std::size_t>(V), 0.0);
    std::vector<Eigen::Vector3d> m1(static_cast<std::size_t>(V), Eigen::Vector3d::Zero());
    std::vector<std::array<double, 6>> m2(static_cast<std::size_t>(V), std::array<double, 6>{});
    for (std::size_t g = 0; g < G; g++)
    {
        const std::size_t v = static_cast<std::size_t>(vid[g]);
        cnt[v] += P.cnt[g];
        blocks[v] += 1.0;
        m1[v] += P.m1[g];
        for (std::size_t k = 0; k < 6; k++)
            m2[v][k] += P.m2[g][k];
    }
    // every visit's groups in time order (all groups are used: the chain withholds none)
    std::vector<std::size_t> first(static_cast<std::size_t>(V), 0), end(static_cast<std::size_t>(V), 0);
    for (std::size_t s = 0; s < G; s++)
    {
        const std::size_t v = static_cast<std::size_t>(vid[o[s]]);
        if (s == 0 || vid[o[s - 1]] != vid[o[s]])
            first[v] = s;
        end[v] = s + 1;
    }
    const double floor_ = 0.1 * voxel;
    const auto direction_variance = [&](double sn, double c, double spread)
    { return sn * sn / (std::max(c, 1.0) * (std::max(spread, floor_) * std::max(spread, floor_))); };
    const double cos_normal = std::cos(passage_np::radians(rule.normal_deg));

    RevisitNormals out;
    const std::size_t n = pr.size();
    out.normal = pr.n;
    out.var.resize(n);
    out.confirmed.assign(n, 0);
    for (std::size_t i = 0; i < n; i++)
    {
        const std::size_t a = static_cast<std::size_t>(pr.a[i]), b = static_cast<std::size_t>(pr.b[i]);
        const std::size_t v = static_cast<std::size_t>(vid[a]);
        const bool same = vid[a] == vid[b];
        const auto others_time = [&](bool pick_last)
        {
            for (std::size_t r = 0; r < 3; r++)
            {
                const std::int64_t pos = pick_last ? static_cast<std::int64_t>(end[v]) - 1 - static_cast<std::int64_t>(r)
                                                   : static_cast<std::int64_t>(first[v] + r);
                if (pos < static_cast<std::int64_t>(first[v]) || pos >= static_cast<std::int64_t>(end[v]))
                    continue;
                const std::size_t g = o[static_cast<std::size_t>(pos)];
                if (g == a || (same && g == b))
                    continue;
                return P.tm[g];
            }
            return std::numeric_limits<double>::quiet_NaN();
        };
        const double t_lo = others_time(false), t_hi = others_time(true);
        const double oc = cnt[v] - P.cnt[a] - (same ? P.cnt[b] : 0.0);
        const Eigen::Vector3d o1 = m1[v] - P.m1[a] - (same ? P.m1[b] : Eigen::Vector3d::Zero());
        std::array<double, 6> o2;
        for (std::size_t k = 0; k < 6; k++)
            o2[k] = m2[v][k] - P.m2[a][k] - (same ? P.m2[b][k] : 0.0);
        const double span = std::isnan(t_hi - t_lo) ? 0.0 : t_hi - t_lo;
        const bool enough = oc >= 2 * rule.min_points && blocks[v] - 1.0 - (same ? 1.0 : 0.0) >= 2.0 && span >= 2.5 * rule.knot_s;
        out.var[i] = 0.25 * (direction_variance(P.sn[a], P.cnt[a], P.spread[a]) + direction_variance(P.sn[b], P.cnt[b], P.spread[b]));
        if (!enough)
            continue;
        const RevisitPlane pl = revisit_plane_of(oc, o1, o2);
        const Eigen::Vector3d n_o = dot3(pl.normal, pr.n[i]) < 0 ? Eigen::Vector3d(-pl.normal) : pl.normal;
        if (pl.sn <= rule.planar_m && pl.spread >= rule.support_share * voxel && dot3(n_o, pr.n[i]) >= cos_normal)
        {
            out.normal[i] = n_o;
            out.var[i] = direction_variance(pl.sn, oc, pl.spread);
            out.confirmed[i] = 1;
        }
    }
    return out;
}

RevisitTravel revisit_travel(const std::vector<double> &t, const std::vector<Eigen::Vector3d> &p)
{
    RevisitTravel tr;
    const double step = 0.1;
    tr.grid = passage_np::arange(t.front(), t.back() + step, step);
    const std::size_t n = tr.grid.size();
    std::vector<double> coord[3];
    for (int c = 0; c < 3; c++)
    {
        std::vector<double> f(t.size());
        for (std::size_t k = 0; k < t.size(); k++)
            f[k] = p[k][c];
        coord[c].resize(n);
        for (std::size_t i = 0; i < n; i++)
            coord[c][i] = passage_np::interp(tr.grid[i], t, f);
    }
    // smoothed over 11 grid steps, the ends padded with their values (np.convolve(np.pad(.., 5, "edge"), ones / 11, "valid"))
    std::vector<Eigen::Vector3d> ps(n);
    const double k11 = 1.0 / 11.0;
    for (std::size_t i = 0; i < n; i++)
        for (int c = 0; c < 3; c++)
        {
            double s = 0.0;
            for (int j = -5; j <= 5; j++)
            {
                const std::int64_t at = std::clamp<std::int64_t>(static_cast<std::int64_t>(i) + j, 0, static_cast<std::int64_t>(n) - 1);
                s += coord[c][static_cast<std::size_t>(at)] * k11;
            }
            ps[i][c] = s;
        }
    std::vector<Eigen::Vector3d> v(n, Eigen::Vector3d::Zero());
    std::vector<double> speed(n, 0.0);
    std::vector<bool> moving(n, false);
    for (std::size_t i = 0; i < n; i++)
    {
        for (int c = 0; c < 2; c++)
        {
            if (n < 2)
                v[i][c] = 0.0;
            else if (i == 0)
                v[i][c] = (ps[1][c] - ps[0][c]) / step;
            else if (i == n - 1)
                v[i][c] = (ps[n - 1][c] - ps[n - 2][c]) / step;
            else
                v[i][c] = (ps[i + 1][c] - ps[i - 1][c]) / (2.0 * step);
        }
        speed[i] = norm3(v[i]);
        moving[i] = speed[i] >= 0.15;
    }
    std::int64_t first_moving = -1;
    for (std::size_t i = 0; i < n && first_moving < 0; i++)
        if (moving[i])
            first_moving = static_cast<std::int64_t>(i);
    tr.direction.resize(n);
    tr.path.resize(n);
    std::int64_t last = -1;
    for (std::size_t i = 0; i < n; i++)
    {
        if (moving[i])
            last = static_cast<std::int64_t>(i);
        const std::size_t l = static_cast<std::size_t>(last >= 0 ? last : (first_moving >= 0 ? first_moving : 0));
        const double s = std::max(speed[l], 1e-9);
        tr.direction[i] = first_moving < 0 ? Eigen::Vector3d(1.0, 0.0, 0.0) : Eigen::Vector3d(v[l].x() / s, v[l].y() / s, v[l].z() / s);
        tr.path[i] = i == 0 ? 0.0 : tr.path[i - 1] + (moving[i] ? speed[i] * step : 0.0);
    }
    return tr;
}

namespace
{
    std::size_t travel_index(const RevisitTravel &tr, double t)
    {
        const double j = std::nearbyint((t - tr.grid.front()) / 0.1);
        return static_cast<std::size_t>(std::clamp(j, 0.0, static_cast<double>(tr.grid.size() - 1)));
    }
} // namespace

Eigen::Vector3d RevisitTravel::at(double t) const
{
    return direction[travel_index(*this, t)];
}

double RevisitTravel::path_at(double t) const
{
    return path[travel_index(*this, t)];
}

int revisit_axis_of(const Eigen::Vector3d &normal, const Eigen::Vector3d &travel, const RevisitRule &rule)
{
    const Eigen::Vector3d side = cross3(Eigen::Vector3d(0.0, 0.0, 1.0), travel);
    const double comp[3] = {normal.z(), dot3(normal, travel), dot3(normal, side)};
    int k = 0;
    for (int c = 1; c < 3; c++)
        if (std::abs(comp[c]) > std::abs(comp[k]))
            k = c;
    return std::abs(comp[k]) >= std::cos(passage_np::radians(rule.class_deg)) ? k : -1;
}

RevisitPairs revisit_level_pairs(const RevisitPatches &P, const RevisitTravel &travel, double gate, const RevisitRule &rule,
                                 const RevisitParallelFor &parallel)
{
    RevisitPairs out;
    const RevisitRawPairs pr = revisit_find_pairs(P, rule, gate, parallel);
    out.raw = pr.size();
    if (pr.size() == 0)
        return out;
    const RevisitNormals nm = revisit_jacobian_normals(P, pr, rule);
    const double tangent = rule.tangent_share * P.voxel;
    for (std::size_t i = 0; i < pr.size(); i++)
    {
        if (!nm.confirmed[i])
            continue;
        out.confirmed++;
        // one residual for choosing and fitting: the distance along the confirmed normal, through the level's gates again
        const Eigen::Vector3d &normal = nm.normal[i];
        const Eigen::Vector3d gap = P.c[static_cast<std::size_t>(pr.b[i])] - P.c[static_cast<std::size_t>(pr.a[i])];
        const double d = dot3(normal, gap);
        const double off = norm3(Eigen::Vector3d(gap.x() - d * normal.x(), gap.y() - d * normal.y(), gap.z() - d * normal.z()));
        if (!(std::abs(d) <= gate && off <= tangent))
        {
            out.regated++;
            continue;
        }
        out.a.push_back(pr.a[i]);
        out.b.push_back(pr.b[i]);
        out.d.push_back(d);
        out.dt.push_back(pr.dt[i]);
        out.normal.push_back(normal);
        out.var.push_back(nm.var[i]);
    }
    const std::size_t n = out.size();
    // the classes (class_counts, pair_class) and the weights
    std::vector<double> uses(P.size(), 0.0);
    for (std::size_t i = 0; i < n; i++)
        uses[static_cast<std::size_t>(out.a[i])] += 1.0;
    for (std::size_t i = 0; i < n; i++)
        uses[static_cast<std::size_t>(out.b[i])] += 1.0;
    const double width = std::max(gate / 3.0, 3.0 * rule.pair_sigma_m);
    out.sep.resize(n);
    out.axis.resize(n);
    out.cls.resize(n);
    out.weight.resize(n);
    for (std::size_t i = 0; i < n; i++)
    {
        const std::size_t a = static_cast<std::size_t>(out.a[i]), b = static_cast<std::size_t>(out.b[i]);
        const int axis = revisit_axis_of(out.normal[i], travel.at(P.tm[a]), rule);
        out.sep[i] = out.dt[i] <= rule.same_pass_s ? 0 : (out.dt[i] >= rule.visit_gap_s ? 1 : 2);
        out.axis[i] = static_cast<std::uint8_t>(axis < 0 ? 3 : axis);
        out.cls[i] = out.sep[i] != 1 ? RevisitPairClass::within_pass : static_cast<RevisitPairClass>(1 + out.axis[i]);
        const double var = (P.sn[a] * P.sn[a] / P.cnt[a] + P.sn[b] * P.sn[b] / P.cnt[b]) + rule.pair_sigma_m * rule.pair_sigma_m;
        const double cap = 1.0 / std::max(uses[a], uses[b]);
        const double q = out.d[i] / width;
        const double robust = 1.0 / ((1.0 + q * q) * (1.0 + q * q));
        out.weight[i] = cap * robust / var;
    }
    return out;
}

RevisitHeld revisit_held_directions(const RevisitPatches &P, const RevisitPairs &pr, const RevisitKnots &knots, const RevisitRule &rule)
{
    const std::size_t K = static_cast<std::size_t>(knots.K());
    const std::size_t n = pr.size();
    // the per-pair matrices of both kinds (np.cross, the outer products, T - var (I - T))
    RevisitHeld out;
    for (int kind = 0; kind < 2; kind++)
    {
        std::vector<std::array<double, 6>> H(K, std::array<double, 6>{});
        for (int side = 0; side < 2; side++)
        {
            const std::vector<std::int64_t> &g = side == 0 ? pr.a : pr.b;
            for (int part = 0; part < 2; part++)
            {
                // one np.bincount: summed over the pairs in their order, then added to H
                std::vector<std::array<double, 6>> acc(K, std::array<double, 6>{});
                for (std::size_t i = 0; i < n; i++)
                {
                    const std::size_t p = static_cast<std::size_t>(g[i]);
                    const RevisitKnots::At at = knots.weights(P.tm[p]);
                    const std::int64_t q = part == 0 ? at.q0 : at.q1;
                    if (q < 0)
                        continue;
                    const double c = part == 0 ? 1.0 - at.f : at.f;
                    const double wc = pr.weight[i] * c * c;
                    const Eigen::Vector3d &nrm = pr.normal[i];
                    double M[3][3];
                    if (kind == 0)
                    {
                        const Eigen::Vector3d j = cross3(P.c[p] - P.sensor[p], nrm);
                        for (int r = 0; r < 3; r++)
                            for (int s = 0; s < 3; s++)
                                M[r][s] = j[r] * j[s];
                    }
                    else
                        for (int r = 0; r < 3; r++)
                            for (int s = 0; s < 3; s++)
                            {
                                const double T = nrm[r] * nrm[s];
                                M[r][s] = T - pr.var[i] * ((r == s ? 1.0 : 0.0) - T);
                            }
                    static constexpr int I[6] = {0, 0, 0, 1, 1, 2}, J[6] = {0, 1, 2, 1, 2, 2};
                    for (int e = 0; e < 6; e++)
                        acc[static_cast<std::size_t>(q)][static_cast<std::size_t>(e)] += wc * M[I[e]][J[e]];
                }
                for (std::size_t q = 0; q < K; q++)
                    for (std::size_t e = 0; e < 6; e++)
                        H[q][e] += acc[q][e];
            }
        }
        std::vector<Eigen::Matrix3d> proj(K);
        for (std::size_t q = 0; q < K; q++)
        {
            Eigen::Matrix3d h;
            h << H[q][0], H[q][1], H[q][2], H[q][1], H[q][3], H[q][4], H[q][2], H[q][4], H[q][5];
            const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> es(h);
            const double top = std::max(es.eigenvalues()(2), 0.0);
            Eigen::Matrix3d m = Eigen::Matrix3d::Zero();
            for (int e = 0; e < 3; e++)
            {
                const double val = es.eigenvalues()(e);
                if (val >= rule.held_ratio * top && val > 0.0)
                    m += es.eigenvectors().col(e) * es.eigenvectors().col(e).transpose();
            }
            proj[q] = m;
        }
        (kind == 0 ? out.rotation : out.translation) = std::move(proj);
    }
    return out;
}
