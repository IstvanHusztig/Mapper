#include "revisit_terms.h"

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
    constexpr double NaN = std::numeric_limits<double>::quiet_NaN();
    constexpr double FORCE_GAP_S = 0.05;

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

    Eigen::Vector3d mulv(const Eigen::Matrix3d &A, const Eigen::Vector3d &x)
    {
        return Eigen::Vector3d((A(0, 0) * x.x() + A(0, 1) * x.y()) + A(0, 2) * x.z(), (A(1, 0) * x.x() + A(1, 1) * x.y()) + A(1, 2) * x.z(),
                               (A(2, 0) * x.x() + A(2, 1) * x.y()) + A(2, 2) * x.z());
    }

    std::size_t searchsorted_left(const std::vector<double> &v, double x)
    {
        return static_cast<std::size_t>(std::lower_bound(v.begin(), v.end(), x) - v.begin());
    }

    double median_of(std::vector<double> v)
    {
        return passage_np::median(std::move(v));
    }

    // np.std (population) of the values
    double pstd(const std::vector<double> &v)
    {
        return passage_np::std_dev(v);
    }

    bool inside_ranges(double t, const std::vector<std::pair<double, double>> &ranges)
    {
        for (const auto &[a, b] : ranges)
            if (t >= a && t < b)
                return true;
        return false;
    }
} // namespace

// ---- rotations ------------------------------------------------------------------------------------------------------

Eigen::Matrix3d revisit_skew(const Eigen::Vector3d &v)
{
    Eigen::Matrix3d K;
    K << 0.0, -v.z(), v.y(), v.z(), 0.0, -v.x(), -v.y(), v.x(), 0.0;
    return K;
}

Eigen::Matrix3d revisit_rot_exp(const Eigen::Vector3d &v)
{
    const double th = norm3(v);
    const Eigen::Vector3d k = th > 1e-12 ? Eigen::Vector3d(v.x() / th, v.y() / th, v.z() / th) : Eigen::Vector3d::Zero();
    const Eigen::Matrix3d K = revisit_skew(k);
    const double s = std::sin(th), c = std::cos(th);
    const Eigen::Matrix3d K2 = mul(K, K);
    Eigen::Matrix3d R;
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            R(i, j) = ((i == j ? 1.0 : 0.0) + s * K(i, j)) + (1.0 - c) * K2(i, j);
    return R;
}

Eigen::Vector3d revisit_rot_log(const Eigen::Matrix3d &R)
{
    const Eigen::Vector3d w(R(2, 1) - R(1, 2), R(0, 2) - R(2, 0), R(1, 0) - R(0, 1));
    const double s = 0.5 * norm3(w);
    const double c = 0.5 * (((R(0, 0) + R(1, 1)) + R(2, 2)) - 1.0);
    const double th = std::atan2(s, c);
    const double f = s > 1e-9 ? th / (2.0 * s) : 0.5;
    return Eigen::Vector3d(w.x() * f, w.y() * f, w.z() * f);
}

Eigen::Matrix3d revisit_left_jacobian(const Eigen::Vector3d &v, bool inverse)
{
    const double a = norm3(v);
    const bool small = a < 1e-6;
    const double s = small ? 1.0 : a;
    const Eigen::Matrix3d K = revisit_skew(v);
    const Eigen::Matrix3d K2 = mul(K, K);
    Eigen::Matrix3d J;
    if (!inverse)
    {
        const double c1 = small ? 0.5 - a * a / 24.0 : (1.0 - std::cos(s)) / (s * s);
        const double c2 = small ? 1.0 / 6.0 - a * a / 120.0 : (s - std::sin(s)) / (s * s * s);
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                J(i, j) = ((i == j ? 1.0 : 0.0) + c1 * K(i, j)) + c2 * K2(i, j);
        return J;
    }
    const double c2 = small ? 1.0 / 12.0 + a * a / 720.0 : 1.0 / (s * s) - (1.0 + std::cos(s)) / (2.0 * s * std::sin(small ? 1.0 : s));
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            J(i, j) = ((i == j ? 1.0 : 0.0) - 0.5 * K(i, j)) + c2 * K2(i, j);
    return J;
}

// ---- the normal equations -------------------------------------------------------------------------------------------

RevisitNormal::Block &RevisitNormal::block(int bi, int bj)
{
    const std::uint64_t key = (static_cast<std::uint64_t>(static_cast<std::uint32_t>(bi)) << 32) | static_cast<std::uint32_t>(bj);
    auto it = blocks_.find(key);
    if (it == blocks_.end())
        it = blocks_.emplace(key, Block::Zero()).first;
    return it->second;
}

void RevisitNormal::add(const int *cols, const double *vals, int m, double r, double w)
{
    if (m == 0)
        return;
    // the row's entries by column, a repeated column's values added first (as a sparse row is built)
    thread_local std::vector<std::pair<int, double>> e;
    e.clear();
    for (int x = 0; x < m; x++)
        e.emplace_back(cols[x], vals[x]);
    std::stable_sort(e.begin(), e.end(), [](const std::pair<int, double> &a, const std::pair<int, double> &b) { return a.first < b.first; });
    std::size_t u = 0;
    for (std::size_t x = 1; x < e.size(); x++)
    {
        if (e[x].first == e[u].first)
            e[u].second += e[x].second;
        else
            e[++u] = e[x];
    }
    e.resize(u + 1);
    // the entries' blocks of 6 unknowns: [start, end) in e
    thread_local std::vector<std::size_t> bs;
    bs.clear();
    for (std::size_t x = 0; x < e.size(); x++)
        if (x == 0 || e[x].first / 6 != e[x - 1].first / 6)
            bs.push_back(x);
    bs.push_back(e.size());
    for (std::size_t x = 0; x + 1 < bs.size(); x++)
        for (std::size_t y = 0; y + 1 < bs.size(); y++)
        {
            Block &B = block(e[bs[x]].first / 6, e[bs[y]].first / 6);
            for (std::size_t i = bs[x]; i < bs[x + 1]; i++)
            {
                const double wi = e[i].second * w;
                for (std::size_t j = bs[y]; j < bs[y + 1]; j++)
                    B(e[i].first % 6, e[j].first % 6) += wi * e[j].second;
            }
        }
    for (const auto &[c, v] : e)
        g_[c] -= v * w * r;
    cost_ += w * r * r;
}

Eigen::Matrix<double, 6, 6> RevisitNormal::block_at(int bi, int bj) const
{
    const std::uint64_t key = (static_cast<std::uint64_t>(static_cast<std::uint32_t>(bi)) << 32) | static_cast<std::uint32_t>(bj);
    const auto it = blocks_.find(key);
    return it == blocks_.end() ? Block::Zero() : it->second;
}

void RevisitNormal::add_block(int at, const Eigen::Matrix3d &M)
{
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++)
            block((at + i) / 6, (at + j) / 6)((at + i) % 6, (at + j) % 6) += M(i, j);
}

void RevisitNormal::merge(const RevisitNormal &other)
{
    // the blocks of `other` in a fixed order (their keys), so the merged sums do not depend on a hash's order
    std::vector<std::uint64_t> keys;
    keys.reserve(other.blocks_.size());
    for (const auto &kv : other.blocks_)
        keys.push_back(kv.first);
    std::sort(keys.begin(), keys.end());
    for (const std::uint64_t k : keys)
    {
        auto it = blocks_.find(k);
        if (it == blocks_.end())
            blocks_.emplace(k, other.blocks_.at(k));
        else
            it->second += other.blocks_.at(k);
    }
    g_ += other.g_;
    cost_ += other.cost_;
}

Eigen::MatrixXd RevisitNormal::dense() const
{
    Eigen::MatrixXd N = Eigen::MatrixXd::Zero(n_, n_);
    for (const auto &[k, B] : blocks_)
    {
        const int bi = static_cast<int>(k >> 32), bj = static_cast<int>(k & 0xffffffffu);
        for (int i = 0; i < 6 && 6 * bi + i < n_; i++)
            for (int j = 0; j < 6 && 6 * bj + j < n_; j++)
                N(6 * bi + i, 6 * bj + j) = B(i, j);
    }
    return N;
}

Eigen::SparseMatrix<double> RevisitNormal::sparse() const
{
    std::vector<Eigen::Triplet<double>> tr;
    tr.reserve(blocks_.size() * 36);
    for (const auto &[k, B] : blocks_)
    {
        const int bi = static_cast<int>(k >> 32), bj = static_cast<int>(k & 0xffffffffu);
        for (int i = 0; i < 6 && 6 * bi + i < n_; i++)
            for (int j = 0; j < 6 && 6 * bj + j < n_; j++)
                if (B(i, j) != 0.0)
                    tr.emplace_back(6 * bi + i, 6 * bj + j, B(i, j));
    }
    Eigen::SparseMatrix<double> S(n_, n_);
    S.setFromTriplets(tr.begin(), tr.end());
    return S;
}

Eigen::VectorXd RevisitNormal::times(const Eigen::VectorXd &x) const
{
    Eigen::VectorXd y = Eigen::VectorXd::Zero(n_);
    std::vector<std::uint64_t> keys;
    for (const auto &kv : blocks_)
        keys.push_back(kv.first);
    std::sort(keys.begin(), keys.end());
    for (const std::uint64_t k : keys)
    {
        const Block &B = blocks_.at(k);
        const int bi = static_cast<int>(k >> 32), bj = static_cast<int>(k & 0xffffffffu);
        for (int i = 0; i < 6 && 6 * bi + i < n_; i++)
            for (int j = 0; j < 6 && 6 * bj + j < n_; j++)
                y[6 * bi + i] += B(i, j) * x[6 * bj + j];
    }
    return y;
}

// ---- inputs ---------------------------------------------------------------------------------------------------------

double revisit_rest_size(const std::vector<Eigen::Vector3d> &acc)
{
    std::vector<double> size(acc.size());
    for (std::size_t i = 0; i < acc.size(); i++)
        size[i] = norm3(acc[i]);
    const std::size_t n = size.size() / 250;
    if (n < 20)
        return median_of(size);
    std::vector<double> sd(n);
    for (std::size_t b = 0; b < n; b++)
        sd[b] = pstd(std::vector<double>(size.begin() + static_cast<std::ptrdiff_t>(250 * b), size.begin() + static_cast<std::ptrdiff_t>(250 * (b + 1))));
    std::vector<std::size_t> o(n);
    std::iota(o.begin(), o.end(), std::size_t{0});
    std::stable_sort(o.begin(), o.end(), [&](std::size_t a, std::size_t b) { return sd[a] < sd[b]; });
    std::vector<double> quiet;
    for (std::size_t q = 0; q < std::max<std::size_t>(n / 20, 1); q++)
        quiet.insert(quiet.end(), size.begin() + static_cast<std::ptrdiff_t>(250 * o[q]), size.begin() + static_cast<std::ptrdiff_t>(250 * (o[q] + 1)));
    return median_of(quiet);
}

std::vector<RevisitRest> revisit_gyro_rests(const RevisitImu &imu, const RevisitTrack &track, const RevisitRule &rule)
{
    const std::vector<double> &tt = imu.t;
    std::vector<RevisitRest> out;
    if (tt.size() < 2)
        return out;
    std::vector<double> size(imu.acc.size());
    for (std::size_t i = 0; i < size.size(); i++)
        size[i] = norm3(imu.acc[i]);
    const double ref = revisit_rest_size(imu.acc);
    std::vector<std::size_t> edges;
    for (const double x : passage_np::arange(tt.front(), tt.back(), 1.0))
        edges.push_back(searchsorted_left(tt, x));
    const auto turn_deg = [&](double t0, double t1) -> std::optional<double>
    {
        const std::size_t i0 = searchsorted_left(track.t, t0), i1 = searchsorted_left(track.t, t1);
        if (i1 < i0 + 2)
            return std::nullopt;
        return passage_np::degrees(norm3(revisit_rot_log(mul(track.R[i0].transpose(), track.R[i1 - 1]))));
    };
    std::vector<bool> quiet;
    for (std::size_t e = 0; e + 1 < edges.size(); e++)
    {
        const std::size_t a = edges[e], b = edges[e + 1];
        bool q = b >= a + 10;
        if (q)
        {
            double most = 0.0;
            for (int c = 0; c < 3; c++)
            {
                std::vector<double> g;
                for (std::size_t s = a; s < b; s++)
                    g.push_back(imu.gyro[s][c]);
                most = std::max(most, passage_np::degrees(pstd(g)));
            }
            q = most < rule.rest_gyro_scatter_deg_s;
        }
        if (q)
            q = pstd(std::vector<double>(size.begin() + static_cast<std::ptrdiff_t>(a), size.begin() + static_cast<std::ptrdiff_t>(b))) < rule.rest_force_share * ref;
        if (q)
        {
            const std::optional<double> turn = turn_deg(tt[a], tt[b - 1]);
            q = turn && *turn < rule.rest_turn_deg;
        }
        quiet.push_back(q);
    }
    for (std::size_t s = 0; s < quiet.size();)
    {
        if (!quiet[s])
        {
            s++;
            continue;
        }
        std::size_t e = s;
        while (e < quiet.size() && quiet[e])
            e++;
        if (static_cast<double>(e - s) >= rule.rest_min_s)
        {
            const std::size_t a = edges[s], b = edges[e];
            RevisitRest r;
            // np.mean: pairwise sums per axis
            for (int c = 0; c < 3; c++)
            {
                std::vector<double> g;
                for (std::size_t k = a; k < b; k++)
                    g.push_back(imu.gyro[k][c]);
                r.mean[c] = passage_np::sum(g) / static_cast<double>(g.size());
            }
            r.t = 0.5 * (tt[a] + tt[b - 1]);
            r.length = tt[b - 1] - tt[a];
            out.push_back(r);
        }
        s = e;
    }
    return out;
}

Eigen::Vector3d revisit_bias_walk(const std::vector<RevisitRest> &rests, const RevisitRule &rule)
{
    Eigen::Vector3d rw = Eigen::Vector3d::Constant(passage_np::radians(rule.bias_rw_deg_s_sqrt_s));
    if (rests.size() >= 2 && rests.back().t - rests.front().t > 0)
        for (int c = 0; c < 3; c++)
            rw[c] = std::max(rw[c], std::abs(rests.back().mean[c] - rests.front().mean[c]) / std::sqrt(rests.back().t - rests.front().t));
    return rw;
}

std::optional<Eigen::Vector3d> revisit_rate_against_gyro(const RevisitTrack &track, const std::vector<Eigen::Vector3d> &node_gyro,
                                                         const std::vector<std::pair<double, double>> &ranges, const RevisitRule &rule)
{
    const std::size_t N = track.t.size();
    Eigen::Vector3d e_sum = Eigen::Vector3d::Zero();
    double t_sum = 0.0;
    std::size_t n = 0;
    std::vector<Eigen::Vector3d> es;
    std::vector<double> ts;
    for (const auto &[a, b] : ranges)
    {
        double t0 = a;
        while (t0 + rule.gyro_span_s <= b)
        {
            const std::size_t i = searchsorted_left(track.t, t0), j = searchsorted_left(track.t, t0 + rule.gyro_span_s);
            if (j > i && j < N)
            {
                Eigen::Matrix3d G = Eigen::Matrix3d::Identity();
                for (std::size_t s = i; s < j; s++)
                {
                    const double dt = track.t[s + 1] - track.t[s];
                    G = mul(G, revisit_rot_exp(Eigen::Vector3d(node_gyro[s + 1].x() * dt, node_gyro[s + 1].y() * dt, node_gyro[s + 1].z() * dt)));
                }
                es.push_back(revisit_rot_log(mul(G.transpose(), mul(track.R[i].transpose(), track.R[j]))));
                ts.push_back(track.t[j] - track.t[i]);
                n++;
            }
            t0 += rule.gyro_span_s;
        }
    }
    if (n == 0)
        return std::nullopt;
    for (int c = 0; c < 3; c++)
    {
        std::vector<double> col(n);
        for (std::size_t k = 0; k < n; k++)
            col[k] = es[k][c];
        e_sum[c] = passage_np::sum(col);
    }
    t_sum = passage_np::sum(ts);
    return Eigen::Vector3d(e_sum.x() / t_sum, e_sum.y() / t_sum, e_sum.z() / t_sum);
}

namespace
{
    // twice_integrated of a quantity constant on the intervals between nodes, at the nodes
    std::vector<Eigen::Vector3d> twice_integrated(const std::vector<Eigen::Vector3d> &q, const std::vector<double> &dt)
    {
        const std::size_t n = q.size() + 1;
        std::vector<Eigen::Vector3d> v(n, Eigen::Vector3d::Zero()), x(n, Eigen::Vector3d::Zero());
        for (std::size_t k = 0; k + 1 < n; k++)
            v[k + 1] = v[k] + q[k] * dt[k];
        for (std::size_t k = 0; k + 1 < n; k++)
            x[k + 1] = x[k] + (v[k] * dt[k] + 0.5 * q[k] * (dt[k] * dt[k]));
        return x;
    }

    // motion_against_accelerometer's mismatch m per window (the time-shift guard needs only it)
    std::vector<Eigen::Vector3d> motion_mismatch(const RevisitTrack &track, const std::vector<double> &node_unix_s, const RevisitImu &imu,
                                                 const std::vector<std::pair<double, double>> &ranges, double window_s, double shift_s, double unit)
    {
        const std::size_t N = track.t.size();
        std::vector<double> ax(imu.acc.size()), ay(imu.acc.size()), az(imu.acc.size());
        for (std::size_t i = 0; i < imu.acc.size(); i++)
        {
            ax[i] = imu.acc[i].x();
            ay[i] = imu.acc[i].y();
            az[i] = imu.acc[i].z();
        }
        std::vector<Eigen::Vector3d> a(N - 1);
        std::vector<double> dt(N - 1);
        for (std::size_t k = 0; k + 1 < N; k++)
        {
            const double at = node_unix_s[k] + shift_s;
            const Eigen::Vector3d f(passage_np::interp(at, imu.unix_s, ax), passage_np::interp(at, imu.unix_s, ay), passage_np::interp(at, imu.unix_s, az));
            Eigen::Matrix3d Rm;
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    Rm(i, j) = 0.5 * (track.R[k](i, j) + track.R[k + 1](i, j));
            const Eigen::Vector3d w = mulv(Rm, f);
            a[k] = Eigen::Vector3d(w.x() * unit, w.y() * unit, w.z() * unit - REVISIT_GRAVITY);
            dt[k] = track.t[k + 1] - track.t[k];
        }
        const std::vector<Eigen::Vector3d> x = twice_integrated(a, dt);
        const double T = window_s;
        std::vector<double> tc;
        for (const auto &[lo, hi] : ranges)
            if (hi - lo >= 2.0 * T)
                for (const double c : passage_np::arange(lo + T, hi - T + 1e-9, T / 2.0))
                    if (c - T >= track.t.front() && c + T <= track.t.back())
                        tc.push_back(c);
        std::vector<Eigen::Vector3d> m;
        const auto idx = [&](double v) { return std::min(searchsorted_left(track.t, v), N - 1); };
        for (const double c : tc)
        {
            const std::size_t i = idx(c - T), j = idx(c), k = idx(c + T);
            if (!(i < j && j < k))
                continue;
            const auto change = [&](const Eigen::Vector3d &qi, const Eigen::Vector3d &qj, const Eigen::Vector3d &qk)
            { return Eigen::Vector3d(((qk - qj) / (track.t[k] - track.t[j]) - (qj - qi) / (track.t[j] - track.t[i])) / (0.5 * (track.t[k] - track.t[i]))); };
            m.push_back(change(track.p[i], track.p[j], track.p[k]) - change(x[i], x[j], x[k]));
        }
        return m;
    }
} // namespace

std::optional<double> revisit_time_shift_guard(const RevisitTrack &track, const std::vector<double> &node_unix_s, const RevisitImu &imu,
                                               const std::vector<std::pair<double, double>> &ranges, const RevisitRule &rule)
{
    const double unit = REVISIT_GRAVITY / revisit_rest_size(imu.acc);
    std::vector<double> shifts(11), rms(11);
    for (int s = 0; s < 11; s++)
    {
        shifts[static_cast<std::size_t>(s)] = -rule.motion_guard_ms + (2.0 * rule.motion_guard_ms) * (static_cast<double>(s) / 10.0);
        const std::vector<Eigen::Vector3d> m = motion_mismatch(track, node_unix_s, imu, ranges, rule.motion_guard_s, shifts[static_cast<std::size_t>(s)] * 1e-3, unit);
        if (m.size() < 30)
        {
            rms[static_cast<std::size_t>(s)] = NaN;
            continue;
        }
        std::vector<double> mx, my;
        for (const Eigen::Vector3d &v : m)
        {
            mx.push_back(v.x());
            my.push_back(v.y());
        }
        const double cx = median_of(mx), cy = median_of(my);
        std::vector<double> sq;
        for (const Eigen::Vector3d &v : m)
            sq.push_back((v.x() - cx) * (v.x() - cx) + (v.y() - cy) * (v.y() - cy));
        rms[static_cast<std::size_t>(s)] = std::sqrt(passage_np::mean(sq));
    }
    for (const double r : rms)
        if (!std::isfinite(r))
            return std::nullopt;
    const std::size_t q = static_cast<std::size_t>(std::min_element(rms.begin(), rms.end()) - rms.begin());
    if (q == 0 || q == rms.size() - 1 || *std::max_element(rms.begin(), rms.end()) - rms[q] < 0.02 * rms[q])
        return std::nullopt;
    // the parabola through the three points about the least: its vertex
    const double x0 = shifts[q - 1], x1 = shifts[q], x2 = shifts[q + 1], y0 = rms[q - 1], y1 = rms[q], y2 = rms[q + 1];
    const double d = (x0 - x1) * (x0 - x2) * (x1 - x2);
    const double A = (x2 * (y1 - y0) + x1 * (y0 - y2) + x0 * (y2 - y1)) / d;
    const double B = (x2 * x2 * (y0 - y1) + x1 * x1 * (y2 - y0) + x0 * x0 * (y1 - y2)) / d;
    return -B / (2.0 * A);
}

RevisitBiasKnots revisit_bias_knots(double t0, double t1, double step)
{
    RevisitBiasKnots bk;
    const int n = std::max(static_cast<int>(std::ceil((t1 - t0) / step - 1e-9)), 1);
    const double h = std::max(t1 - t0, 1e-6) / n;
    for (int i = 0; i <= n; i++)
        bk.time.push_back(t0 + static_cast<double>(i) * h);
    return bk;
}

RevisitBiasKnots::At RevisitBiasKnots::weights(double t) const
{
    const int B_ = B();
    const double x = std::clamp((t - time.front()) / (time.back() - time.front()) * static_cast<double>(B_ - 1), 0.0, static_cast<double>(B_ - 1));
    At at;
    at.m0 = std::min(static_cast<int>(std::floor(x)), B_ - 2);
    at.m1 = at.m0 + 1;
    at.g = x - at.m0;
    return at;
}

Eigen::Vector3d RevisitBiasKnots::at(const std::vector<Eigen::Vector3d> &values, double t) const
{
    const At w = weights(t);
    const Eigen::Vector3d &a = values[static_cast<std::size_t>(w.m0)], &b = values[static_cast<std::size_t>(w.m1)];
    return Eigen::Vector3d((1.0 - w.g) * a.x() + w.g * b.x(), (1.0 - w.g) * a.y() + w.g * b.y(), (1.0 - w.g) * a.z() + w.g * b.z());
}

std::vector<Eigen::Vector3d> revisit_knot_directions(const std::vector<double> &times, const RevisitAlong &along)
{
    std::vector<Eigen::Vector3d> out(times.size(), along.direction);
    if (along.stretches.empty())
        return out;
    for (std::size_t i = 0; i < times.size(); i++)
    {
        std::size_t best = 0;
        double best_gap = 0.0;
        for (std::size_t s = 0; s < along.stretches.size(); s++)
        {
            const double gap = std::max(std::max(along.stretches[s].t0 - times[i], times[i] - along.stretches[s].t1), 0.0);
            if (s == 0 || gap < best_gap)
            {
                best = s;
                best_gap = gap;
            }
        }
        out[i] = along.stretches[best].direction;
    }
    return out;
}

RevisitTrack revisit_corrected(const RevisitTrack &start, const RevisitKnots &knots, const std::vector<Eigen::Vector3d> &theta,
                               const std::vector<Eigen::Vector3d> &u, const std::vector<std::pair<double, double>> &ranges)
{
    RevisitTrack out = start;
    for (std::size_t k = 0; k < start.t.size(); k++)
    {
        if (!inside_ranges(start.t[k], ranges))
            continue;
        const RevisitKnots::At at = knots.weights(start.t[k]);
        if (at.q0 < 0)
            continue;
        const double f = at.f;
        const Eigen::Vector3d &a = theta[static_cast<std::size_t>(at.q0)], &b = theta[static_cast<std::size_t>(at.q1)];
        const Eigen::Vector3d th((1 - f) * a.x() + f * b.x(), (1 - f) * a.y() + f * b.y(), (1 - f) * a.z() + f * b.z());
        out.R[k] = mul(revisit_rot_exp(th), start.R[k]);
        const Eigen::Vector3d &ua = u[static_cast<std::size_t>(at.q0)], &ub = u[static_cast<std::size_t>(at.q1)];
        out.p[k] = start.p[k] + Eigen::Vector3d((1 - f) * ua.x() + f * ub.x(), (1 - f) * ua.y() + f * ub.y(), (1 - f) * ua.z() + f * ub.z());
    }
    return out;
}

// ---- the pairs ------------------------------------------------------------------------------------------------------

RevisitNormal revisit_pair_rows(const RevisitPatches &P, const RevisitPairs &pr, const RevisitKnots &knots, const RevisitHeld &held, int n_unknown,
                                const RevisitParallelFor &parallel, std::optional<RevisitPairClass> only, std::size_t chunk)
{
    const std::size_t n = pr.size();
    const std::size_t chunks = (n + chunk - 1) / chunk;
    std::vector<RevisitNormal> parts(chunks, RevisitNormal(n_unknown));
    parallel(chunks, [&](std::size_t ch)
             {
                 RevisitNormal &part = parts[ch];
                 int cols[24];
                 double vals[24];
                 for (std::size_t i = ch * chunk; i < std::min(n, (ch + 1) * chunk); i++)
                 {
                     if (only && pr.cls[i] != *only)
                         continue;
                     const Eigen::Vector3d &nrm = pr.normal[i];
                     int e = 0;
                     for (int side = 0; side < 2; side++)
                     {
                         const std::size_t g = static_cast<std::size_t>(side == 0 ? pr.b[i] : pr.a[i]);
                         const double sign = side == 0 ? 1.0 : -1.0;
                         const RevisitKnots::At at = knots.weights(P.tm[g]);
                         const Eigen::Vector3d lever = cross3(P.c[g] - P.sensor[g], nrm);
                         for (int part_ = 0; part_ < 2; part_++)
                         {
                             const std::int64_t q = part_ == 0 ? at.q0 : at.q1;
                             const double w = part_ == 0 ? 1.0 - at.f : at.f;
                             const Eigen::Vector3d hr = mulv(held.rotation[static_cast<std::size_t>(q)], lever);
                             const Eigen::Vector3d ht = mulv(held.translation[static_cast<std::size_t>(q)], nrm);
                             for (int c = 0; c < 6; c++)
                             {
                                 cols[e] = static_cast<int>(6 * q) + c;
                                 vals[e] = sign * w * (c < 3 ? hr[c] : ht[c - 3]);
                                 e++;
                             }
                         }
                     }
                     part.add(cols, vals, 24, pr.d[i], pr.weight[i]);
                 }
             });
    RevisitNormal out(n_unknown);
    for (const RevisitNormal &p : parts)
        out.merge(p);
    return out;
}

// ---- the gyro -------------------------------------------------------------------------------------------------------

std::optional<RevisitGyroInterval> revisit_gyro_interval(const RevisitTrack &start, const RevisitKnots &knots, int q,
                                                         const std::vector<Eigen::Vector3d> &theta, const RevisitBiasKnots &bk,
                                                         const std::vector<Eigen::Vector3d> &bias, const RevisitInertial &inertial)
{
    if (q + 1 >= knots.K() || !knots.next[static_cast<std::size_t>(q)])
        return std::nullopt;
    // gyro_products of the Python: the interval's nodes, its length (the knot after the end of a range finds its node in
    // the next range: that interval spans the gap and is no measurement) and the gyro's rotation over it
    const std::size_t N = start.t.size();
    const std::size_t n0 = std::min(searchsorted_left(start.t, knots.time[static_cast<std::size_t>(q)]), N - 1);
    const std::size_t n1 = std::min(searchsorted_left(start.t, knots.time[static_cast<std::size_t>(q + 1)]), N - 1);
    RevisitGyroInterval g;
    g.T = start.t[n1] - start.t[n0];
    if (g.T > 2.0 * knots.ks || !(g.T > 0))
        return std::nullopt;
    std::vector<Eigen::Vector3d> a(n1 - n0); // per step s (node s -> s + 1): the rotation vector (w - b) dt, its sample at s + 1
    std::vector<Eigen::Matrix3d> E(n1 - n0);
    Eigen::Matrix3d G = Eigen::Matrix3d::Identity();
    for (std::size_t s = n0; s < n1; s++)
    {
        const double dt = start.t[s + 1] - start.t[s];
        const Eigen::Vector3d b = bk.at(bias, start.t[s + 1]);
        const Eigen::Vector3d w = inertial.gyro[s + 1] - b;
        a[s - n0] = Eigen::Vector3d(w.x() * dt, w.y() * dt, w.z() * dt);
        E[s - n0] = revisit_rot_exp(a[s - n0]);
        G = mul(G, E[s - n0]);
    }
    g.angle = norm3(revisit_rot_log(G));
    const Eigen::Matrix3d R0 = mul(revisit_rot_exp(theta[static_cast<std::size_t>(q)]), start.R[n0]);
    const Eigen::Matrix3d R1 = mul(revisit_rot_exp(theta[static_cast<std::size_t>(q + 1)]), start.R[n1]);
    g.e = revisit_rot_log(mul(G.transpose(), mul(R0.transpose(), R1)));
    // the knots' columns: Exp(e) = G^T R_q^T Exp(d) R_{q+1} = Exp(e) Exp(R_{q+1}^T d), so de = J_r^-1(e) R_{q+1}^T d =
    // J_l^-1(e) G^T R_q^T d (the user's decision of 2026-12-09 on design D2)
    const Eigen::Matrix3d A = revisit_left_jacobian(g.e, true);
    g.knot = mul(mul(A, G.transpose()), R0.transpose());
    // the bias columns: backward over the steps with S = E_{k+1} ... E_n, each step's bias weights at its sample
    g.first_bias = bk.weights(start.t[n0 + 1]).m0;
    std::vector<Eigen::Matrix3d> D(static_cast<std::size_t>(bk.weights(start.t[n1]).m1 - g.first_bias + 1), Eigen::Matrix3d::Zero());
    Eigen::Matrix3d S = Eigen::Matrix3d::Identity();
    for (std::size_t s = n1; s-- > n0;)
    {
        const double dt = start.t[s + 1] - start.t[s];
        Eigen::Matrix3d M = mul(S.transpose(), revisit_left_jacobian(-a[s - n0], false)); // J_r(a) = J_l(-a)
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                M(i, j) = M(i, j) * dt;
        const RevisitBiasKnots::At w = bk.weights(start.t[s + 1]);
        Eigen::Matrix3d &D0 = D[static_cast<std::size_t>(w.m0 - g.first_bias)], &D1 = D[static_cast<std::size_t>(w.m1 - g.first_bias)];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
            {
                D0(i, j) = D0(i, j) + (1.0 - w.g) * M(i, j);
                D1(i, j) = D1(i, j) + w.g * M(i, j);
            }
        S = mul(E[s - n0], S);
    }
    for (const Eigen::Matrix3d &d : D)
        g.bias.push_back(mul(A, d));
    return g;
}

double revisit_gyro_rows(RevisitNormal &rows, const RevisitTrack &start, const RevisitKnots &knots, const std::vector<Eigen::Vector3d> &theta,
                         const RevisitBiasKnots &bk, const std::vector<Eigen::Vector3d> &bias, const RevisitInertial &inertial, const RevisitRule &rule,
                         int col_b)
{
    const double arw = passage_np::radians(rule.gyro_arw_deg_sqrt_s), fl = passage_np::radians(rule.gyro_floor_deg);
    double largest = 0.0;
    bool any = false;
    std::vector<int> cols;
    std::vector<double> vals;
    for (int q = 0; q + 1 < knots.K(); q++)
    {
        const std::optional<RevisitGyroInterval> g = revisit_gyro_interval(start, knots, q, theta, bk, bias, inertial);
        if (!g)
            continue;
        const double sig = std::sqrt((arw * arw * g->T + (rule.gyro_scale * g->angle) * (rule.gyro_scale * g->angle)) + fl * fl);
        for (int c = 0; c < 3; c++)
        {
            cols.clear();
            vals.clear();
            for (int j = 0; j < 3; j++)
            {
                cols.push_back(6 * (q + 1) + j);
                vals.push_back(g->knot(c, j));
            }
            for (int j = 0; j < 3; j++)
            {
                cols.push_back(6 * q + j);
                vals.push_back(-g->knot(c, j));
            }
            for (std::size_t m = 0; m < g->bias.size(); m++)
                for (int j = 0; j < 3; j++)
                {
                    cols.push_back(col_b + 3 * (g->first_bias + static_cast<int>(m)) + j);
                    vals.push_back(g->bias[m](c, j));
                }
            rows.add(cols, vals, g->e[c], 1.0 / (sig * sig));
            largest = std::max(largest, std::abs(g->e[c]));
        }
        any = true;
    }
    return any ? passage_np::degrees(largest) : 0.0;
}

void revisit_bias_rows(RevisitNormal &rows, const RevisitBiasKnots &bk, const std::vector<Eigen::Vector3d> &bias, const Eigen::Vector3d &bias0,
                       const RevisitInertial &inertial, const Eigen::Vector3d &rw, const RevisitRule &rule, int col_b)
{
    const int B = bk.B();
    for (int c = 0; c < 3; c++)
        for (int m = 0; m + 1 < B; m++)
        {
            const int cols[2] = {col_b + 3 * (m + 1) + c, col_b + 3 * m + c};
            const double vals[2] = {1.0, -1.0};
            const double span = bk.time[static_cast<std::size_t>(m + 1)] - bk.time[static_cast<std::size_t>(m)];
            rows.add(cols, vals, 2, bias[static_cast<std::size_t>(m + 1)][c] - bias[static_cast<std::size_t>(m)][c], 1.0 / (rw[c] * rw[c] * span));
        }
    if (!inertial.rests.empty())
    {
        const double rest_sigma = passage_np::radians(rule.bias_rest_sigma_deg_s);
        for (int c = 0; c < 3; c++)
            for (const RevisitRest &r : inertial.rests)
            {
                const RevisitBiasKnots::At m = bk.weights(r.t);
                const Eigen::Vector3d now = bk.at(bias, r.t);
                const int cols[2] = {col_b + 3 * m.m0 + c, col_b + 3 * m.m1 + c};
                const double vals[2] = {1.0 - m.g, m.g};
                rows.add(cols, vals, 2, now[c] - r.mean[c], 1.0 / (rest_sigma * rest_sigma));
            }
    }
    else
    {
        const double s = passage_np::radians(rule.bias_sigma_deg_s);
        for (int c = 0; c < 3; c++)
        {
            const int col = col_b + c;
            const double one = 1.0;
            rows.add(&col, &one, 1, bias[0][c] - bias0[c], 1.0 / (s * s));
        }
    }
}

// ---- the accelerometer ----------------------------------------------------------------------------------------------

namespace
{
    struct ForceFrame
    {
        const std::vector<double> *t = nullptr;
        const std::vector<Eigen::Vector3d> *p = nullptr;
        std::vector<double> dt, mid;
        std::vector<Eigen::Vector3d> F0, F1, F;
        std::vector<long long> outside_before, gaps_before;
    };

    ForceFrame force_frame(const RevisitTrack &pose, const std::vector<std::pair<double, double>> &ranges, const Eigen::Vector3d &offset,
                           const RevisitInertial &inertial)
    {
        ForceFrame fr;
        const std::size_t N = pose.t.size();
        fr.t = &pose.t;
        fr.p = &pose.p;
        fr.dt.resize(N - 1);
        fr.mid.resize(N - 1);
        fr.F0.resize(N - 1);
        fr.F1.resize(N - 1);
        fr.F.resize(N - 1);
        for (std::size_t k = 0; k + 1 < N; k++)
        {
            fr.dt[k] = pose.t[k + 1] - pose.t[k];
            const Eigen::Vector3d &a = inertial.acc[k];
            const Eigen::Vector3d f(a.x() * inertial.unit - offset.x(), a.y() * inertial.unit - offset.y(), a.z() * inertial.unit - offset.z());
            fr.F0[k] = mulv(pose.R[k], f);
            fr.F1[k] = mulv(pose.R[k + 1], f);
            fr.F[k] = Eigen::Vector3d(0.5 * (fr.F0[k].x() + fr.F1[k].x()), 0.5 * (fr.F0[k].y() + fr.F1[k].y()), 0.5 * (fr.F0[k].z() + fr.F1[k].z()));
            fr.mid[k] = pose.t[k] + 0.5 * fr.dt[k];
        }
        fr.outside_before.assign(N + 1, 0);
        for (std::size_t k = 0; k < N; k++)
            fr.outside_before[k + 1] = fr.outside_before[k] + (inside_ranges(pose.t[k], ranges) ? 0 : 1);
        fr.gaps_before.assign(N, 0);
        for (std::size_t k = 0; k + 1 < N; k++)
            fr.gaps_before[k + 1] = fr.gaps_before[k] + (fr.dt[k] > FORCE_GAP_S ? 1 : 0);
        return fr;
    }

    struct Window
    {
        std::size_t i, j, k;
        std::vector<double> c;
        double gam[3];
        Eigen::Vector3d r;
    };

    std::optional<Window> force_window(const ForceFrame &fr, double tc, double T)
    {
        const std::vector<double> &t = *fr.t;
        const std::vector<Eigen::Vector3d> &p = *fr.p;
        Window w;
        w.i = searchsorted_left(t, tc - T);
        w.j = searchsorted_left(t, tc);
        w.k = searchsorted_left(t, tc + T);
        const std::size_t i = w.i, j = w.j, k = w.k;
        if (k >= t.size() || !(i < j && j < k))
            return std::nullopt;
        if (std::max(std::max(std::abs(t[i] - (tc - T)), std::abs(t[j] - tc)), std::abs(t[k] - (tc + T))) > FORCE_GAP_S)
            return std::nullopt;
        if (fr.outside_before[k + 1] - fr.outside_before[i] != 0 || fr.gaps_before[k] - fr.gaps_before[i] != 0)
            return std::nullopt;
        const double h = 0.5 * (t[k] - t[i]);
        w.c.resize(k - i);
        for (std::size_t s = i; s < k; s++)
        {
            const double x = fr.mid[s];
            const double hat = x < t[j] ? (x - t[i]) / (t[j] - t[i]) : (t[k] - x) / (t[k] - t[j]);
            w.c[s - i] = fr.dt[s] * hat / h;
        }
        w.gam[0] = 1.0 / (t[j] - t[i]) / h;
        w.gam[1] = (-1.0 / (t[j] - t[i]) - 1.0 / (t[k] - t[j])) / h;
        w.gam[2] = 1.0 / (t[k] - t[j]) / h;
        Eigen::Vector3d cF = Eigen::Vector3d::Zero();
        double csum = 0.0;
        for (std::size_t s = i; s < k; s++)
        {
            cF += w.c[s - i] * fr.F[s];
            csum += w.c[s - i];
        }
        for (int a = 0; a < 3; a++)
            w.r[a] = (w.gam[0] * p[i][a] + w.gam[1] * p[j][a] + w.gam[2] * p[k][a]) - (cF[a] - csum * (a == 2 ? REVISIT_GRAVITY : 0.0));
        return w;
    }

    struct Made
    {
        std::size_t i, k;
        std::vector<double> c;
        std::vector<int> cols[3];
        std::vector<double> vals[3];
        Eigen::Vector3d r;
        double var;
    };
} // namespace

Eigen::MatrixXd revisit_force_covariance(const std::vector<RevisitForceWindow> &run, const std::vector<double> &dt, double independent)
{
    const std::size_t m = run.size();
    Eigen::MatrixXd C = Eigen::MatrixXd::Zero(static_cast<Eigen::Index>(m), static_cast<Eigen::Index>(m));
    std::vector<double> energy(m), shared(m);
    for (std::size_t a = 0; a < m; a++)
    {
        C(static_cast<Eigen::Index>(a), static_cast<Eigen::Index>(a)) = run[a].var;
        double e = 0.0;
        for (std::size_t s = run[a].i; s < run[a].k; s++)
            e += run[a].c[s - run[a].i] * run[a].c[s - run[a].i] / dt[s];
        energy[a] = e;
        shared[a] = std::max(run[a].var - independent * independent, 0.0);
    }
    for (std::size_t a = 0; a < m; a++)
        for (std::size_t b = a + 1; b < m; b++)
        {
            const std::size_t lo = std::max(run[a].i, run[b].i), hi = std::min(run[a].k, run[b].k);
            if (hi <= lo)
                continue;
            double s = 0.0;
            for (std::size_t x = lo; x < hi; x++)
                s += run[a].c[x - run[a].i] * run[b].c[x - run[b].i] / dt[x];
            const double rho = s / std::sqrt(energy[a] * energy[b]);
            C(static_cast<Eigen::Index>(a), static_cast<Eigen::Index>(b)) = C(static_cast<Eigen::Index>(b), static_cast<Eigen::Index>(a)) =
                rho * std::sqrt(shared[a] * shared[b]);
        }
    return C;
}

RevisitForceRead revisit_force_rows(RevisitNormal *rows, const RevisitTrack &start, const RevisitTrack &pose, const RevisitKnots &knots,
                                    const std::vector<std::pair<double, double>> &ranges, const Eigen::Vector3d &offset,
                                    const RevisitInertial &inertial, const RevisitRule &rule, int col_o, const std::vector<Eigen::Vector3d> *theta)
{
    RevisitForceRead out;
    const double T = rule.force_window_s;
    const int n = static_cast<int>(std::lround(T / knots.ks));
    const ForceFrame fr = force_frame(pose, ranges, offset, inertial);
    const std::size_t N = pose.t.size();
    std::vector<RevisitKnots::At> at(N);
    for (std::size_t k = 0; k < N; k++)
        at[k] = knots.weights(start.t[k]);
    // node_rotation_jacobians: how each node's attitude turns when a knot's correction is updated
    std::vector<Eigen::Matrix3d> A0, A1;
    std::vector<Eigen::Matrix3d> G0, G1;
    if (rows)
    {
        A0.assign(N, Eigen::Matrix3d::Zero());
        A1.assign(N, Eigen::Matrix3d::Zero());
        for (std::size_t k = 0; k < N; k++)
        {
            if (at[k].q0 < 0)
                continue;
            const double f = at[k].f;
            if (!theta)
            {
                A0[k] = (1.0 - f) * Eigen::Matrix3d::Identity();
                A1[k] = f * Eigen::Matrix3d::Identity();
                continue;
            }
            const Eigen::Vector3d &a = (*theta)[static_cast<std::size_t>(at[k].q0)], &b = (*theta)[static_cast<std::size_t>(at[k].q1)];
            const Eigen::Vector3d th((1.0 - f) * a.x() + f * b.x(), (1.0 - f) * a.y() + f * b.y(), (1.0 - f) * a.z() + f * b.z());
            const Eigen::Matrix3d Jt = revisit_left_jacobian(th, false);
            A0[k] = (1.0 - f) * mul(Jt, revisit_left_jacobian(a, true));
            A1[k] = f * mul(Jt, revisit_left_jacobian(b, true));
        }
        G0.resize(N - 1);
        G1.resize(N - 1);
        for (std::size_t k = 0; k + 1 < N; k++)
        {
            G0[k] = 0.5 * revisit_skew(fr.F0[k]);
            G1[k] = 0.5 * revisit_skew(fr.F1[k]);
        }
    }
    std::vector<Made> made;
    const int K = knots.K();
    for (int q = n; q < K - n; q++)
    {
        if (knots.ids[static_cast<std::size_t>(q)] % (n / 2) != 0 || knots.ids[static_cast<std::size_t>(q + n)] - knots.ids[static_cast<std::size_t>(q - n)] != 2 * n)
            continue;
        const double tc = knots.time[static_cast<std::size_t>(q)];
        const std::optional<Window> win = force_window(fr, tc, T);
        if (!win)
            continue;
        bool outside = false;
        for (std::size_t s = win->i; s <= win->k; s++)
            outside = outside || at[s].q0 < 0;
        if (outside)
            continue;
        out.centres.push_back(tc);
        out.residuals.push_back(win->r);
        if (!rows)
            continue;
        const std::size_t i = win->i, k = win->k;
        Eigen::Matrix3d A = Eigen::Matrix3d::Zero();
        for (std::size_t s = i; s < k; s++)
        {
            Eigen::Matrix3d Rm;
            for (int x = 0; x < 3; x++)
                for (int y = 0; y < 3; y++)
                    Rm(x, y) = 0.5 * (pose.R[s](x, y) + pose.R[s + 1](x, y));
            A += win->c[s - i] * Rm;
        }
        const std::int64_t base = at[i].q0, top = at[k].q1;
        std::vector<Eigen::Matrix3d> M(static_cast<std::size_t>(top - base + 1), Eigen::Matrix3d::Zero());
        for (int part = 0; part < 4; part++)
            for (std::size_t s = i; s < k; s++)
            {
                const std::size_t node = part < 2 ? s : s + 1;
                const std::int64_t kq = part % 2 == 0 ? at[node].q0 : at[node].q1;
                const Eigen::Matrix3d &Gx = part < 2 ? G0[s] : G1[s];
                const Eigen::Matrix3d &Ax = part % 2 == 0 ? A0[node] : A1[node];
                M[static_cast<std::size_t>(kq - base)] += win->c[s - i] * mul(Gx, Ax);
            }
        const std::size_t tri[3] = {i, win->j, k};
        Made m;
        m.i = i;
        m.k = k;
        m.c = win->c;
        m.r = win->r;
        double energy = 0.0;
        for (std::size_t s = i; s < k; s++)
            energy += win->c[s - i] * win->c[s - i] / fr.dt[s];
        m.var = std::max(rule.force_sigma_mps2 * rule.force_sigma_mps2, rule.accel_density_mps2_sqrt_hz * rule.accel_density_mps2_sqrt_hz * energy);
        for (int comp = 0; comp < 3; comp++)
        {
            for (int part = 0; part < 2; part++)
                for (int x = 0; x < 3; x++)
                {
                    const RevisitKnots::At &ut = at[tri[x]];
                    // knots.weights of the window's three nodes' times (the same as the nodes' own)
                    m.cols[comp].push_back(static_cast<int>(6 * (part == 0 ? ut.q0 : ut.q1)) + 3 + comp);
                    m.vals[comp].push_back(win->gam[x] * (part == 0 ? 1.0 - ut.f : ut.f));
                }
            for (std::int64_t qq = base; qq <= top; qq++)
                for (int c = 0; c < 3; c++)
                {
                    m.cols[comp].push_back(static_cast<int>(6 * qq) + c);
                    m.vals[comp].push_back(M[static_cast<std::size_t>(qq - base)](comp, c));
                }
            for (int c = 0; c < 3; c++)
            {
                m.cols[comp].push_back(col_o + c);
                m.vals[comp].push_back(A(comp, c));
            }
        }
        made.push_back(std::move(m));
    }
    if (!rows)
        return out;
    // whitened_force_rows: runs of windows whose samples overlap; each run whitened by the inverse of its covariance's
    // Cholesky factor (entries below 1e-9 of the diagonal left out)
    std::size_t s0 = 0;
    while (s0 < made.size())
    {
        std::size_t s1 = s0 + 1;
        std::size_t reach = made[s0].k;
        while (s1 < made.size() && made[s1].i < reach)
        {
            reach = std::max(reach, made[s1].k);
            s1++;
        }
        std::vector<RevisitForceWindow> run;
        for (std::size_t x = s0; x < s1; x++)
            run.push_back({made[x].i, made[x].k, made[x].c, made[x].var});
        const Eigen::MatrixXd C = revisit_force_covariance(run, fr.dt, rule.force_independent_mps2);
        const Eigen::Index m = static_cast<Eigen::Index>(run.size());
        const Eigen::MatrixXd L = C.llt().matrixL();
        const Eigen::MatrixXd W = L.triangularView<Eigen::Lower>().solve(Eigen::MatrixXd::Identity(m, m));
        for (Eigen::Index a = 0; a < m; a++)
        {
            std::vector<Eigen::Index> use;
            for (Eigen::Index b = 0; b <= a; b++)
                if (std::abs(W(a, b)) > 1e-9 * std::abs(W(a, a)))
                    use.push_back(b);
            for (int comp = 0; comp < 3; comp++)
            {
                std::vector<int> cols;
                std::vector<double> vals;
                double r = 0.0;
                for (const Eigen::Index b : use)
                {
                    const Made &mb = made[s0 + static_cast<std::size_t>(b)];
                    cols.insert(cols.end(), mb.cols[comp].begin(), mb.cols[comp].end());
                    for (const double v : mb.vals[comp])
                        vals.push_back(W(a, b) * v);
                    r += W(a, b) * mb.r[comp];
                }
                rows->add(cols, vals, r, 1.0);
            }
        }
        s0 = s1;
    }
    return out;
}

// ---- the priors -----------------------------------------------------------------------------------------------------

namespace
{
    // direction_groups: the entries grouped by their direction, the groups in np.unique's order (lexicographic)
    std::vector<std::pair<Eigen::Vector3d, std::vector<int>>> direction_groups(const std::vector<Eigen::Vector3d> &dirs, const std::vector<int> &index)
    {
        std::map<std::array<double, 3>, std::vector<int>> g;
        for (const int i : index)
        {
            const Eigen::Vector3d &d = dirs[static_cast<std::size_t>(i)];
            g[{d.x(), d.y(), d.z()}].push_back(i);
        }
        std::vector<std::pair<Eigen::Vector3d, std::vector<int>>> out;
        for (auto &[k, v] : g)
            out.emplace_back(Eigen::Vector3d(k[0], k[1], k[2]), std::move(v));
        return out;
    }
} // namespace

void revisit_prior_rows(RevisitNormal &rows, RevisitNormal &stations, RevisitNormal &accel, const RevisitKnots &knots,
                        const std::vector<Eigen::Vector3d> &theta, const std::vector<Eigen::Vector3d> &u, const RevisitAlong *along, int gauge,
                        bool with_gyro, bool with_force, const Eigen::Vector3d &offset, const RevisitRule &rule, int col_o)
{
    const int K = knots.K();
    std::vector<int> q;
    for (int k = 0; k < K; k++)
        if (knots.next[static_cast<std::size_t>(k)])
            q.push_back(k);
    const Eigen::Vector3d up(0.0, 0.0, 1.0);
    std::vector<Eigen::Vector3d> dk;
    if (along)
        dk = revisit_knot_directions(knots.time, *along);
    std::vector<std::pair<Eigen::Vector3d, std::vector<int>>> steps;
    if (!along)
        steps = {{Eigen::Vector3d(1.0, 0.0, 0.0), q}, {Eigen::Vector3d(0.0, 1.0, 0.0), q}, {up, q}};
    else
        for (const auto &[d, qg] : direction_groups(dk, q))
            for (const Eigen::Vector3d &e : {up, cross3(up, d)})
                steps.emplace_back(e, qg);
    const double w_step = 1.0 / (rule.step_sigma_m * rule.step_sigma_m);
    for (const auto &[e, qg] : steps)
        for (const int k : qg)
        {
            const int cols[6] = {6 * (k + 1) + 3, 6 * (k + 1) + 4, 6 * (k + 1) + 5, 6 * k + 3, 6 * k + 4, 6 * k + 5};
            const double vals[6] = {e.x(), e.y(), e.z(), -e.x(), -e.y(), -e.z()};
            rows.add(cols, vals, 6, dot3(u[static_cast<std::size_t>(k + 1)] - u[static_cast<std::size_t>(k)], e), w_step);
        }
    if (along)
    {
        std::vector<int> q2;
        for (int k = 0; k + 1 < K; k++)
            if (knots.next[static_cast<std::size_t>(k)] && knots.next[static_cast<std::size_t>(k + 1)])
                q2.push_back(k + 1);
        const double s = rule.walk_acc_mps2 * knots.ks * knots.ks;
        for (const auto &[d, mid] : direction_groups(dk, q2))
            for (const int m : mid)
            {
                const int k = m - 1;
                const int cols[9] = {6 * k + 3, 6 * k + 4, 6 * k + 5, 6 * (k + 1) + 3, 6 * (k + 1) + 4, 6 * (k + 1) + 5, 6 * (k + 2) + 3, 6 * (k + 2) + 4, 6 * (k + 2) + 5};
                const double vals[9] = {d.x(), d.y(), d.z(), -2 * d.x(), -2 * d.y(), -2 * d.z(), d.x(), d.y(), d.z()};
                const Eigen::Vector3d &u0 = u[static_cast<std::size_t>(k)], &u1 = u[static_cast<std::size_t>(k + 1)], &u2 = u[static_cast<std::size_t>(k + 2)];
                const Eigen::Vector3d acc((u0.x() - 2 * u1.x()) + u2.x(), (u0.y() - 2 * u1.y()) + u2.y(), (u0.z() - 2 * u1.z()) + u2.z());
                rows.add(cols, vals, 9, dot3(acc, d), 1.0 / (s * s));
            }
        for (int qs = 0; qs < K; qs++)
        {
            std::vector<int> vm;
            for (std::size_t v = 0; v < along->t.size(); v++)
                if (std::abs(along->t[v] - knots.time[static_cast<std::size_t>(qs)]) <= 0.5 * knots.ks)
                    vm.push_back(static_cast<int>(v));
            if (vm.empty())
                continue;
            const int cols[3] = {6 * qs + 3, 6 * qs + 4, 6 * qs + 5};
            const auto add = [&](const Eigen::Vector3d &d, const std::vector<int> &vg)
            {
                double least = std::numeric_limits<double>::infinity();
                for (const int v : vg)
                    least = std::min(least, along->sigma[static_cast<std::size_t>(v)]);
                const double vals[3] = {d.x(), d.y(), d.z()};
                stations.add(cols, vals, 3, dot3(u[static_cast<std::size_t>(qs)], d), 1.0 / (least * least));
            };
            if (along->view_direction.empty())
                add(along->direction, vm);
            else
                for (const auto &[d, vg] : direction_groups(along->view_direction, vm))
                    add(d, vg);
        }
    }
    if (!with_gyro)
    {
        const double s = passage_np::radians(rule.step_sigma_deg);
        for (int c = 0; c < 3; c++)
            for (const int k : q)
            {
                const int cols[6] = {6 * (k + 1), 6 * (k + 1) + 1, 6 * (k + 1) + 2, 6 * k, 6 * k + 1, 6 * k + 2};
                double vals[6] = {0, 0, 0, 0, 0, 0};
                vals[c] = 1.0;
                vals[3 + c] = -1.0;
                rows.add(cols, vals, 6, theta[static_cast<std::size_t>(k + 1)][c] - theta[static_cast<std::size_t>(k)][c], 1.0 / (s * s));
            }
    }
    if (with_force)
        for (int c = 0; c < 3; c++)
        {
            const int col = col_o + c;
            const double one = 1.0;
            accel.add(&col, &one, 1, offset[c], 1.0 / (rule.force_offset_sigma_mps2 * rule.force_offset_sigma_mps2));
        }
    const double wg = 1.0 / (rule.gauge_sigma_m * rule.gauge_sigma_m);
    std::vector<Eigen::Vector3d> es;
    if (along && !along->t.empty())
        es = {up, cross3(up, dk[static_cast<std::size_t>(gauge)])};
    else
        es = {Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d(0.0, 1.0, 0.0), up};
    for (const Eigen::Vector3d &e : es)
    {
        const int cols[3] = {6 * gauge + 3, 6 * gauge + 4, 6 * gauge + 5};
        const double vals[3] = {e.x(), e.y(), e.z()};
        rows.add(cols, vals, 3, dot3(u[static_cast<std::size_t>(gauge)], e), wg);
    }
    const double sd = passage_np::radians(rule.gauge_sigma_deg);
    for (int c = with_force ? 2 : 0; c < 3; c++)
    {
        const int col = 6 * gauge + c;
        const double one = 1.0;
        rows.add(&col, &one, 1, theta[static_cast<std::size_t>(gauge)][c], 1.0 / (sd * sd));
    }
}

std::vector<double> revisit_stay_along_sigma(const RevisitKnots &knots, const RevisitAlong *along, const RevisitRule &rule)
{
    std::vector<double> out(static_cast<std::size_t>(knots.K()), rule.stay_sigma_m);
    if (!rule.stay_from_stations || !along || along->all_t.empty())
        return out;
    std::vector<std::size_t> o(along->all_t.size());
    std::iota(o.begin(), o.end(), std::size_t{0});
    std::stable_sort(o.begin(), o.end(), [&](std::size_t a, std::size_t b) { return along->all_t[a] < along->all_t[b]; });
    for (int qk = 0; qk < knots.K(); qk++)
    {
        const double tq = knots.time[static_cast<std::size_t>(qk)];
        double s = -std::numeric_limits<double>::infinity();
        bool any = false;
        std::size_t nearest = 0;
        double best = std::numeric_limits<double>::infinity();
        for (std::size_t x = 0; x < o.size(); x++)
        {
            const double gap = std::abs(along->all_t[o[x]] - tq);
            if (gap <= 0.5 * knots.ks)
            {
                s = std::max(s, along->all_sigma[o[x]]);
                any = true;
            }
            if (gap < best)
            {
                best = gap;
                nearest = x;
            }
        }
        if (!any)
            s = along->all_sigma[o[nearest]];
        out[static_cast<std::size_t>(qk)] = std::max(rule.stay_sigma_m, s);
    }
    return out;
}

RevisitNormal revisit_stay_matrix(const RevisitHeld &held, int K, int n_unknown, const RevisitRule &rule, const std::vector<double> *along_sigma,
                                  const std::vector<Eigen::Vector3d> *direction)
{
    RevisitNormal S(n_unknown);
    const Eigen::Matrix3d I = Eigen::Matrix3d::Identity();
    const double sd = passage_np::radians(rule.stay_sigma_deg);
    for (int q = 0; q < K; q++)
    {
        const std::size_t qq = static_cast<std::size_t>(q);
        Eigen::Matrix3d Wt = I / (rule.stay_sigma_m * rule.stay_sigma_m);
        if (along_sigma && direction)
        {
            const Eigen::Vector3d &d = (*direction)[qq];
            Wt += (1.0 / ((*along_sigma)[qq] * (*along_sigma)[qq]) - 1.0 / (rule.stay_sigma_m * rule.stay_sigma_m)) * (d * d.transpose());
        }
        const Eigen::Matrix3d free_t = I - held.translation[qq];
        S.add_block(6 * q, (I - held.rotation[qq]) / (sd * sd));
        S.add_block(6 * q + 3, mul(mul(free_t, Wt), free_t));
    }
    return S;
}

// ---- the motion reading ---------------------------------------------------------------------------------------------

RevisitMotionReading revisit_motion_reading(const RevisitTrack &start, const RevisitTrack &pose, const RevisitKnots &knots,
                                            const std::vector<std::pair<double, double>> &ranges, const Eigen::Vector3d *offset,
                                            const RevisitInertial *inertial, const RevisitRule &rule)
{
    RevisitMotionReading out{NaN, NaN, NaN, NaN, NaN, NaN};
    const int K = knots.K();
    std::vector<Eigen::Vector3d> pk(static_cast<std::size_t>(K));
    std::vector<double> coord(pose.t.size());
    for (int c = 0; c < 3; c++)
    {
        for (std::size_t k = 0; k < pose.t.size(); k++)
            coord[k] = pose.p[k][c];
        for (int q = 0; q < K; q++)
            pk[static_cast<std::size_t>(q)][c] = passage_np::interp(knots.time[static_cast<std::size_t>(q)], pose.t, coord);
    }
    for (int q = 0; q + 1 < K; q++)
        if (knots.next[static_cast<std::size_t>(q)])
        {
            const double v = norm3(pk[static_cast<std::size_t>(q + 1)] - pk[static_cast<std::size_t>(q)]) / knots.ks;
            if (std::isnan(out.speed_mps) || v > out.speed_mps)
            {
                out.speed_mps = v;
                out.speed_t = knots.time[static_cast<std::size_t>(q)] + 0.5 * knots.ks;
            }
        }
    if (!offset || !inertial || rule.force_window_s <= 0)
        return out;
    const double T = rule.force_window_s;
    const RevisitForceRead rd = revisit_force_rows(nullptr, start, pose, knots, ranges, *offset, *inertial, rule, 0, nullptr);
    for (std::size_t x = 0; x < rd.centres.size(); x++)
    {
        const double m = norm3(rd.residuals[x]);
        if (std::isnan(out.centre_mps2) || m > out.centre_mps2)
        {
            out.centre_mps2 = m;
            out.centre_t = rd.centres[x];
        }
    }
    const ForceFrame fr = force_frame(pose, ranges, *offset, *inertial);
    for (std::size_t x = 0; x + 1 < rd.centres.size(); x++)
    {
        const double gap = rd.centres[x + 1] - rd.centres[x];
        if (!(std::abs(gap - 0.5 * T) <= 1e-8 + 1e-5 * std::abs(0.5 * T)))
            continue;
        const double tc = rd.centres[x] + 0.25 * T;
        const std::optional<Window> w = force_window(fr, tc, T);
        if (!w)
            continue;
        const double m = norm3(w->r);
        if (std::isnan(out.midway_mps2) || m > out.midway_mps2)
        {
            out.midway_mps2 = m;
            out.midway_t = tc;
        }
    }
    return out;
}
