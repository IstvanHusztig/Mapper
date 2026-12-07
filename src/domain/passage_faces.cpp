#include "passage_faces.h"

#include <algorithm>
#include <charconv>
#include <limits>
#include <set>
#include <unordered_map>
#include <unordered_set>
#include <utility>

// ---- numpy's arithmetic -------------------------------------------------------------------------------------------------

namespace passage_np
{
double sum(const double *a, std::size_t n)
{
    if (n < 8)
    {
        double res = 0.0;
        for (std::size_t i = 0; i < n; i++)
            res += a[i];
        return res;
    }
    if (n <= 128)
    {
        double r[8];
        for (int j = 0; j < 8; j++)
            r[j] = a[j];
        std::size_t i = 8;
        for (; i < n - (n % 8); i += 8)
            for (int j = 0; j < 8; j++)
                r[j] += a[i + j];
        double res = ((r[0] + r[1]) + (r[2] + r[3])) + ((r[4] + r[5]) + (r[6] + r[7]));
        for (; i < n; i++)
            res += a[i];
        return res;
    }
    std::size_t n2 = n / 2;
    n2 -= n2 % 8;
    return sum(a, n2) + sum(a + n2, n - n2);
}

double sum(const std::vector<double> &values)
{
    return sum(values.data(), values.size());
}

double mean(const std::vector<double> &values)
{
    if (values.empty())
        return std::numeric_limits<double>::quiet_NaN();
    return sum(values) / static_cast<double>(values.size());
}

double median(std::vector<double> v)
{
    const std::size_t n = v.size();
    if (n == 0)
        return std::numeric_limits<double>::quiet_NaN();
    std::sort(v.begin(), v.end());
    if (n % 2 == 1)
        return v[n / 2];
    return (v[n / 2 - 1] + v[n / 2]) / 2.0;
}

double percentile(std::vector<double> v, double q)
{
    const std::size_t n = v.size();
    if (n == 0)
        return std::numeric_limits<double>::quiet_NaN();
    std::sort(v.begin(), v.end());
    const double quantile = q / 100.0;
    const double virtual_index = static_cast<double>(n - 1) * quantile;
    if (virtual_index >= static_cast<double>(n - 1))
        return v[n - 1];
    if (virtual_index < 0.0)
        return v[0];
    const double previous = std::floor(virtual_index);
    const std::size_t k = static_cast<std::size_t>(previous);
    const double gamma = virtual_index - previous;
    const double a = v[k], b = v[k + 1];
    const double diff = b - a;
    if (gamma >= 0.5)
        return b - diff * (1.0 - gamma);
    return a + diff * gamma;
}

double std_dev(const std::vector<double> &values)
{
    const double m = mean(values);
    std::vector<double> sq(values.size());
    for (std::size_t i = 0; i < values.size(); i++)
    {
        const double x = values[i] - m;
        sq[i] = x * x;
    }
    return std::sqrt(sum(sq) / static_cast<double>(values.size()));
}

double round2(double x)
{
    if (!std::isfinite(x))
        return x;
    char buf[64];
    const auto r = std::to_chars(buf, buf + sizeof(buf), x, std::chars_format::fixed, 2);
    double out = 0.0;
    std::from_chars(buf, r.ptr, out);
    return out;
}

std::vector<double> arange(double start, double stop, double step)
{
    const double len = std::ceil((stop - start) / step);
    if (!(len > 0.0))
        return {};
    const std::size_t n = static_cast<std::size_t>(len);
    std::vector<double> out(n);
    out[0] = start;
    if (n > 1)
    {
        out[1] = start + step;
        const double delta = out[1] - out[0];
        for (std::size_t i = 2; i < n; i++)
            out[i] = start + static_cast<double>(i) * delta;
    }
    return out;
}

double interp(double x, const std::vector<double> &xp, const std::vector<double> &fp, double left, double right)
{
    if (std::isnan(x))
        return x;
    const std::size_t n = xp.size();
    if (x < xp[0])
        return left;
    if (x > xp[n - 1])
        return right;
    const std::size_t j = static_cast<std::size_t>(std::upper_bound(xp.begin(), xp.end(), x) - xp.begin()) - 1;
    if (j == n - 1)
        return fp[j];
    if (xp[j] == x)
        return fp[j];
    const double slope = (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]);
    double r = slope * (x - xp[j]) + fp[j];
    if (std::isnan(r))
    {
        r = slope * (x - xp[j + 1]) + fp[j + 1];
        if (std::isnan(r) && fp[j] == fp[j + 1])
            r = fp[j];
    }
    return r;
}

std::size_t searchsorted_left(const std::vector<double> &v, double x)
{
    return static_cast<std::size_t>(std::lower_bound(v.begin(), v.end(), x) - v.begin());
}

std::size_t searchsorted_right(const std::vector<double> &v, double x)
{
    return static_cast<std::size_t>(std::upper_bound(v.begin(), v.end(), x) - v.begin());
}
} // namespace passage_np

using passage_np::dot3;

// ---- the local planes ---------------------------------------------------------------------------------------------------

namespace
{
    struct Voxel
    {
        std::int64_t x, y, z;
        bool operator==(const Voxel &o) const { return x == o.x && y == o.y && z == o.z; }
    };
    struct VoxelHash
    {
        std::size_t operator()(const Voxel &k) const
        {
            std::uint64_t h = 1469598103934665603ULL;
            for (const std::int64_t v : {k.x, k.y, k.z})
                h = (h ^ static_cast<std::uint64_t>(v)) * 1099511628211ULL;
            return static_cast<std::size_t>(h);
        }
    };

    Voxel voxel_of(const Eigen::Vector3d &p, double v)
    {
        return {static_cast<std::int64_t>(std::floor(p.x() / v)), static_cast<std::int64_t>(std::floor(p.y() / v)),
                static_cast<std::int64_t>(std::floor(p.z() / v))};
    }

    // exact nearest neighbours on a grid of cubic cells: of the points nearer than `reach` (distance as scipy's cKDTree
    // computes it, sqrt(((0 + dx^2) + dy^2) + dz^2)), the k nearest by (squared distance, index)
    class NeighbourGrid
    {
    public:
        NeighbourGrid(const std::vector<Eigen::Vector3d> &points, double cell) : points_(points), cell_(cell)
        {
            for (std::size_t k = 0; k < points_.size(); k++)
                cells_[voxel_of(points_[k], cell_)].push_back(k);
        }

        void nearest(const Eigen::Vector3d &q, int k, double reach, std::vector<std::pair<double, std::size_t>> &out) const
        {
            out.clear();
            const double limit = reach * reach;
            const double r = reach * (1.0 + 1e-9);
            std::int64_t lo[3], hi[3];
            for (int a = 0; a < 3; a++)
            {
                lo[a] = static_cast<std::int64_t>(std::floor((q(a) - r) / cell_));
                hi[a] = static_cast<std::int64_t>(std::floor((q(a) + r) / cell_));
            }
            for (std::int64_t x = lo[0]; x <= hi[0]; x++)
                for (std::int64_t y = lo[1]; y <= hi[1]; y++)
                    for (std::int64_t z = lo[2]; z <= hi[2]; z++)
                    {
                        const auto it = cells_.find(Voxel{x, y, z});
                        if (it == cells_.end())
                            continue;
                        for (const std::size_t i : it->second)
                        {
                            const Eigen::Vector3d &p = points_[i];
                            const double dx = p.x() - q.x(), dy = p.y() - q.y(), dz = p.z() - q.z();
                            const double s = ((0.0 + dx * dx) + dy * dy) + dz * dz;
                            if (s < limit)
                                out.emplace_back(s, i);
                        }
                    }
            const std::size_t keep = std::min(out.size(), static_cast<std::size_t>(std::max(0, k)));
            std::partial_sort(out.begin(), out.begin() + static_cast<std::ptrdiff_t>(keep), out.end());
            out.resize(keep);
        }

    private:
        const std::vector<Eigen::Vector3d> &points_;
        double cell_;
        std::unordered_map<Voxel, std::vector<std::size_t>, VoxelHash> cells_;
    };
} // namespace

std::vector<std::size_t> passage_thin(const std::vector<Eigen::Vector3d> &points, double v)
{
    std::unordered_set<Voxel, VoxelHash> seen;
    std::vector<std::size_t> kept;
    for (std::size_t k = 0; k < points.size(); k++)
        if (seen.insert(voxel_of(points[k], v)).second)
            kept.push_back(k);
    return kept;
}

std::vector<std::size_t> plane_patches(const std::vector<Eigen::Vector3d> &points, const Eigen::Vector3d &axis, double v,
                                       const PlanePatchRule &rule)
{
    std::vector<std::size_t> out;
    const std::vector<std::size_t> keep = passage_thin(points, v);
    if (keep.size() < 16)
        return out;
    std::vector<Eigen::Vector3d> y;
    y.reserve(keep.size());
    for (const std::size_t k : keep)
        y.push_back(points[k]);
    const NeighbourGrid grid(y, rule.reach_m);
    const double search = rule.reach_m * (1.0 + 1e-12);
    std::vector<std::pair<double, std::size_t>> nb;
    const int K = rule.neighbours;
    for (std::size_t i = 0; i < y.size(); i++)
    {
        grid.nearest(y[i], K, search, nb);
        if (static_cast<int>(nb.size()) < K || !(std::sqrt(nb[static_cast<std::size_t>(K - 1)].first) < rule.reach_m))
            continue;
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (const auto &[s, j] : nb)
            mean += y[j];
        mean /= static_cast<double>(K);
        Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
        for (int a = 0; a < 3; a++)
            for (int b = 0; b < 3; b++)
            {
                double s2 = 0.0;
                for (const auto &[s, j] : nb)
                    s2 += (y[j](a) - mean(a)) * (y[j](b) - mean(b));
                scatter(a, b) = s2;
            }
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(scatter);
        const Eigen::Vector3d l = eig.eigenvalues(); // ascending
        const Eigen::Vector3d normal = eig.eigenvectors().col(0);
        if (l(0) < rule.flat * l(1) && l(1) > rule.wide * l(2) && std::abs(dot3(normal, axis)) >= rule.across)
            out.push_back(keep[i]);
    }
    return out;
}

// ---- the faces ----------------------------------------------------------------------------------------------------------

namespace
{
    Eigen::Vector3d lateral_of(const Eigen::Vector3d &d)
    {
        return Eigen::Vector3d(-d.y(), d.x(), 0.0);
    }

    std::vector<double> take(const std::vector<double> &v, const std::vector<std::size_t> &sel)
    {
        std::vector<double> out;
        out.reserve(sel.size());
        for (const std::size_t i : sel)
            out.push_back(v[i]);
        return out;
    }
} // namespace

std::vector<PassagePeak> passage_peaks(const std::vector<double> &s, const std::vector<double> &lat, const std::vector<double> &up,
                                       int min_count, const PassageRule &rule, const std::vector<double> *contrast_from)
{
    std::vector<PassagePeak> out;
    if (static_cast<int>(s.size()) < min_count)
        return out;
    const std::vector<double> &full = contrast_from ? *contrast_from : s;
    const double top = std::max(*std::max_element(full.begin(), full.end()), *std::max_element(s.begin(), s.end()));
    const long long nb = static_cast<long long>(std::floor(top / rule.bin_m)) + 22;
    const auto bincount = [&](const std::vector<double> &v)
    {
        std::vector<double> c(static_cast<std::size_t>(nb), 0.0);
        for (const double x : v)
        {
            const long long k = static_cast<long long>(std::floor(x / rule.bin_m));
            if (k >= static_cast<long long>(c.size()))
                c.resize(static_cast<std::size_t>(k + 1), 0.0);
            c[static_cast<std::size_t>(k)] += 1.0;
        }
        return c;
    };
    const std::vector<double> counts = bincount(s);
    const std::vector<double> back = contrast_from ? bincount(full) : counts;
    const long long m = static_cast<long long>(counts.size());
    std::vector<double> smooth(counts.size());
    for (long long j = 0; j < m; j++)
        smooth[j] = (j > 0 ? counts[j - 1] : 0.0) + counts[j] + (j + 1 < m ? counts[j + 1] : 0.0);
    std::vector<long long> peaks;
    for (long long j = 1; j < nb - 1; j++)
        if (smooth[j] >= min_count && smooth[j] >= smooth[j - 1] && smooth[j] > smooth[j + 1])
            peaks.push_back(j);
    std::stable_sort(peaks.begin(), peaks.end(), [&](long long a, long long b) { return -smooth[a] < -smooth[b]; });
    const long long nback = static_cast<long long>(back.size());
    for (const long long j : peaks)
    {
        const double c = (static_cast<double>(j) + 0.5) * rule.bin_m;
        if (contrast_from)
        {
            std::vector<double> side;
            for (long long i = std::max(0LL, j - 15); i < std::min(nback, std::max(0LL, j - 5)); i++)
                side.push_back(back[i]);
            for (long long i = j + 6; i < std::min(nback, j + 16); i++)
                side.push_back(back[i]);
            const double background = side.empty() ? 0.0 : passage_np::mean(side) * 3;
            if (smooth[j] < rule.contrast * std::max(background, 1.0))
                continue;
        }
        std::vector<std::size_t> sel;
        for (std::size_t i = 0; i < s.size(); i++)
            if (std::abs(s[i] - c) <= rule.half_m)
                sel.push_back(i);
        if (static_cast<int>(sel.size()) < min_count)
            continue;
        const std::vector<double> ls = take(lat, sel), us = take(up, sel);
        const double ea = passage_np::percentile(ls, 90) - passage_np::percentile(ls, 10);
        const double eu = passage_np::percentile(us, 90) - passage_np::percentile(us, 10);
        if (ea < rule.min_extent_m || eu < rule.min_extent_m)
            continue;
        const std::vector<double> ss = take(s, sel);
        const double med = passage_np::median(ss);
        bool near_other = false;
        for (const PassagePeak &o : out)
            if (std::abs(o.s - med) < 2 * rule.half_m)
                near_other = true;
        if (near_other)
            continue;
        std::vector<double> dev(ss.size());
        for (std::size_t i = 0; i < ss.size(); i++)
            dev[i] = std::abs(ss[i] - med);
        PassagePeak p;
        p.s = med;
        p.mad = passage_np::median(dev);
        p.n = static_cast<int>(sel.size());
        p.across = ea;
        p.vertical = eu;
        p.sel = std::move(sel);
        out.push_back(std::move(p));
    }
    return out;
}

PassageOutline passage_thin_outline(const PassageOutline &q, std::size_t most)
{
    if (q.size() <= most)
        return q;
    const std::size_t step = static_cast<std::size_t>(std::ceil(static_cast<double>(q.size()) / static_cast<double>(most)));
    PassageOutline out;
    for (std::size_t i = 0; i < q.size(); i += step)
        out.push_back(q[i]);
    return out;
}

void passage_outline(const std::vector<Eigen::Vector3d> &hit, const std::vector<Eigen::Vector3d> &x, const Eigen::Vector3d &d, double side,
                     double c, const PassageRule &rule, PassageOutline &hit_out, PassageOutline &through_out)
{
    const Eigen::Vector3d lat = lateral_of(d);
    PassageOutline h;
    h.reserve(hit.size());
    for (const Eigen::Vector3d &p : hit)
        h.emplace_back(static_cast<float>(dot3(p, lat)), static_cast<float>(p.z()));
    PassageOutline t;
    for (const Eigen::Vector3d &p : x)
    {
        const double a = side * dot3(p, d);
        if (!(a > c + rule.apart_m))
            continue;
        const double k = c / a;
        const Eigen::Vector3d q(p.x() * k, p.y() * k, p.z() * k);
        t.emplace_back(static_cast<float>(dot3(q, lat)), static_cast<float>(q.z()));
    }
    hit_out = passage_thin_outline(h, 300);
    through_out = passage_thin_outline(t, 300);
}

MiddleStats passage_middle_stats(const std::vector<Eigen::Vector3d> &x, const Eigen::Vector3d &d, double side, double c,
                                 const std::vector<Eigen::Vector3d> &hit, const PassageSection *section, const PassageRule &rule)
{
    MiddleStats out;
    if (!section)
        return out;
    const Eigen::Vector3d lat = lateral_of(d);
    const double hw = rule.middle_share * section->width + rule.middle_slope * c;
    const double hh = rule.middle_share * section->height + rule.middle_slope * c;
    for (const Eigen::Vector3d &p : x)
    {
        const double a = side * dot3(p, d);
        if (std::abs(dot3(p, lat)) < hw && std::abs(p.z()) < hh && std::abs(a - c) <= rule.apart_m)
            out.stop++;
        if (a > c + rule.apart_m)
        {
            const double k = c / a;
            const Eigen::Vector3d q(p.x() * k, p.y() * k, p.z() * k);
            if (std::abs(dot3(q, lat)) < hw && std::abs(q.z()) < hh)
                out.beyond++;
        }
    }
    const double cell = rule.bin_m * std::max(1.0, c / 5.0);
    std::set<std::pair<long long, long long>> covered;
    for (const Eigen::Vector3d &p : hit)
    {
        const double u = dot3(p, lat), w = p.z();
        if (std::abs(u) < hw && std::abs(w) < hh)
            covered.emplace(static_cast<long long>((u + hw) / cell), static_cast<long long>((w + hh) / cell));
    }
    const long long total = std::max(1LL, static_cast<long long>(std::ceil(2 * hw / cell)) * static_cast<long long>(std::ceil(2 * hh / cell)));
    out.cover = static_cast<double>(covered.size()) / static_cast<double>(total);
    return out;
}

std::vector<SliceFace> passage_near_faces(const std::vector<Eigen::Vector3d> &every, const Eigen::Vector3d &d, const PassageRule &rule,
                                          const PassageSection *section, bool outlines)
{
    std::vector<SliceFace> out;
    const Eigen::Vector3d lat = lateral_of(d);
    std::vector<Eigen::Vector3d> x;
    for (const Eigen::Vector3d &p : every)
        if (passage_np::norm3(p) <= rule.near_max_m)
            x.push_back(p);
    if (static_cast<int>(x.size()) < 4 * rule.min_patches)
        return out;
    const std::vector<std::size_t> idx = plane_patches(x, d, rule.near_voxel_m);
    if (static_cast<int>(idx.size()) < rule.min_patches)
        return out;
    std::vector<Eigen::Vector3d> p;
    p.reserve(idx.size());
    for (const std::size_t i : idx)
        p.push_back(x[i]);
    std::vector<double> a(p.size());
    for (std::size_t i = 0; i < p.size(); i++)
        a[i] = dot3(p[i], d);
    for (const double side : {1.0, -1.0})
    {
        std::vector<Eigen::Vector3d> pm;
        std::vector<double> s, l, u;
        for (std::size_t i = 0; i < p.size(); i++)
            if (side * a[i] >= rule.min_face_m)
            {
                pm.push_back(p[i]);
                s.push_back(side * a[i]);
                l.push_back(dot3(p[i], lat));
                u.push_back(p[i].z());
            }
        for (const PassagePeak &f : passage_peaks(s, l, u, rule.min_patches, rule))
        {
            SliceFace face;
            face.d = side * f.s;
            face.mad = f.mad;
            face.n = f.n;
            face.across = f.across;
            face.vertical = f.vertical;
            face.far = false;
            if (outlines)
            {
                std::vector<Eigen::Vector3d> q;
                q.reserve(f.sel.size());
                for (const std::size_t i : f.sel)
                    q.push_back(pm[i]);
                passage_outline(q, every, d, side, f.s, rule, face.hit, face.through);
                const MiddleStats m = passage_middle_stats(every, d, side, f.s, q, section, rule);
                face.stop = m.stop;
                face.beyond = m.beyond;
                face.cover = m.cover;
            }
            out.push_back(std::move(face));
        }
    }
    return out;
}

std::vector<SliceFace> passage_far_faces(const std::vector<Eigen::Vector3d> &x, const Eigen::Vector3d &d, const PassageRule &rule,
                                         const PassageSection *section, bool outlines)
{
    std::vector<SliceFace> out;
    const Eigen::Vector3d lat = lateral_of(d);
    std::vector<double> a(x.size());
    for (std::size_t i = 0; i < x.size(); i++)
        a[i] = dot3(x[i], d);
    for (const double side : {1.0, -1.0})
    {
        std::vector<double> s_all, s_far, l, u;
        std::vector<Eigen::Vector3d> xs;
        for (std::size_t i = 0; i < x.size(); i++)
        {
            if (!(side * a[i] > 0.0))
                continue;
            const double s = side * a[i];
            s_all.push_back(s);
            if (s >= rule.far_min_m)
            {
                s_far.push_back(s);
                xs.push_back(x[i]);
                l.push_back(dot3(x[i], lat));
                u.push_back(x[i].z());
            }
        }
        for (const PassagePeak &f : passage_peaks(s_far, l, u, rule.min_rays, rule, &s_all))
        {
            std::vector<Eigen::Vector3d> q;
            q.reserve(f.sel.size());
            for (const std::size_t i : f.sel)
                q.push_back(xs[i]);
            Eigen::Vector3d mean = Eigen::Vector3d::Zero();
            for (const Eigen::Vector3d &v : q)
                mean += v;
            mean /= static_cast<double>(q.size());
            Eigen::Matrix3d scatter = Eigen::Matrix3d::Zero();
            for (int r = 0; r < 3; r++)
                for (int k = 0; k < 3; k++)
                {
                    double s2 = 0.0;
                    for (const Eigen::Vector3d &v : q)
                        s2 += (v(r) - mean(r)) * (v(k) - mean(k));
                    scatter(r, k) = s2;
                }
            const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(scatter);
            const Eigen::Vector3d v0 = eig.eigenvectors().col(0);
            if (std::abs(dot3(v0, d)) < rule.normal_cos)
                continue;
            SliceFace face;
            face.d = side * f.s;
            face.mad = f.mad;
            face.n = f.n;
            face.across = f.across;
            face.vertical = f.vertical;
            face.far = true;
            face.normal = v0 * passage_np::sign(dot3(v0, d));
            if (outlines)
            {
                passage_outline(q, x, d, side, f.s, rule, face.hit, face.through);
                const MiddleStats m = passage_middle_stats(x, d, side, f.s, q, section, rule);
                face.stop = m.stop;
                face.beyond = m.beyond;
                face.cover = m.cover;
            }
            out.push_back(std::move(face));
        }
    }
    return out;
}

std::vector<SliceFace> passage_find_faces(const std::vector<Eigen::Vector3d> &points, const std::vector<double> &times, const Eigen::Vector3d &d,
                                          const PassageRule &rule, const PassageSection *section, bool far_normals_only)
{
    std::vector<SliceFace> out;
    for (const bool near : {true, false})
    {
        if (near && far_normals_only)
            continue;
        const bool outlines = !far_normals_only;
        const double length = near ? rule.near_slice_s : rule.far_slice_s;
        std::vector<std::int64_t> key(times.size());
        for (std::size_t i = 0; i < times.size(); i++)
            key[i] = static_cast<std::int64_t>(std::floor(times[i] / length));
        std::vector<std::size_t> order(times.size());
        for (std::size_t i = 0; i < order.size(); i++)
            order[i] = i;
        std::stable_sort(order.begin(), order.end(), [&](std::size_t a, std::size_t b) { return key[a] < key[b]; });
        std::size_t b0 = 0;
        while (b0 < order.size())
        {
            std::size_t b1 = b0 + 1;
            while (b1 < order.size() && key[order[b1]] == key[order[b0]])
                b1++;
            if (static_cast<int>(b1 - b0) >= rule.min_rays)
            {
                std::vector<Eigen::Vector3d> chunk;
                chunk.reserve(b1 - b0);
                for (std::size_t i = b0; i < b1; i++)
                    chunk.push_back(points[order[i]]);
                std::vector<SliceFace> found = near ? passage_near_faces(chunk, d, rule, section, outlines) : passage_far_faces(chunk, d, rule, section, outlines);
                for (SliceFace &f : found)
                {
                    f.t = (static_cast<double>(key[order[b0]]) + 0.5) * length;
                    out.push_back(std::move(f));
                }
            }
            b0 = b1;
        }
    }
    std::stable_sort(out.begin(), out.end(), [](const SliceFace &a, const SliceFace &b) { return a.t < b.t || (a.t == b.t && a.d < b.d); });
    return out;
}
