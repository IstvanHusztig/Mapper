#include "passage_stations.h"

#include <unsupported/Eigen/FFT>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdarg>
#include <cstdio>
#include <numeric>
#include <set>
#include <stdexcept>
#include <tuple>

using passage_np::dot3;

namespace
{
    std::string fmt(const char *format, ...)
    {
        char buf[1024];
        va_list args;
        va_start(args, format);
        std::vsnprintf(buf, sizeof(buf), format, args);
        va_end(args);
        return buf;
    }

    const double nan_value = std::numeric_limits<double>::quiet_NaN();

    std::vector<int> views_of(const std::vector<int> &comp, int c)
    {
        std::vector<int> out;
        for (int k = 0; k < static_cast<int>(comp.size()); k++)
            if (comp[k] == c)
                out.push_back(k);
        return out;
    }

    // the smallest of the components with the most `size` (the Python's max over a set of small integers, which it
    // iterates in increasing order)
    int largest_of(const std::map<int, int> &sizes)
    {
        int best = sizes.begin()->first, most = sizes.begin()->second;
        for (const auto &[c, n] : sizes)
            if (n > most)
            {
                most = n;
                best = c;
            }
        return best;
    }

    // the residuals' mean and root mean square in numpy's order
    double residual_mean(const std::vector<FaceMatch> &m)
    {
        std::vector<double> r;
        for (const FaceMatch &x : m)
            r.push_back(x.residual);
        return passage_np::mean(r);
    }
    double residual_rms(const std::vector<FaceMatch> &m)
    {
        std::vector<double> r;
        for (const FaceMatch &x : m)
            r.push_back(x.residual * x.residual);
        return std::sqrt(passage_np::mean(r));
    }

    // the sorted set of round(x - y, 2) of every pair (with a reach: those with |x - y| <= reach). The rounding is the
    // method (change passage-fit-three-flaws, design D4): the candidate shifts are tried on a 1 cm grid, each then scored
    // on the faces' full values; it imitates no printed file
    std::vector<double> rounded_differences(const std::vector<double> &a, const std::vector<double> &b, const double *reach = nullptr)
    {
        std::set<double> s;
        for (const double x : a)
            for (const double y : b)
                if (!reach || std::abs(x - y) <= *reach)
                    s.insert(passage_np::round2(x - y));
        return {s.begin(), s.end()};
    }

    PassageOutline concatenated(const PassageOutline &a, const PassageOutline &b)
    {
        PassageOutline out = a;
        out.insert(out.end(), b.begin(), b.end());
        return out;
    }

    std::vector<std::int64_t> cells_of(const PassageOutline &q, double scale, double c)
    {
        std::vector<std::int64_t> out;
        out.reserve(q.size());
        for (const Eigen::Vector2f &v : q)
        {
            const std::int64_t k0 = static_cast<std::int64_t>(std::floor(static_cast<double>(v.x()) * scale / c));
            const std::int64_t k1 = static_cast<std::int64_t>(std::floor(static_cast<double>(v.y()) * scale / c));
            out.push_back(k0 * 100003 + k1);
        }
        return out;
    }

    const std::vector<std::int64_t> &filled_cells(const MapFace &f, const PassageRule &rule)
    {
        if (!f.filled)
        {
            const double c = rule.sight_cell_m;
            std::vector<std::int64_t> grown;
            grown.reserve(9 * f.hit.size());
            for (const int i : {-1, 0, 1})
                for (const int j : {-1, 0, 1})
                    for (const Eigen::Vector2f &v : f.hit)
                    {
                        const std::int64_t k0 = static_cast<std::int64_t>(std::floor(static_cast<double>(v.x()) / c));
                        const std::int64_t k1 = static_cast<std::int64_t>(std::floor(static_cast<double>(v.y()) / c));
                        grown.push_back((k0 + i) * 100003 + (k1 + j));
                    }
            std::sort(grown.begin(), grown.end());
            grown.erase(std::unique(grown.begin(), grown.end()), grown.end());
            if (!f.through.empty())
            {
                std::vector<std::int64_t> through = cells_of(f.through, 1.0, c);
                std::sort(through.begin(), through.end());
                std::vector<std::int64_t> left;
                std::set_difference(grown.begin(), grown.end(), through.begin(), through.end(), std::back_inserter(left));
                grown = std::move(left);
            }
            f.filled = std::move(grown);
        }
        return *f.filled;
    }

    template <typename Face> void outlines_of(const std::vector<const Face *> &fs, bool &has, PassageOutline &hit, PassageOutline &through, std::size_t most)
    {
        has = !fs.empty();
        for (const Face *f : fs)
            if (!f->has_outline)
                has = false;
        hit.clear();
        through.clear();
        if (!has)
            return;
        PassageOutline h, t;
        for (const Face *f : fs)
        {
            h.insert(h.end(), f->hit.begin(), f->hit.end());
            t.insert(t.end(), f->through.begin(), f->through.end());
        }
        hit = passage_thin_outline(h, most);
        through = passage_thin_outline(t, most);
    }
} // namespace

// ---- D2 -------------------------------------------------------------------------------------------------------------------

Eigen::Vector3d passage_horizontal(const Eigen::Vector3d &v)
{
    const Eigen::Vector3d h(v.x(), v.y(), 0.0);
    const double n = std::sqrt((h.x() * h.x() + h.y() * h.y()) + h.z() * h.z());
    return Eigen::Vector3d(h.x() / n, h.y() / n, h.z() / n);
}

std::vector<PassageStretch> passage_blind_stretches(const std::vector<PassageWindowReading> &rd, const std::vector<double> &start,
                                                    const std::vector<double> &end, const PassageRule &rule)
{
    const int W = static_cast<int>(rd.size());
    std::vector<bool> weak(rd.size());
    for (int k = 0; k < W; k++)
    {
        const PassageWindowReading &r = rd[k];
        const bool ok = r.present && !r.rest && std::isfinite(r.ratio) && std::isfinite(r.weak.x()) && std::isfinite(r.weak.y()) && std::isfinite(r.weak.z());
        weak[k] = ok && r.ratio < rule.weak_ratio;
    }
    const double cos_tol = std::cos(passage_np::radians(rule.axis_tolerance_deg));
    std::vector<PassageStretch> out;
    int k = 0;
    while (k < W)
    {
        if (!weak[k])
        {
            k++;
            continue;
        }
        int first = k, last = k;
        Eigen::Vector3d total = rd[k].weak;
        for (int j = k + 1; j < W; j++)
        {
            if (weak[j])
            {
                const Eigen::Vector3d a = rd[j].weak;
                const double n = std::sqrt((total.x() * total.x() + total.y() * total.y()) + total.z() * total.z());
                const Eigen::Vector3d mean(total.x() / n, total.y() / n, total.z() / n);
                const double c = dot3(a, mean);
                if (std::abs(c) < cos_tol)
                    break;
                const double sg = passage_np::sign(c);
                total = Eigen::Vector3d(total.x() + a.x() * sg, total.y() + a.y() * sg, total.z() + a.z() * sg);
                last = j;
            }
            else if (start[j] - end[last] > rule.join_gap_s)
                break;
        }
        int n_weak = 0;
        std::vector<double> durations;
        for (int i = first; i <= last; i++)
            if (weak[i])
            {
                n_weak++;
                durations.push_back(end[i] - start[i]);
            }
        const double weak_s = passage_np::sum(durations);
        if (weak_s >= rule.min_stretch_s && n_weak >= rule.min_weak_share * (last - first + 1))
            out.push_back(PassageStretch{first, last, passage_horizontal(total), n_weak});
        k = last + 1;
    }
    return out;
}

PassageWindowReading passage_window_reading(const Window &window)
{
    PassageWindowReading r;
    if (window.readings)
    {
        r.present = true;
        r.rest = window.readings->at_rest;
        r.ratio = window.readings->information_ratio;
        r.weak = window.readings->weak_axis;
    }
    return r;
}

std::vector<PassageStretch> passage_blind_stretches(const std::vector<Window> &windows, const PassageRule &rule)
{
    const PassageTrack track = passage_track_of(windows);
    return passage_blind_stretches(track.readings, track.start, track.end, rule);
}

// ---- D4 -------------------------------------------------------------------------------------------------------------------

std::vector<PassageEpoch> passage_epochs(const std::vector<SliceFace> &faces, const PassageRule &rule)
{
    std::map<long long, std::vector<const SliceFace *>> by;
    for (const SliceFace &f : faces)
        by[static_cast<long long>(std::floor(f.t / rule.epoch_s))].push_back(&f);
    std::vector<PassageEpoch> out;
    for (auto &[e, list] : by)
    {
        const double mid = (static_cast<double>(e) + 0.5) * rule.epoch_s;
        std::stable_sort(list.begin(), list.end(), [](const SliceFace *a, const SliceFace *b) { return a->t < b->t; });
        std::vector<std::vector<const SliceFace *>> tracks;
        for (const SliceFace *f : list)
        {
            bool linked = false;
            for (auto &tr : tracks)
            {
                const SliceFace *last = tr.back();
                if (std::abs(f->d - last->d) <= rule.walker_mps * std::abs(f->t - last->t) + 0.12 && passage_np::sign(f->d) == passage_np::sign(last->d))
                {
                    tr.push_back(f);
                    linked = true;
                    break;
                }
            }
            if (!linked)
                tracks.push_back({f});
        }
        std::vector<EpochFace> fs;
        for (const auto &tr : tracks)
        {
            bool far = false;
            for (const SliceFace *f : tr)
                far = far || f->far;
            if (!far && tr.size() < 2)
                continue;
            double tmin = tr[0]->t, tmax = tr[0]->t;
            for (const SliceFace *f : tr)
            {
                tmin = std::min(tmin, f->t);
                tmax = std::max(tmax, f->t);
            }
            double dist, speed;
            if (tmax - tmin >= 0.2)
            {
                // np.polyfit(tt - mid, dd, 1): least squares of a line
                std::vector<double> x, y;
                for (const SliceFace *f : tr)
                {
                    x.push_back(f->t - mid);
                    y.push_back(f->d);
                }
                const double xm = passage_np::mean(x), ym = passage_np::mean(y);
                double sxy = 0.0, sxx = 0.0;
                for (std::size_t i = 0; i < x.size(); i++)
                {
                    sxy += (x[i] - xm) * (y[i] - ym);
                    sxx += (x[i] - xm) * (x[i] - xm);
                }
                const double slope = sxy / sxx;
                dist = ym - slope * xm;
                speed = -slope;
            }
            else
            {
                std::vector<double> dd;
                for (const SliceFace *f : tr)
                    dd.push_back(f->d);
                dist = passage_np::median(dd);
                speed = nan_value;
            }
            bool near_other = false;
            for (const EpochFace &g : fs)
                if (std::abs(dist - g.d) < rule.match_m)
                    near_other = true;
            if (near_other)
                continue;
            EpochFace g;
            g.d = dist;
            g.speed = speed;
            g.obs = static_cast<int>(tr.size());
            g.far = far;
            g.has_outline = true;
            for (const SliceFace *f : tr)
            {
                g.n += f->n;
                g.hit.insert(g.hit.end(), f->hit.begin(), f->hit.end());
                g.through.insert(g.through.end(), f->through.begin(), f->through.end());
                g.stop += f->stop;
                g.beyond += f->beyond;
            }
            g.across = tr[0]->across;
            g.vertical = tr[0]->vertical;
            g.cover = tr[0]->cover;
            for (const SliceFace *f : tr)
            {
                g.across = std::max(g.across, f->across);
                g.vertical = std::max(g.vertical, f->vertical);
                g.cover = std::max(g.cover, f->cover);
            }
            g.side = static_cast<int>(-passage_np::sign(dist));
            fs.push_back(std::move(g));
        }
        if (!fs.empty())
        {
            std::stable_sort(fs.begin(), fs.end(), [](const EpochFace &a, const EpochFace &b) { return a.d < b.d; });
            out.push_back(PassageEpoch{mid, std::move(fs)});
        }
    }
    return out;
}

std::vector<FaceMatch> passage_match(const std::vector<double> &da, const std::vector<double> &db, double shift, double tol)
{
    struct Pair
    {
        double r;
        int i, j;
    };
    std::vector<Pair> pairs;
    for (int i = 0; i < static_cast<int>(da.size()); i++)
        for (int j = 0; j < static_cast<int>(db.size()); j++)
            pairs.push_back({std::abs(da[i] - shift - db[j]), i, j});
    std::stable_sort(pairs.begin(), pairs.end(), [](const Pair &a, const Pair &b) { return a.r < b.r; });
    std::vector<bool> used_a(da.size(), false), used_b(db.size(), false);
    std::vector<FaceMatch> out;
    for (const Pair &p : pairs)
    {
        if (p.r > tol)
            break;
        if (used_a[p.i] || used_b[p.j])
            continue;
        used_a[p.i] = used_b[p.j] = true;
        out.push_back({p.i, p.j, da[p.i] - shift - db[p.j]});
    }
    return out;
}

std::optional<EpochTie> passage_tie(const PassageEpoch &a, const PassageEpoch &b, const PassageRule &rule, std::optional<int> min_faces,
                                    std::optional<double> reach)
{
    const int mf = min_faces ? *min_faces : rule.min_faces;
    std::vector<double> da, db;
    for (const EpochFace &f : a.faces)
        da.push_back(f.d);
    for (const EpochFace &f : b.faces)
        db.push_back(f.d);
    const double r = reach ? *reach : rule.walker_mps * std::abs(b.t - a.t) + 0.5;
    struct Scored
    {
        int n;
        double rms, shift;
        std::vector<FaceMatch> m;
    };
    std::vector<Scored> scored;
    for (const double s0 : rounded_differences(da, db, &r))
    {
        std::vector<FaceMatch> m = passage_match(da, db, s0, rule.match_m);
        if (m.empty())
            continue;
        const double s2 = s0 + residual_mean(m);
        m = passage_match(da, db, s2, rule.match_m);
        if (!m.empty())
            scored.push_back({static_cast<int>(m.size()), residual_rms(m), s2, m});
    }
    if (scored.empty())
        return std::nullopt;
    std::stable_sort(scored.begin(), scored.end(), [](const Scored &x, const Scored &y) { return x.n > y.n || (x.n == y.n && x.rms < y.rms); });
    const Scored &best = scored[0];
    const Scored *runner = nullptr;
    for (std::size_t k = 1; k < scored.size(); k++)
        if (std::abs(scored[k].shift - best.shift) > rule.apart_m)
        {
            runner = &scored[k];
            break;
        }
    EpochTie t;
    t.ta = a.t;
    t.tb = b.t;
    t.shift = best.shift;
    t.faces = best.n;
    t.rms = best.rms;
    if (runner)
        t.runner_shift = runner->shift;
    t.runner_faces = runner ? runner->n : 0;
    t.accepted = best.n >= mf && (!runner || runner->n < best.n);
    for (const FaceMatch &x : best.m)
        t.pairs.emplace_back(x.i, x.j);
    return t;
}

bool passage_continuous(const PassageEpoch &a, const PassageEpoch &b, const std::optional<EpochTie> &t, const PassageRule &rule)
{
    if (!t || !t->accepted)
        return false;
    for (const auto &[i, j] : t->pairs)
        if (!passage_same_face_possible(a.faces[i], b.faces[j], rule))
            return false;
    if (t->faces >= 2)
        return true;
    const auto [i, j] = t->pairs[0];
    const EpochFace &fa = a.faces[i], &fb = b.faces[j];
    if (fa.far && fb.far)
        return true;
    if (!(std::isfinite(fa.speed) && std::isfinite(fb.speed)))
        return false;
    return std::abs(t->shift - 0.5 * (fa.speed + fb.speed) * (b.t - a.t)) <= 0.15;
}

void passage_face_flags(std::vector<MapFace> &faces, const PassageRule &rule)
{
    for (MapFace &f : faces)
        f.side = static_cast<int>(passage_np::sign(passage_np::mean(f.seen) - f.p));
    for (MapFace &f : faces)
    {
        bool further = false;
        for (const MapFace &h : faces)
            if (h.side == f.side && -f.side * (h.p - f.p) > rule.apart_m)
                further = true;
        const int total = f.stop + f.beyond;
        f.end = f.far && !further && f.stop >= rule.min_stop && f.beyond <= rule.end_beyond_share * total;
        f.closes = passage_closes(f, rule) || f.end;
    }
}

std::vector<PassageView> passage_views(const std::vector<PassageEpoch> &epochs, const PassageSection &section, const PassageRule &rule)
{
    std::vector<PassageView> groups;
    for (const PassageEpoch &e : epochs)
    {
        PassageView *g = groups.empty() ? nullptr : &groups.back();
        std::optional<EpochTie> t;
        if (g && e.t - g->epochs.back().t <= rule.group_gap_s)
            t = passage_tie(g->epochs.back(), e, rule, 1);
        if (g && passage_continuous(g->epochs.back(), e, t, rule))
        {
            g->epochs.push_back(e);
            g->offsets.push_back(g->offsets.back() + t->shift);
        }
        else
        {
            PassageView v;
            v.epochs.push_back(e);
            v.offsets.push_back(0.0);
            groups.push_back(std::move(v));
        }
    }
    for (PassageView &g : groups)
    {
        struct Raw
        {
            double pos, off;
            const EpochFace *f;
        };
        std::vector<Raw> raw;
        for (std::size_t k = 0; k < g.epochs.size(); k++)
            for (const EpochFace &f : g.epochs[k].faces)
                raw.push_back({g.offsets[k] + f.d, g.offsets[k], &f});
        std::stable_sort(raw.begin(), raw.end(), [](const Raw &a, const Raw &b) { return a.pos < b.pos; });
        struct Cluster
        {
            std::vector<double> ps, seen;
            std::vector<const EpochFace *> fs;
        };
        std::vector<Cluster> clusters;
        for (const Raw &r : raw)
        {
            if (!clusters.empty() && r.pos - clusters.back().ps.back() <= rule.match_m)
            {
                clusters.back().ps.push_back(r.pos);
                clusters.back().seen.push_back(r.off);
                clusters.back().fs.push_back(r.f);
            }
            else
                clusters.push_back(Cluster{{r.pos}, {r.off}, {r.f}});
        }
        const std::size_t need = g.epochs.size() >= 3 ? 2 : 1;
        g.faces.clear();
        for (const Cluster &c : clusters)
        {
            if (c.ps.size() < need)
                continue;
            MapFace f;
            f.p = passage_np::median(c.ps);
            f.seen = c.seen;
            f.n = static_cast<int>(c.ps.size());
            double across = c.fs[0]->across, vertical = c.fs[0]->vertical, cover = c.fs[0]->cover;
            bool far = false;
            for (const EpochFace *x : c.fs)
            {
                across = std::max(across, x->across);
                vertical = std::max(vertical, x->vertical);
                cover = std::max(cover, x->cover);
                f.stop += x->stop;
                f.beyond += x->beyond;
                far = far || x->far;
            }
            f.blocking = across >= rule.blocking * section.width && vertical >= rule.blocking * section.height;
            f.cover = cover;
            f.far = far;
            outlines_of(c.fs, f.has_outline, f.hit, f.through, 600);
            g.faces.push_back(std::move(f));
        }
        // a face hides what is behind it only if nothing was seen beyond it from here
        for (MapFace &f : g.faces)
        {
            const double most = *std::max_element(f.seen.begin(), f.seen.end());
            const bool ahead = f.p > most;
            bool beyond = false;
            for (const MapFace &h : g.faces)
                if (ahead ? h.p > f.p + rule.apart_m : h.p < f.p - rule.apart_m)
                    beyond = true;
            f.blocking = f.blocking && !beyond;
        }
        passage_face_flags(g.faces, rule);
        g.t0 = g.epochs.front().t;
        g.t1 = g.epochs.back().t;
    }
    std::vector<PassageView> out;
    for (PassageView &g : groups)
        if (!g.faces.empty())
            out.push_back(std::move(g));
    return out;
}

std::pair<std::optional<double>, int> passage_sight_share(const MapFace &f, const MapFace &g, double df, double dg, const PassageRule &rule)
{
    if (!f.has_outline || !g.has_outline || f.hit.empty() || g.hit.empty() || dg <= 0)
        return {std::nullopt, 0};
    const std::vector<std::int64_t> &filled = filled_cells(f, rule);
    const double scale = df / dg;
    int inside = 0;
    for (const Eigen::Vector2f &v : g.hit)
    {
        const double q0 = static_cast<double>(v.x()) * scale, q1 = static_cast<double>(v.y()) * scale;
        const std::int64_t k = static_cast<std::int64_t>(std::floor(q0 / rule.sight_cell_m)) * 100003 + static_cast<std::int64_t>(std::floor(q1 / rule.sight_cell_m));
        if (std::binary_search(filled.begin(), filled.end(), k))
            inside++;
    }
    return {static_cast<double>(inside) / static_cast<double>(g.hit.size()), static_cast<int>(g.hit.size())};
}

std::string passage_reason_text(const ShiftWhy &w)
{
    if (!w.hider)
        return fmt("%s (%+.2f / %+.2f m)", w.kind.c_str(), w.a, w.b);
    const std::string share = w.share ? fmt(", share %.2f of %d samples", *w.share, w.samples) : std::string();
    return fmt("a face at %+.2f m (map side %c) %s the face at %+.2f m seen from %+.2f m%s", w.hider_at, w.hider_of, w.kind.c_str(), w.hidden,
               w.sensor, share.c_str());
}

ShiftScoreResult passage_score_shift(const std::vector<MapFace> &A, const std::vector<MapFace> &B, double shift, const PassageRule &rule,
                                     std::vector<ShiftWhy> *why)
{
    std::vector<double> pa, pb;
    for (const MapFace &f : A)
        pa.push_back(f.p);
    for (const MapFace &f : B)
        pb.push_back(f.p + shift);
    ShiftScoreResult r;
    r.m = passage_match(pa, pb, 0.0, rule.match_m);
    for (const FaceMatch &x : r.m)
        if (!passage_same_face_possible(A[x.i], B[x.j], rule))
        {
            r.bad++;
            if (why)
            {
                ShiftWhy w;
                w.kind = "one face stops the rays the other lets through";
                w.a = pa[x.i];
                w.b = pb[x.j];
                why->push_back(w);
            }
        }
    for (int pass = 0; pass < 2; pass++)
    {
        const std::vector<MapFace> &X = pass == 0 ? A : B;
        const std::vector<double> &px = pass == 0 ? pa : pb;
        const std::vector<MapFace> &Y = pass == 0 ? B : A;
        const std::vector<double> &py = pass == 0 ? pb : pa;
        const double off = pass == 0 ? shift : 0.0;
        const char name = pass == 0 ? 'a' : 'b';
        for (std::size_t i = 0; i < X.size(); i++)
        {
            const MapFace &f = X[i];
            if (!(f.blocking || f.closes))
                continue;
            std::optional<ShiftWhy> hidden;
            for (std::size_t j = 0; j < Y.size() && !hidden; j++)
            {
                const MapFace &g = Y[j];
                for (const double sensor : g.seen)
                {
                    const double s = sensor + off;
                    const double lo = std::min(s, py[j]), hi = std::max(s, py[j]);
                    if (lo + rule.apart_m < px[i] && px[i] < hi - rule.apart_m)
                    {
                        const auto [share, samples] = passage_sight_share(f, g, std::abs(px[i] - s), std::abs(py[j] - s), rule);
                        if (!share || *share >= rule.sight_share)
                        {
                            ShiftWhy w;
                            w.hider = true;
                            w.kind = share ? "hides" : "hides (no outline: by place)";
                            w.hider_at = px[i];
                            w.hider_of = name;
                            w.hidden = py[j];
                            w.sensor = s;
                            w.share = share;
                            w.samples = samples;
                            hidden = w;
                            break;
                        }
                    }
                }
            }
            if (hidden)
            {
                r.bad++;
                if (why)
                    why->push_back(*hidden);
            }
        }
    }
    r.matches = static_cast<int>(r.m.size());
    r.rms = r.m.empty() ? 0.0 : residual_rms(r.m);
    return r;
}

std::vector<double> passage_agreeing_spans(const std::vector<double> &pa, const std::vector<double> &pb, double tol, int min_faces)
{
    std::vector<double> out;
    if (static_cast<int>(pa.size()) < min_faces || static_cast<int>(pb.size()) < min_faces)
        return out;
    std::vector<double> c;
    for (const double x : pa)
        for (const double y : pb)
            c.push_back(x - y);
    std::sort(c.begin(), c.end());
    std::vector<double> cuts;
    for (const double v : c)
        cuts.push_back(v - tol);
    for (const double v : c)
        cuts.push_back(v + tol);
    for (std::size_t i = 0; i < c.size(); i++)
    {
        const std::size_t k = passage_np::searchsorted_left(c, c[i] + 2 * tol);
        for (std::size_t j = i + 1; j < k; j++)
            cuts.push_back((c[i] + c[j]) / 2);
    }
    std::sort(cuts.begin(), cuts.end());
    cuts.erase(std::unique(cuts.begin(), cuts.end()), cuts.end());
    struct Run
    {
        std::set<std::pair<int, int>> pairs;
        double first, last;
    };
    std::optional<Run> run;
    const auto consecutive = [&](double x0, double x1)
    { return static_cast<long long>(passage_np::searchsorted_left(cuts, x1)) - static_cast<long long>(passage_np::searchsorted_left(cuts, x0)) <= 1; };
    for (std::size_t q = 0; q + 1 < cuts.size(); q++)
    {
        const double x = (cuts[q] + cuts[q + 1]) / 2;
        const long long active = static_cast<long long>(passage_np::searchsorted_right(c, x + tol)) - static_cast<long long>(passage_np::searchsorted_left(c, x - tol));
        if (active < min_faces)
            continue;
        const std::vector<FaceMatch> m = passage_match(pa, pb, x, tol);
        std::optional<std::set<std::pair<int, int>>> pairs;
        if (static_cast<int>(m.size()) >= min_faces)
        {
            pairs.emplace();
            for (const FaceMatch &f : m)
                pairs->emplace(f.i, f.j);
        }
        if (run && (!pairs || *pairs != run->pairs || !consecutive(run->last, x)))
        {
            out.push_back((run->first + run->last) / 2);
            run.reset();
        }
        if (pairs)
            run = Run{*pairs, run ? run->first : x, x};
    }
    if (run)
        out.push_back((run->first + run->last) / 2);
    return out;
}

std::vector<ScoredShift> passage_scored_shifts(const std::vector<MapFace> &A, const std::vector<MapFace> &B, const PassageRule &rule, bool why)
{
    std::vector<double> pa, pb;
    for (const MapFace &f : A)
        pa.push_back(f.p);
    for (const MapFace &f : B)
        pb.push_back(f.p);
    // shift_tries: every pair's distance (centred), then the middle of every stretch on which min_faces faces agree
    std::vector<std::pair<double, bool>> tries;
    for (const double s0 : rounded_differences(pa, pb))
        tries.emplace_back(s0, true);
    for (const double s : passage_agreeing_spans(pa, pb, rule.match_m, rule.min_faces))
        tries.emplace_back(s, false);
    std::vector<ScoredShift> out;
    for (const auto &[s0, centre] : tries)
    {
        const ShiftScoreResult r0 = passage_score_shift(A, B, s0, rule);
        if (r0.matches == 0)
            continue;
        double s2 = s0 + residual_mean(r0.m);
        std::vector<ShiftWhy> w;
        ShiftScoreResult r = passage_score_shift(A, B, s2, rule, why ? &w : nullptr);
        if (!centre && r.matches < r0.matches)
        {
            w.clear();
            s2 = s0;
            r = passage_score_shift(A, B, s0, rule, why ? &w : nullptr);
        }
        if (r.matches)
        {
            ScoredShift x;
            x.shift = s2;
            x.matches = r.matches;
            x.bad = r.bad;
            x.score = r.matches - r.bad;
            x.rms = r.rms;
            x.why = std::move(w);
            x.has_why = why;
            out.push_back(std::move(x));
        }
    }
    return out;
}

std::pair<std::optional<ScoredShift>, std::optional<ScoredShift>> passage_best_shift(const std::vector<MapFace> &A, const std::vector<MapFace> &B,
                                                                                     const PassageRule &rule, const PassageShiftPossible *possible)
{
    std::vector<ScoredShift> scored;
    for (ScoredShift &x : passage_scored_shifts(A, B, rule))
        if (x.bad == 0 && (!possible || (*possible)(x.shift)))
            scored.push_back(std::move(x));
    if (scored.empty())
        return {std::nullopt, std::nullopt};
    std::stable_sort(scored.begin(), scored.end(), [](const ScoredShift &a, const ScoredShift &b) { return a.score > b.score || (a.score == b.score && a.rms < b.rms); });
    std::optional<ScoredShift> runner;
    for (std::size_t k = 1; k < scored.size(); k++)
        if (std::abs(scored[k].shift - scored[0].shift) > rule.apart_m)
        {
            runner = scored[k];
            break;
        }
    return {scored[0], runner};
}

std::vector<ScoredShift> passage_single_wall_shifts(const std::vector<MapFace> &A, const std::vector<MapFace> &B, const PassageRule &rule,
                                                    const PassageShiftPossible *possible)
{
    std::vector<ScoredShift> out;
    for (const MapFace &fa : A)
        for (const MapFace &fb : B)
        {
            if (!(fa.closes && fb.closes) || fa.side != fb.side)
                continue;
            const double shift = fa.p - fb.p;
            if (possible && !(*possible)(shift))
                continue;
            const ShiftScoreResult r = passage_score_shift(A, B, shift, rule);
            bool apart = true;
            for (const ScoredShift &o : out)
                if (!(std::abs(shift - o.shift) > rule.apart_m))
                    apart = false;
            if (r.bad == 0 && apart)
            {
                ScoredShift x;
                x.shift = shift;
                x.matches = r.matches;
                x.bad = r.bad;
                x.rms = r.rms;
                x.score = r.matches;
                out.push_back(x);
            }
        }
    return out;
}

PassageShiftPossible passage_reach_test(const std::vector<PassageView> &views, const std::vector<int> &comp, const std::vector<double> &origin,
                                        int a, int b, const PassageRule &rule)
{
    return [&views, comp, origin, a, b, &rule](double shift)
    {
        for (std::size_t ga = 0; ga < views.size(); ga++)
            for (std::size_t gb = 0; gb < views.size(); gb++)
                if (comp[ga] == a && comp[gb] == b)
                {
                    const double dx = origin[gb] + shift - origin[ga];
                    const double dt = std::abs(views[gb].t0 - views[ga].t0);
                    if (std::abs(dx) > rule.walker_mps * dt + 0.5)
                        return false;
                }
        return true;
    };
}

namespace
{
    std::vector<PassageContradicted> contradicted_joins(const std::vector<PassageView> &views, const PassageMaps &maps, const PassageRule &rule)
    {
        std::vector<PassageContradicted> out;
        std::vector<int> ids;
        for (const auto &[k, f] : maps.faces)
            ids.push_back(k);
        for (std::size_t x = 0; x < ids.size(); x++)
            for (std::size_t y = x + 1; y < ids.size(); y++)
            {
                const int a = ids[x], b = ids[y];
                const PassageShiftPossible possible = passage_reach_test(views, maps.comp, maps.origin, a, b, rule);
                std::optional<PassageContradicted> best;
                for (ScoredShift &q : passage_scored_shifts(maps.faces.at(a), maps.faces.at(b), rule, true))
                    if (q.matches >= rule.min_faces && q.bad > 0 && possible(q.shift) &&
                        (!best || q.matches > best->matches || (q.matches == best->matches && -q.rms > -best->rms)))
                        best = PassageContradicted{a, b, q.shift, q.matches, q.rms, q.bad, q.why};
                if (best)
                    out.push_back(*best);
            }
        return out;
    }
} // namespace

PassageMaps passage_build_map(const std::vector<PassageView> &views, const PassageRule &rule, const PassagePredict *predict)
{
    PassageMaps M;
    const int n = static_cast<int>(views.size());
    M.comp.resize(views.size());
    std::iota(M.comp.begin(), M.comp.end(), 0);
    M.origin.assign(views.size(), 0.0);
    for (int k = 0; k < n; k++)
        M.faces[k] = views[k].faces;
    struct Candidate
    {
        double lead;
        int matches;
        double neg_rms;
        int a, b;
        ScoredShift best;
        std::optional<ScoredShift> runner;
    };
    while (true)
    {
        std::vector<Candidate> cands;
        std::vector<PassageRefused> refused;
        std::vector<int> ids;
        for (const auto &[k, f] : M.faces)
            ids.push_back(k);
        for (std::size_t x = 0; x < ids.size(); x++)
            for (std::size_t y = x + 1; y < ids.size(); y++)
            {
                const int a = ids[x], b = ids[y];
                const PassageShiftPossible possible = passage_reach_test(views, M.comp, M.origin, a, b, rule);
                auto [best, runner] = passage_best_shift(M.faces[a], M.faces[b], rule, &possible);
                if (!best)
                    continue;
                const double lead = best->score - (runner ? runner->score : 0);
                if (best->matches >= rule.min_faces && best->bad == 0 && (!runner || runner->matches < rule.min_faces))
                    cands.push_back({lead, best->matches, -best->rms, a, b, *best, runner});
                else if (best->matches >= rule.min_faces)
                    refused.push_back({a, b, *best, runner});
                else
                {
                    const std::vector<ScoredShift> single = passage_single_wall_shifts(M.faces[a], M.faces[b], rule, &possible);
                    if (single.size() == 1)
                    {
                        ScoredShift s = single[0];
                        s.single = true;
                        cands.push_back({0.5, 1, -single[0].rms, a, b, s, std::nullopt});
                    }
                    else if (single.size() > 1)
                        refused.push_back({a, b, single[0], single[1]});
                }
            }
        M.refused = refused;
        std::stable_sort(cands.begin(), cands.end(), [](const Candidate &x, const Candidate &y)
                         { return std::make_tuple(-x.lead, -x.matches, -x.neg_rms) < std::make_tuple(-y.lead, -y.matches, -y.neg_rms); });
        std::optional<std::pair<Candidate, std::optional<std::pair<double, double>>>> chosen;
        for (const Candidate &cand : cands)
        {
            const std::vector<int> va = views_of(M.comp, cand.a), vb = views_of(M.comp, cand.b);
            bool barred = false;
            for (const PassageVeto &v : M.vetoed)
                if (v.views_a == va && v.views_b == vb)
                    barred = true;
            if (barred)
                continue;
            std::optional<std::pair<double, double>> place;
            if (predict)
            {
                place = (*predict)(M.comp, M.origin, M.joins, cand.a, cand.b);
                if (std::abs(cand.best.shift - place->first) > rule.place_veto_sigma * place->second)
                {
                    M.vetoed.push_back(PassageVeto{cand.a, cand.b, va, vb, cand.best.shift, cand.matches, cand.best.rms, cand.best.single, place->first,
                                                   place->second});
                    continue;
                }
            }
            chosen.emplace(cand, place);
            break;
        }
        if (!chosen)
            break;
        const Candidate &c = chosen->first;
        PassageJoin j;
        j.a = c.a;
        j.b = c.b;
        j.shift = c.best.shift;
        j.matches = c.matches;
        j.rms = c.best.rms;
        j.runner = c.runner;
        j.single = c.best.single;
        if (chosen->second)
        {
            j.has_place = true;
            j.predicted = chosen->second->first;
            j.sigma = chosen->second->second;
        }
        M.joins.push_back(j);
        const double shift = c.best.shift;
        for (int k = 0; k < n; k++)
            if (M.comp[k] == c.b)
            {
                M.comp[k] = c.a;
                M.origin[k] += shift;
            }
        std::vector<MapFace> merged = M.faces[c.a];
        std::vector<MapFace> from_b = std::move(M.faces[c.b]);
        M.faces.erase(c.b);
        for (const MapFace &f : from_b)
        {
            MapFace g = f;
            g.p = f.p + shift;
            for (double &q : g.seen)
                q = q + shift;
            MapFace *h = nullptr;
            for (MapFace &x : merged)
                if (std::abs(x.p - g.p) <= rule.match_m)
                {
                    h = &x;
                    break;
                }
            if (h)
            {
                h->p = (h->p * h->n + g.p * g.n) / (h->n + g.n);
                h->n += g.n;
                h->seen.insert(h->seen.end(), g.seen.begin(), g.seen.end());
                h->blocking = h->blocking || g.blocking;
                h->stop += g.stop;
                h->beyond += g.beyond;
                h->cover = std::max(h->cover, g.cover);
                h->far = h->far || g.far;
                h->filled.reset();
                if (h->has_outline && g.has_outline)
                {
                    const std::vector<const MapFace *> both{h, &g};
                    PassageOutline hit, through;
                    bool has = false;
                    outlines_of(both, has, hit, through, 600);
                    h->hit = std::move(hit);
                    h->through = std::move(through);
                }
                else
                {
                    h->has_outline = false;
                    h->hit.clear();
                    h->through.clear();
                }
            }
            else
                merged.push_back(std::move(g));
        }
        passage_face_flags(merged, rule);
        M.faces[c.a] = std::move(merged);
    }
    M.contradicted = contradicted_joins(views, M, rule);
    return M;
}

std::vector<PassageCandidate> passage_candidate_report(const std::vector<PassageView> &views, const PassageMaps &maps, const PassageRule &rule,
                                                       const PassagePredict *predict)
{
    std::map<std::pair<int, int>, std::string> pairs;
    for (const PassageRefused &r : maps.refused)
        pairs.emplace(std::make_pair(r.a, r.b), "ambiguous");
    for (const PassageVeto &v : maps.vetoed)
        if (maps.faces.count(v.a) && maps.faces.count(v.b) && views_of(maps.comp, v.a) == v.views_a && views_of(maps.comp, v.b) == v.views_b)
            pairs.emplace(std::make_pair(v.a, v.b), "vetoed by the place");
    std::vector<PassageCandidate> out;
    for (const auto &[ab, why] : pairs)
    {
        const auto [a, b] = ab;
        const PassageShiftPossible possible = passage_reach_test(views, maps.comp, maps.origin, a, b, rule);
        std::vector<ScoredShift> qs;
        for (ScoredShift &q : passage_scored_shifts(maps.faces.at(a), maps.faces.at(b), rule, true))
            if (q.matches >= rule.min_faces && possible(q.shift))
                qs.push_back(std::move(q));
        std::stable_sort(qs.begin(), qs.end(), [](const ScoredShift &x, const ScoredShift &y)
                         { return std::make_tuple(x.bad, -x.matches, x.rms) < std::make_tuple(y.bad, -y.matches, y.rms); });
        std::vector<ScoredShift> shifts;
        const auto apart = [&](double s)
        {
            for (const ScoredShift &o : shifts)
                if (!(std::abs(s - o.shift) > rule.apart_m))
                    return false;
            return true;
        };
        for (ScoredShift &q : qs)
            if (apart(q.shift))
            {
                q.single = false;
                shifts.push_back(q);
            }
        for (const ScoredShift &q : passage_single_wall_shifts(maps.faces.at(a), maps.faces.at(b), rule, &possible))
            if (apart(q.shift))
            {
                ScoredShift x;
                const ShiftScoreResult r = passage_score_shift(maps.faces.at(a), maps.faces.at(b), q.shift, rule, &x.why);
                x.shift = q.shift;
                x.matches = r.matches;
                x.rms = r.rms;
                x.bad = r.bad;
                x.single = true;
                x.has_why = true;
                shifts.push_back(std::move(x));
            }
        PassageCandidate c;
        c.a = a;
        c.b = b;
        c.why = why;
        if (predict)
        {
            const auto [pred, sigma] = (*predict)(maps.comp, maps.origin, maps.joins, a, b);
            c.has_place = true;
            c.predicted = pred;
            c.sigma = sigma;
        }
        std::stable_sort(shifts.begin(), shifts.end(), [](const ScoredShift &x, const ScoredShift &y) { return x.shift < y.shift; });
        c.shifts = std::move(shifts);
        out.push_back(std::move(c));
    }
    return out;
}

// ---- D5 -------------------------------------------------------------------------------------------------------------------

std::vector<StationTie> passage_station_ties(const std::vector<PassageView> &views, const std::vector<int> &comp, const std::vector<double> &origin,
                                             const std::vector<PassageJoin> &joins, const PassageRule &rule)
{
    double rms = 0.0;
    bool any = false;
    for (const PassageJoin &j : joins)
    {
        rms = any ? std::max(rms, j.rms) : j.rms;
        any = true;
    }
    std::set<int> comps(comp.begin(), comp.end());
    std::vector<StationTie> out;
    for (const int c : comps)
    {
        std::vector<std::tuple<double, double, int>> ep;
        for (int k = 0; k < static_cast<int>(views.size()); k++)
            if (comp[k] == c)
                for (std::size_t e = 0; e < views[k].epochs.size(); e++)
                    ep.emplace_back(views[k].epochs[e].t, origin[k] + views[k].offsets[e], k);
        std::sort(ep.begin(), ep.end());
        for (std::size_t i = 0; i + 1 < ep.size(); i++)
        {
            const auto [ta, xa, ka] = ep[i];
            const auto [tb, xb, kb] = ep[i + 1];
            out.push_back({ta, tb, xb - xa, ka == kb ? rule.group_sigma_m : std::max(rule.tie_sigma_m, rms)});
        }
    }
    return out;
}

const char *passage_step_name(PassageStep kind)
{
    switch (kind)
    {
    case PassageStep::rest:
        return "rest";
    case PassageStep::held:
        return "held";
    case PassageStep::standing:
        return "standing";
    default:
        return "walk";
    }
}

namespace
{
    // place_system: the placement's rows (columns with their values, duplicates added), weights and right-hand sides
    struct PlaceRow
    {
        std::vector<std::pair<int, double>> entries;
        double rhs, w;
    };

    std::vector<PlaceRow> place_system(const std::vector<double> &grid, const std::vector<PassageStep> &kind, const std::vector<double> &held_step,
                                       const std::vector<StationTie> &ties, double x0, const PassageRule &rule,
                                       const std::vector<PassageOpenSpan> &open_spans, std::vector<std::size_t> *tie_rows)
    {
        const int n = static_cast<int>(grid.size());
        std::vector<PlaceRow> rows;
        const auto add = [&](const std::vector<int> &cols, const std::vector<double> &vals, double b, double sigma)
        {
            PlaceRow r;
            for (std::size_t k = 0; k < cols.size(); k++)
            {
                bool found = false;
                for (auto &e : r.entries)
                    if (e.first == cols[k])
                    {
                        e.second += vals[k];
                        found = true;
                    }
                if (!found)
                    r.entries.emplace_back(cols[k], 0.0 + vals[k]);
            }
            r.rhs = b;
            r.w = 1.0 / sigma;
            rows.push_back(std::move(r));
        };
        add({0}, {1.0}, x0, 1e-3);
        const double dt = rule.grid_s;
        for (int k = 0; k + 1 < n; k++)
        {
            if (kind[k] == PassageStep::rest)
                add({k, k + 1}, {-1.0, 1.0}, 0.0, rule.rest_sigma_m);
            else if (kind[k] == PassageStep::held)
                add({k, k + 1}, {-1.0, 1.0}, held_step[k], rule.held_sigma_m);
            else if (kind[k] == PassageStep::standing)
                add({k, k + 1}, {-1.0, 1.0}, 0.0, rule.standing_sigma_m);
        }
        for (int k = 1; k + 1 < n; k++)
            if (kind[k - 1] == PassageStep::walk || kind[k] == PassageStep::walk)
                add({k - 1, k, k + 1}, {1.0, -2.0, 1.0}, 0.0, rule.walk_acc_mps2 * dt * dt);
        const auto at = [&](double t, std::vector<int> &cols, std::vector<double> &vals)
        {
            const double u = std::min(std::max((t - grid[0]) / dt, 0.0), n - 1.000001);
            const int k = static_cast<int>(u);
            cols.push_back(k);
            cols.push_back(k + 1);
            vals.push_back(1.0 - (u - k));
            vals.push_back(u - k);
        };
        for (const StationTie &t : ties)
        {
            std::vector<int> ca, cb;
            std::vector<double> va, vb;
            at(t.ta, ca, va);
            at(t.tb, cb, vb);
            if (tie_rows)
                tie_rows->push_back(rows.size());
            std::vector<int> cols = ca;
            cols.insert(cols.end(), cb.begin(), cb.end());
            std::vector<double> vals{-va[0], -va[1], vb[0], vb[1]};
            add(cols, vals, t.shift, t.sigma);
        }
        for (const PassageOpenSpan &s : open_spans)
            add({s.k0, s.k1}, {-1.0, 1.0}, s.travel, s.sigma);
        return rows;
    }

    // the normal matrix and right-hand side of the weighted rows
    void normal_equations(const std::vector<PlaceRow> &rows, int n, Eigen::MatrixXd &N, Eigen::VectorXd &b)
    {
        N = Eigen::MatrixXd::Zero(n, n);
        b = Eigen::VectorXd::Zero(n);
        for (const PlaceRow &r : rows)
            for (const auto &[c1, v1] : r.entries)
            {
                const double a1 = v1 * r.w;
                b(c1) += a1 * (r.rhs * r.w);
                for (const auto &[c2, v2] : r.entries)
                    N(c1, c2) += a1 * (v2 * r.w);
            }
    }

    // a solver of the symmetric positive definite normal matrix (LU where Cholesky fails)
    struct PlaceSolver
    {
        Eigen::LLT<Eigen::MatrixXd> llt;
        Eigen::PartialPivLU<Eigen::MatrixXd> lu;
        bool use_lu = false;
        explicit PlaceSolver(const Eigen::MatrixXd &N) : llt(N)
        {
            if (llt.info() != Eigen::Success)
            {
                use_lu = true;
                lu.compute(N);
            }
        }
        Eigen::VectorXd solve(const Eigen::VectorXd &b) const { return use_lu ? Eigen::VectorXd(lu.solve(b)) : Eigen::VectorXd(llt.solve(b)); }
        Eigen::VectorXd inverse_diagonal(int n) const
        {
            Eigen::VectorXd d(n);
            if (use_lu)
            {
                const Eigen::MatrixXd inv = lu.inverse();
                for (int i = 0; i < n; i++)
                    d(i) = inv(i, i);
                return d;
            }
            const Eigen::MatrixXd Linv = llt.matrixL().solve(Eigen::MatrixXd::Identity(n, n));
            for (int i = 0; i < n; i++)
                d(i) = Linv.col(i).squaredNorm();
            return d;
        }
    };
} // namespace

PassagePlacement passage_place(const std::vector<double> &grid, const std::vector<PassageStep> &kind, const std::vector<double> &held_step,
                               const std::vector<StationTie> &ties, double x0, const PassageRule &rule, const std::vector<PassageOpenSpan> &open_spans)
{
    const int n = static_cast<int>(grid.size());
    std::vector<std::size_t> tie_rows;
    const std::vector<PlaceRow> rows = place_system(grid, kind, held_step, ties, x0, rule, open_spans, &tie_rows);
    Eigen::MatrixXd N;
    Eigen::VectorXd b;
    normal_equations(rows, n, N, b);
    const PlaceSolver solver(N);
    const Eigen::VectorXd x = solver.solve(b);
    const Eigen::VectorXd diag = solver.inverse_diagonal(n);
    PassagePlacement out;
    out.x.assign(x.data(), x.data() + n);
    out.sigma.resize(static_cast<std::size_t>(n));
    for (int i = 0; i < n; i++)
        out.sigma[i] = std::sqrt(std::max(diag(i), 0.0));
    for (const std::size_t r : tie_rows)
    {
        double s = 0.0;
        for (const auto &[c, v] : rows[r].entries)
            s += v * x(c);
        out.residuals.push_back(s - rows[r].rhs);
    }
    return out;
}

PassagePredict passage_place_predictor(const std::vector<PassageView> &views, const std::vector<double> &grid, const std::vector<PassageStep> &kind,
                                       const std::vector<double> &held_step, double x0, const PassageRule &rule)
{
    return [&views, &grid, &kind, &held_step, x0, &rule](const std::vector<int> &comp, const std::vector<double> &origin, const std::vector<PassageJoin> &joins,
                                                         int a, int b) -> std::pair<double, double>
    {
        const int n = static_cast<int>(grid.size());
        const double dt = rule.grid_s;
        const std::vector<PlaceRow> rows = place_system(grid, kind, held_step, passage_station_ties(views, comp, origin, joins, rule), x0, rule, {}, nullptr);
        Eigen::MatrixXd N;
        Eigen::VectorXd rhs;
        normal_equations(rows, n, N, rhs);
        const PlaceSolver solver(N);
        const Eigen::VectorXd x = solver.solve(rhs);
        const auto weights = [&](int c, Eigen::VectorXd &w, double &constant)
        {
            w = Eigen::VectorXd::Zero(n);
            constant = 0.0;
            const std::vector<int> vs = views_of(comp, c);
            for (const int k : vs)
            {
                const PassageView &g = views[k];
                for (std::size_t e = 0; e < g.epochs.size(); e++)
                {
                    const double u = std::min(std::max((g.epochs[e].t - grid[0]) / dt, 0.0), n - 1.000001);
                    const int i = static_cast<int>(u);
                    const double share = 1.0 / static_cast<double>(g.epochs.size()) / static_cast<double>(vs.size());
                    w(i) += (1.0 - (u - i)) * share;
                    w(i + 1) += (u - i) * share;
                    constant -= (origin[k] + g.offsets[e]) * share;
                }
            }
        };
        Eigen::VectorXd wa, wb;
        double ca = 0.0, cb = 0.0;
        weights(a, wa, ca);
        weights(b, wb, cb);
        const Eigen::VectorXd wd = wb - wa;
        const double pred = wd.dot(x) + cb - ca;
        const double var = wd.dot(solver.solve(wd));
        return {pred, std::sqrt(std::max(var, 0.0))};
    };
}

std::vector<std::pair<double, double>> passage_keep_unspanned(const std::vector<double> &grid, const std::vector<PassageStep> &kind, std::vector<double> &x,
                                                              const std::vector<double> &along, const std::vector<std::pair<double, double>> &spans)
{
    const std::size_t m = grid.size() - 1;
    std::vector<bool> spanned(m, false), free(m, false);
    for (const auto &[t0, t1] : spans)
        for (std::size_t k = 0; k < m; k++)
            if (grid[k] >= t0 - 1e-9 && grid[k + 1] <= t1 + 1e-9)
                spanned[k] = true;
    bool any = false;
    for (std::size_t k = 0; k < m; k++)
    {
        free[k] = !spanned[k] && kind[k] == PassageStep::walk;
        any = any || free[k];
    }
    if (!any)
        return {};
    std::vector<double> y(grid.size());
    double c = 0.0;
    y[0] = x[0] + c;
    for (std::size_t k = 1; k < grid.size(); k++)
    {
        c += spanned[k - 1] ? x[k] - x[k - 1] : along[k] - along[k - 1];
        y[k] = x[0] + c;
    }
    x = std::move(y);
    std::vector<std::pair<double, double>> out;
    std::size_t k = 0;
    while (k < m)
    {
        if (!free[k])
        {
            k++;
            continue;
        }
        std::size_t e = k;
        while (e < m && free[e])
            e++;
        out.emplace_back(grid[k], grid[e]);
        k = e;
    }
    return out;
}

std::vector<PassageBridged> passage_bridged_spans(const std::vector<PassageView> &views, const std::vector<int> &comp, const std::vector<double> &grid,
                                                  const std::vector<double> &sigma, const PassageRule &rule)
{
    std::map<int, int> sizes;
    for (int k = 0; k < static_cast<int>(views.size()); k++)
        sizes[comp[k]] += static_cast<int>(views[k].epochs.size());
    if (sizes.empty())
        return {};
    const int main = largest_of(sizes);
    std::vector<double> times;
    for (int k = 0; k < static_cast<int>(views.size()); k++)
        if (comp[k] == main)
            for (const PassageEpoch &e : views[k].epochs)
                times.push_back(e.t);
    std::sort(times.begin(), times.end());
    std::vector<PassageBridged> out;
    for (std::size_t i = 0; i + 1 < times.size(); i++)
    {
        const double t0 = times[i], t1 = times[i + 1];
        if (t1 - t0 <= rule.bridge_report_s)
            continue;
        std::optional<std::size_t> top;
        for (std::size_t k = 0; k < grid.size(); k++)
            if (grid[k] > t0 && grid[k] < t1 && std::isfinite(sigma[k]) && (!top || sigma[k] > sigma[*top]))
                top = k;
        PassageBridged b;
        b.t0 = t0;
        b.t1 = t1;
        b.sigma = top ? sigma[*top] : nan_value;
        b.t_sigma = top ? grid[*top] : nan_value;
        for (int j = 0; j < static_cast<int>(views.size()); j++)
            if (comp[j] != main && views[j].t1 > t0 && views[j].t0 < t1)
                b.unjoined.push_back(fmt("view %d (%.2f-%.2f s)", j, views[j].t0, views[j].t1));
        out.push_back(std::move(b));
    }
    return out;
}

// ---- the run --------------------------------------------------------------------------------------------------------------

PassageTrack passage_track(std::vector<double> t, std::vector<Eigen::Matrix3d> R, std::vector<Eigen::Vector3d> pos, std::vector<std::size_t> first,
                           std::vector<PassageWindowReading> readings)
{
    PassageTrack track;
    track.t = std::move(t);
    track.R = std::move(R);
    track.pos = std::move(pos);
    track.first = std::move(first);
    track.readings = std::move(readings);
    const std::size_t W = track.first.size() - 1;
    track.start.resize(W);
    track.end.resize(W);
    for (std::size_t w = 0; w < W; w++)
        track.start[w] = track.t[track.first[w]];
    for (std::size_t w = 0; w + 1 < W; w++)
        track.end[w] = track.start[w + 1];
    if (W > 0)
        track.end[W - 1] = track.t.back();
    return track;
}

PassageTrack passage_track_of(const std::vector<Window> &windows)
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
    if (t.empty())
        return {};
    return passage_track(std::move(t), std::move(R), std::move(pos), std::move(first), std::move(readings));
}

// ---- the standing reader (tools/gait.py detect) ---------------------------------------------------------------------------

namespace
{
    constexpr double gait_gravity_span_s = 1.0;
    constexpr double gait_spectrum_span_s = 4.0;
    constexpr double gait_motion_span_s = 2.0;
    constexpr double gait_step_band_low = 1.2, gait_step_band_high = 2.6;
    constexpr double gait_reference_low = 0.3, gait_reference_high = 6.0;
    constexpr double gait_walk_clear_min = 6.0, gait_stand_clear_max = 10.0;
    constexpr double gait_walk_rms_min = 0.040, gait_stand_rms_max = 0.035;
    constexpr int gait_pad = 1 << 17;
    constexpr double gait_step_s = 0.1; // standing_reader: detect(imu, 0.1)
} // namespace

PassageStandingReader::PassageStandingReader(const Imu &imu)
{
    const std::size_t n = imu.size();
    if (n < 2)
        return;
    // gait.load_imu: t = (timestamp - the first) * 1e-9 from the file's integer nanoseconds
    const long long ns0 = std::llround(imu[0].timestamps.first * 1e9);
    t_.resize(n);
    std::vector<Eigen::Vector3d> acc(n);
    for (std::size_t i = 0; i < n; i++)
    {
        t_[i] = static_cast<double>(std::llround(imu[i].timestamps.first * 1e9) - ns0) * 1e-9;
        acc[i] = imu[i].acc.cast<double>();
    }
    std::vector<double> steps(n - 1);
    for (std::size_t i = 0; i + 1 < n; i++)
        steps[i] = t_[i + 1] - t_[i];
    fs_ = 1.0 / passage_np::median(steps);
    // vertical_acceleration: the gravity direction from a moving mean (np.convolve 'same' with ones(k) / k), normalised
    const long long k = std::max(1LL, static_cast<long long>(gait_gravity_span_s * fs_));
    const long long left = k / 2;
    const double weight = 1.0 / static_cast<double>(k);
    vertical_.resize(n);
    for (std::size_t i = 0; i < n; i++)
    {
        Eigen::Vector3d g = Eigen::Vector3d::Zero();
        const long long m0 = std::max(0LL, static_cast<long long>(i) - left);
        const long long m1 = std::min(static_cast<long long>(n) - 1, static_cast<long long>(i) - left + k - 1);
        for (long long m = m0; m <= m1; m++)
            g += acc[static_cast<std::size_t>(m)] * weight;
        const double norm = passage_np::norm3(g);
        g = Eigen::Vector3d(g.x() / norm, g.y() / norm, g.z() / norm);
        vertical_[i] = dot3(acc[i], g) - 1.0;
    }
    ns_ = static_cast<std::size_t>(std::nearbyint(gait_spectrum_span_s * fs_));
    nm_ = static_cast<std::size_t>(std::nearbyint(gait_motion_span_s * fs_));
    const double lo = gait_spectrum_span_s / 2, hi = t_.back() - gait_spectrum_span_s / 2;
    for (const double c : passage_np::arange(lo, hi, gait_step_s))
    {
        const std::size_t i = passage_np::searchsorted_left(t_, c - gait_spectrum_span_s / 2);
        if (i + ns_ > n)
            break;
        times_.push_back(c);
    }
    state_.assign(times_.size(), -1);
}

bool PassageStandingReader::standing_of(std::size_t row)
{
    if (state_[row] >= 0)
        return state_[row] == 1;
    const double c = times_[row];
    const std::size_t i = passage_np::searchsorted_left(t_, c - gait_spectrum_span_s / 2);
    const std::size_t j = passage_np::searchsorted_left(t_, c - gait_motion_span_s / 2);
    // step_peak
    const std::vector<double> x(vertical_.begin() + static_cast<std::ptrdiff_t>(i), vertical_.begin() + static_cast<std::ptrdiff_t>(i + ns_));
    const double xm = passage_np::mean(x);
    const std::size_t M = x.size();
    std::vector<double> padded(static_cast<std::size_t>(gait_pad), 0.0);
    const double pi = 3.141592653589793;
    for (std::size_t q = 0; q < M; q++)
    {
        const double nq = (1.0 - static_cast<double>(M)) + 2.0 * static_cast<double>(q);
        const double w = M > 1 ? 0.5 + 0.5 * std::cos(pi * nq / (static_cast<double>(M) - 1.0)) : 1.0;
        padded[q] = (x[q] - xm) * w;
    }
    Eigen::FFT<double> fft;
    std::vector<std::complex<double>> spectrum;
    fft.fwd(spectrum, padded);
    const std::size_t half = static_cast<std::size_t>(gait_pad / 2);
    std::vector<double> p(half + 1), f(half + 1);
    const double val = 1.0 / (static_cast<double>(gait_pad) * (1.0 / fs_));
    for (std::size_t q = 0; q <= half; q++)
    {
        const double a = std::hypot(spectrum[q].real(), spectrum[q].imag());
        p[q] = a * a;
        f[q] = static_cast<double>(q) * val;
    }
    const auto in_band = [&](std::size_t q) { return f[q] >= gait_step_band_low && f[q] <= gait_step_band_high; };
    std::size_t best = 0;
    double best_value = 0.0;
    bool started = false;
    std::vector<double> ref;
    for (std::size_t q = 0; q <= half; q++)
    {
        const double v = in_band(q) ? p[q] : -1.0;
        if (!started || v > best_value)
        {
            best_value = v;
            best = q;
            started = true;
        }
        if (f[q] >= gait_reference_low && f[q] <= gait_reference_high)
            ref.push_back(p[q]);
    }
    const double ref_mean = passage_np::mean(ref);
    double clear = 0.0;
    if (best > 0 && best < half && in_band(best - 1) && in_band(best + 1) && p[best] >= p[best - 1] && p[best] >= p[best + 1])
        clear = ref_mean > 0 ? p[best] / ref_mean : 0.0;
    const std::size_t j1 = std::min(vertical_.size(), j + nm_);
    const std::vector<double> motion(vertical_.begin() + static_cast<std::ptrdiff_t>(j), vertical_.begin() + static_cast<std::ptrdiff_t>(j1));
    const double rms = passage_np::std_dev(motion);
    // classify: walking first, then standing
    const bool walking = clear >= gait_walk_clear_min && rms >= gait_walk_rms_min;
    const bool standing = !walking && rms < gait_stand_rms_max && clear < gait_stand_clear_max;
    state_[row] = standing ? 1 : 0;
    return standing;
}

bool PassageStandingReader::standing_at(double t)
{
    if (times_.empty())
        return false;
    const std::size_t k = std::min(passage_np::searchsorted_left(times_, t), times_.size() - 1);
    return standing_of(k);
}

// ---- run_stretch ----------------------------------------------------------------------------------------------------------

namespace
{
    struct GridKinds
    {
        std::vector<PassageStep> kind;
        std::vector<double> held_step, along;
    };

    GridKinds grid_kinds(const PassageTrack &track, const PassageStretch &s, const std::vector<double> &grid, const std::function<bool(double)> &standing_at,
                         const PassageRule &rule)
    {
        const Eigen::Vector3d d = s.direction;
        std::vector<double> along_nodes(track.pos.size());
        for (std::size_t k = 0; k < track.pos.size(); k++)
            along_nodes[k] = dot3(track.pos[k] - track.pos[0], d);
        GridKinds out;
        out.along.resize(grid.size());
        for (std::size_t k = 0; k < grid.size(); k++)
            out.along[k] = passage_np::interp(grid[k], track.t, along_nodes);
        const long long W = static_cast<long long>(track.start.size());
        for (std::size_t k = 0; k + 1 < grid.size(); k++)
        {
            const double mid = 0.5 * (grid[k] + grid[k + 1]);
            const long long w = std::min(std::max(static_cast<long long>(passage_np::searchsorted_right(track.start, mid)) - 1, 0LL), W - 1);
            const PassageWindowReading &r = track.readings[static_cast<std::size_t>(w)];
            const double ratio = std::isnan(r.ratio) ? 1.0 : r.ratio;
            const bool weak = r.present && !r.rest && ratio < rule.weak_ratio;
            const bool outside = w < s.first || w > s.last;
            PassageStep kind;
            if (r.rest)
                kind = PassageStep::rest;
            else if (!weak && r.present && outside)
                kind = PassageStep::held;
            else
                kind = standing_at(mid) ? PassageStep::standing : PassageStep::walk;
            out.kind.push_back(kind);
            out.held_step.push_back(out.along[k + 1] - out.along[k]);
        }
        return out;
    }

    std::string z_text(double x, double p, double sg)
    {
        return sg > 0 ? fmt("%+.2f", (x - p) / sg) : std::string("-");
    }

    std::string span_text(const std::vector<PassageView> &views, const std::vector<int> &comp, int m)
    {
        double lo = 0.0, hi = 0.0;
        bool any = false;
        for (int k = 0; k < static_cast<int>(views.size()); k++)
            if (comp[k] == m)
            {
                lo = any ? std::min(lo, views[k].t0) : views[k].t0;
                hi = any ? std::max(hi, views[k].t1) : views[k].t1;
                any = true;
            }
        return fmt("%.2f-%.2f s", lo, hi);
    }

    std::string runner_text(const std::optional<ScoredShift> &r)
    {
        return r ? fmt("%+.2f m (%d faces, %d hidden)", r->shift, r->matches, r->bad) : std::string("none");
    }
} // namespace

PassageStretchResult passage_run_stretch(const PassageTrack &track, const PassageStretch &stretch, const PassageRule &rule,
                                         const std::function<bool(double)> &standing_at, const PassageWindowPoints &points, Logger &logger)
{
    PassageStretchResult r;
    r.stretch = stretch;
    PassageStretch &s = r.stretch;
    const std::size_t W = track.start.size();
    const double t0 = track.start[static_cast<std::size_t>(s.first)] - rule.margin_s;
    const double t1 = track.end[static_cast<std::size_t>(s.last)] + rule.margin_s;
    std::vector<std::size_t> ws;
    for (std::size_t w = 0; w < W; w++)
        if (track.end[w] > t0 && track.start[w] < t1)
            ws.push_back(w);
    // stretch_rays: the windows' points turned by their nodes' rotations
    std::vector<Eigen::Vector3d> v;
    std::vector<double> t;
    std::vector<Point3Di> pts;
    for (const std::size_t w : ws)
    {
        if (!points(w, pts))
            throw std::runtime_error(fmt("the points of window %zu cannot be read", w));
        const long long n_nodes = static_cast<long long>(track.first[w + 1] - track.first[w]);
        for (const Point3Di &p : pts)
        {
            if (p.index_pose < 0 || p.index_pose >= n_nodes)
                continue;
            const Eigen::Matrix3d &R = track.R[track.first[w] + static_cast<std::size_t>(p.index_pose)];
            const Eigen::Vector3d &q = p.point;
            v.emplace_back((R(0, 0) * q.x() + R(0, 1) * q.y()) + R(0, 2) * q.z(), (R(1, 0) * q.x() + R(1, 1) * q.y()) + R(1, 2) * q.z(),
                           (R(2, 0) * q.x() + R(2, 1) * q.y()) + R(2, 2) * q.z());
            t.push_back(p.timestamp);
        }
    }
    // the first pass: the far faces' normals refine the direction
    {
        const std::vector<SliceFace> first = passage_find_faces(v, t, s.direction, rule, nullptr, true);
        std::vector<Eigen::Vector3d> normals;
        for (const SliceFace &f : first)
            if (f.far && f.n >= 15)
                normals.push_back(f.normal);
        Eigen::Vector3d d2 = s.direction;
        if (normals.size() >= 5)
        {
            Eigen::Vector3d sum = Eigen::Vector3d::Zero();
            for (const Eigen::Vector3d &n : normals)
                sum = Eigen::Vector3d(sum.x() + n.x(), sum.y() + n.y(), sum.z() + n.z());
            const double count = static_cast<double>(normals.size());
            d2 = passage_horizontal(Eigen::Vector3d(sum.x() / count, sum.y() / count, sum.z() / count));
            r.used_far_faces = static_cast<int>(normals.size());
        }
        r.turned_deg = passage_np::degrees(std::acos(std::min(std::max(std::abs(dot3(d2, s.direction)), 0.0), 1.0)));
        if (r.used_far_faces)
            s.direction = d2 * passage_np::sign(dot3(d2, s.direction));
    }
    {
        const Eigen::Vector3d lat(-s.direction.y(), s.direction.x(), 0.0);
        std::vector<double> nl, nz;
        for (const Eigen::Vector3d &p : v)
            if (passage_np::norm3(p) <= 3.0)
            {
                nl.push_back(dot3(p, lat));
                nz.push_back(p.z());
            }
        r.section.width = passage_np::percentile(nl, 95) - passage_np::percentile(nl, 5);
        r.section.height = passage_np::percentile(nz, 95) - passage_np::percentile(nz, 5);
    }
    r.faces = passage_find_faces(v, t, s.direction, rule, &r.section);
    int n_near = 0, n_far = 0;
    for (const SliceFace &f : r.faces)
        (f.far ? n_far : n_near)++;
    log_info(logger) << fmt("  direction %+.4f %+.4f (turned %.2f deg from the weak axis by %d far faces); %zu face observations (%d near, %d far)",
                            s.direction.x(), s.direction.y(), r.turned_deg, r.used_far_faces, r.faces.size(), n_near, n_far);
    r.epochs = passage_epochs(r.faces, rule);
    r.views = passage_views(r.epochs, r.section, rule);
    const std::vector<PassageView> &groups = r.views;
    r.grid = passage_np::arange(track.start[ws.front()], track.end[ws.back()], rule.grid_s);
    GridKinds gk = grid_kinds(track, s, r.grid, standing_at, rule);
    r.kind = std::move(gk.kind);
    r.along = std::move(gk.along);
    const std::vector<double> held_step = std::move(gk.held_step);
    for (const PassageView &g : groups)
        if (g.epochs.size() > 1)
            for (std::size_t k = 0; k + 1 < r.grid.size(); k++)
            {
                const double mid = 0.5 * (r.grid[k] + r.grid[k + 1]);
                if (mid >= g.t0 && mid <= g.t1 && r.kind[k] == PassageStep::held)
                    r.kind[k] = PassageStep::walk;
            }
    const PassagePredict predict = passage_place_predictor(groups, r.grid, r.kind, held_step, r.along[0], rule);
    r.maps = passage_build_map(groups, rule, &predict);
    r.candidates = passage_candidate_report(groups, r.maps, rule, &predict);
    const PassageMaps &M = r.maps;
    std::set<int> comps(M.comp.begin(), M.comp.end());
    log_info(logger) << fmt("  passage section %.2f x %.2f m; %zu epochs with faces in %zu views; %zu joins, %zu map(s), %zu pair(s) left ambiguous",
                            r.section.width, r.section.height, r.epochs.size(), groups.size(), M.joins.size(), comps.size(), M.refused.size());
    for (std::size_t k = 0; k < groups.size(); k++)
    {
        std::string faces;
        for (const MapFace &f : groups[k].faces)
            faces += fmt(" %+.2f%s%s%s", f.p, f.blocking ? "B" : "", f.closes ? "C" : "",
                         passage_stops(f, rule) ? "s" : (passage_seen_through(f, rule) ? "t" : ""));
        log_info(logger) << fmt("    view %zu: %6.2f-%6.2f s, map %d, at %+8.2f m; faces", k, groups[k].t0, groups[k].t1, M.comp[k], M.origin[k]) + faces;
    }
    for (const PassageJoin &j : M.joins)
        log_info(logger) << fmt("    join view %d to %d: shift %+.2f m, %d faces%s, rms %.3f m; next best ", j.b, j.a, j.shift, j.matches,
                                j.single ? " (one closing wall)" : "", j.rms) +
                                runner_text(j.runner) +
                                (j.has_place ? fmt("; place %+.2f m, sigma %.2f m, z ", j.predicted, j.sigma) + z_text(j.shift, j.predicted, j.sigma) : std::string());
    for (const PassageRefused &x : M.refused)
        log_info(logger) << fmt("    ambiguous %d-%d: %+.2f m (%d faces, %d hidden) against ", x.a, x.b, x.best.shift, x.best.matches, x.best.bad) + runner_text(x.runner);
    for (const PassageVeto &x : M.vetoed)
        log_info(logger) << fmt("    vetoed by the place: view %d to %d at %+.2f m (%d faces%s); place %+.2f m, sigma %.2f m, z ", x.b, x.a, x.shift, x.matches,
                                x.single ? ", one closing wall" : "", x.predicted, x.sigma) +
                                z_text(x.shift, x.predicted, x.sigma);
    for (const PassageCandidate &c : r.candidates)
    {
        log_info(logger) << fmt("    candidate (%s): map %d (%s) to map %d (%s)", c.why.c_str(), c.b, span_text(groups, M.comp, c.b).c_str(), c.a,
                                span_text(groups, M.comp, c.a).c_str()) +
                                (c.has_place ? fmt("; place %+.2f m, sigma %.2f m", c.predicted, c.sigma) : std::string());
        for (const ScoredShift &q : c.shifts)
        {
            std::string reasons;
            for (const ShiftWhy &w : q.why)
                reasons += "; " + passage_reason_text(w);
            log_info(logger) << fmt("      %+.2f m: %d faces%s, rms %.3f m, %d contradictions", q.shift, q.matches, q.single ? " (one closing wall)" : "", q.rms, q.bad) +
                                    (c.has_place ? ", z " + z_text(q.shift, c.predicted, c.sigma) : std::string()) + reasons;
        }
    }
    for (const PassageContradicted &c : M.contradicted)
    {
        std::string reasons;
        for (std::size_t k = 0; k < c.why.size(); k++)
        {
            const ShiftWhy &w = c.why[k];
            if (k)
                reasons += "; ";
            if (w.hider)
                reasons += fmt("a face at %+.2f m (map %d) %s the face at %+.2f m seen from %+.2f m", w.hider_at, w.hider_of == 'a' ? c.a : c.b, w.kind.c_str(), w.hidden,
                               w.sensor) +
                           (w.share ? fmt(" (share %.2f of %d samples)", *w.share, w.samples) : std::string());
            else
                reasons += fmt("%s (%+.2f / %+.2f m)", w.kind.c_str(), w.a, w.b);
        }
        log_info(logger) << fmt("    refused map %d (%s) to map %d (%s): shift %+.2f m, %d faces, rms %.3f m; ", c.b, span_text(groups, M.comp, c.b).c_str(), c.a,
                                span_text(groups, M.comp, c.a).c_str(), c.shift, c.matches, c.rms) +
                                reasons;
    }
    r.used = passage_station_ties(groups, M.comp, M.origin, M.joins, rule);
    PassagePlacement placed = passage_place(r.grid, r.kind, held_step, r.used, r.along[0], rule);
    std::map<int, int> sizes;
    for (const int c : M.comp)
        sizes[c]++;
    int largest = 0;
    for (const auto &[c, n] : sizes)
        largest = std::max(largest, n);
    if (sizes.empty() || largest < 2)
    {
        log_info(logger) << "  no stations: no two views of this stretch are tied; left as the odometry had it";
        r.used.clear();
        r.residuals.clear();
        r.x = r.along;
        r.sigma.assign(r.grid.size(), nan_value);
        r.placed = false;
        return r;
    }
    r.placed = true;
    std::set<int> joined;
    for (const auto &[c, n] : sizes)
        if (n >= 2)
            joined.insert(c);
    std::vector<PassageOpenSpan> open_spans;
    if (!r.used.empty())
    {
        std::map<int, int> epochs_of;
        for (const int c : joined)
            epochs_of[c] = 0;
        for (int k = 0; k < static_cast<int>(groups.size()); k++)
            if (joined.count(M.comp[k]))
                epochs_of[M.comp[k]] += static_cast<int>(groups[k].epochs.size());
        const int main = largest_of(epochs_of);
        double t_first = 0.0, t_last = 0.0;
        bool any = false;
        for (int k = 0; k < static_cast<int>(groups.size()); k++)
            if (M.comp[k] == main)
                for (const PassageEpoch &e : groups[k].epochs)
                {
                    t_first = any ? std::min(t_first, e.t) : e.t;
                    t_last = any ? std::max(t_last, e.t) : e.t;
                    any = true;
                }
        std::vector<double> steps;
        for (std::size_t k = 0; k + 1 < r.grid.size(); k++)
            if (r.grid[k] >= t_first && r.grid[k + 1] <= t_last && r.kind[k] == PassageStep::walk)
                steps.push_back(std::abs(placed.x[k + 1] - placed.x[k]));
        if (steps.size() > 10)
        {
            const double speed = passage_np::sum(steps) / (static_cast<double>(steps.size()) * rule.grid_s);
            std::vector<std::size_t> after;
            for (std::size_t k = 0; k + 1 < r.grid.size(); k++)
                if (r.grid[k] >= t_last && r.kind[k] == PassageStep::walk)
                    after.push_back(k);
            if (after.size() > 20)
            {
                std::vector<double> proj;
                for (const std::size_t k : after)
                {
                    const std::size_t i = passage_np::searchsorted_left(track.t, r.grid[k]);
                    const Eigen::Matrix3d &R = track.R[i];
                    proj.push_back(dot3(Eigen::Vector3d(R(0, 0), R(1, 0), R(2, 0)), s.direction));
                }
                const double projection = passage_np::mean(proj);
                const double heading = passage_np::sign(projection);
                const double travel = heading * speed * static_cast<double>(after.size()) * rule.grid_s;
                open_spans.push_back({static_cast<int>(after.front()), static_cast<int>(after.back()) + 1, travel, rule.open_speed_relative_sigma * std::abs(travel)});
                log_info(logger) << fmt("  not pinned after %.1f s: %.1f s of walking carried at the pinned walks' %.2f m/s (%s by the sensor's axis, mean projection "
                                        "%+.2f): %+.1f m, sigma %.1f m",
                                        t_last, static_cast<double>(after.size()) * rule.grid_s, speed, heading > 0 ? "+" : "-", projection, travel,
                                        open_spans.back().sigma);
                placed = passage_place(r.grid, r.kind, held_step, r.used, r.along[0], rule, open_spans);
            }
        }
    }
    std::vector<std::pair<double, double>> spans;
    for (const int c : joined)
    {
        double lo = 0.0, hi = 0.0;
        bool any = false;
        for (int k = 0; k < static_cast<int>(groups.size()); k++)
            if (M.comp[k] == c)
                for (const PassageEpoch &e : groups[k].epochs)
                {
                    lo = any ? std::min(lo, e.t) : e.t;
                    hi = any ? std::max(hi, e.t) : e.t;
                    any = true;
                }
        spans.emplace_back(lo, hi);
    }
    for (const PassageOpenSpan &o : open_spans)
        spans.emplace_back(r.grid[static_cast<std::size_t>(o.k0)], r.grid[static_cast<std::size_t>(o.k1)]);
    r.x = placed.x;
    r.sigma = placed.sigma;
    r.residuals = placed.residuals;
    for (const auto &[a, b] : passage_keep_unspanned(r.grid, r.kind, r.x, r.along, spans))
        if (b - a >= 1.0)
            log_info(logger) << fmt("  not moved %.2f-%.2f s: %.1f s of walking that no station spans keep the odometry's travel", a, b, b - a);
    r.bridged = passage_bridged_spans(groups, M.comp, r.grid, r.sigma, rule);
    for (const PassageBridged &b : r.bridged)
    {
        std::string unjoined;
        for (std::size_t k = 0; k < b.unjoined.size(); k++)
            unjoined += (k ? ", " : "") + b.unjoined[k];
        log_info(logger) << fmt("  bridged %.2f-%.2f s (%.1f s without a station): largest sigma %.2f m at %.2f s", b.t0, b.t1, b.t1 - b.t0, b.sigma, b.t_sigma) +
                                (b.unjoined.empty() ? std::string() : "; views not joined inside: " + unjoined);
    }
    return r;
}

PassageStationsResult passage_stations(const PassageTrack &track, const PassageRule &rule, const std::function<bool(double)> &standing_at,
                                       const PassageWindowPoints &points, Logger &logger)
{
    PassageStationsResult out;
    out.stretches = passage_blind_stretches(track.readings, track.start, track.end, rule);
    log_info(logger) << fmt("passage stations: %zu windows; %zu blind stretch(es)", track.start.size(), out.stretches.size());
    for (std::size_t i = 0; i < out.stretches.size(); i++)
    {
        const PassageStretch &s = out.stretches[i];
        log_info(logger) << fmt("stretch %zu: windows %d-%d (%.1f-%.1f s, %d weak), weak axis %+.4f %+.4f", i, s.first, s.last,
                                track.start[static_cast<std::size_t>(s.first)], track.end[static_cast<std::size_t>(s.last)], s.weak, s.direction.x(),
                                s.direction.y());
        PassageStretchResult r = passage_run_stretch(track, s, rule, standing_at, points, logger);
        std::vector<double> moved(r.grid.size());
        double largest = 0.0;
        for (std::size_t k = 0; k < r.grid.size(); k++)
        {
            moved[k] = r.x[k] - r.along[k];
            largest = std::max(largest, std::abs(moved[k]));
        }
        double largest_residual = 0.0;
        for (const double x : r.residuals)
            largest_residual = std::max(largest_residual, std::abs(x));
        log_info(logger) << fmt("  placement: travel along the direction from %.2f to %.2f m (the odometry: %.2f to %.2f); largest move %.2f m; ties used %zu, "
                                "largest residual %.3f m",
                                r.x.front(), r.x.back(), r.along.front(), r.along.back(), largest, r.used.size(), largest_residual);
        out.placed.push_back(std::move(r));
    }
    out.positions = passage_placed_positions(track, out.placed, std::vector<bool>(out.placed.size(), true));
    return out;
}

std::vector<Eigen::Vector3d> passage_placed_positions(const PassageTrack &track, const std::vector<PassageStretchResult> &placed, const std::vector<bool> &use)
{
    if (use.size() != placed.size())
        throw std::logic_error("passage stations: one flag per placed stretch");
    std::vector<Eigen::Vector3d> positions = track.pos;
    for (std::size_t i = 0; i < placed.size(); i++)
    {
        if (!use[i])
            continue;
        const PassageStretchResult &r = placed[i];
        std::vector<double> moved(r.grid.size());
        for (std::size_t k = 0; k < r.grid.size(); k++)
            moved[k] = r.x[k] - r.along[k];
        const Eigen::Vector3d d = r.stretch.direction;
        for (std::size_t n = 0; n < track.t.size(); n++)
        {
            const double shift = passage_np::interp(track.t[n], r.grid, moved, 0.0, moved.back());
            Eigen::Vector3d &p = positions[n];
            p = Eigen::Vector3d(p.x() + shift * d.x(), p.y() + shift * d.y(), p.z() + shift * d.z());
        }
    }
    return positions;
}
