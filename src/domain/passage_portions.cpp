#include "passage_portions.h"

#include "passage_faces.h"
#include "passage_stations.h"

#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstdio>
#include <limits>
#include <map>

namespace
{
    std::string fixed(double x, int decimals)
    {
        char buf[64];
        std::snprintf(buf, sizeof(buf), "%.*f", decimals, x);
        return buf;
    }

    // every digit a double needs to be read back as the same double
    std::string num(double x)
    {
        char buf[64];
        const auto r = std::to_chars(buf, buf + sizeof(buf), x);
        return std::string(buf, r.ptr);
    }
} // namespace

PortionLine::PortionLine(std::vector<double> t, std::vector<Eigen::Vector3d> pos) : t_(std::move(t))
{
    x_.resize(pos.size());
    y_.resize(pos.size());
    z_.resize(pos.size());
    arc_.assign(pos.size(), 0.0);
    for (std::size_t k = 0; k < pos.size(); k++)
    {
        x_[k] = pos[k].x();
        y_[k] = pos[k].y();
        z_[k] = pos[k].z();
    }
    double c = 0.0;
    for (std::size_t k = 1; k < pos.size(); k++)
    {
        c += passage_np::norm3(pos[k] - pos[k - 1]);
        arc_[k] = c;
    }
}

Eigen::Vector3d PortionLine::at(double time) const
{
    return Eigen::Vector3d(passage_np::interp(time, t_, x_), passage_np::interp(time, t_, y_), passage_np::interp(time, t_, z_));
}

double PortionLine::arc_at(double time) const
{
    return passage_np::interp(time, t_, arc_);
}

double PortionLine::length(double t0, double t1) const
{
    return arc_at(t1) - arc_at(t0);
}

void PortionLine::nodes(double t0, double t1, std::vector<double> &times, std::vector<Eigen::Vector3d> &positions) const
{
    times.clear();
    times.push_back(t0);
    for (const double t : t_)
        if (t > t0 && t < t1)
            times.push_back(t);
    times.push_back(t1);
    positions.clear();
    for (const double t : times)
        positions.push_back(at(t));
}

void PortionLine::samples(double t0, double t1, double step, std::vector<double> &times, std::vector<Eigen::Vector3d> &positions) const
{
    const double a0 = arc_at(t0), a1 = arc_at(t1);
    const long long n = std::max(static_cast<long long>(std::ceil((a1 - a0) / step)), 1LL);
    const double ds = (a1 - a0) / static_cast<double>(n);
    const long long len = static_cast<long long>(t_.size());
    times.assign(static_cast<std::size_t>(n + 1), 0.0);
    for (long long q = 0; q <= n; q++)
    {
        const double s = q == n ? a1 : static_cast<double>(q) * ds + a0;
        const long long i = std::min(std::max(static_cast<long long>(passage_np::searchsorted_left(arc_, s)), 1LL), len - 1);
        const double lo = arc_[static_cast<std::size_t>(i - 1)], hi = arc_[static_cast<std::size_t>(i)];
        const double w = hi > lo ? (s - lo) / (hi - lo) : 1.0;
        const double t = t_[static_cast<std::size_t>(i - 1)] + w * (t_[static_cast<std::size_t>(i)] - t_[static_cast<std::size_t>(i - 1)]);
        times[static_cast<std::size_t>(q)] = std::min(std::max(t, t0), t1);
    }
    times.front() = t0;
    times.back() = t1;
    positions.clear();
    for (const double t : times)
        positions.push_back(at(t));
}

void PortionLine::dense(double t0, double t1, double step, std::vector<double> &times, std::vector<Eigen::Vector3d> &positions) const
{
    std::vector<double> ts;
    std::vector<Eigen::Vector3d> ps;
    nodes(t0, t1, times, positions);
    samples(t0, t1, step, ts, ps);
    times.insert(times.end(), ts.begin(), ts.end());
    positions.insert(positions.end(), ps.begin(), ps.end());
}

std::vector<bool> portion_near_places(const std::vector<double> &ta, const std::vector<Eigen::Vector3d> &pa, const std::vector<double> &tb,
                                      const std::vector<Eigen::Vector3d> &pb, const PortionRule &rule, double min_dt, const PortionLine *line)
{
    const bool by_path = line && rule.same_place_path_m > 0;
    std::vector<double> sa, sb;
    if (by_path)
    {
        for (const double t : ta)
            sa.push_back(line->arc_at(t));
        for (const double t : tb)
            sb.push_back(line->arc_at(t));
    }
    std::vector<bool> out(ta.size(), false);
    for (std::size_t i = 0; i < ta.size(); i++)
        for (std::size_t j = 0; j < tb.size(); j++)
        {
            const double plan = std::hypot(pa[i].x() - pb[j].x(), pa[i].y() - pb[j].y());
            const double high = std::abs(pa[i].z() - pb[j].z());
            if (plan <= rule.same_place_m && high <= rule.same_place_height_m && std::abs(ta[i] - tb[j]) >= min_dt &&
                (!by_path || std::abs(sa[i] - sb[j]) >= rule.same_place_path_m))
            {
                out[i] = true;
                break;
            }
        }
    return out;
}

namespace
{
    double share_of(const std::vector<bool> &flags)
    {
        std::size_t n = 0;
        for (const bool f : flags)
            n += f ? 1 : 0;
        return static_cast<double>(n) / static_cast<double>(flags.size());
    }
} // namespace

std::pair<bool, double> portion_same_place(const PortionLine &line, const PortionStretch &a, const PortionStretch &b, const PortionRule &rule)
{
    const double la = line.length(a.t0, a.t1), lb = line.length(b.t0, b.t1);
    const PortionStretch &shorter = la <= lb ? a : b;
    const PortionStretch &longer = la <= lb ? b : a;
    std::vector<double> ts, tl;
    std::vector<Eigen::Vector3d> ps, pl;
    line.samples(shorter.t0, shorter.t1, rule.path_step_m, ts, ps);
    line.dense(longer.t0, longer.t1, rule.path_step_m, tl, pl);
    const double share = share_of(portion_near_places(ts, ps, tl, pl, rule, 0.0, &line));
    return {share >= rule.same_place_share, share};
}

double portion_margin(const PortionLine &line, double edge, int side, const PortionRule &rule, std::pair<double, double> walk)
{
    double m = rule.portion_margin_s;
    if (rule.portion_margin_min_m > 0)
    {
        const double target = line.arc_at(edge) + side * rule.portion_margin_min_m;
        double need;
        if (side < 0)
        {
            const long long i = static_cast<long long>(passage_np::searchsorted_right(line.arc(), target)) - 1;
            need = i >= 0 ? edge - line.t()[static_cast<std::size_t>(i)] : std::numeric_limits<double>::infinity();
        }
        else
        {
            const std::size_t i = passage_np::searchsorted_left(line.arc(), target);
            need = i < line.t().size() ? line.t()[i] - edge : std::numeric_limits<double>::infinity();
        }
        m = std::max(m, need);
    }
    m = std::min(m, rule.portion_margin_max_s);
    const double limit = side < 0 ? edge - walk.first : walk.second - edge;
    return std::max(std::min(m, limit), 0.0);
}

std::vector<PassagePortion> passage_list_portions(const std::vector<PortionStretch> &stretches, const PortionLine &line, std::pair<double, double> walk,
                                                  const PortionRule &rule)
{
    if (stretches.empty())
        return {};
    std::map<int, PortionStretch> S;
    for (const PortionStretch &s : stretches)
        S[s.n] = s;
    std::map<int, int> parent;
    for (const auto &[n, s] : S)
        parent[n] = n;
    const auto root = [&](int n)
    {
        while (parent[n] != n)
        {
            parent[n] = parent[parent[n]];
            n = parent[n];
        }
        return n;
    };
    std::vector<int> ns;
    for (const auto &[n, s] : S)
        ns.push_back(n);
    for (std::size_t i = 0; i < ns.size(); i++)
        for (std::size_t j = i + 1; j < ns.size(); j++)
            if (portion_same_place(line, S[ns[i]], S[ns[j]], rule).first)
                parent[root(ns[j])] = root(ns[i]);
    // the groups in the order of their first stretch's number
    std::vector<int> roots;
    std::map<int, std::vector<int>> groups;
    for (const int n : ns)
    {
        const int r = root(n);
        if (!groups.count(r))
            roots.push_back(r);
        groups[r].push_back(n);
    }
    struct Portion
    {
        std::vector<int> stretches;
        std::vector<std::string> notes;
        double span[2] = {0.0, 0.0};
        double margins[2] = {0.0, 0.0};
        double range[2] = {0.0, 0.0};
        std::vector<std::string> cuts;
    };
    const auto by_start = [&](std::vector<int> v)
    {
        std::sort(v.begin(), v.end());
        std::stable_sort(v.begin(), v.end(), [&](int a, int b) { return S[a].t0 < S[b].t0; });
        return v;
    };
    std::vector<Portion> ports;
    for (const int r : roots)
    {
        Portion p;
        p.stretches = by_start(groups[r]);
        ports.push_back(std::move(p));
    }
    const auto span = [&](const Portion &p)
    {
        double lo = S[p.stretches[0]].t0, hi = S[p.stretches[0]].t1;
        for (const int n : p.stretches)
        {
            lo = std::min(lo, S[n].t0);
            hi = std::max(hi, S[n].t1);
        }
        return std::make_pair(lo, hi);
    };
    const auto merge = [&](std::size_t pi, std::size_t qi, const std::string &why)
    {
        std::vector<int> both = ports[pi].stretches;
        for (const int n : ports[qi].stretches)
            if (std::find(both.begin(), both.end(), n) == both.end())
                both.push_back(n);
        ports[pi].stretches = by_start(both);
        ports[pi].notes.insert(ports[pi].notes.end(), ports[qi].notes.begin(), ports[qi].notes.end());
        ports[pi].notes.push_back(why);
        ports.erase(ports.begin() + static_cast<std::ptrdiff_t>(qi));
    };
    const auto sort_ports = [&]()
    { std::stable_sort(ports.begin(), ports.end(), [&](const Portion &a, const Portion &b) { return span(a).first < span(b).first; }); };
    while (true) // ranges whose stretches share a time are one portion (A, B, A, B)
    {
        sort_ports();
        bool found = false;
        for (std::size_t k = 0; k + 1 < ports.size(); k++)
            if (span(ports[k]).second > span(ports[k + 1]).first)
            {
                merge(k, k + 1, "stretches share a time: joined");
                found = true;
                break;
            }
        if (!found)
            break;
    }
    while (true)
    {
        for (Portion &p : ports)
        {
            const auto [s0, s1] = span(p);
            p.span[0] = s0;
            p.span[1] = s1;
            p.margins[0] = portion_margin(line, s0, -1, rule, walk);
            p.margins[1] = portion_margin(line, s1, +1, rule, walk);
            p.range[0] = s0 - p.margins[0];
            p.range[1] = s1 + p.margins[1];
            p.cuts.clear();
        }
        std::stable_sort(ports.begin(), ports.end(), [](const Portion &a, const Portion &b) { return a.span[0] < b.span[0]; });
        bool joined = false;
        for (std::size_t k = 0; k + 1 < ports.size(); k++)
        {
            Portion &p = ports[k], &q = ports[k + 1];
            if (p.range[1] > q.range[0])
            {
                const double gap = q.span[0] - p.span[1];
                if (gap < 2 * rule.end_handle_s)
                {
                    merge(k, k + 1, "only " + fixed(gap, 1) + " s of sound walk between two places: joined");
                    joined = true;
                    break;
                }
                const double mid = 0.5 * (p.span[1] + q.span[0]);
                p.range[1] = q.range[0] = mid;
                p.margins[1] = mid - p.span[1];
                q.margins[0] = q.span[0] - mid;
                for (Portion *x : {&p, &q})
                    x->cuts.push_back("cut at " + fixed(mid, 1) + " s, the middle of " + fixed(gap, 1) + " s of sound walk");
            }
        }
        if (!joined)
            break;
    }
    std::vector<PassagePortion> out;
    for (std::size_t k = 0; k < ports.size(); k++)
    {
        const Portion &p = ports[k];
        PassagePortion o;
        o.n = static_cast<int>(k) + 1;
        o.stretches = p.stretches;
        for (int i = 0; i < 2; i++)
        {
            o.range[i] = p.range[i];
            o.span[i] = p.span[i];
            o.margins[i] = p.margins[i];
        }
        std::vector<double> tr;
        std::vector<Eigen::Vector3d> pr;
        line.dense(p.range[0], p.range[1], rule.path_step_m, tr, pr);
        std::vector<bool> flags;
        for (const int n : p.stretches)
        {
            std::vector<double> ts;
            std::vector<Eigen::Vector3d> ps;
            line.samples(S[n].t0, S[n].t1, rule.path_step_m, ts, ps);
            const std::vector<bool> f = portion_near_places(ts, ps, tr, pr, rule, rule.visit_gap_s, &line);
            flags.insert(flags.end(), f.begin(), f.end());
        }
        o.pass_share = share_of(flags);
        o.to_fit = o.pass_share >= rule.same_place_share;
        o.reason = o.to_fit ? "to be fitted" : "one pass: not fitted";
        o.memory_gb = (p.range[1] - p.range[0]) * rule.memory_gb_per_s * rule.memory_factor;
        for (const std::vector<std::string> *list : {&p.notes, &p.cuts})
            for (const std::string &note : *list)
                if (std::find(o.notes.begin(), o.notes.end(), note) == o.notes.end())
                    o.notes.push_back(note);
        out.push_back(std::move(o));
    }
    return out;
}

std::vector<std::string> portion_columns()
{
    return {"portion", "range_t0", "range_t1", "span_t0", "span_t1", "margin_before_s", "margin_after_s", "stretches",
            "to_fit", "reason", "pass_share", "memory_gb", "note"};
}

std::vector<std::vector<std::string>> portion_rows(const std::vector<PassagePortion> &portions)
{
    std::vector<std::vector<std::string>> rows;
    for (const PassagePortion &p : portions)
    {
        std::string stretches, notes;
        for (std::size_t k = 0; k < p.stretches.size(); k++)
            stretches += (k ? " " : "") + std::to_string(p.stretches[k]);
        for (std::size_t k = 0; k < p.notes.size(); k++)
            notes += (k ? "; " : "") + p.notes[k];
        rows.push_back({std::to_string(p.n), num(p.range[0]), num(p.range[1]), num(p.span[0]), num(p.span[1]), num(p.margins[0]), num(p.margins[1]), stretches,
                        p.to_fit ? "yes" : "no", p.reason, num(p.pass_share), num(p.memory_gb), notes});
    }
    return rows;
}

std::vector<std::string> portion_text(const std::vector<PassagePortion> &portions)
{
    if (portions.empty())
        return {"no blind stretch: no portion, nothing is fitted; the trajectory stays the stations'"};
    std::vector<std::string> out;
    int fitted = 0;
    for (const PassagePortion &p : portions)
    {
        std::string stretches, notes;
        for (std::size_t k = 0; k < p.stretches.size(); k++)
            stretches += (k ? " " : "") + std::to_string(p.stretches[k]);
        for (std::size_t k = 0; k < p.notes.size(); k++)
            notes += (k ? "; " : "") + p.notes[k];
        out.push_back("portion " + std::to_string(p.n) + ": range " + fixed(p.range[0], 1) + "-" + fixed(p.range[1], 1) + " s (" + fixed(p.range[1] - p.range[0], 1) +
                      " s), stretches " + stretches + " (" + fixed(p.span[0], 1) + "-" + fixed(p.span[1], 1) + " s), margins " + fixed(p.margins[0], 1) + " / " +
                      fixed(p.margins[1], 1) + " s, " + p.reason + " (share of path with another visit " + fixed(p.pass_share, 2) + "), memory about " +
                      fixed(p.memory_gb, 1) + " GB" + (notes.empty() ? std::string() : "; " + notes));
        fitted += p.to_fit ? 1 : 0;
    }
    out.push_back(std::to_string(portions.size()) + " portion(s), " + std::to_string(fitted) + " to be fitted, " + std::to_string(static_cast<int>(portions.size()) - fitted) +
                  " not fitted (one pass)");
    return out;
}

std::pair<double, double> portion_walk(std::optional<std::pair<double, double>> start_rest, std::optional<std::pair<double, double>> end_rest, double length)
{
    const double after_rest = 2.0, before_rest = 1.5; // FIT_AFTER_REST_S, FIT_BEFORE_REST_S
    return {start_rest ? start_rest->second + after_rest : after_rest, end_rest ? end_rest->first - before_rest : length - before_rest};
}

std::pair<int, int> passage_range_windows(const std::vector<double> &start, const std::vector<double> &end, double t0, double t1)
{
    const int W = static_cast<int>(start.size());
    int first = 0, last = W - 1;
    while (first < W && !(end[static_cast<std::size_t>(first)] > t0))
        first++;
    while (last >= 0 && !(start[static_cast<std::size_t>(last)] < t1))
        last--;
    return {first, last};
}

PortionRule passage_portion_rule(double margin_s)
{
    PortionRule rule;
    rule.portion_margin_s = margin_s;
    return rule;
}

std::vector<PassageProtectedRange> passage_protected_ranges(const std::vector<Window> &windows, const PortionRule &portion_rule)
{
    const PassageRule rule{};
    std::vector<double> t;
    std::vector<Eigen::Vector3d> pos;
    std::vector<std::size_t> first{0};
    std::vector<PassageWindowReading> readings;
    for (const Window &w : windows)
    {
        for (std::size_t k = 0; k < w.poses.size(); k++)
        {
            t.push_back(w.timestamps[k].first);
            pos.push_back(w.poses[k].translation());
        }
        first.push_back(t.size());
        readings.push_back(passage_window_reading(w));
    }
    if (t.empty())
        return {};
    const PassageTrack track = passage_track(std::move(t), {}, std::move(pos), std::move(first), std::move(readings));
    const std::vector<PassageStretch> found = passage_blind_stretches(track.readings, track.start, track.end, rule);
    if (found.empty())
        return {};
    // the walked line as the stage reads it (its node times to whole nanoseconds), the stretches by their windows' times
    std::vector<double> line_t(track.t.size());
    for (std::size_t k = 0; k < track.t.size(); k++)
        line_t[k] = static_cast<double>(std::llrint(track.t[k] * 1e9)) * 1e-9;
    std::vector<PortionStretch> stretches;
    for (std::size_t i = 0; i < found.size(); i++)
        stretches.push_back({static_cast<int>(i), track.start[static_cast<std::size_t>(found[i].first)], track.end[static_cast<std::size_t>(found[i].last)]});
    const PortionLine line(line_t, track.pos);
    std::vector<PassageProtectedRange> out;
    for (const PassagePortion &p : passage_list_portions(stretches, line, {track.t.front(), track.t.back()}, portion_rule))
    {
        if (!p.to_fit)
            continue;
        const auto [a, b] = passage_range_windows(track.start, track.end, p.range[0], p.range[1]);
        out.push_back({p.n, p.range[0], p.range[1], a, b});
    }
    return out;
}

bool passage_stretches_protected(const std::vector<std::pair<int, int>> &stretches, const std::vector<PassageProtectedRange> &ranges)
{
    for (const auto &[first, last] : stretches)
        if (std::none_of(ranges.begin(), ranges.end(), [&](const PassageProtectedRange &r) { return r.first_window <= first && last <= r.last_window; }))
            return false;
    return true;
}
