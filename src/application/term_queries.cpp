#include "term_queries.h"

#include <algorithm>
#include <numbers>
#include <cmath>
#include <map>
#include <set>
#include <tuple>

namespace
{
    const std::set<std::string> kSolveUnknowns = {"bias_x",    "bias_y",    "bias_z",  "offset_x", "offset_y", "offset_z",
                                                  "v_start_x", "v_start_y", "v_start_z", "v_end_x", "v_end_y",  "v_end_z"};

    std::string int_text(const std::optional<int> &v) { return v ? std::to_string(*v) : std::string(); }

    // the identity of a solve, as the Python reader's solve_key
    using SolveKey = std::tuple<std::string, std::string, std::string, std::string, std::string, std::string, std::string, std::string>;
    SolveKey solve_key(const ProbeRow &r)
    {
        return {r.producer, r.run, r.stage, int_text(r.level), int_text(r.update), int_text(r.window), r.state, int_text(r.iteration)};
    }

    std::string solve_label(const ProbeRow &r)
    {
        std::string s = r.stage;
        const auto part = [&](const char *prefix, const std::optional<int> &v)
        {
            if (v)
                s += std::string(" ") + prefix + std::to_string(*v);
        };
        part("L", r.level);
        part("u", r.update);
        part("w", r.window);
        if (!r.state.empty())
            s += " " + r.state;
        part("i", r.iteration);
        return s;
    }

    bool producer_selected(const TermFilter &f, const ProbeRow &r) { return f.producer.empty() || r.producer == f.producer; }

    // the query's range rule for a row's time (tools/probe_lib.py in_range): a row of one time is kept when a <= t0 <= b, a
    // stretch [t0, t1) when t0 <= b and t1 > a
    bool time_selected(const TermFilter &f, double t0, double t1)
    {
        if (!f.seconds)
            return true;
        const auto [a, b] = *f.seconds;
        return t0 == t1 ? (a <= t0 && t0 <= b) : (t0 <= b && t1 > a);
    }

    // Where a row is: a row with a window by the windows when they are given (also the windows a time range was turned
    // into); a row without one (the fit's) by the time range, and dropped by a window range given alone.
    bool place_selected(const TermFilter &f, const std::optional<int> &window, double t0, double t1)
    {
        if (f.windows && window)
            return *window >= f.windows->first && *window <= f.windows->second;
        if (f.windows && !f.seconds)
            return false;
        return time_selected(f, t0, t1);
    }

    // the odometry's per-term table: one moment per window, state, motion and unknown
    void table_moments(const std::vector<ProbeRow> &rows, const TermFilter &f, std::vector<TermMoment> &out)
    {
        // per window state: the sources in the solve's total, and per (motion, unknown) each source's weight and pull
        struct State
        {
            const ProbeRow *first = nullptr;
            std::vector<std::string> order; // sources in row order
            std::map<std::string, bool> in_total;
            std::map<std::tuple<std::string, std::string, std::string>, std::pair<std::optional<double>, std::optional<double>>> wp;
            std::vector<std::pair<std::string, std::string>> motion_unknowns;
        };
        std::map<SolveKey, State> states;
        std::vector<SolveKey> state_order;
        // the windows' travel directions (probe window_direction), by producer, run and window
        struct Direction
        {
            std::optional<double> x, y;
            bool fallback = false;
        };
        std::map<std::tuple<std::string, std::string, int>, Direction> directions;
        for (const ProbeRow &r : rows)
        {
            if (r.probe != "window_direction" || !r.window)
                continue;
            Direction &d = directions[{r.producer, r.run, *r.window}];
            if (r.quantity == "along_x")
                d.x = r.value;
            else if (r.quantity == "along_y")
                d.y = r.value;
            else if (r.quantity == "fallback")
                d.fallback = r.value != 0.0;
        }
        for (const ProbeRow &r : rows)
        {
            if (r.probe != "window_terms" || !producer_selected(f, r) || (!f.state.empty() && r.state != f.state))
                continue;
            if (!r.t0 || !place_selected(f, r.window, *r.t0, r.t1.value_or(*r.t0)))
                continue;
            const SolveKey key = solve_key(r);
            auto [it, fresh] = states.try_emplace(key);
            State &s = it->second;
            if (fresh)
            {
                s.first = &r;
                state_order.push_back(key);
            }
            if (!s.in_total.count(r.source))
            {
                s.order.push_back(r.source);
                s.in_total[r.source] = false;
            }
            if (r.quantity == "in_total")
                s.in_total[r.source] = r.value != 0.0;
            const bool weight = r.quantity.rfind("weight_", 0) == 0;
            const bool pull = r.quantity.rfind("pull_", 0) == 0;
            if (!weight && !pull)
                continue;
            const std::string motion = r.quantity.substr(weight ? 7 : 5);
            if (!f.motion.empty() && motion != f.motion)
                continue;
            if (!f.unknown.empty() && r.unknown != f.unknown)
                continue;
            const std::pair<std::string, std::string> mu{motion, r.unknown};
            if (std::find(s.motion_unknowns.begin(), s.motion_unknowns.end(), mu) == s.motion_unknowns.end())
                s.motion_unknowns.push_back(mu);
            auto &v = s.wp[{r.source, motion, r.unknown}];
            (weight ? v.first : v.second) = r.value;
        }
        for (const SolveKey &key : state_order)
        {
            const State &s = states.at(key);
            for (const auto &[motion, unknown] : s.motion_unknowns)
            {
                TermMoment m;
                m.producer = s.first->producer;
                m.run = s.first->run;
                m.solve = solve_label(*s.first);
                m.window = s.first->window;
                m.state = s.first->state;
                m.t0 = s.first->t0.value_or(0.0);
                m.t1 = s.first->t1.value_or(m.t0);
                m.motion = motion;
                m.unknown = unknown;
                m.unit = motion == "turn" ? "deg" : "m";
                if (m.window)
                    if (const auto d = directions.find({m.producer, m.run, *m.window}); d != directions.end() && d->second.x && d->second.y)
                    {
                        m.direction = std::make_pair(*d->second.x, *d->second.y);
                        m.direction_fallback = d->second.fallback;
                    }
                double total_weight = 0.0;
                for (const std::string &src : s.order)
                {
                    const auto it = s.wp.find({src, motion, unknown});
                    if (s.in_total.at(src) && it != s.wp.end() && it->second.first)
                        total_weight += *it->second.first;
                }
                for (const std::string &src : s.order)
                {
                    const auto it = s.wp.find({src, motion, unknown});
                    if (it == s.wp.end())
                        continue;
                    if (src == "total" && it->second.second)
                        m.table_net = it->second.second;
                    if (!s.in_total.at(src) || !it->second.first)
                        continue;
                    SourceReading r;
                    r.source = src;
                    r.weight = it->second.first;
                    r.pull = it->second.second;
                    if (total_weight > 0.0)
                    {
                        r.stiffness = *r.weight / total_weight;
                        r.contribution = r.pull ? *r.weight * *r.pull / total_weight : 0.0;
                    }
                    m.net += r.contribution;
                    m.sources.push_back(std::move(r));
                }
                if (!m.sources.empty())
                    out.push_back(std::move(m));
            }
        }
    }

    // the fit's share rows: one moment per solve, stretch and unknown, the shares as means per node
    void share_moments(const std::vector<ProbeRow> &rows, const TermFilter &f, std::vector<TermMoment> &out)
    {
        std::map<std::tuple<SolveKey, double, double>, double> nodes;
        for (const ProbeRow &r : rows)
            if (r.probe == "share" && r.quantity == "nodes" && r.t0 && r.t1)
                nodes[{solve_key(r), *r.t0, *r.t1}] = r.value;
        using MomentKey = std::tuple<SolveKey, double, double, std::string>;
        std::map<MomentKey, size_t> index;
        for (const ProbeRow &r : rows)
        {
            if (r.probe != "share" || r.quantity != "share" || !r.item.empty() || !r.t0 || !r.t1 || !producer_selected(f, r))
                continue;
            if (!place_selected(f, r.window, *r.t0, *r.t1) || (!f.state.empty() && r.state != f.state))
                continue;
            if (!f.unknown.empty() && r.unknown != f.unknown)
                continue;
            if (!f.motion.empty() && f.motion != "share")
                continue;
            const SolveKey key = solve_key(r);
            const MomentKey mk{key, *r.t0, *r.t1, r.unknown};
            auto [it, fresh] = index.try_emplace(mk, out.size());
            if (fresh)
            {
                TermMoment m;
                m.producer = r.producer;
                m.run = r.run;
                m.solve = solve_label(r);
                m.window = r.window;
                m.state = r.state;
                m.t0 = *r.t0;
                m.t1 = *r.t1;
                m.motion = "share";
                m.unknown = r.unknown;
                m.unit = r.unit;
                if (!kSolveUnknowns.count(r.unknown))
                {
                    const auto n = nodes.find({key, *r.t0, *r.t1});
                    m.nodes = n != nodes.end() ? n->second : 1.0;
                }
                out.push_back(std::move(m));
            }
            TermMoment &m = out[it->second];
            SourceReading s;
            s.source = r.source;
            s.contribution = r.value / m.nodes;
            m.net += s.contribution;
            m.sources.push_back(std::move(s));
        }
    }

    double quantity_of(const SourceReading &s, TermQuantity by)
    {
        return by == TermQuantity::Stiffness ? s.stiffness.value_or(0.0) : std::abs(s.contribution);
    }
}

double term_unit_floor(const std::string &unit)
{
    if (unit == "m")
        return 1e-3;
    if (unit == "deg")
        return 1e-2;
    return 1e-9;
}

std::vector<TermMoment> term_moments(const std::vector<ProbeRow> &rows, const TermFilter &filter)
{
    std::vector<TermMoment> out;
    table_moments(rows, filter, out);
    share_moments(rows, filter, out);
    return out;
}

std::vector<WhoLine> term_who(const std::vector<TermMoment> &moments, TermQuantity by)
{
    // per (run, state, motion, unknown): per source the weight sums and, per solve, the node-weighted contribution sums
    struct Source
    {
        double weight = 0.0;
        bool has_weight = false;
        std::map<std::string, std::pair<double, double>> per_solve; // solve -> (sum of contribution * nodes, sum of nodes)
        int moments = 0;
    };
    struct Group
    {
        std::string producer, run, state, motion, unknown, unit;
        double weight = 0.0;
        std::vector<std::string> order;
        std::map<std::string, Source> sources;
        std::map<std::string, double> solve_nodes; // solve -> sum of nodes over its moments
    };
    using GroupKey = std::tuple<std::string, std::string, std::string, std::string, std::string>;
    std::map<GroupKey, Group> groups;
    std::vector<GroupKey> order;
    for (const TermMoment &m : moments)
    {
        const auto key = std::make_tuple(m.producer, m.run, m.state, m.motion, m.unknown);
        auto [it, fresh] = groups.try_emplace(key);
        Group &g = it->second;
        if (fresh)
        {
            g.producer = m.producer;
            g.run = m.run;
            g.state = m.state;
            g.motion = m.motion;
            g.unknown = m.unknown;
            g.unit = m.unit;
            order.push_back(key);
        }
        g.solve_nodes[m.solve] += m.nodes;
        for (const SourceReading &s : m.sources)
        {
            auto [sit, new_source] = g.sources.try_emplace(s.source);
            if (new_source)
                g.order.push_back(s.source);
            Source &src = sit->second;
            src.moments++;
            if (s.weight)
            {
                src.weight += *s.weight;
                src.has_weight = true;
                g.weight += *s.weight;
            }
            auto &ps = src.per_solve[m.solve];
            ps.first += s.contribution * m.nodes;
        }
    }
    std::vector<WhoLine> out;
    for (const auto &key : order)
    {
        const Group &g = groups.at(key);
        std::vector<WhoLine> lines;
        double net = 0.0;
        for (const std::string &name : g.order)
        {
            const Source &src = g.sources.at(name);
            WhoLine l;
            l.producer = g.producer;
            l.run = g.run;
            l.state = g.state;
            l.motion = g.motion;
            l.unknown = g.unknown;
            l.unit = g.unit;
            l.source = name;
            l.moments = src.moments;
            if (src.has_weight && g.weight > 0.0)
                l.stiffness = src.weight / g.weight;
            for (const auto &[solve, sums] : src.per_solve)
                l.contribution += sums.first / g.solve_nodes.at(solve);
            net += l.contribution;
            lines.push_back(std::move(l));
        }
        const double floor = term_unit_floor(g.unit);
        for (WhoLine &l : lines)
        {
            l.net = net;
            if (std::abs(l.contribution) > floor && std::abs(net) > 0.0)
                l.role = (l.contribution > 0.0) == (net > 0.0) ? "pushes" : "against";
            else if (std::abs(l.contribution) > floor)
                l.role = "pushes";
            else if (l.stiffness && *l.stiffness >= 0.1)
                l.role = "holds";
        }
        std::stable_sort(lines.begin(), lines.end(), [by](const WhoLine &a, const WhoLine &b)
                         {
                             const double qa = by == TermQuantity::Stiffness ? a.stiffness.value_or(-1.0) : std::abs(a.contribution);
                             const double qb = by == TermQuantity::Stiffness ? b.stiffness.value_or(-1.0) : std::abs(b.contribution);
                             return qa > qb;
                         });
        out.insert(out.end(), lines.begin(), lines.end());
    }
    return out;
}

std::vector<FightLine> term_fights(const std::vector<TermMoment> &moments)
{
    std::vector<FightLine> out;
    for (const TermMoment &m : moments)
    {
        if (m.sources.empty())
            continue;
        const auto [neg, pos] = std::minmax_element(m.sources.begin(), m.sources.end(),
                                                    [](const SourceReading &a, const SourceReading &b) { return a.contribution < b.contribution; });
        const double floor = term_unit_floor(m.unit);
        if (!(pos->contribution > floor && neg->contribution < -floor))
            continue;
        FightLine l;
        l.moment = &m;
        l.pushes = pos->source;
        l.push = pos->contribution;
        l.holds = neg->source;
        l.hold = neg->contribution;
        l.fight = std::min(std::abs(l.push), std::abs(l.hold)) / std::max(std::abs(m.net), floor);
        out.push_back(l);
    }
    std::stable_sort(out.begin(), out.end(), [](const FightLine &a, const FightLine &b) { return a.fight > b.fight; });
    return out;
}

std::vector<DominatesLine> term_dominates(const std::vector<TermMoment> &moments, const std::string &source, TermQuantity by, double least)
{
    std::vector<DominatesLine> out;
    for (const TermMoment &m : moments)
    {
        const auto mine = std::find_if(m.sources.begin(), m.sources.end(), [&](const SourceReading &s) { return s.source == source; });
        if (mine == m.sources.end())
            continue;
        double total = 0.0;
        const SourceReading *top = nullptr;
        for (const SourceReading &s : m.sources)
        {
            const double q = quantity_of(s, by);
            total += q;
            if (!top || q > quantity_of(*top, by))
                top = &s;
        }
        if (top->source != source || total <= 0.0)
            continue;
        const double part = by == TermQuantity::Stiffness ? quantity_of(*mine, by) : quantity_of(*mine, by) / total;
        if (part < least)
            continue;
        DominatesLine l;
        l.moment = &m;
        l.part = part;
        l.contribution = mine->contribution;
        l.stiffness = mine->stiffness;
        out.push_back(l);
    }
    return out;
}

DirectionCheck term_directions_agree(const TermMoment &a, const TermMoment &b)
{
    DirectionCheck c;
    if (!a.direction || !b.direction)
    {
        c.why = "direction not recorded";
        return c;
    }
    const double dot = a.direction->first * b.direction->first + a.direction->second * b.direction->second;
    const double cross = a.direction->first * b.direction->second - a.direction->second * b.direction->first;
    c.angle_deg = std::abs(std::atan2(cross, dot)) * 180.0 / std::numbers::pi;
    if (a.direction_fallback || b.direction_fallback)
        c.why = "a fallback direction (less than 1 cm of horizontal travel)";
    else if (*c.angle_deg > kCommonBasisMaxDeg + 1e-9) // exactly 10 degrees, up to rounding, is still common
        c.why = "directions differ by more than 10 degrees";
    else
        c.comparable = true;
    return c;
}

bool term_quantity_recorded(const std::vector<TermMoment> &moments, TermQuantity by)
{
    if (by == TermQuantity::Contribution)
        return true;
    for (const TermMoment &m : moments)
        for (const SourceReading &s : m.sources)
            if (s.stiffness)
                return true;
    return false;
}

std::vector<std::string> term_sources(const std::vector<TermMoment> &moments)
{
    std::set<std::string> names;
    for (const TermMoment &m : moments)
        for (const SourceReading &s : m.sources)
            names.insert(s.source);
    return {names.begin(), names.end()};
}
