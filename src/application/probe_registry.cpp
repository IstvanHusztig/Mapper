#include "probe_registry.h"
#include "report_command.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <limits>
#include <map>
#include <ostream>
#include <set>
#include <sstream>
#include <stdexcept>

namespace
{
    std::string num(double v)
    {
        if (!std::isfinite(v))
            return "";
        char buf[32];
        std::snprintf(buf, sizeof(buf), "%.6g", v);
        return buf;
    }
    std::string num(const std::optional<double> &v) { return v ? num(*v) : std::string(); }
    std::string percent(const std::optional<double> &v) { return v ? num(100.0 * *v) + " %" : std::string("NOT MEASURED"); }

    bool term_row(const ProbeRow &r) { return r.probe == "window_terms" || r.probe == "share"; }

    const char *const kNoStiffness = "stiffness: NOT MEASURED for these rows (the fit's share rows have none); use --by contribution";

    TermFilter filter_of(const ProbeSelection &s)
    {
        TermFilter f;
        f.windows = s.windows;
        f.seconds = s.seconds; // kept beside the windows it was turned into, for the rows without a window
        f.state = s.state;
        f.motion = s.motion;
        f.unknown = s.unknown;
        f.producer = s.producer;
        return f;
    }

    std::string window_text(const TermMoment &m) { return m.window ? std::to_string(*m.window) : std::string(); }

    std::string selection_text(const ProbeSelection &s)
    {
        std::string t;
        if (s.windows)
            t += " windows " + std::to_string(s.windows->first) + "-" + std::to_string(s.windows->second);
        else if (s.seconds)
            t += " " + num(s.seconds->first) + "-" + num(s.seconds->second) + " s";
        if (!s.state.empty())
            t += " " + s.state;
        if (!s.motion.empty())
            t += " " + s.motion;
        if (!s.unknown.empty())
            t += " " + s.unknown;
        if (!s.producer.empty())
            t += " (" + s.producer + ")";
        return t;
    }

    const char *by_name(TermQuantity q) { return q == TermQuantity::Stiffness ? "stiffness" : "contribution"; }

    ProbeTable empty_table(const std::string &title)
    {
        ProbeTable t;
        t.title = title;
        t.notes.push_back("no rows in the selection: NOT MEASURED");
        return t;
    }

    // Two or more runs on one window (design D17): the first run's moment is the reference. Where the directions agree, the
    // change of each source's contribution and stiffness (largest change of contribution first); otherwise a flag and no
    // common ranking: each run stays in its own axes above.
    void add_run_comparison(ProbeTable &t, const std::vector<TermMoment> &moments)
    {
        std::vector<const TermMoment *> firsts;
        for (const TermMoment &m : moments)
        {
            const auto same = [&](const TermMoment *f)
            {
                return f->window == m.window && f->state == m.state && f->motion == m.motion && f->unknown == m.unknown && f->producer == m.producer &&
                       (m.window || (f->t0 == m.t0 && f->t1 == m.t1)); // the fit's moments: the same stretch
            };
            const auto ref = std::find_if(firsts.begin(), firsts.end(), same);
            if (ref == firsts.end())
            {
                firsts.push_back(&m);
                continue;
            }
            const TermMoment &a = **ref;
            if (a.run == m.run)
                continue;
            const DirectionCheck c = term_directions_agree(a, m);
            const std::string where = "window " + window_text(m) + " " + m.state + " " + m.motion + " " + m.unknown + ", " + a.run + " -> " + m.run;
            if (!c.comparable)
            {
                t.notes.push_back("FLAG " + where + ": " + c.why + (c.angle_deg ? " (" + num(*c.angle_deg) + " deg)" : "") +
                                  ": each run in its own axes, no common ranking");
                continue;
            }
            struct Change
            {
                std::string source;
                double contribution = 0.0;
                std::optional<double> stiffness;
            };
            std::vector<Change> changes;
            const auto find = [](const TermMoment &x, const std::string &name) -> const SourceReading *
            {
                for (const SourceReading &s : x.sources)
                    if (s.source == name)
                        return &s;
                return nullptr;
            };
            for (const TermMoment *x : {&a, &m})
                for (const SourceReading &s : x->sources)
                {
                    if (std::any_of(changes.begin(), changes.end(), [&](const Change &c2) { return c2.source == s.source; }))
                        continue;
                    const SourceReading *ra = find(a, s.source), *rb = find(m, s.source);
                    Change ch;
                    ch.source = s.source;
                    ch.contribution = (rb ? rb->contribution : 0.0) - (ra ? ra->contribution : 0.0);
                    if (ra && rb && ra->stiffness && rb->stiffness)
                        ch.stiffness = *rb->stiffness - *ra->stiffness;
                    changes.push_back(ch);
                }
            std::stable_sort(changes.begin(), changes.end(),
                             [](const Change &x, const Change &y) { return std::abs(x.contribution) > std::abs(y.contribution); });
            std::string line = where + " (directions " + num(*c.angle_deg) + " deg apart), change of contribution [" + m.unit + "] / stiffness:";
            for (const Change &ch : changes)
                line += " " + ch.source + " " + num(ch.contribution) + (ch.stiffness ? " / " + num(100.0 * *ch.stiffness) + " %" : "");
            t.notes.push_back(line);
        }
    }

    ProbeTable table_action(const ProbeSelection &s, const std::vector<ProbeRow> &rows)
    {
        const std::vector<TermMoment> moments = term_moments(rows, filter_of(s));
        const std::string title = "per-term table" + selection_text(s);
        if (moments.empty())
            return empty_table(title);
        ProbeTable t;
        t.title = title;
        t.columns = {"run", "window", "state", "motion", "unknown", "source", "weight", "pull", "stiffness", "contribution", "unit"};
        double worst = 0.0;
        for (const TermMoment &m : moments)
        {
            for (const SourceReading &r : m.sources)
                t.rows.push_back({m.run, window_text(m), m.state, m.motion, m.unknown, r.source, num(r.weight), r.pull ? num(*r.pull) : "no pull",
                                  r.stiffness ? percent(r.stiffness) : "", num(r.contribution), m.unit});
            t.rows.push_back({m.run, window_text(m), m.state, m.motion, m.unknown, "(net)", "", "", "", num(m.net), m.unit});
            if (m.table_net)
                worst = std::max(worst, std::abs(*m.table_net - m.net) / std::max(1e-12, std::abs(*m.table_net)));
        }
        t.notes.push_back("stiffness = w / sum(w): what holds the window along the motion; contribution = w p / sum(w): what "
                          "pushes it (the contributions add up to the net); only the sources in the solve's total");
        t.notes.push_back("the net against the table's own total pull: largest relative difference " + num(worst) +
                          " (the table's 9 digits)");
        add_run_comparison(t, moments);
        return t;
    }

    double median(std::vector<double> v)
    {
        if (v.empty())
            return std::numeric_limits<double>::quiet_NaN();
        std::sort(v.begin(), v.end());
        const size_t n = v.size();
        return n % 2 ? v[n / 2] : 0.5 * (v[n / 2 - 1] + v[n / 2]);
    }

    // The odometry table over a range, per state, motion, unknown and source (the former tools/window_terms.py summary): in
    // how many windows the source holds the window most (largest weight), its median hold 1 / sqrt(w) (a sigma), its median
    // and largest pull; and the remaining step, the total's pull (near zero where the terms balance).
    ProbeTable summary_action(const ProbeSelection &s, const std::vector<ProbeRow> &rows)
    {
        const std::vector<TermMoment> moments = term_moments(rows, filter_of(s));
        const std::string title = "per-term summary" + selection_text(s);
        if (moments.empty())
            return empty_table(title);
        struct Source
        {
            int strongest = 0;
            std::vector<double> holds, pulls;
        };
        struct Group
        {
            std::string state, motion, unknown, unit;
            int windows = 0;
            std::vector<std::string> order;
            std::map<std::string, Source> sources;
            std::vector<double> remaining;
        };
        std::vector<Group> groups;
        for (const TermMoment &m : moments)
        {
            if (m.motion == "share")
                continue;
            auto g = std::find_if(groups.begin(), groups.end(), [&](const Group &x)
                                  { return x.state == m.state && x.motion == m.motion && x.unknown == m.unknown; });
            if (g == groups.end())
            {
                groups.push_back({m.state, m.motion, m.unknown, m.unit});
                g = groups.end() - 1;
            }
            g->windows++;
            if (m.table_net)
                g->remaining.push_back(*m.table_net);
            const SourceReading *top = nullptr;
            for (const SourceReading &r : m.sources)
            {
                if (!g->sources.count(r.source))
                    g->order.push_back(r.source);
                Source &src = g->sources[r.source];
                if (r.weight && *r.weight > 0.0)
                    src.holds.push_back(1.0 / std::sqrt(*r.weight));
                if (r.pull)
                    src.pulls.push_back(*r.pull);
                if (r.weight && (!top || *r.weight > *top->weight))
                    top = &r;
            }
            if (top)
                g->sources[top->source].strongest++;
        }
        ProbeTable t;
        t.title = title;
        t.columns = {"state", "motion", "unknown", "source", "windows", "holds_most", "median_hold", "median_pull", "largest_pull", "unit"};
        for (Group &g : groups)
        {
            std::stable_sort(g.order.begin(), g.order.end(),
                             [&](const std::string &a, const std::string &b)
                             {
                                 // a source without weight (no hold) goes last; NaN must not enter the comparison
                                 const double ha = median(g.sources[a].holds), hb = median(g.sources[b].holds);
                                 if (std::isnan(ha) || std::isnan(hb))
                                     return !std::isnan(ha) && std::isnan(hb);
                                 return ha < hb;
                             });
            for (const std::string &name : g.order)
            {
                const Source &src = g.sources.at(name);
                double largest = std::numeric_limits<double>::quiet_NaN();
                for (double p : src.pulls)
                    if (!(std::abs(p) <= std::abs(largest)))
                        largest = p;
                t.rows.push_back({g.state, g.motion, g.unknown, name, std::to_string(g.windows), std::to_string(src.strongest),
                                  num(median(src.holds)), num(median(src.pulls)), num(largest), g.unit});
            }
            if (!g.remaining.empty())
            {
                double largest = 0.0;
                for (double v : g.remaining)
                    largest = std::max(largest, std::abs(v));
                t.notes.push_back(g.state + " " + g.motion + " " + g.unknown + ": remaining step (the total's pull) median " + num(median(g.remaining)) +
                                  ", largest |" + num(largest) + "| " + g.unit);
            }
        }
        t.notes.push_back("hold = 1 / sqrt(weight), a sigma in m (turn deg): the smallest holds the most; sorted by median hold; the pull is one "
                          "linear step with everything else held");
        return t;
    }

    ProbeTable who_action(const ProbeSelection &s, const std::vector<ProbeRow> &rows)
    {
        const std::vector<TermMoment> moments = term_moments(rows, filter_of(s));
        const std::string title = std::string("who holds and who pushes") + selection_text(s);
        if (moments.empty())
            return empty_table(title);
        ProbeTable t;
        t.title = title;
        t.columns = {"producer", "run", "state", "motion", "unknown", "source", "stiffness", "contribution", "of_net", "net", "unit", "role"};
        if (!term_quantity_recorded(moments, s.by))
            t.notes.push_back(kNoStiffness);
        // the unknowns asked for that no moment holds (a reading that is not there is named, never zero)
        std::string missing;
        for (const char *u : probe_unknowns())
            if ((s.unknown.empty() || s.unknown == u) &&
                std::none_of(moments.begin(), moments.end(), [&](const TermMoment &m) { return m.unknown == u; }))
                missing += (missing.empty() ? "" : ", ") + std::string(u);
        if (!missing.empty())
            t.notes.push_back("NOT MEASURED (no rows): " + missing);
        for (const WhoLine &l : term_who(moments, s.by))
            t.rows.push_back({l.producer, l.run, l.state, l.motion, l.unknown, l.source, percent(l.stiffness), num(l.contribution),
                              l.net != 0.0 ? num(l.contribution / l.net) : "", num(l.net), l.unit, l.role});
        t.notes.push_back(std::string("sorted by ") + by_name(s.by) +
                          "; stiffness pooled over the moments (sum of a source's weights over the sum of all), contribution "
                          "summed over the solves (a table window is one solve; the fit's shares are means per node)");
        t.notes.push_back("role: pushes (its contribution has the net's sign), against (the opposite sign), holds (no push beyond "
                          "1 mm / 0.01 deg, at least 10 % of the stiffness); the fit's share rows have no stiffness");
        return t;
    }

    ProbeTable fights_action(const ProbeSelection &s, const std::vector<ProbeRow> &rows)
    {
        const std::vector<TermMoment> moments = term_moments(rows, filter_of(s));
        const std::string title = std::string("fights") + selection_text(s);
        if (moments.empty())
            return empty_table(title);
        const std::vector<FightLine> lines = term_fights(moments);
        ProbeTable t;
        t.title = title;
        t.columns = {"run", "solve", "t0", "t1", "motion", "unknown", "pushes", "push", "holds", "hold", "net", "unit", "fight"};
        for (size_t i = 0; i < lines.size() && int(i) < s.top; i++)
        {
            const FightLine &l = lines[i];
            const TermMoment &m = *l.moment;
            t.rows.push_back({m.run, m.solve, num(m.t0), num(m.t1), m.motion, m.unknown, l.pushes, num(l.push), l.holds, num(l.hold), num(m.net),
                              m.unit, num(l.fight)});
        }
        t.notes.push_back("fight = min(|push|, |hold|) / max(|net|, floor), floor 1 mm for a move and 0.01 deg for a turn; "
                          "push and hold are the largest positive and negative contributions; largest first");
        t.notes.push_back(std::to_string(lines.size()) + " fighting moments of " + std::to_string(moments.size()));
        return t;
    }

    ProbeTable dominates_action(const ProbeSelection &s, const std::vector<ProbeRow> &rows)
    {
        const std::vector<TermMoment> moments = term_moments(rows, filter_of(s));
        const std::string title = "where " + s.source + " dominates by " + by_name(s.by) + selection_text(s);
        if (moments.empty())
            return empty_table(title);
        const std::vector<DominatesLine> lines = term_dominates(moments, s.source, s.by, s.least);
        ProbeTable t;
        t.title = title;
        if (!term_quantity_recorded(moments, s.by))
            t.notes.push_back(kNoStiffness);
        t.columns = {"run", "solve", "t0", "t1", "motion", "unknown", "part", "stiffness", "contribution", "net", "unit"};
        for (size_t i = 0; i < lines.size() && int(i) < s.top; i++)
        {
            const DominatesLine &l = lines[i];
            const TermMoment &m = *l.moment;
            t.rows.push_back({m.run, m.solve, num(m.t0), num(m.t1), m.motion, m.unknown, num(l.part), percent(l.stiffness), num(l.contribution),
                              num(m.net), m.unit});
        }
        t.notes.push_back(std::string("part: ") +
                          (s.by == TermQuantity::Stiffness ? "its stiffness share" : "|contribution| over the sum of all |contributions|") +
                          "; listed where " + s.source + " is the largest and part >= " + num(s.least) + "; " +
                          std::to_string(lines.size()) + " moments");
        const std::vector<std::string> sources = term_sources(moments);
        if (std::find(sources.begin(), sources.end(), s.source) == sources.end())
        {
            std::string all;
            for (const std::string &n : sources)
                all += (all.empty() ? "" : ", ") + n;
            t.notes.push_back("source '" + s.source + "': no rows (NOT MEASURED); the sources are: " + all);
        }
        return t;
    }

    bool parse_range(const std::string &text, double &a, double &b)
    {
        const size_t dash = text.find('-', 1); // a leading minus is a sign
        try
        {
            size_t used = 0;
            if (dash == std::string::npos)
            {
                a = b = std::stod(text, &used);
                return used == text.size() && std::isfinite(a);
            }
            a = std::stod(text.substr(0, dash), &used);
            if (used != dash)
                return false;
            const std::string rest = text.substr(dash + 1);
            b = std::stod(rest, &used);
            return used == rest.size() && std::isfinite(a) && std::isfinite(b) && a <= b;
        }
        catch (const std::exception &)
        {
            return false;
        }
    }
}

const std::vector<ProbeAction> &probe_actions()
{
    static const std::vector<ProbeAction> actions = {
        {"summary", "the per-term table over a range: who holds most, median hold and pull, the remaining step", "window_terms",
         [](const ProbeRow &r) { return r.probe == "window_terms"; }, false, summary_action},
        {"table", "one window's per-term table: each source's weight, pull, stiffness share and contribution", "window_terms or share", term_row,
         false, table_action},
        {"who", "who holds and who pushes, per state, motion and unknown, over the selection", "window_terms or share", term_row, false,
         who_action},
        {"fights", "where sources push in opposite directions, largest fight first", "window_terms or share", term_row, false, fights_action},
        {"dominates", "where one source (--source) is the largest by stiffness or contribution", "window_terms or share", term_row, true,
         dominates_action},
    };
    return actions;
}

const ProbeAction *find_probe_action(const std::string &name)
{
    for (const ProbeAction &a : probe_actions())
        if (a.name == name)
            return &a;
    return nullptr;
}

std::string probe_usage()
{
    std::ostringstream s;
    s << "usage: dMapper-cmd --probe <action> <input>... [--windows a-b] [--seconds t0-t1] [--state guess|result]\n"
         "       [--motion shift|stretch|curve|turn] [--unknown along|side|up|roll|pitch|yaw] [--by stiffness|contribution]\n"
         "       [--source <name>] [--producer <name>] [--min <part>] [--top <n>] [--csv]\n"
         "an input is a result folder (its window_terms.csv or probe_rows.csv), a window_terms.csv or a probe_rows.csv\n"
         "actions:\n";
    for (const ProbeAction &a : probe_actions())
        s << "  " << std::left << std::setw(10) << a.name << a.summary << "\n";
    s << "  " << std::left << std::setw(10) << "report"
      << "the report of one run: places to check, what held and pushed there, what the later stages did\n"
      << "            " << report_usage();
    return s.str();
}

ProbeCommand parse_probe_command(const std::vector<std::string> &args)
{
    ProbeCommand c;
    if (args.empty())
    {
        c.error = "no action given";
        return c;
    }
    c.action = find_probe_action(args[0]);
    if (!c.action)
    {
        c.error = "unknown action '" + args[0] + "'";
        return c;
    }
    ProbeSelection &s = c.selection;
    static const std::set<std::string> states = {"guess", "result"};
    static const std::set<std::string> motions = {"shift", "stretch", "curve", "turn", "share"};
    for (size_t i = 1; i < args.size(); i++)
    {
        const std::string &a = args[i];
        if (a.size() > 1 && a[0] == '-' && a[1] != '-')
        {
            c.error = "unknown option " + a + " (options start with --)";
            return c;
        }
        if (a.rfind("--", 0) != 0)
        {
            s.inputs.push_back(a);
            continue;
        }
        if (a == "--csv")
        {
            s.csv = true;
            continue;
        }
        if (i + 1 >= args.size())
        {
            c.error = "option " + a + " needs a value";
            return c;
        }
        const std::string &v = args[++i];
        double lo = 0.0, hi = 0.0;
        if (a == "--windows")
        {
            if (!parse_range(v, lo, hi) || lo != std::floor(lo) || hi != std::floor(hi))
            {
                c.error = "--windows takes a window number or a range a-b, not '" + v + "'";
                return c;
            }
            s.windows = std::make_pair(int(lo), int(hi));
        }
        else if (a == "--seconds")
        {
            if (!parse_range(v, lo, hi))
            {
                c.error = "--seconds takes a time or a range t0-t1, not '" + v + "'";
                return c;
            }
            s.seconds = std::make_pair(lo, hi);
        }
        else if (a == "--state" && states.count(v))
            s.state = v;
        else if (a == "--motion" && motions.count(v))
            s.motion = v;
        else if (a == "--unknown" && std::find_if(probe_unknowns().begin(), probe_unknowns().end(),
                                                  [&](const char *u) { return v == u; }) != probe_unknowns().end())
            s.unknown = v;
        else if (a == "--source")
            s.source = v;
        else if (a == "--producer")
            s.producer = v;
        else if (a == "--by" && (v == "stiffness" || v == "contribution"))
            s.by = v == "stiffness" ? TermQuantity::Stiffness : TermQuantity::Contribution;
        else if (a == "--min" && parse_range(v, lo, hi) && lo == hi)
            s.least = lo;
        else if (a == "--top" && parse_range(v, lo, hi) && lo == hi && lo >= 1 && lo == std::floor(lo))
            s.top = int(lo);
        else
        {
            c.error = "unknown option or value: " + a + " " + v;
            return c;
        }
    }
    if (s.windows && s.seconds)
        c.error = "give --windows or --seconds, not both";
    else if (s.inputs.empty())
        c.error = "no input given";
    else if (c.action->needs_source && s.source.empty())
        c.error = "action " + c.action->name + " needs --source";
    return c;
}

std::optional<std::pair<int, int>> windows_of_seconds(const std::vector<ProbeRow> &rows, std::pair<double, double> seconds,
                                                      const std::string &producer)
{
    // each window's span [start, end): its rows' t0 to the next window's start (a window's points run up to it); the last
    // window to its rows' latest t1 (the travel direction rows carry the window's duration), else the one time t0
    std::map<int, std::pair<double, double>> span;
    for (const ProbeRow &r : rows)
    {
        if (!r.window || !r.t0 || (!producer.empty() && r.producer != producer))
            continue;
        auto [it, added] = span.try_emplace(*r.window, *r.t0, *r.t0);
        if (!added)
            it->second.first = std::min(it->second.first, *r.t0);
        if (r.t1 && *r.t1 > it->second.second)
            it->second.second = *r.t1;
    }
    for (auto it = span.begin(); it != span.end(); ++it)
    {
        const auto next = std::next(it);
        if (next != span.end())
            it->second.second = next->second.first;
    }
    const auto [a, b] = seconds;
    std::optional<std::pair<int, int>> out;
    for (const auto &[window, w] : span)
    {
        const bool covered = w.second > w.first ? (w.first <= b && w.second > a) : (a <= w.first && w.first <= b);
        if (!covered)
            continue;
        if (!out)
            out = std::make_pair(window, window);
        out->second = window;
    }
    return out;
}

void print_probe_table(const ProbeTable &t, std::ostream &out, bool csv)
{
    if (csv)
    {
        const auto field = [](const std::string &s)
        {
            if (s.find_first_of(",\"\n") == std::string::npos)
                return s;
            std::string q = "\"";
            for (char c : s)
                q += c == '"' ? std::string("\"\"") : std::string(1, c);
            return q + "\"";
        };
        const auto line = [&](const std::vector<std::string> &cells)
        {
            for (size_t c = 0; c < cells.size(); c++)
                out << (c ? "," : "") << field(cells[c]);
            out << "\n";
        };
        out << "# " << t.title << "\n";
        if (!t.columns.empty())
        {
            line(t.columns);
            for (const auto &row : t.rows)
                line(row);
        }
        for (const std::string &n : t.notes)
            out << "# " << n << "\n";
        return;
    }
    out << t.title << "\n";
    if (!t.columns.empty())
    {
        std::vector<size_t> width(t.columns.size());
        for (size_t c = 0; c < t.columns.size(); c++)
            width[c] = t.columns[c].size();
        for (const auto &row : t.rows)
            for (size_t c = 0; c < row.size() && c < width.size(); c++)
                width[c] = std::max(width[c], row[c].size());
        const auto line = [&](const std::vector<std::string> &cells)
        {
            for (size_t c = 0; c < cells.size(); c++)
                out << (c ? "  " : "") << std::left << std::setw(int(width[c])) << cells[c];
            out << "\n";
        };
        line(t.columns);
        for (const auto &row : t.rows)
            line(row);
    }
    for (const std::string &n : t.notes)
        out << "  " << n << "\n";
}

int run_probe_command(const std::vector<std::string> &args, const ProbeInputLoader &load, std::ostream &out, std::ostream &err)
{
    ProbeCommand c = parse_probe_command(args);
    if (!c.error.empty())
    {
        err << "dMapper --probe: " << c.error << "\n" << probe_usage();
        return 2;
    }
    std::vector<ProbeRow> rows;
    std::map<std::pair<std::string, std::string>, std::string> run_input; // (producer, run) -> the input it came from
    for (const std::string &input : c.selection.inputs)
    {
        std::vector<ProbeRow> got;
        try
        {
            got = load(input);
        }
        catch (const std::exception &e)
        {
            err << "dMapper --probe " << c.action->name << ": " << e.what() << "\n";
            return 1;
        }
        if (std::none_of(got.begin(), got.end(), c.action->accepts))
        {
            std::set<std::string> probes;
            for (const ProbeRow &r : got)
                probes.insert(r.probe);
            std::string held;
            for (const std::string &p : probes)
                held += (held.empty() ? "" : ", ") + p;
            err << "dMapper --probe " << c.action->name << ": " << input << " holds no rows of " << c.action->reads
                << " (it holds: " << (held.empty() ? "nothing" : held) << ")\n";
            return 1;
        }
        // two inputs of one run name would be merged into one run, and their comparison skipped
        std::set<std::pair<std::string, std::string>> names;
        for (const ProbeRow &r : got)
            names.insert({r.producer, r.run});
        for (const auto &name : names)
        {
            const auto [it, added] = run_input.try_emplace(name, input);
            if (!added)
            {
                err << "dMapper --probe " << c.action->name << ": " << it->second << " and " << input << " both hold run '" << name.second
                    << "' (" << name.first << "); give runs of different names (a run is named after its result folder or table file)\n";
                return 1;
            }
        }
        rows.insert(rows.end(), std::make_move_iterator(got.begin()), std::make_move_iterator(got.end()));
    }
    ProbeSelection &s = c.selection;
    std::string resolved;
    if (s.seconds)
    {
        if (const auto w = windows_of_seconds(rows, *s.seconds, s.producer))
        {
            s.windows = w;
            resolved = num(s.seconds->first) + "-" + num(s.seconds->second) + " s = windows " + std::to_string(w->first) + "-" +
                       std::to_string(w->second);
        }
    }
    ProbeTable t = c.action->run(s, rows);
    if (!resolved.empty())
        t.notes.insert(t.notes.begin(), resolved);
    print_probe_table(t, out, s.csv);
    return 0;
}
