#include "report_command.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <map>
#include <sstream>

namespace
{
    std::string fixed(double v, int digits)
    {
        std::ostringstream s;
        s << std::fixed << std::setprecision(digits) << v;
        return s.str();
    }

    // for the CSV: reads back exactly
    std::string num(double v)
    {
        std::ostringstream s;
        s << std::setprecision(17) << v;
        return s.str();
    }

    std::string csv_field(const std::string &s)
    {
        if (s.find_first_of(",\"\n") == std::string::npos)
            return s;
        std::string q = "\"";
        for (char c : s)
            q += c == '"' ? std::string("\"\"") : std::string(1, c);
        return q + "\"";
    }

    const ResultWindow *window_of(const RunResult &r, int number)
    {
        for (const ResultWindow &w : r.windows)
            if (w.window == number)
                return &w;
        return nullptr;
    }

    std::string kind_name(const ReportPlace &p)
    {
        return p.kind != PlaceKind::WeakRun ? "flagged windows" : p.held_by_pattern ? "held by the surface pattern" : "weak run";
    }

    std::string place_line(const RunResult &r, const ReportPlace &p)
    {
        std::ostringstream s;
        const ResultWindow *a = window_of(r, p.first_window);
        const ResultWindow *b = window_of(r, p.last_window);
        s << p.id << "  " << kind_name(p) << ", windows " << p.first_window << "-" << p.last_window;
        if (a && b)
            s << ", t " << fixed(a->time_s, 1) << "-" << fixed(b->time_s + b->duration_s, 1) << " s";
        if (p.group == 1)
            s << ", holds a window bent severely";
        if (p.kind == PlaceKind::WeakRun)
            s << "; " << p.weak_windows << " weak windows, sigma along the axis " << fixed(p.sigma_m, 2) << " m, axis (" << fixed(p.axis.x(), 2)
              << ", " << fixed(p.axis.y(), 2) << ", " << fixed(p.axis.z(), 2) << ")";
        if (p.flagged_windows > 0)
        {
            s << "; flagged windows " << p.flagged_windows << " (";
            bool first = true;
            for (const auto &[n, name] : {std::pair<int, const char *>{p.bent_severely, "bent severely"}, {p.bent, "bent"}, {p.fast, "fast"},
                                          {p.bias_high, "bias high"}, {p.time_limit, "time limit"}})
                if (n > 0)
                {
                    s << (first ? "" : ", ") << name << " " << n;
                    first = false;
                }
            s << ")";
        }
        s << "; largest bend " << fixed(p.largest_bend_deg, 2) << " deg"
          << (p.bent == 0 && p.bent_severely == 0 ? " (no window flagged bent)" : "");
        return s.str();
    }

    struct Ranking
    {
        const char *name, *unit;
        const std::vector<ReportObservation> *list;
        int digits;
    };
    std::vector<Ranking> rankings(const ReportPlaces &p)
    {
        return {{"jump along the weak axis / its sigma (sigma from the diagonal)", "", &p.jump, 2},
                {"velocity chi-square", "", &p.chi2, 2},
                {"largest bend", "deg", &p.bend, 2},
                {"information ratio, smallest first", "", &p.ratio, 4}};
    }
    std::string ranking_key(int k)
    {
        static const char *keys[] = {"jump_along_weak_axis", "velocity_chi2", "largest_bend_deg", "information_ratio"};
        return keys[k];
    }
    constexpr int kPerRanking = 5;

    std::string who_text(const std::vector<WhoLine> &lines, bool stiffness, size_t n)
    {
        std::ostringstream s;
        for (size_t k = 0; k < lines.size() && k < n; k++)
        {
            const WhoLine &l = lines[k];
            s << (k ? "; " : "") << l.source << " [" << term_source_group(l.source) << "] ";
            if (stiffness)
                s << (l.stiffness ? fixed(100.0 * *l.stiffness, 0) + " %" : std::string("-"));
            else
                s << (l.unit == "m" ? fixed(1000.0 * l.contribution, 2) + " mm" : fixed(l.contribution, 3) + " " + l.unit);
        }
        return s.str();
    }
}

RunReport make_run_report(const RunResult &result, int top)
{
    RunReport rep;
    rep.result = &result;
    rep.top = top;
    const LoopOdometryRule rule = loop_odometry_rule(result.settings);
    rep.places = find_report_places(result.windows, rule, result.solver_readings ? &*result.solver_readings : nullptr);
    for (size_t k = 0; k < rep.places.places.size() && int(k) < top; k++)
        rep.terms.push_back(place_terms(result.term_rows, rep.places.places[k]));
    rep.later = later_stages(result);
    for (const std::string &n : result.not_recorded)
        if (n.rfind("the log (none named", 0) != 0) // named below, with what it would give
            rep.not_measured.push_back(n);
    if (!rep.later.moved_not_measured.empty())
        rep.not_measured.push_back("the hand-off to final distance: " + rep.later.moved_not_measured);
    if (!result.log_given)
        rep.not_measured.push_back(std::string(rep.later.loop_from_results ? "" : "the loop edges applied, ") +
                                   "the passage fit's outcome and the stage durations (no log in the folder and none named; --log <file>)");
    if (rep.later.loop_outcome == "applied" && !rep.later.edges_consistent)
        rep.not_measured.push_back("the loop edges applied: the edges read from the log do not add up to its count; listed as read");
    if (result.recording.empty())
        rep.not_measured.push_back("which recording it was (no window record of this run, one from before 2026-12-24, or its files could not be hashed)");
    rep.not_measured.push_back("part 3, the sentences (built with the result view, design D33)");
    return rep;
}

// what the loop closure's part was read from
static std::string loop_source(const LaterStages &l)
{
    return l.loop_from_results ? "the results file" : "the log";
}

// part 1: the run
static void print_run_identity(const RunResult &r, std::ostream &out)
{
    out << "\n1. THE RUN\n";
    out << "  settings version " << (r.settings_version.empty() ? "not recorded" : r.settings_version) << ", " << r.windows.size()
        << " windows";
    if (!r.windows.empty())
        out << ", " << fixed(r.windows.back().time_s + r.windows.back().duration_s, 1) << " s";
    out << "\n";
    if (!r.windows_from.empty())
        out << "  windows read from " << r.windows_from << "\n";
    for (const RecordedFile &f : r.recording)
        out << "  recording: " << f.role << " " << f.name << ", " << f.bytes << " bytes, sha256 " << f.sha256 << "\n";
    if (r.log_given)
        for (const std::string &line : r.log_lines)
            if (line.find("stage durations") != std::string::npos)
                out << "  from the log: " << line.substr(line.find("stage durations")) << "\n";
}

// how far the later stages moved one place, and the loop edges at it
static void print_place_moved(const LaterStages &l, const ReportPlace &pl, std::ostream &out)
{
    const PlaceMoved pm = place_moved(l, pl);
    out << "  " << pl.id << ": ";
    if (pm.before_m && pm.after_m)
        out << fixed(*pm.before_m, 2) << " m before, " << fixed(*pm.after_m, 2) << " m after (change " << (*pm.after_m >= *pm.before_m ? "+" : "")
            << fixed(*pm.after_m - *pm.before_m, 2) << " m)";
    else
        out << "before " << (pm.before_m ? fixed(*pm.before_m, 2) + " m" : std::string("not measured")) << ", after "
            << (pm.after_m ? fixed(*pm.after_m, 2) + " m" : std::string("not measured"));
    if (pm.largest_step_m)
        out << "; largest step " << fixed(*pm.largest_step_m, 2) << " m at w" << pm.step_window;
    if (pm.peak_m)
        out << "; peak " << fixed(*pm.peak_m, 4) << " m at w" << pm.peak_window;
    if (l.loop_outcome == "applied")
    {
        const std::vector<LoopEdgeApplied> at = edges_at(l, pl);
        out << "; loop edges applied here (read from " << loop_source(l) << "): " << at.size();
        for (const LoopEdgeApplied &e : at)
            out << " [segments " << e.segment_i << (e.cross_floor ? "=>" : "->") << e.segment_j << ": windows " << e.first_i << "-"
                << e.last_i << " / " << e.first_j << "-" << e.last_j << "]";
    }
    out << "\n";
}

// part 5: the later stages
static void print_later_stages(const RunReport &rep, std::ostream &out)
{
    out << "\n5. WHAT THE LATER STAGES DID (how far the map was moved, not an error against the truth)\n";
    const LaterStages &l = rep.later;
    if (!l.moved_not_measured.empty())
        out << "  hand-off to final distance: not measured (" << l.moved_not_measured << ")\n";
    else
    {
        out << "  the distance between the odometry's hand-off and the final trajectory, per window. A distance that is the same before\n"
               "  and after a place was carried in from earlier; where it changes, the later stages moved the map.\n";
        const std::vector<WindowStep> steps = moved_steps(l);
        out << "  largest changes from one window to the next (over " << steps.size() << " steps):";
        for (size_t k = 0; k < steps.size() && k < 8; k++)
            out << (k ? "," : "") << " w" << steps[k].window << " " << fixed(steps[k].step_m, 2) << " m";
        out << "\n";
        for (size_t k = 0; k < rep.places.places.size() && int(k) < rep.top; k++)
            print_place_moved(l, rep.places.places[k], out);
    }
    if (l.loop_outcome.empty())
        out << "  loop closure: " << (rep.result->settings.use_loop_closure ? "not read (no log named)" : "switched off in the settings") << "\n";
    else
    {
        out << "  loop closure (read from " << loop_source(l) << "): " << l.loop_outcome;
        if (l.loop_outcome == "applied")
            out << ", " << l.applied.size() << " edges" << (l.edges_consistent ? "" : " (the log's count: " + (l.logged_count ? std::to_string(*l.logged_count) : std::string("none")) + ")");
        out << (l.held_level ? "; the walk levelled by gravity" : "") << "\n";
    }
    out << "  passage fit" << (l.log_read ? " (read from the log): " + (l.passage_summary.empty() ? "no summary line" : l.passage_summary) : ": not read (no log named)")
        << "\n";
}

void print_run_report(const RunReport &rep, std::ostream &out)
{
    const RunResult &r = *rep.result;
    const ReportPlaces &p = rep.places;
    out << "REPORT OF ONE RUN: " << r.run << "\n";
    print_run_identity(r, out);

    out << "\n2. WHERE: places to check (" << p.places.size() << "; the order of design D34";
    if (int(p.places.size()) > rep.top)
        out << "; the first " << rep.top << " shown";
    out << ")\n";
    out << "  evidence: weak runs " << p.weak_runs << ", flagged windows " << p.flagged_windows << ", windows stopped by the time limit "
        << p.time_limited_windows << "; weak runs from "
        << (p.solver_readings ? "the solver's own readings" : "the feature table's readings (the loop closure's own may differ)") << "\n";
    const ReportCoverage &c = p.coverage;
    out << "  coverage: readable windows " << c.readable << " of " << c.windows << "; flags measured: bent " << c.bent_measured << ", bent severely "
        << c.bent_severely_measured << ", fast " << c.fast_measured << ", bias high " << c.bias_high_measured << " of " << c.windows << "\n";
    if (p.places.empty())
        out << "  no place to check: weak runs 0, flagged windows 0, windows stopped by the time limit 0\n";
    for (size_t k = 0; k < p.places.size() && int(k) < rep.top; k++)
        out << "  " << k + 1 << ". " << place_line(r, p.places[k]) << "\n";
    // what the display count hides: the flagged windows in places that are not shown
    for (size_t k = rep.top; k < p.places.size(); k++)
        if (p.places[k].flagged_windows > 0)
            out << "  not shown, with flagged windows: " << k + 1 << ". " << place_line(r, p.places[k]) << "\n";
    out << "  ranked observations (not places; each names the place it lies in, follows within " << kAttachWindows
        << " windows or directly precedes; a place that is not shown above has its rank):\n";
    const auto place_note = [&](const ReportObservation &o) -> std::string
    {
        if (o.place.empty())
            return "no place";
        std::string note = (o.attached ? "after " : o.before ? "before " : "in ") + o.place;
        for (size_t k = rep.top; k < p.places.size(); k++)
            if (p.places[k].id == o.place)
                note += ", not shown: rank " + std::to_string(k + 1);
        return note;
    };
    const std::vector<Ranking> ranks = rankings(p);
    const int ranked[] = {c.jump_ranked, c.chi2_ranked, c.bend_ranked, c.ratio_ranked};
    for (size_t k = 0; k < ranks.size(); k++)
    {
        out << "    " << ranks[k].name << " (over " << ranked[k] << " windows):";
        for (int j = 0; j < kPerRanking && j < int(ranks[k].list->size()); j++)
        {
            const ReportObservation &o = (*ranks[k].list)[j];
            out << (j ? "," : "") << " w" << o.window << " " << fixed(o.value, ranks[k].digits) << (*ranks[k].unit ? std::string(" ") + ranks[k].unit : "")
                << " (" << place_note(o) << ")";
        }
        out << "\n";
    }

    out << "\n3. WHAT WAS MEASURED, IN PLAIN WORDS: not in this version (built with the result view)\n";

    out << "\n4. WHAT HELD AND WHAT PUSHED (the per-term tool's who and fights; result state, the stretch of each window)\n";
    if (!r.terms_recorded)
        out << "  not recorded: the run was made without the per-term table\n";
    else
        for (const PlaceTerms &t : rep.terms)
        {
            out << "  " << t.place << ":";
            if (!t.recorded)
            {
                out << " no per-term rows for its windows\n";
                continue;
            }
            out << "\n";
            for (const PlaceDirectionTerms &d : t.directions)
            {
                out << "    " << std::left << std::setw(6) << d.unknown << std::right << " largest holder, per window:";
                for (size_t k = 0; k < d.largest_holder.size(); k++)
                    out << (k ? "," : "") << " " << d.largest_holder[k].first << " in " << d.largest_holder[k].second;
                out << " of " << d.moments << " windows\n";
                out << "           holds, weights pooled over the " << d.moments << " windows: " << who_text(d.by_stiffness, true, 3) << "\n";
                out << "           pushes, summed over the " << d.moments << " windows: " << who_text(d.by_contribution, false, 3) << "\n";
                out << "           fights in " << d.fighting << " of " << d.moments << " windows";
                if (d.largest_fight)
                    out << "; largest at " << d.largest_fight_window << ": " << d.largest_fight->pushes << " "
                        << fixed(1000.0 * d.largest_fight->push, 2) << " mm against " << d.largest_fight->holds << " "
                        << fixed(1000.0 * d.largest_fight->hold, 2) << " mm";
                out << "\n";
            }
        }

    print_later_stages(rep, out);

    out << "\n6. WHAT THE REPORT COULD NOT MEASURE, AND ITS SCOPE\n";
    for (const std::string &n : rep.not_measured)
        out << "  not measured: " << n << "\n";
    out << "  scope: the report says where the run was weak and what the windows relied on there; it does not say where the true "
           "wall is, and a section without a warning is not thereby right.\n";
}

// what the windows were read from, and the recording's hashes, as the CSV's lines
template <class Line>
static void csv_run_sources(const RunResult &r, const Line &line)
{
    line(1, "", "", "windows_from", r.windows_from, "");
    for (const RecordedFile &f : r.recording)
        line(1, "", "", "recording_" + f.role + "_sha256", f.sha256, "");
}

// part 5, as the CSV's lines
template <class Line>
static void csv_later_stages(const RunReport &rep, const Line &line)
{
    for (size_t k = 0; k < rep.places.places.size(); k++)
    {
        const PlaceMoved pm = place_moved(rep.later, rep.places.places[k]);
        if (pm.before_m)
            line(5, rep.places.places[k].id, "", "hand_off_to_final_before", num(*pm.before_m), "m");
        if (pm.after_m)
            line(5, rep.places.places[k].id, "", "hand_off_to_final_after", num(*pm.after_m), "m");
        if (pm.largest_step_m)
            line(5, rep.places.places[k].id, std::to_string(pm.step_window), "hand_off_to_final_largest_step", num(*pm.largest_step_m), "m");
    }
    for (const WindowMoved &m : rep.later.moved)
        if (m.distance_m)
            line(5, "", std::to_string(m.window), "hand_off_to_final", num(*m.distance_m), "m");
    if (!rep.later.loop_outcome.empty())
    {
        const std::string from = rep.later.loop_from_results ? "_from_results" : "_from_log";
        line(5, "", "", "loop_closure" + from, rep.later.loop_outcome, "");
        if (rep.later.held_level)
            line(5, "", "", "loop_closure_held_level" + from, "true", "");
        for (const LoopEdgeApplied &e : rep.later.applied)
            line(5, "", "", "loop_edge" + from, std::to_string(e.segment_i) + (e.cross_floor ? "=>" : "->") + std::to_string(e.segment_j), "");
    }
    if (rep.later.log_read)
        line(5, "", "", "passage_fit_from_log", rep.later.passage_summary, "");
}

void print_run_report_csv(const RunReport &rep, std::ostream &out)
{
    const RunResult &r = *rep.result;
    const ReportPlaces &p = rep.places;
    out << "part,place,window,item,value,unit\n";
    const auto line = [&](int part, const std::string &place, const std::string &window, const std::string &item, const std::string &value,
                          const std::string &unit)
    { out << part << "," << csv_field(place) << "," << window << "," << csv_field(item) << "," << csv_field(value) << "," << unit << "\n"; };
    line(1, "", "", "run", r.run, "");
    line(1, "", "", "settings_version", r.settings_version, "");
    line(1, "", "", "windows", std::to_string(r.windows.size()), "");
    csv_run_sources(r, line);
    line(2, "", "", "weak_runs_from", p.solver_readings ? "solver" : "table", "");
    line(2, "", "", "readable_windows", std::to_string(p.coverage.readable), "");
    for (size_t k = 0; k < p.places.size(); k++)
    {
        const ReportPlace &pl = p.places[k];
        line(2, pl.id, "", "rank", std::to_string(k + 1), "");
        line(2, pl.id, "", "kind", kind_name(pl), "");
        line(2, pl.id, "", "first_window", std::to_string(pl.first_window), "");
        line(2, pl.id, "", "last_window", std::to_string(pl.last_window), "");
        line(2, pl.id, "", "group", std::to_string(pl.group), "");
        if (pl.kind == PlaceKind::WeakRun)
        {
            line(2, pl.id, "", "weak_windows", std::to_string(pl.weak_windows), "");
            line(2, pl.id, "", "sigma_along_axis", num(pl.sigma_m), "m");
        }
        line(2, pl.id, "", "flagged_windows", std::to_string(pl.flagged_windows), "");
        line(2, pl.id, "", "largest_bend", num(pl.largest_bend_deg), "deg");
    }
    const std::vector<Ranking> ranks = rankings(p);
    for (size_t k = 0; k < ranks.size(); k++)
        for (int j = 0; j < kPerRanking && j < int(ranks[k].list->size()); j++)
        {
            const ReportObservation &o = (*ranks[k].list)[j];
            line(2, o.place, std::to_string(o.window), ranking_key(int(k)) + (o.attached ? "_after" : o.before ? "_before" : ""), num(o.value),
                 ranks[k].unit);
        }
    for (const PlaceTerms &t : rep.terms)
        for (const PlaceDirectionTerms &d : t.directions)
        {
            for (const WhoLine &w : d.by_stiffness)
                if (w.stiffness)
                    line(4, t.place, "", "stiffness_" + d.unknown + "_" + w.source, num(*w.stiffness), "1");
            for (const WhoLine &w : d.by_contribution)
                line(4, t.place, "", "contribution_summed_" + d.unknown + "_" + w.source, num(w.contribution), w.unit);
            for (const auto &[source, windows] : d.largest_holder)
                line(4, t.place, "", "largest_holder_windows_" + d.unknown + "_" + source, std::to_string(windows), "");
            line(4, t.place, "", "windows_" + d.unknown, std::to_string(d.moments), "");
            line(4, t.place, "", "fighting_" + d.unknown, std::to_string(d.fighting), "");
        }
    csv_later_stages(rep, line);
    for (const std::string &n : rep.not_measured)
        line(6, "", "", "not_measured", n, "");
}

std::string report_usage()
{
    return "usage: dMapper-cmd --probe report <result folder> [--params <file>] [--log <file>] [--top <n>] [--csv]\n";
}

int run_report_command(const std::vector<std::string> &args, const RunResultLoader &load, std::ostream &out, std::ostream &err)
{
    std::optional<std::filesystem::path> folder, params, log;
    int top = 10;
    bool csv = false;
    const auto usage_error = [&](const std::string &why)
    {
        err << "dMapper --probe report: " << why << "\n" << report_usage();
        return 2;
    };
    for (size_t k = 1; k < args.size(); k++)
    {
        const std::string &a = args[k];
        const auto value = [&]() -> std::optional<std::string>
        {
            if (k + 1 >= args.size())
                return std::nullopt;
            return args[++k];
        };
        if (a == "--csv")
            csv = true;
        else if (a == "--params" || a == "--log" || a == "--top")
        {
            const auto v = value();
            if (!v)
                return usage_error(a + " needs a value");
            if (a == "--params")
                params = *v;
            else if (a == "--log")
                log = *v;
            else
            {
                try
                {
                    size_t used = 0;
                    top = std::stoi(*v, &used);
                    if (used != v->size() || top < 1)
                        throw std::invalid_argument("");
                }
                catch (const std::exception &)
                {
                    return usage_error("--top needs a whole number of at least 1");
                }
            }
        }
        else if (!a.empty() && a[0] == '-')
            return usage_error("unknown option '" + a + "'");
        else if (folder)
            return usage_error("one result folder only ('" + a + "' is a second)");
        else
            folder = a;
    }
    if (!folder)
        return usage_error("no result folder given");
    RunResult result;
    try
    {
        result = load(*folder, params, log);
    }
    catch (const std::exception &e)
    {
        err << "dMapper --probe report: " << e.what() << "\n";
        return 1;
    }
    const RunReport rep = make_run_report(result, top);
    if (csv)
        print_run_report_csv(rep, out);
    else
        print_run_report(rep, out);
    return 0;
}
