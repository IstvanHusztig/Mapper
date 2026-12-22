#include "report_places.h"

#include <algorithm>
#include <cmath>
#include <map>

namespace
{
    bool flag(const ResultWindow &w, const char *column) { return w.text(column) == "TRIGGER"; }
    bool measured(const ResultWindow &w, const char *column)
    {
        const std::string t = w.text(column);
        return t == "TRIGGER" || t == "CLEAR";
    }

    std::optional<Eigen::Vector3d> vector3(const ResultWindow &w, const std::string &prefix, const std::string &suffix = "")
    {
        const auto x = w.value(prefix + "x" + suffix), y = w.value(prefix + "y" + suffix), z = w.value(prefix + "z" + suffix);
        if (!x || !y || !z)
            return std::nullopt;
        return Eigen::Vector3d(*x, *y, *z);
    }

    std::optional<double> largest_bend(const ResultWindow &w)
    {
        std::optional<double> out;
        for (const char *c : {"heading_bend_deg", "roll_bend_deg", "pitch_bend_deg"})
            if (const auto v = w.value(c))
                out = std::max(out.value_or(0.0), std::abs(*v));
        return out;
    }

    bool readable(const std::optional<WindowReadings> &x)
    {
        return x && std::isfinite(x->information_ratio) && std::isfinite(x->duration_s) && x->duration_s > 0.0 && x->placed_move.allFinite() &&
               x->weak_axis.allFinite() && !x->at_rest;
    }

    std::string place_id(int first, int last) { return "P" + std::to_string(first) + "-" + std::to_string(last); }
}

static ReportPlace weak_run_place(const LoopOdometryRun &r)
{
    ReportPlace p;
    p.kind = PlaceKind::WeakRun;
    p.first_window = r.first_window + 1;
    p.last_window = r.last_window + 1;
    p.weak_windows = r.weak_windows;
    p.held_by_pattern = held_by_pattern(r);
    p.sigma_m = r.sigma_m;
    p.axis = r.axis;
    p.duration_s = r.duration_s;
    return p;
}

// ReportPlace::group, the order of the list
static int place_group(const ReportPlace &p)
{
    if (p.bent_severely > 0)
        return 1;
    if (p.kind == PlaceKind::WeakRun && !p.held_by_pattern)
        return 2;
    return p.flagged_windows > 0 ? 3 : 4;
}

static bool by_sigma(int group) { return group == 2 || group == 4; }

std::vector<std::optional<WindowReadings>> table_readings(const std::vector<ResultWindow> &windows)
{
    const int n = windows.empty() ? 0 : windows.back().window;
    std::vector<std::optional<WindowReadings>> out(std::max(n, 0));
    for (const ResultWindow &w : windows)
    {
        if (w.window < 1)
            continue;
        const auto ratio = w.value("information_ratio");
        const auto axis = vector3(w, "weak_axis_");
        const auto move = vector3(w, "result_move_");
        const auto rest = w.value("at_rest");
        if (!ratio || !axis || !move || !rest)
            continue;
        WindowReadings r;
        r.information_ratio = *ratio;
        r.weak_axis = *axis;
        r.placed_move = *move;
        r.at_rest = *rest != 0.0;
        r.duration_s = w.duration_s;
        out[w.window - 1] = r;
    }
    return out;
}

ReportPlaces find_report_places(const std::vector<ResultWindow> &windows, const LoopOdometryRule &rule,
                                const std::vector<std::optional<WindowReadings>> *solver_readings)
{
    ReportPlaces out;
    const std::vector<std::optional<WindowReadings>> from_table = table_readings(windows);
    out.solver_readings = solver_readings != nullptr;
    const std::vector<std::optional<WindowReadings>> &readings = solver_readings ? *solver_readings : from_table;
    std::map<int, const ResultWindow *> by_number;
    for (const ResultWindow &w : windows)
        by_number[w.window] = &w;

    // coverage
    ReportCoverage &cov = out.coverage;
    cov.windows = int(windows.size());
    for (const ResultWindow &w : windows)
    {
        if (w.window >= 1 && w.window <= int(readings.size()) && readable(readings[w.window - 1]))
            cov.readable++;
        cov.bent_measured += measured(w, "verdict_bent");
        cov.bent_severely_measured += measured(w, "verdict_bent_severely");
        cov.fast_measured += measured(w, "verdict_fast");
        cov.bias_high_measured += measured(w, "verdict_bias_high");
    }

    // E1: the weak runs of the loop closure's own calculation (no segments: the runs only)
    const std::vector<LoopOdometryRun> runs = loop_odometry_step_information(readings, {}, rule).runs;
    out.weak_runs = int(runs.size());

    // E2, E3: flagged windows, grouped with a bridge of one window
    const auto flagged = [&](const ResultWindow &w)
    {
        return flag(w, "verdict_bent_severely") || flag(w, "verdict_bent") || flag(w, "verdict_fast") || flag(w, "verdict_bias_high") ||
               w.text("stop") == "time limit";
    };
    std::vector<std::pair<int, int>> flag_groups;
    for (const ResultWindow &w : windows)
    {
        if (!flagged(w))
            continue;
        out.flagged_windows++;
        out.time_limited_windows += w.text("stop") == "time limit";
        if (!flag_groups.empty() && w.window - flag_groups.back().second <= 2)
            flag_groups.back().second = w.window;
        else
            flag_groups.push_back({w.window, w.window});
    }

    // places: each weak run (window numbers = index + 1), with the flag groups that overlap or touch it merged in
    std::vector<ReportPlace> places;
    for (const LoopOdometryRun &r : runs)
        places.push_back(weak_run_place(r));
    // A flag group is cut where weak runs lie (their windows are theirs); each piece outside every run merges into the run
    // it touches (the run before it first), else it is a flag place. So no two places share a window, also where two
    // weak runs touch (an axis turn) or a bridged group spans the gap between two runs.
    const size_t n_runs = places.size();
    std::vector<std::pair<int, int>> run_ranges;
    for (const ReportPlace &p : places)
        run_ranges.push_back({p.first_window, p.last_window});
    const auto in_run = [&](int k)
    {
        for (const auto &[f, l] : run_ranges)
            if (k >= f && k <= l)
                return true;
        return false;
    };
    for (const auto &[first, last] : flag_groups)
        for (int a = first; a <= last;)
        {
            if (in_run(a))
            {
                a++;
                continue;
            }
            int b = a;
            while (b + 1 <= last && !in_run(b + 1))
                b++;
            ReportPlace *into = nullptr;
            for (size_t r = 0; r < n_runs && !into; r++)
                if (run_ranges[r].second == a - 1)
                    into = &places[r];
            for (size_t r = 0; r < n_runs && !into; r++)
                if (run_ranges[r].first == b + 1)
                    into = &places[r];
            if (into)
            {
                into->first_window = std::min(into->first_window, a);
                into->last_window = std::max(into->last_window, b);
            }
            else
            {
                ReportPlace p;
                p.kind = PlaceKind::Flags;
                p.first_window = a;
                p.last_window = b;
                places.push_back(p);
            }
            a = b + 1;
        }
    // the flags inside each place, its group and id
    for (ReportPlace &p : places)
    {
        for (int k = p.first_window; k <= p.last_window; k++)
        {
            const auto it = by_number.find(k);
            if (it == by_number.end())
                continue;
            const ResultWindow &w = *it->second;
            p.bent_severely += flag(w, "verdict_bent_severely");
            p.bent += flag(w, "verdict_bent");
            p.fast += flag(w, "verdict_fast");
            p.bias_high += flag(w, "verdict_bias_high");
            p.time_limit += w.text("stop") == "time limit";
            p.flagged_windows += flagged(w);
            if (const auto b = largest_bend(w))
                p.largest_bend_deg = std::max(p.largest_bend_deg, *b);
        }
        p.group = place_group(p);
        p.id = place_id(p.first_window, p.last_window);
    }
    std::sort(places.begin(), places.end(),
              [](const ReportPlace &a, const ReportPlace &b)
              {
                  if (a.group != b.group)
                      return a.group < b.group;
                  if (by_sigma(a.group))
                  {
                      if (a.sigma_m != b.sigma_m)
                          return a.sigma_m > b.sigma_m;
                  }
                  else
                  {
                      if (a.flagged_windows != b.flagged_windows)
                          return a.flagged_windows > b.flagged_windows;
                      if (a.largest_bend_deg != b.largest_bend_deg)
                          return a.largest_bend_deg > b.largest_bend_deg;
                  }
                  return a.first_window < b.first_window;
              });
    out.places = places;

    // the observations: each with the place it lies in, or follows within kAttachWindows
    const auto locate = [&](ReportObservation &o)
    {
        for (const ReportPlace &p : out.places)
            if (o.window >= p.first_window && o.window <= p.last_window)
            {
                o.place = p.id;
                o.attached = false;
                return;
            }
        // the nearest place it follows within kAttachWindows, or the place it directly precedes (the nearer of the two;
        // at equal distance the one it follows)
        int best = kAttachWindows + 1;
        for (const ReportPlace &p : out.places)
            if (o.window > p.last_window && o.window - p.last_window <= kAttachWindows && o.window - p.last_window < best)
            {
                best = o.window - p.last_window;
                o.place = p.id;
                o.attached = true;
                o.before = false;
            }
        if (best > 1)
            for (const ReportPlace &p : out.places)
                if (o.window == p.first_window - 1)
                {
                    o.place = p.id;
                    o.attached = false;
                    o.before = true;
                    break;
                }
    };
    for (const ResultWindow &w : windows)
    {
        const std::optional<WindowReadings> &rd = w.window >= 1 && w.window <= int(readings.size()) ? readings[w.window - 1] : std::nullopt;
        // the jump along the weak axis against the prior's sigma along it (from the per-axis sigmas)
        const auto start = vector3(w, "velocity_start_");
        const auto prior = vector3(w, "prepared_velocity_prior_", "_mps");
        const auto sigma = vector3(w, "prepared_velocity_prior_sigma_", "_mps");
        if (readable(rd) && start && prior && sigma && sigma->allFinite())
        {
            const Eigen::Vector3d a = rd->weak_axis.normalized();
            const double s = std::sqrt((a.array() * sigma->array()).square().sum());
            if (s > 0.0)
            {
                ReportObservation o;
                o.window = w.window;
                o.value = std::abs((*start - *prior).dot(a)) / s;
                out.jump.push_back(o);
            }
        }
        if (const auto chi2 = w.value("velocity_chi2"))
            out.chi2.push_back({w.window, *chi2, "", false});
        if (const auto b = largest_bend(w))
            out.bend.push_back({w.window, *b, "", false});
        if (readable(rd))
            out.ratio.push_back({w.window, rd->information_ratio, "", false});
    }
    const auto descending = [](const ReportObservation &a, const ReportObservation &b)
    { return a.value != b.value ? a.value > b.value : a.window < b.window; };
    const auto ascending = [](const ReportObservation &a, const ReportObservation &b)
    { return a.value != b.value ? a.value < b.value : a.window < b.window; };
    std::sort(out.jump.begin(), out.jump.end(), descending);
    std::sort(out.chi2.begin(), out.chi2.end(), descending);
    std::sort(out.bend.begin(), out.bend.end(), descending);
    std::sort(out.ratio.begin(), out.ratio.end(), ascending);
    for (auto *list : {&out.jump, &out.chi2, &out.bend, &out.ratio})
        for (ReportObservation &o : *list)
            locate(o);
    cov.jump_ranked = int(out.jump.size());
    cov.chi2_ranked = int(out.chi2.size());
    cov.bend_ranked = int(out.bend.size());
    cov.ratio_ranked = int(out.ratio.size());
    return out;
}
