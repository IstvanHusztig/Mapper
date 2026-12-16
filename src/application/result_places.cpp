#include "result_places.h"

#include "lm_solver.h"
#include "loop_closure.h"
#include "window_verdict.h"

#include <cmath>
#include <cstdio>
#include <map>
#include <sstream>

namespace
{
    std::string number(double v)
    {
        std::ostringstream s;
        s.precision(17);
        s << v;
        return s.str();
    }

    std::string clock(double s)
    {
        const long t = std::lround(std::max(s, 0.0));
        char text[32];
        if (t >= 3600)
            std::snprintf(text, sizeof(text), "%ld:%02ld:%02ld", t / 3600, (t / 60) % 60, t % 60);
        else
            std::snprintf(text, sizeof(text), "%ld:%02ld", t / 60, t % 60);
        return text;
    }

    std::string fixed(double v, int digits)
    {
        char text[32];
        std::snprintf(text, sizeof(text), "%.*f", digits, v);
        return text;
    }
}

std::vector<ResultWindow> result_windows_of(const std::vector<SavedWindow> &windows, double start_s)
{
    std::vector<ResultWindow> out;
    out.reserve(windows.size());
    for (const SavedWindow &w : windows)
    {
        ResultWindow r;
        r.window = w.window;
        r.time_s = w.first_time_s - start_s;
        r.duration_s = w.last_time_s - w.first_time_s;
        r.columns["duration_s"] = number(r.duration_s);
        if (w.verdict)
        {
            const WindowVerdict &v = *w.verdict;
            r.columns["verdict_bent"] = check_name(v.bent);
            r.columns["verdict_bent_severely"] = check_name(v.bent_severely);
            r.columns["verdict_fast"] = check_name(v.fast);
            r.columns["verdict_bias_high"] = check_name(v.bias_high);
            r.columns["stop"] = lm_stop_name(v.evidence.stop);
            const auto put = [&](const char *column, const std::optional<double> &value) {
                if (value)
                    r.columns[column] = number(*value);
            };
            put("heading_bend_deg", v.evidence.heading_bend_deg);
            put("roll_bend_deg", v.evidence.roll_bend_deg);
            put("pitch_bend_deg", v.evidence.pitch_bend_deg);
            put("velocity_chi2", v.evidence.velocity_chi2);
        }
        if (w.readings)
        {
            const WindowReadings &x = *w.readings;
            r.columns["information_ratio"] = number(x.information_ratio);
            r.columns["at_rest"] = x.at_rest ? "1" : "0";
            const char *axes = "xyz";
            for (int k = 0; k < 3; k++)
            {
                r.columns[std::string("weak_axis_") + axes[k]] = number(x.weak_axis[k]);
                r.columns[std::string("result_move_") + axes[k]] = number(x.placed_move[k]);
            }
            r.columns["duration_s"] = number(x.duration_s);
            r.duration_s = x.duration_s;
        }
        out.push_back(std::move(r));
    }
    return out;
}

std::string place_words(const ReportPlace &p, double from_s, double to_s)
{
    std::ostringstream s;
    const int windows = p.last_window - p.first_window + 1;
    const std::string span = clock(from_s) + " to " + clock(to_s) + " (" + std::to_string(windows) + (windows == 1 ? " window)" : " windows)");
    if (p.kind == PlaceKind::WeakRun)
        s << "Weak run, " << span << ": the LiDAR held little along one direction, placed within +-" << fixed(p.sigma_m, 1) << " m along it";
    else
        s << (p.flagged_windows == 1 ? "A flagged window, " : "Flagged windows, ") << span;
    std::vector<std::string> flags;
    if (p.bent > 0 || p.bent_severely > 0)
    {
        std::string bent = std::to_string(std::max(p.bent, p.bent_severely)) + " bent";
        if (p.bent_severely > 0)
            bent += " (" + std::to_string(p.bent_severely) + " severely)";
        flags.push_back(bent);
    }
    if (p.fast > 0)
        flags.push_back(std::to_string(p.fast) + " too fast");
    if (p.bias_high > 0)
        flags.push_back(std::to_string(p.bias_high) + " with a high gyro bias");
    if (p.time_limit > 0)
        flags.push_back(std::to_string(p.time_limit) + " stopped at the time limit");
    for (std::size_t k = 0; k < flags.size(); k++)
        s << (k == 0 ? (p.kind == PlaceKind::WeakRun ? "; " : ": ") : ", ") << flags[k];
    if (p.largest_bend_deg > 0.0)
        s << " (largest bend " << fixed(p.largest_bend_deg, 1) << " deg)";
    return s.str();
}

ResultPlaces places_of(const SavedResult &result)
{
    ResultPlaces out;
    if (result.windows.empty())
    {
        out.note = result.record_note.empty() ? "no record of the run's windows" : result.record_note;
        return out;
    }
    const double start = result.trajectory.empty() ? result.windows.front().first_time_s : result.trajectory.front().time_s;
    const std::vector<ResultWindow> rows = result_windows_of(result.windows, start);
    // the solver's own readings, indexed by window number - 1, as the loop closure saw them
    int last = 0;
    for (const SavedWindow &w : result.windows)
        last = std::max(last, w.window);
    std::vector<std::optional<WindowReadings>> readings(std::max(last, 0));
    bool any_readings = false, any_verdict = false;
    std::map<int, const SavedWindow *> by_number;
    for (const SavedWindow &w : result.windows)
    {
        if (w.window >= 1)
        {
            readings[w.window - 1] = w.readings;
            by_number[w.window] = &w;
        }
        any_readings = any_readings || w.readings.has_value();
        any_verdict = any_verdict || w.verdict.has_value();
    }
    if (!any_verdict && !any_readings)
    {
        out.note = "the record holds no verdicts or readings (a record of an older schema): no places";
        return out;
    }
    const ReportPlaces found = find_report_places(rows, loop_odometry_rule(result.settings), any_readings ? &readings : nullptr);
    for (const ReportPlace &p : found.places)
    {
        ResultPlace r;
        r.place = p;
        const auto first = by_number.find(p.first_window), lastw = by_number.find(p.last_window);
        r.from_s = (first != by_number.end() ? first->second->first_time_s : start) - start;
        r.to_s = (lastw != by_number.end() ? lastw->second->last_time_s : start) - start;
        r.words = place_words(p, r.from_s, r.to_s);
        out.places.push_back(std::move(r));
    }
    if (out.places.empty())
        out.note = "no places to check: no weak run, flagged window or window stopped at the time limit";
    return out;
}
