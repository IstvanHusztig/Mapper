#include "result_places.h"

#include "window_record.h"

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

std::vector<ResultWindow> windows_of_record(const WindowRecord &record)
{
    if (record.rows.empty())
        return {};
    std::vector<ResultWindow> out = result_windows_of(saved_windows_of(record), record.rows.front().first_time_s);
    for (std::size_t k = 0; k < out.size(); k++)
    {
        const WindowRecordRow &row = record.rows[k];
        out[k].columns["handoff"] = row.handoff_done ? "done" : "cancelled";
        if (row.poses.empty() || (row.readings && row.readings->place_found_again))
            continue;
        const Eigen::Vector3d last = row.poses.back().translation();
        const char *axes = "xyz";
        for (int a = 0; a < 3; a++)
            out[k].columns[std::string("handed_last_") + axes[a] + "_m"] = number(last[a]);
    }
    return out;
}

std::string other_run_than(const std::vector<ResultWindow> &table, const std::vector<ResultWindow> &record)
{
    const auto differ = [](double a, double b) { return std::abs(a - b) > 1e-6 * (1.0 + std::max(std::abs(a), std::abs(b))); };
    if (table.size() != record.size())
        return std::to_string(record.size()) + " windows, the feature table has " + std::to_string(table.size());
    for (std::size_t k = 0; k < table.size(); k++)
    {
        const std::string window = "window " + std::to_string(table[k].window);
        if (record[k].window != table[k].window || differ(record[k].time_s, table[k].time_s) || differ(record[k].duration_s, table[k].duration_s))
            return window + " has another time in the feature table";
        for (const auto &[column, text] : record[k].columns)
            if (const auto a = record[k].value(column), b = table[k].value(column); a && b && differ(*a, *b))
                return window + " has another " + column + " in the feature table";
    }
    return "";
}

// what the place is and when, without its flags
static std::string place_kind_words(const ReportPlace &p, const std::string &span)
{
    if (p.kind != PlaceKind::WeakRun)
        return (p.flagged_windows == 1 ? "A flagged window, " : "Flagged windows, ") + span;
    const std::string within = ", placed within +-" + fixed(p.sigma_m, 1) + " m along it";
    if (p.held_by_pattern)
        return "Held by the surface pattern, " + span + ": little in the scans' shape along one direction" + within;
    return "Weak run, " + span + ": the LiDAR held little along one direction" + within;
}

std::string place_words(const ReportPlace &p, double from_s, double to_s)
{
    std::ostringstream s;
    const int windows = p.last_window - p.first_window + 1;
    const std::string span = clock(from_s) + " to " + clock(to_s) + " (" + std::to_string(windows) + (windows == 1 ? " window)" : " windows)");
    s << place_kind_words(p, span);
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

namespace
{
    // the record's windows by number, and the solver's readings indexed by window number - 1, as the loop closure saw them
    struct WindowsByNumber
    {
        std::map<int, const SavedWindow *> window;
        std::vector<std::optional<WindowReadings>> readings;
        bool any_readings = false, any_verdict = false;
    };

    WindowsByNumber windows_by_number(const std::vector<SavedWindow> &windows)
    {
        WindowsByNumber out;
        int last = 0;
        for (const SavedWindow &w : windows)
            last = std::max(last, w.window);
        out.readings.resize(static_cast<std::size_t>(std::max(last, 0)));
        for (const SavedWindow &w : windows)
        {
            if (w.window >= 1)
            {
                out.readings[static_cast<std::size_t>(w.window - 1)] = w.readings;
                out.window[w.window] = &w;
            }
            out.any_readings = out.any_readings || w.readings.has_value();
            out.any_verdict = out.any_verdict || w.verdict.has_value();
        }
        return out;
    }

    // a found place with its times from the walk's start and its words
    ResultPlace result_place(const ReportPlace &p, const std::map<int, const SavedWindow *> &window, double start)
    {
        ResultPlace r;
        r.place = p;
        const auto first = window.find(p.first_window), last = window.find(p.last_window);
        r.from_s = (first != window.end() ? first->second->first_time_s : start) - start;
        r.to_s = (last != window.end() ? last->second->last_time_s : start) - start;
        r.words = place_words(p, r.from_s, r.to_s);
        return r;
    }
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
    const WindowsByNumber by_number = windows_by_number(result.windows);
    if (!by_number.any_verdict && !by_number.any_readings)
    {
        out.note = "the record holds no verdicts or readings (a record of an older schema): no places";
        return out;
    }
    const ReportPlaces found = find_report_places(result_windows_of(result.windows, start), loop_odometry_rule(result.settings),
                                                  by_number.any_readings ? &by_number.readings : nullptr);
    for (const ReportPlace &p : found.places)
        out.places.push_back(result_place(p, by_number.window, start));
    if (out.places.empty())
        out.note = "no places to check: no weak run, flagged window or window stopped at the time limit";
    return out;
}
