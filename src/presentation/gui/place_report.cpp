#include "place_report.h"

#include "clock_text.h"

#include <dmapper_version.h>
#include <place_card.h>

#include <algorithm>
#include <array>
#include <cstdio>
#include <optional>
#include <sstream>

namespace
{
    std::string number(double value, int decimals)
    {
        char text[48];
        std::snprintf(text, sizeof(text), "%.*f", decimals, value);
        return text;
    }

    double walked_m(const std::vector<ResultNode> &trajectory)
    {
        double length = 0.0;
        for (std::size_t k = 1; k < trajectory.size(); k++)
            length += (trajectory[k].pose.translation() - trajectory[k - 1].pose.translation()).norm();
        return length;
    }

    std::string windows_text(int first, int last)
    {
        return first == last ? "window " + std::to_string(first) : "windows " + std::to_string(first) + " to " + std::to_string(last);
    }

    // a part of the walk with the windows it lies in
    std::string range_text(const Session &session, const SavedResult &result, const std::array<double, 2> &range)
    {
        const std::optional<std::array<int, 2>> windows = windows_between(result, range[0], range[1]);
        return from_to(session, range[0], range[1]) + (windows ? ", " + windows_text((*windows)[0], (*windows)[1]) : "");
    }

    void head(std::ostream &out, const Session &session, const SavedResult &result)
    {
        out << "The places marked in this result, written by dMapper " << dmapper_version() << "\n\n"
            << "Result: " << result.name << "\n";
        if (!result.trajectory.empty())
            out << "Walk: " << number(walked_m(result.trajectory), 0) << " m in " << clock_text(result.trajectory.back().time_s - result.trajectory.front().time_s)
                << "\n";
        out << "Places: " << session.places.size() << "\n\n"
            << "Times are from the start of the walk, which is " << number(session.start_s, 3) << " s on the recording's clock.\n"
            << "Windows are the numbers of the result's window record.\n";
    }

    // the user's text, its further lines under the first
    void user_text(std::ostream &out, const char *name, const std::string &text)
    {
        if (text.empty())
            return;
        out << "   " << name << ": ";
        for (const char c : text)
            out << c << (c == '\n' ? "      " : "");
        out << "\n";
    }

    // when it was: a section's or an added place's own times, a found place's from its windows
    void time_of(std::ostream &out, const SavedResult &result, const Session &session, const ScenePlace &p)
    {
        const std::string windows = windows_text(p.first_number, p.last_number);
        if (p.time_s && p.end_time_s)
            out << "   Time: " << from_to(session, *p.time_s, *p.end_time_s) << ", " << windows << "\n";
        else if (p.time_s)
            out << "   " << (p.spot ? "Nearest point of the walk: " : "Time: ") << clock_text(*p.time_s - session.start_s) << ", " << windows << "\n";
        else
        {
            const auto window = [&](int n) { return std::find_if(result.windows.begin(), result.windows.end(), [n](const SavedWindow &w) { return w.window == n; }); };
            const auto first = window(p.first_number), last = window(p.last_number);
            const bool known = first != result.windows.end() && last != result.windows.end();
            out << "   Time: " << (known ? from_to(session, first->first_time_s, last->last_time_s) + ", " : "") << windows << "\n";
        }
    }

    void ranges(std::ostream &out, const char *title, const Session &session, const SavedResult &result, const std::vector<std::array<double, 2>> &times)
    {
        if (!times.empty())
            out << "   " << title << "\n";
        for (const std::array<double, 2> &range : times)
            out << "      " << range_text(session, result, range) << "\n";
    }

    void spot(std::ostream &out, const Session &session, const SavedResult &result, const ScenePlace &p, const SpotSeen &seen)
    {
        out << "   Position in the map: " << number(p.spot->x(), 2) << " " << number(p.spot->y(), 2) << " " << number(p.spot->z(), 2) << " m, radius "
            << number(p.spot_radius_m, 2) << " m\n";
        if (!seen.complete)
        {
            ranges(out, "Which passes measured it is not known: the points around it were not loaded. The walk was near it:", session, result, p.passes);
            return;
        }
        if (seen.radius_m < p.spot_radius_m)
            out << "   Its points were loaded only within " << number(seen.radius_m, 2) << " m: looked no farther.\n";
        out << (seen.passes.seen.empty() ? "   No pass measured it.\n" : "   Measured by:\n");
        for (std::size_t n = 0; n < seen.passes.seen.size(); n++)
        {
            const SpotPass &pass = seen.passes.seen[n];
            out << "      Pass " << n + 1 << ": " << range_text(session, result, {pass.from_s, pass.to_s}) << ", " << pass.points << " points\n";
        }
        ranges(out, "Near, but nothing measured there:", session, result, seen.near_only);
        ranges(out, "No cloud saved for:", session, result, seen.no_cloud);
    }

    const char *kind_of(const ScenePlace &p)
    {
        return p.spot ? "a spot" : p.end_time_s ? "a section" : p.added ? "a place on the walk" : "found by dMapper";
    }
}

bool has_marks(const Session &session)
{
    return std::any_of(session.places.begin(), session.places.end(), [&](const ScenePlace &p) {
        const auto found = std::find_if(session.found_places.begin(), session.found_places.end(), [&](const ScenePlace &f) { return f.id == p.id; });
        return p.added || !p.words.empty() || !p.symptom.empty() || (found != session.found_places.end() && found->title != p.title);
    });
}

std::string places_report(const Session &session, const SavedResult &result, const std::vector<ReportedPlace> &box)
{
    std::ostringstream out;
    head(out, session, result);
    for (std::size_t k = 0; k < session.places.size() && k < box.size(); k++)
    {
        const ScenePlace &p = session.places[k];
        out << "\n" << k + 1 << ". " << p.title << " (" << kind_of(p) << ", " << p.id << ")\n";
        user_text(out, "Seen there", p.symptom);
        user_text(out, "Note", p.words);
        time_of(out, result, session, p);
        if (p.spot)
            spot(out, session, result, p, box[k].seen);
        for (const CardLine &line : box[k].said)
            out << "   dMapper: " << line.text << "\n";
    }
    return out.str();
}
