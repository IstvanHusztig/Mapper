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

    // the head's two lines that tell one walk from another
    std::string walk_line(const SavedResult &result)
    {
        if (result.trajectory.empty())
            return {};
        return "Walk: " + number(walked_m(result.trajectory), 0) + " m in " + clock_text(result.trajectory.back().time_s - result.trajectory.front().time_s) + "\n";
    }
    std::string clock_line(const Session &session)
    {
        return "Times are from the start of the walk, which is " + number(session.start_s, 3) + " s on the recording's clock.\n";
    }

    void head(std::ostream &out, const Session &session, const SavedResult &result)
    {
        out << "The places marked in this result, written by dMapper " << dmapper_version() << "\n\n"
            << "Result: " << result.name << "\n"
            << walk_line(result) << "Places: " << session.places.size() << "\n\n"
            << clock_line(session) << "Windows are the numbers of the result's window record.\n";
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

    std::string position_line(const ScenePlace &p)
    {
        return "   Position in the map: " + number(p.spot->x(), 2) + " " + number(p.spot->y(), 2) + " " + number(p.spot->z(), 2) + " m" +
               (p.analysis ? ", radius " + number(p.analysis->radius_m, 2) + " m" : "");
    }

    constexpr const char *not_known = "Which passes measured it is not known: the points around it were not loaded. The walk was near it:";
    constexpr const char *said_by_dmapper = "   dMapper: ";
    constexpr const char *not_judged = "Not judged";

    // The lines an earlier report has of this spot under its position, those on the judging apart (they are written anew);
    // empty: none, or its passes were not known then either. A user's further lines are set in deeper than the report's
    // own, so none is taken for one.
    std::string known_before(const std::string &before, const ScenePlace &p)
    {
        const std::string heading_end = " (a spot, " + p.id + ")", position = position_line(p);
        std::istringstream lines(before);
        std::string line, kept;
        bool in_spot = false, under_position = false;
        while (std::getline(lines, line))
        {
            if (!line.starts_with("   ")) // a heading, or the empty line before one
            {
                if (under_position)
                    break;
                in_spot = line.ends_with(heading_end);
            }
            else if (under_position)
            {
                if (line == std::string("   ") + not_known)
                    return {};
                if (!line.starts_with(std::string(said_by_dmapper) + not_judged))
                    kept += line + "\n";
            }
            else
                under_position = in_spot && line == position;
        }
        return kept;
    }

    void passes_of(std::ostream &out, const Session &session, const SavedResult &result, const SpotAnalysis &analysis, const SpotSeen &seen)
    {
        if (!seen.complete)
        {
            ranges(out, not_known, session, result, analysis.passes);
            return;
        }
        if (seen.radius_m < analysis.radius_m)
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
        return p.merging() ? "a merging spot" : p.spot ? "a spot" : p.end_time_s ? "a section" : p.added ? "a place on the walk" : "found by dMapper";
    }
}

bool has_marks(const Session &session)
{
    return std::any_of(session.places.begin(), session.places.end(), [&](const ScenePlace &p) {
        const auto found = std::find_if(session.found_places.begin(), session.found_places.end(), [&](const ScenePlace &f) { return f.id == p.id; });
        return p.added || !p.words.empty() || !p.symptom.empty() || (found != session.found_places.end() && found->title != p.title);
    });
}

std::string places_report(const Session &session, const SavedResult &result, const std::vector<ReportedPlace> &box, const std::string &before)
{
    std::ostringstream out;
    head(out, session, result);
    const bool same_walk = before.find(clock_line(session)) != std::string::npos && before.find(walk_line(result)) != std::string::npos;
    for (std::size_t k = 0; k < session.places.size() && k < box.size(); k++)
    {
        const ScenePlace &p = session.places[k];
        out << "\n" << k + 1 << ". " << p.title << " (" << kind_of(p) << ", " << p.id << ")\n";
        user_text(out, "Seen there", p.symptom);
        user_text(out, "Note", p.words);
        time_of(out, result, session, p);
        const std::string known = p.analysis && !box[k].seen.complete && same_walk ? known_before(before, p) : std::string();
        if (p.spot)
            out << position_line(p) << "\n";
        if (p.analysis && known.empty())
            passes_of(out, session, result, *p.analysis, box[k].seen);
        out << known;
        for (const CardLine &line : box[k].said)
            if (known.empty() || line.text.starts_with(not_judged)) // what is known of it has its own sentences
                out << said_by_dmapper << line.text << "\n";
    }
    return out.str();
}
