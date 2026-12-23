#include "card_words.h"

#include "clock_text.h"

#include <cstdio>
#include <utility>

namespace
{
    std::string number(const char *format, double value)
    {
        char text[48];
        std::snprintf(text, sizeof(text), format, value);
        return text;
    }

    // "4 held, 1 by nothing": the counts that are not zero
    std::string counted(const std::vector<std::pair<std::size_t, const char *>> &counts)
    {
        std::string text;
        for (const auto &[count, what] : counts)
            if (count > 0)
                text += (text.empty() ? "" : ", ") + std::to_string(count) + " " + what;
        return text;
    }

    void add_value(std::vector<CardLine> &lines, const std::string &what, const std::optional<CardValue> &value, const char *format, double start_s)
    {
        if (value)
            lines.push_back({what + ": " + number(format, value->value) + ", at " + clock_text(value->time_s - start_s), false, value->time_s});
        else
            lines.push_back({what + ": not measured"});
    }

    void add_odometry(std::vector<CardLine> &lines, const CardOdometry &o, double start_s)
    {
        lines.push_back({"The odometry (" + std::to_string(o.windows) + (o.windows == 1 ? " window)" : " windows)"), true});
        const std::string flags = counted({{o.bent_severely, "bent severely"}, {o.bent, "bent"}, {o.fast, "fast"}, {o.bias_high, "with a high gyro bias"}});
        if (o.judged == 0)
            lines.push_back({"Flags: not judged by this run"});
        else
            lines.push_back({"Flags: " + (flags.empty() ? "none" : flags) + (o.judged < o.windows ? " (" + std::to_string(o.judged) + " windows judged)" : "")});
        add_value(lines, "Largest bend against the gyro", o.largest_bend_deg, "%.1f deg", start_s);
        add_value(lines, "Highest speed", o.highest_speed_mps, "%.1f m/s", start_s);
        add_value(lines, "Weakest hold by the scans (information ratio)", o.lowest_information_ratio, "%.3f", start_s);
        const std::string held = counted({{o.held, "by the scans"}, {o.by_pattern, "by the surface pattern"}, {o.place_found_again, "by nothing, the place found again after"},
                                          {o.not_held, "by nothing"}, {o.at_rest, "at rest"}});
        lines.push_back({"Windows held: " + (held.empty() ? std::string("not measured") : held)});
        if (o.judged > 0)
            lines.push_back({"Solver: " + counted({{o.converged, "converged"}, {o.iteration_limit, "stopped at the iteration limit"},
                                                   {o.time_limit, "stopped at the time limit"}, {o.forced, "forced by a replay"}})});
        else
            lines.push_back({"Solver: not recorded"});
    }

    const char *name_of(CardStage stage)
    {
        switch (stage)
        {
        case CardStage::LoopClosure: return "loop closure";
        case CardStage::PassageFit: return "passage fit";
        case CardStage::Consistency: return "consistency";
        }
        return "";
    }

    std::string stages_text(const PlaceCard &card)
    {
        if (!card.settings_read)
            return "Which stages ran is not known: the run's settings are missing";
        if (card.later.empty())
            return "No stage after the odometry was switched on";
        std::string names;
        for (const CardStage stage : card.later)
            names += (names.empty() ? "" : ", ") + std::string(name_of(stage));
        return card.later.size() == 1 ? "By the " + names : "By " + names + " together: the result does not keep them apart";
    }

    void add_moved(std::vector<CardLine> &lines, const PlaceCard &card, const std::vector<std::string> &part_names, double start_s)
    {
        lines.push_back({"What moved it afterwards", true});
        lines.push_back({stages_text(card)});
        const bool named = part_names.size() == card.parts.size();
        for (std::size_t k = 0; k < card.parts.size(); k++)
        {
            const CardMoved &m = card.parts[k].moved;
            const std::string name = named ? part_names[k] + ": moved" : "Moved";
            add_value(lines, name + " at its start", m.first_m, "%.2f m", start_s);
            if (!m.first_m)
                continue;
            add_value(lines, "   at its end", m.last_m, "%.2f m", start_s);
            add_value(lines, "   at most", m.largest_m, "%.2f m", start_s);
            if (m.largest_step_m)
                add_value(lines, "   largest change from one window to the next", m.largest_step_m, "%.2f m", start_s);
            if (m.found_again > 0)
                lines.push_back({"   " + std::to_string(m.found_again) + " windows of it moved by the odometry itself, when it found the place again"});
            const std::optional<Eigen::Vector3d> &first = card.parts.front().moved.mean;
            if (named && k > 0 && first && m.mean)
                lines.push_back({"   against " + part_names.front() + ": " + number("%.2f m", (*m.mean - *first).norm())});
        }
    }

    void add_not_recorded(std::vector<CardLine> &lines, const PlaceCard &card)
    {
        lines.push_back({"Not recorded by this run", true});
        if (!card.later.empty() && card.later.front() == CardStage::LoopClosure)
            lines.push_back({"Which loop closures touch this place"});
        if (card.later.size() > 1)
            lines.push_back({"How far each of the later stages moved it"});
        if (card.settings_read && !card.window_terms)
            lines.push_back({"What held and what pushed the windows (the per-term table was off)"});
        if (lines.back().heading)
            lines.pop_back();
    }
}

std::vector<CardLine> card_lines(const PlaceCard &card, const std::vector<std::string> &part_names, double start_s, const std::string &nothing)
{
    if (!card.no_record.empty())
        return {{"Nothing about its windows: " + card.no_record}};
    if (card.parts.empty())
        return {{nothing.empty() ? "The run's record has no window here" : nothing}};
    std::vector<CardLine> lines;
    add_odometry(lines, card.odometry, start_s);
    add_moved(lines, card, part_names, start_s);
    add_not_recorded(lines, card);
    return lines;
}
