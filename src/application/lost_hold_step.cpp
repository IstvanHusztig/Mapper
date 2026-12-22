#include "lost_hold_step.h"

#include <algorithm>
#include <iomanip>
#include <string>

namespace
{
    bool without_hold(const Window &window)
    {
        return window.readings && window.readings->information_ratio < lost_hold_information_ratio;
    }

    void keep(const std::vector<Point3Di> &points, const Window &window, double time_s, LostHold &state)
    {
        state.seen.push_back({time_s, points_above_ground(points, window.poses)});
        while (state.seen.front().time_s < time_s - lost_hold_kept_s)
            state.seen.pop_front();
    }

    void log_section(const LostHold::Section &s, std::size_t i, double time_s, const std::string &end, Logger &logger)
    {
        LogMessage msg = log_info(logger);
        msg << "place after lost hold: windows " << s.first + 1 << " to " << i + 1 << " (" << std::fixed << std::setprecision(1) << time_s - s.from_s << " s): ";
        if (s.told)
            msg << std::setprecision(0) << "fit " << 100.0 * s.told->stays << " -> " << 100.0 * s.told->fits << " %, next best place "
                << 100.0 * s.told->next_place << " %, shift " << std::setprecision(3) << s.told->shift.x() << " " << s.told->shift.y() << " m; ";
        msg << end;
    }

    // the window's answer goes into the section; whether it and the one before count and agree
    bool agrees_with_last(const PlaceAnswer &answer, LostHold::Section &s)
    {
        const bool agree = answer.verdict == PlaceVerdict::counts && s.last && s.last->verdict == PlaceVerdict::counts &&
                           (answer.shift - s.last->shift).norm() <= lost_hold_agree_m;
        s.last = answer;
        if (answer.verdict != PlaceVerdict::too_few_points || !s.told)
            s.told = answer;
        return agree;
    }

    void note_hold(LostHold::Section &s, bool lost, double time_s)
    {
        if (lost)
        {
            s.without_hold++;
            s.held_again_s.reset();
        }
        else if (!s.held_again_s)
            s.held_again_s = time_s;
    }

    // a section that is over without a move: why, else empty
    std::string over(const LostHold::Section &s, bool lost, double time_s)
    {
        if (!lost && s.last && s.last->verdict == PlaceVerdict::stands_right)
            return "not moved: " + place_verdict_text(PlaceVerdict::stands_right);
        if (s.held_again_s.value_or(time_s) - s.from_s > lost_hold_longest_s)
            return "not moved: too long without a clear place";
        if (s.held_again_s && time_s - *s.held_again_s >= lost_hold_waits_s)
            return "not moved: " + (s.told->verdict == PlaceVerdict::counts ? std::string("two windows in a row did not agree") : place_verdict_text(s.told->verdict));
        return "";
    }

    PlaceAnswer ask(const std::vector<Point3Di> &points, const Window &window, const LostHold &state)
    {
        std::vector<Eigen::Vector3d> before;
        for (const LostHold::Seen &s : state.seen)
            before.insert(before.end(), s.points.begin(), s.points.end());
        return compare_places(before, points_above_ground(points, window.poses));
    }

    template <typename Sets> void move_sets(Sets &sets, const PlaceMove &move, const std::vector<Window> &windows)
    {
        std::size_t w = move.last + 1; // the last set is that of the last window
        for (auto set = sets.rbegin(); set != sets.rend() && w > move.first_lost; ++set)
        {
            w--;
            const Eigen::Vector2d shift = moved_share(move, windows, windows[w].timestamps[windows[w].timestamps.size() / 2].first) * move.shift;
            for (auto &p : *set)
            {
                p.x = static_cast<decltype(p.x)>(p.x + shift.x());
                p.y = static_cast<decltype(p.y)>(p.y + shift.y());
            }
        }
    }

    void move_carry(const PlaceMove &move, const std::vector<Window> &windows, WindowLoopCarry &carry)
    {
        move_sets(carry.ground_reference, move, windows);
        move_sets(carry.surface_reference, move, windows);
        // the speed carried through the section was wrong by about this much
        const double length_s = windows[move.first_found].timestamps.front().first - windows[move.first_lost].timestamps.front().first;
        if (length_s > 0.0)
            carry.velocity_cov.topLeftCorner<2, 2>().diagonal().array() += move.shift.squaredNorm() / (length_s * length_s);
    }
}

std::optional<PlaceMove> follow_lost_hold(const std::vector<Point3Di> &points, const std::vector<Window> &windows, std::size_t i,
                                          WindowLoopCarry &carry, Logger &logger)
{
    LostHold &state = carry.lost_hold;
    const Window &window = windows[i];
    if (window.timestamps.empty())
        return std::nullopt;
    const double time_s = window.timestamps.front().first;
    const bool lost = without_hold(window);
    if (!state.section)
    {
        if (lost)
            state.section = LostHold::Section{i, time_s};
        else
            keep(points, window, time_s, state);
        return std::nullopt;
    }

    LostHold::Section &s = *state.section;
    note_hold(s, lost, time_s);
    if (!lost && (s.given_up || s.without_hold < 2)) // one window alone is no section
    {
        state.section.reset();
        keep(points, window, time_s, state);
        return std::nullopt;
    }
    if (s.given_up)
        return std::nullopt;

    const std::optional<PlaceAnswer> before = s.last;
    if (agrees_with_last(ask(points, window, state), s))
    {
        const PlaceMove move{s.first, i - 1, i, 0.5 * (before->shift + s.last->shift)};
        log_section(s, i, time_s, "the path is moved by " + std::to_string(move.shift.x()) + " " + std::to_string(move.shift.y()) + " m", logger);
        state.moves.push_back(move);
        move_carry(move, windows, carry);
        state.section.reset();
        state.seen.clear();
        return move;
    }
    if (const std::string end = over(s, lost, time_s); !end.empty())
    {
        log_section(s, i, time_s, end, logger);
        s.given_up = true;
        if (!lost)
        {
            state.section.reset();
            keep(points, window, time_s, state);
        }
    }
    return std::nullopt;
}

Eigen::Affine3d end_to_continue_from(const std::vector<Window> &windows, std::size_t i, const WindowLoopCarry &carry)
{
    const std::vector<PlaceMove> &moves = carry.lost_hold.moves;
    Eigen::Affine3d end = windows[i].poses.back();
    if (!moves.empty() && moves.back().last == i)
        end.translation().head<2>() += moves.back().shift;
    return end;
}

const Window *window_before_previous(const std::vector<Window> &windows, std::size_t i, const WindowLoopCarry &carry)
{
    const std::vector<PlaceMove> &moves = carry.lost_hold.moves;
    return i < 2 || (!moves.empty() && moves.back().last == i - 2) ? nullptr : &windows[i - 2];
}

void mark_moved_sections(std::vector<WindowRecordRow> &rows, const WindowLoopCarry &carry)
{
    for (const PlaceMove &move : carry.lost_hold.moves)
        for (WindowRecordRow &row : rows)
            if (row.window >= move.first_lost && row.window <= move.last && row.readings)
                row.readings->floor_measured = true;
}

void apply_place_moves(std::vector<Window> &windows, const WindowLoopCarry &carry, ProgressReporter &progress)
{
    if (carry.lost_hold.moves.empty())
        return;
    progress.change_finished_windows(
        [&]
        {
            for (const PlaceMove &move : carry.lost_hold.moves)
                apply_place_move(windows, move);
        });
}
