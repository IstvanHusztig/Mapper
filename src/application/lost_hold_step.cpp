#include "lost_hold_step.h"

#include <algorithm>
#include <iomanip>
#include <iterator>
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

    bool agree(const PlaceAnswer &a, const PlaceAnswer &b)
    {
        return a.verdict == PlaceVerdict::counts && b.verdict == PlaceVerdict::counts && (a.shift - b.shift).norm() <= lost_hold_agree_m;
    }

    // the window's answer goes into the section; whether it and the one before count and agree
    bool agrees_with_last(const PlaceAnswer &answer, LostHold::Section &s)
    {
        const bool agrees = s.last && agree(answer, *s.last);
        s.last = answer;
        if (answer.verdict != PlaceVerdict::too_few_points || !s.told)
            s.told = answer;
        return agrees;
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

    // no move though the last answer counts: whether two windows never agreed, or what the second one's end said
    std::string why_no_agreement(const LostHold::Section &s)
    {
        if (!s.end_told)
            return "two windows in a row did not agree";
        if (*s.end_told == PlaceVerdict::counts)
            return "two windows agreed, the second one's end did not";
        return "two windows agreed, of the second one's end: " + place_verdict_text(*s.end_told);
    }

    // a section that is over without a move: why, else empty
    std::string over(const LostHold::Section &s, bool lost, double time_s)
    {
        if (!lost && s.last && s.last->verdict == PlaceVerdict::stands_right)
            return "not moved: " + place_verdict_text(PlaceVerdict::stands_right);
        if (s.held_again_s.value_or(time_s) - s.from_s > lost_hold_longest_s)
            return "not moved: too long without a clear place";
        if (s.held_again_s && time_s - *s.held_again_s >= lost_hold_waits_s)
            return "not moved: " + (s.told->verdict == PlaceVerdict::counts ? why_no_agreement(s) : place_verdict_text(s.told->verdict));
        return "";
    }

    PlaceAnswer ask(const std::vector<Point3Di> &points, const Window &window, const LostHold &state)
    {
        std::vector<Eigen::Vector3d> before;
        for (const LostHold::Seen &s : state.seen)
            before.insert(before.end(), s.points.begin(), s.points.end());
        return compare_places(before, points_above_ground(points, window.poses));
    }

    // The same with what the window's second half saw. The path goes on from the window's end, and a window that is pulled
    // back to its place by its own solve is off at its start and right at its end: moved, it would be off again.
    PlaceAnswer ask_at_end(const std::vector<Point3Di> &points, const Window &window, const LostHold &state)
    {
        std::vector<Point3Di> second_half;
        std::copy_if(points.begin(), points.end(), std::back_inserter(second_half),
                     [&](const Point3Di &p) { return 2 * static_cast<std::size_t>(p.index_pose) >= window.poses.size() - 1; });
        return ask(second_half, window, state);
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

    std::optional<PlaceAnswer> at_end;
    if (agrees_with_last(ask(points, window, state), s))
    {
        at_end = ask_at_end(points, window, state);
        s.end_told = at_end->verdict;
    }
    if (at_end && agree(*at_end, *s.last))
    {
        const PlaceMove move{s.first, i - 1, i, at_end->shift};
        log_section(s, i, time_s, "the path is moved by " + std::to_string(move.shift.x()) + " " + std::to_string(move.shift.y()) + " m, what the window's second half says", logger);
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
    const std::vector<PlaceMove> &moves = carry.lost_hold.moves;
    for (WindowRecordRow &row : rows)
        if (row.readings)
            row.readings->place_found_again = std::any_of(moves.begin(), moves.end(), [&](const PlaceMove &m) { return row.window >= m.first_lost && row.window <= m.last; });
}

std::string why_moves_differ(const std::vector<WindowRecordRow> &rows, std::size_t i, std::size_t first, const std::optional<PlaceMove> &move)
{
    const auto found_again = [&](std::size_t w) { return w < rows.size() && rows[w].readings && rows[w].readings->place_found_again; };
    const bool ends_here = found_again(i) && !found_again(i + 1);
    // the run that wrote the record moved the path at window i: its mark says so (since schema 5), or it continued from the
    // moved end (a solve that pulls the next window back can hide that)
    const auto moved_in_record = [&](const Eigen::Vector2d &shift)
    {
        if (ends_here)
            return true;
        const Eigen::Vector2d step = (rows[i + 1].poses.front().translation() - rows[i].poses.back().translation()).head<2>();
        return (step - shift).norm() < step.norm();
    };
    const auto start_at = [](std::size_t window) { return "start the replay at window " + std::to_string(window + 1) + " or before"; };
    if (move && i + 1 < first && !moved_in_record(move->shift))
        return "use_place_after_lost_hold moves the path at window " + std::to_string(i + 1) + ", and the recorded run did not: " + start_at(move->first_lost);
    if (!move && ends_here)
    {
        std::size_t from = i;
        while (from > 0 && found_again(from - 1))
            from--;
        return "the recorded run moved the path at window " + std::to_string(i + 1) + " (use_place_after_lost_hold), and this replay does not: " + start_at(from);
    }
    return "";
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
