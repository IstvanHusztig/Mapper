#include "place_card.h"

#include "lidar_hold.h"
#include "loop_closure.h"

#include <algorithm>
#include <cmath>
#include <iterator>
#include <set>

namespace
{
    void keep_largest(std::optional<CardValue> &kept, const std::optional<double> &value, const SavedWindow &w)
    {
        if (value && (!kept || *value > kept->value))
            kept = CardValue{*value, w.window, w.first_time_s};
    }

    void keep_smallest(std::optional<CardValue> &kept, double value, const SavedWindow &w)
    {
        if (!kept || value < kept->value)
            kept = CardValue{value, w.window, w.first_time_s};
    }

    std::optional<double> size_of(const std::optional<double> &value)
    {
        return value ? std::optional<double>(std::abs(*value)) : std::nullopt;
    }

    void count_stop(CardOdometry &o, LmStop stop)
    {
        switch (stop)
        {
        case LmStop::converged: o.converged++; break;
        case LmStop::iteration_limit: o.iteration_limit++; break;
        case LmStop::time_limit: o.time_limit++; break;
        case LmStop::forced: o.forced++; break;
        }
    }

    void count_verdict(CardOdometry &o, const SavedWindow &w)
    {
        const WindowVerdict &v = *w.verdict;
        o.judged++;
        o.bent_severely += v.bent_severely == Check::trigger;
        o.bent += v.bent == Check::trigger && v.bent_severely != Check::trigger;
        o.fast += v.fast == Check::trigger;
        o.bias_high += v.bias_high == Check::trigger;
        for (const std::optional<double> &bend : {v.evidence.heading_bend_deg, v.evidence.roll_bend_deg, v.evidence.pitch_bend_deg})
            keep_largest(o.largest_bend_deg, size_of(bend), w);
        keep_largest(o.highest_speed_mps, v.evidence.speed_mps, w);
        count_stop(o, v.evidence.stop);
    }

    void count_hold(CardOdometry &o, const SavedWindow &w, const LoopOdometryRule &rule)
    {
        const LidarHold hold = lidar_hold(*w.readings, rule);
        o.held += hold == LidarHold::Held;
        o.by_pattern += hold == LidarHold::ByPattern;
        o.place_found_again += hold == LidarHold::PlaceFoundAgain;
        o.not_held += hold == LidarHold::NotHeld;
        o.at_rest += hold == LidarHold::AtRest;
        if (hold != LidarHold::AtRest)
            keep_smallest(o.lowest_information_ratio, w.readings->information_ratio, w);
    }

    // the final trajectory's node at a window's last node: the record and the trajectory print a time to well under this
    const ResultNode *node_at(const std::vector<ResultNode> &trajectory, double time_s)
    {
        constexpr double same_s = 1e-4;
        const auto it = std::lower_bound(trajectory.begin(), trajectory.end(), time_s - same_s, [](const ResultNode &n, double t) { return n.time_s < t; });
        return it != trajectory.end() && it->time_s <= time_s + same_s ? &*it : nullptr;
    }

    CardMoved moved_of(const SavedResult &result, std::size_t first, std::size_t last)
    {
        CardMoved moved;
        std::optional<Eigen::Vector3d> before; // the window's before it, only if measured
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        int measured = 0;
        for (std::size_t k = first; k <= last; k++)
        {
            const SavedWindow &w = result.windows[k];
            moved.found_again += w.readings && w.readings->place_found_again;
            const ResultNode *node = w.last_position ? node_at(result.trajectory, w.last_time_s) : nullptr;
            if (!node)
            {
                before.reset();
                continue;
            }
            const Eigen::Vector3d move = node->pose.translation() - *w.last_position;
            moved.last_m = CardValue{move.norm(), w.window, w.first_time_s};
            if (!moved.first_m)
                moved.first_m = moved.last_m;
            keep_largest(moved.largest_m, move.norm(), w);
            if (before)
                keep_largest(moved.largest_step_m, (move - *before).norm(), w);
            before = move;
            sum += move;
            measured++;
        }
        if (measured > 0)
            moved.mean = sum / measured;
        return moved;
    }
}

std::optional<std::array<int, 2>> windows_between(const SavedResult &result, double from_s, double to_s)
{
    // the windows stand in time order: those that end at or after the first time and begin at or before the second
    const auto first = std::partition_point(result.windows.begin(), result.windows.end(), [&](const SavedWindow &w) { return w.last_time_s < from_s; });
    const auto end = std::partition_point(first, result.windows.end(), [&](const SavedWindow &w) { return w.first_time_s <= to_s; });
    if (first == end)
        return std::nullopt;
    return std::array<int, 2>{first->window, std::prev(end)->window};
}

PlaceCard place_card(const SavedResult &result, const std::vector<std::array<int, 2>> &ranges)
{
    PlaceCard card;
    card.settings_read = result.settings_read;
    if (result.settings_read)
    {
        if (result.settings.use_loop_closure)
            card.later.push_back(CardStage::LoopClosure);
        if (result.settings.use_passage_fit)
            card.later.push_back(CardStage::PassageFit);
        if (result.settings.use_consistency)
            card.later.push_back(CardStage::Consistency);
        card.window_terms = result.settings.log_window_terms;
    }
    if (result.windows.empty())
    {
        card.no_record = result.record_note.empty() ? "the result has no window record" : result.record_note;
        return card;
    }
    std::set<std::size_t> all;
    for (const std::array<int, 2> &range : ranges)
    {
        const auto first = std::partition_point(result.windows.begin(), result.windows.end(), [&](const SavedWindow &w) { return w.window < range[0]; });
        const auto end = std::partition_point(first, result.windows.end(), [&](const SavedWindow &w) { return w.window <= range[1]; });
        if (first == end)
            continue;
        const std::size_t a = static_cast<std::size_t>(first - result.windows.begin()), b = static_cast<std::size_t>(end - result.windows.begin()) - 1;
        card.parts.push_back({result.windows[a].window, result.windows[b].window, moved_of(result, a, b)});
        for (std::size_t k = a; k <= b; k++)
            all.insert(k);
    }
    const LoopOdometryRule rule = loop_odometry_rule(result.settings);
    for (const std::size_t k : all)
    {
        const SavedWindow &w = result.windows[k];
        card.odometry.windows++;
        if (w.verdict)
            count_verdict(card.odometry, w);
        if (w.readings)
            count_hold(card.odometry, w, rule);
    }
    return card;
}
