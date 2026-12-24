#include "place_card.h"

#include "lidar_hold.h"
#include "loop_closure.h"

#include <algorithm>
#include <iterator>

namespace
{
    // the final trajectory's node at a window's last node: the record and the trajectory print a time to well under this
    const ResultNode *node_at(const std::vector<ResultNode> &trajectory, double time_s)
    {
        constexpr double same_s = 1e-4;
        const auto it = std::lower_bound(trajectory.begin(), trajectory.end(), time_s - same_s, [](const ResultNode &n, double t) { return n.time_s < t; });
        return it != trajectory.end() && it->time_s <= time_s + same_s ? &*it : nullptr;
    }

    // whether the record's last pose is where the odometry left the window. Not where it found the place again: the
    // odometry's own move comes after that pose was recorded, and the difference would count it as a later stage's.
    bool left_as_recorded(const SavedWindow &w) { return w.last_position && !(w.readings && w.readings->place_found_again); }

    void count_flags(CardPart &part, const SavedWindow &w, const LoopOdometryRule &rule)
    {
        if (w.verdict)
        {
            part.bent += w.verdict->bent == Check::trigger || w.verdict->bent_severely == Check::trigger;
            part.fast += w.verdict->fast == Check::trigger;
            part.bias_high += w.verdict->bias_high == Check::trigger;
        }
        part.not_held += w.readings && lidar_hold(*w.readings, rule) == LidarHold::NotHeld;
    }

    CardPart part_of(const SavedResult &result, std::size_t first, std::size_t last, const LoopOdometryRule &rule)
    {
        CardPart part;
        part.first_window = result.windows[first].window;
        part.last_window = result.windows[last].window;
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        int measured = 0;
        for (std::size_t k = first; k <= last; k++)
        {
            const SavedWindow &w = result.windows[k];
            count_flags(part, w, rule);
            const ResultNode *node = left_as_recorded(w) ? node_at(result.trajectory, w.last_time_s) : nullptr;
            if (!node)
                continue;
            const Eigen::Vector3d move = node->pose.translation() - *w.last_position;
            part.largest_m = std::max(part.largest_m.value_or(0.0), move.norm());
            sum += move;
            measured++;
        }
        if (measured > 0)
            part.moved = sum / measured;
        return part;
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
    const LoopOdometryRule rule = loop_odometry_rule(result.settings);
    for (const std::array<int, 2> &range : ranges)
    {
        const auto first = std::partition_point(result.windows.begin(), result.windows.end(), [&](const SavedWindow &w) { return w.window < range[0]; });
        const auto end = std::partition_point(first, result.windows.end(), [&](const SavedWindow &w) { return w.window <= range[1]; });
        if (first != end)
            card.parts.push_back(part_of(result, static_cast<std::size_t>(first - result.windows.begin()), static_cast<std::size_t>(end - result.windows.begin()) - 1, rule));
    }
    return card;
}
