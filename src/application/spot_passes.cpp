#include "spot_passes.h"

#include <algorithm>

SpotPasses spot_passes_seen(std::vector<double> times_s, double gap_s, std::size_t fewest_points)
{
    std::sort(times_s.begin(), times_s.end());
    SpotPasses passes;
    for (std::size_t first = 0; first < times_s.size();)
    {
        std::size_t end = first + 1;
        while (end < times_s.size() && times_s[end] - times_s[end - 1] < gap_s)
            end++;
        if (end - first >= fewest_points)
            passes.seen.push_back({times_s[first], times_s[end - 1], end - first});
        else
            passes.stray_points += end - first;
        first = end;
    }
    return passes;
}

std::vector<std::array<double, 2>> near_not_seen(const std::vector<std::array<double, 2>> &near_ranges, const std::vector<SpotPass> &seen)
{
    std::vector<std::array<double, 2>> unseen;
    for (const std::array<double, 2> &range : near_ranges)
        if (std::none_of(seen.begin(), seen.end(), [&](const SpotPass &p) { return p.from_s <= range[1] && p.to_s >= range[0]; }))
            unseen.push_back(range);
    return unseen;
}

std::vector<double> pass_borders(const std::vector<SpotPass> &seen)
{
    std::vector<double> borders;
    for (std::size_t n = 1; n < seen.size(); n++)
        borders.push_back(0.5 * (seen[n - 1].to_s + seen[n].from_s));
    return borders;
}
