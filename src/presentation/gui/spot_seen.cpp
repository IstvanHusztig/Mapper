#include "spot_seen.h"

#include <algorithm>

namespace
{
    // the spot's ranges that are loaded in the session, in the ranges' order; nullptr: that one is not
    std::vector<const SectionCloud *> loaded_ranges(const Session &session, const ScenePlace &spot)
    {
        std::vector<const SectionCloud *> ranges;
        for (const std::uint64_t id : spot.full_density)
        {
            const auto it = std::find_if(session.sections().begin(), session.sections().end(), [&](const SectionCloud &s) { return s.id == id; });
            ranges.push_back(id != 0 && it != session.sections().end() ? &*it : nullptr);
        }
        return ranges;
    }
}

SpotSeen spot_seen(const Session &session, const ScenePlace &spot)
{
    SpotSeen seen;
    const std::vector<const SectionCloud *> ranges = loaded_ranges(session, spot);
    if (!spot.spot || !spot.analysis || ranges.empty() || ranges.size() != spot.analysis->passes.size() || std::find(ranges.begin(), ranges.end(), nullptr) != ranges.end())
        return seen;
    seen.complete = true;
    seen.radius_m = spot.analysis->radius_m;
    for (const SectionCloud *range : ranges) // loaded only as far as the setting said when it was read
        if (range->ball)
            seen.radius_m = std::min(seen.radius_m, range->ball->radius_m);
    const SectionBall region{*spot.spot, seen.radius_m};
    std::vector<double> times;
    std::vector<std::array<double, 2>> with_cloud;
    for (std::size_t k = 0; k < ranges.size(); k++)
    {
        for (const CloudPoint &p : ranges[k]->points)
            if (region.holds(p.position))
                times.push_back(session.start_s + static_cast<double>(p.time_s));
        seen.no_cloud.insert(seen.no_cloud.end(), ranges[k]->no_cloud.begin(), ranges[k]->no_cloud.end());
        if (ranges[k]->no_cloud.empty()) // "measured nothing" can't be said of a time without its cloud
            with_cloud.push_back(spot.analysis->passes[k]);
    }
    seen.passes = spot_passes_seen(std::move(times));
    seen.near_only = near_not_seen(with_cloud, seen.passes.seen);
    return seen;
}

const SpotSeen &SpotSeenBook::of(const Session &session, const ScenePlace &spot)
{
    std::vector<std::uint64_t> loaded;
    for (const SectionCloud *range : loaded_ranges(session, spot))
        loaded.push_back(range ? range->id : 0);
    Kept &kept = kept_[spot.id];
    const float radius_m = spot.analysis ? spot.analysis->radius_m : 0.0f;
    if (kept.loaded != loaded || kept.radius_m != radius_m)
        kept = {radius_m, std::move(loaded), spot_seen(session, spot)};
    return kept.seen;
}
