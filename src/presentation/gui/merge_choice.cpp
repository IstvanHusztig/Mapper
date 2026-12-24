#include "merge_choice.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace
{
    std::string metres(double m)
    {
        char text[32];
        std::snprintf(text, sizeof text, "%.1f m", m);
        return text;
    }

    const MergeSpot *spot_of(const MergeCloud &cloud, const std::string &id)
    {
        const auto it = std::find_if(cloud.spots.begin(), cloud.spots.end(), [&](const MergeSpot &s) { return s.id == id; });
        return !id.empty() && it != cloud.spots.end() ? &*it : nullptr;
    }

    // the pairs chosen; none when one lacks a spot or both have the same
    std::optional<cloud_merge::SpotPairs> pairs_of(const MergeChoice &choice, const MergeCloud &first, const MergeCloud &second)
    {
        cloud_merge::SpotPairs pairs;
        for (std::size_t k = 0; k < pairs.size(); k++)
        {
            const MergeSpot *const a = spot_of(first, choice.spots[k][0]), *const b = spot_of(second, choice.spots[k][1]);
            if (!a || !b)
                return std::nullopt;
            pairs[k] = {a->at, b->at};
        }
        if (choice.spots[0][0] == choice.spots[1][0] || choice.spots[0][1] == choice.spots[1][1])
            return std::nullopt;
        return pairs;
    }

    void settle_spots(MergeChoice &choice, const std::vector<MergeCloud> &clouds, std::size_t side)
    {
        const MergeCloud *const cloud = cloud_of(clouds, choice.tabs[side]);
        for (auto &pair : choice.spots)
            if (!cloud || !spot_of(*cloud, pair[side]))
                pair[side].clear();
        if (!cloud)
            return;
        for (auto &pair : choice.spots)
            for (const MergeSpot &spot : cloud->spots)
                if (pair[side].empty() && choice.spots[0][side] != spot.id && choice.spots[1][side] != spot.id)
                    pair[side] = spot.id;
    }
}

const MergeCloud *cloud_of(const std::vector<MergeCloud> &clouds, std::uint64_t tab)
{
    const auto it = std::find_if(clouds.begin(), clouds.end(), [&](const MergeCloud &c) { return c.tab == tab; });
    return it != clouds.end() ? &*it : nullptr;
}

void settle(MergeChoice &choice, const std::vector<MergeCloud> &clouds)
{
    for (std::uint64_t &tab : choice.tabs)
        if (!cloud_of(clouds, tab))
            tab = 0;
    for (std::uint64_t &tab : choice.tabs)
        for (const MergeCloud &cloud : clouds)
            if (tab == 0 && choice.tabs[0] != cloud.tab && choice.tabs[1] != cloud.tab)
                tab = cloud.tab;
    for (const std::size_t side : {0, 1})
        settle_spots(choice, clouds, side);
}

MergeReady merge_ready(const MergeChoice &choice, const std::vector<MergeCloud> &clouds)
{
    if (const std::string blocked = merge_blocked(clouds.size()); !blocked.empty())
        return {std::nullopt, true, blocked + "."};
    const MergeCloud *const first = cloud_of(clouds, choice.tabs[0]), *const second = cloud_of(clouds, choice.tabs[1]);
    if (!first || !second || first == second)
        return {std::nullopt, true, "Choose two different clouds."};
    for (const MergeCloud *cloud : {first, second})
        if (cloud->spots.size() < 2)
            return {std::nullopt, true, cloud->name + " needs two merging spots: right-click its cloud and choose \"Mark a merging spot...\"."};
    const std::optional<cloud_merge::SpotPairs> pairs = pairs_of(choice, *first, *second);
    if (!pairs)
        return {std::nullopt, true, "Choose the same thing in both clouds for each pair, and different spots for the two pairs."};
    const MergeAsk ask{first->folder, second->folder, *pairs};
    const cloud_merge::PairsCheck check = cloud_merge::check_pairs(ask.pairs);
    const std::string apart = "The spots are " + metres(check.first_m) + " apart in cloud 1 and " + metres(check.second_m) + " in cloud 2";
    switch (check.state)
    {
    case cloud_merge::PairsState::NotTheSame:
        return {std::nullopt, true, apart + ". The pairs are swapped, or do not mark the same things."};
    case cloud_merge::PairsState::TooClose:
        return {std::nullopt, true, apart + ". That is too close together: mark two things farther apart."};
    case cloud_merge::PairsState::Close:
        return {ask, true, apart + ". They agree, but spots farther apart are safer."};
    case cloud_merge::PairsState::Good:
        break;
    }
    return {ask, false, apart + ". They agree."};
}

std::string merge_step_words(const MergeState &state)
{
    if (state.step == MergeState::Step::Saving)
        return "Saving the merged result";
    return state.of > 0 && state.done == state.of ? "Fitting cloud 2 onto cloud 1" : "Reading the clouds";
}

std::string merge_blocked(std::size_t results_open)
{
    return results_open < 2 ? "Open the two results to be merged first, each in a tab of its own" : "";
}

FitWords fit_words(const cloud_merge::MergeFit &fit)
{
    char text[256];
    std::snprintf(text, sizeof text, "%.0f %% of the surface both clouds saw around the spots lies together, %.1f cm apart in the middle. Moved %.2f m and turned %.1f degrees from the marks.",
                  100.0 * fit.share, 100.0 * fit.median_distance_m, fit.moved_m, fit.turned_deg);
    FitWords words{text, {}};
    if (cloud_merge::state_of(fit) != cloud_merge::FitState::NotHeld)
        return words;
    const bool up = std::abs(fit.weakest_direction.z()) > 0.7;
    words.warning = std::string("The surfaces do not hold cloud 2 ") + (up ? "in height" : "in one direction, usually along the passage") + ": there it lies where the marks put it. Look at this closely before you save.";
    return words;
}
