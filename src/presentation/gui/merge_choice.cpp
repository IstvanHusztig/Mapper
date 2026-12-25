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

    // a name without the spaces around it and without capitals
    std::string plain(const std::string &name)
    {
        const std::size_t from = name.find_first_not_of(" \t\r\n");
        if (from == std::string::npos)
            return {};
        std::string text = name.substr(from, name.find_last_not_of(" \t\r\n") - from + 1);
        for (char &c : text)
            c = c >= 'A' && c <= 'Z' ? static_cast<char>(c - 'A' + 'a') : c;
        return text;
    }

    bool taken(const MergeChoice &choice, std::size_t side, const std::string &spot)
    {
        return choice.spots[0][side] == spot || choice.spots[1][side] == spot;
    }

    // the first spot of this side's cloud that no pair has, of this name when one is asked for; none: nullptr
    const MergeSpot *free_spot(const MergeChoice &choice, const MergeCloud &cloud, std::size_t side, const std::string *name)
    {
        const auto it = std::find_if(cloud.spots.begin(), cloud.spots.end(), [&](const MergeSpot &s) {
            return !taken(choice, side, s.id) && (!name || (!plain(*name).empty() && plain(s.title) == plain(*name)));
        });
        return it != cloud.spots.end() ? &*it : nullptr;
    }

    // a pair completed by the spot of the same name, or an empty one filled with two of the same name
    void pair_by_name(MergeChoice &choice, std::array<std::string, 2> &pair, const std::array<const MergeCloud *, 2> &clouds)
    {
        for (const std::size_t side : {0, 1})
            if (const MergeSpot *const other = spot_of(*clouds[1 - side], pair[1 - side]); other && pair[side].empty())
                if (const MergeSpot *const same = free_spot(choice, *clouds[side], side, &other->title))
                    pair[side] = same->id;
        if (!pair[0].empty() || !pair[1].empty())
            return;
        for (const MergeSpot &spot : clouds[0]->spots)
            if (const MergeSpot *const same = free_spot(choice, *clouds[1], 1, &spot.title); same && !taken(choice, 0, spot.id))
            {
                pair = {spot.id, same->id};
                return;
            }
    }

    // the spots that are gone, and those that were only suggested, leave the choice
    void keep_the_users(MergeChoice &choice, const std::array<const MergeCloud *, 2> &clouds)
    {
        for (std::size_t k = 0; k < choice.spots.size(); k++)
            for (const std::size_t side : {0, 1})
                if (std::string &spot = choice.spots[k][side]; !clouds[side] || !spot_of(*clouds[side], spot) || spot == choice.suggested[k][side])
                    spot.clear();
    }

    void fill_in_order(MergeChoice &choice, const std::array<const MergeCloud *, 2> &clouds)
    {
        for (auto &pair : choice.spots)
            for (const std::size_t side : {0, 1})
                if (const MergeSpot *const next = clouds[side] && pair[side].empty() ? free_spot(choice, *clouds[side], side, nullptr) : nullptr)
                    pair[side] = next->id;
    }

    void settle_spots(MergeChoice &choice, const std::vector<MergeCloud> &clouds)
    {
        const std::array<const MergeCloud *, 2> chosen{cloud_of(clouds, choice.tabs[0]), cloud_of(clouds, choice.tabs[1])};
        keep_the_users(choice, chosen);
        const auto by_user = choice.spots;
        if (chosen[0] && chosen[1])
            for (auto &pair : choice.spots)
                pair_by_name(choice, pair, chosen);
        fill_in_order(choice, chosen);
        for (std::size_t k = 0; k < choice.spots.size(); k++)
            for (const std::size_t side : {0, 1})
                choice.suggested[k][side] = by_user[k][side].empty() ? choice.spots[k][side] : std::string();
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
    settle_spots(choice, clouds);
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

namespace
{
    std::string pairing_words(cloud_merge::Pairing pairing)
    {
        switch (pairing)
        {
        case cloud_merge::Pairing::Swapped:
            return "The two spots were marked in the opposite order in cloud 2. dMapper paired them the right way round.";
        case cloud_merge::Pairing::Unclear:
            return "dMapper cannot tell which spots belong together: cloud 2 could also lie turned half around. Check that each pair marks the same thing before you save.";
        case cloud_merge::Pairing::AsMarked:
            break;
        }
        return {};
    }
}

FitWords fit_words(const cloud_merge::MergeFit &fit, cloud_merge::Pairing pairing)
{
    char text[256];
    std::snprintf(text, sizeof text, "%.0f %% of the surface both clouds saw around the spots lies together, %.1f cm apart in the middle. Moved %.2f m and turned %.1f degrees from the marks.",
                  100.0 * fit.share, 100.0 * fit.median_distance_m, fit.moved_m, fit.turned_deg);
    FitWords words{text, {}, pairing_words(pairing)};
    if (cloud_merge::state_of(fit) != cloud_merge::FitState::NotHeld)
        return words;
    const bool up = std::abs(fit.weakest_direction.z()) > 0.7;
    words.warning = std::string("The surfaces do not hold cloud 2 ") + (up ? "in height" : "in one direction, usually along the passage") + ": there it lies where the marks put it. Look at this closely before you save.";
    return words;
}
