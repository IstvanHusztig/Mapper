#include "card_book.h"

#include <optional>
#include <utility>

CardAsk card_ask(const SavedResult &result, const ScenePlace &place, const SpotSeen &seen)
{
    CardAsk ask;
    if (!place.spot)
    {
        ask.windows.push_back({place.first_number, place.last_number});
        return ask;
    }
    int n = 0; // as numbered in the box, also where one has no window
    const auto add = [&](const char *kind, double from_s, double to_s) {
        n++;
        if (const std::optional<std::array<int, 2>> range = windows_between(result, from_s, to_s))
        {
            ask.windows.push_back(*range);
            ask.names.push_back(kind + std::to_string(n));
        }
    };
    if (seen.complete)
        for (const SpotPass &pass : seen.passes.seen)
            add("Pass ", pass.from_s, pass.to_s);
    else
        for (const std::array<double, 2> &near_it : place.passes)
            add("Time near it ", near_it[0], near_it[1]);
    if (seen.complete && seen.passes.seen.empty())
        ask.nothing = seen.no_cloud.empty() ? "No pass measured this spot" : "No pass is known to have measured this spot: the result has no cloud of some of the times near it";
    return ask;
}

const std::vector<CardLine> &CardBook::of(const Session &session, const SavedResult &result, const ScenePlace &place, const SpotSeen &seen)
{
    CardAsk ask = card_ask(result, place, seen);
    Kept &kept = kept_[place.id];
    if (!kept.lines.empty() && kept.result_number == session.result_number && kept.ask == ask)
        return kept.lines;
    kept.result_number = session.result_number;
    kept.lines = card_lines(place_card(result, ask.windows), ask.names, session.start_s, ask.nothing);
    kept.ask = std::move(ask);
    return kept.lines;
}
