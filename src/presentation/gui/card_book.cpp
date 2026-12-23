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
    if (!seen.complete)
        return ask;
    int n = 0; // as numbered in the box, also where one has no window
    for (const SpotPass &pass : seen.passes.seen)
    {
        n++;
        if (const std::optional<std::array<int, 2>> range = windows_between(result, pass.from_s, pass.to_s))
        {
            ask.windows.push_back(*range);
            ask.names.push_back("Pass " + std::to_string(n));
        }
    }
    return ask;
}

const std::vector<CardLine> &CardBook::of(const Session &session, const SavedResult &result, const ScenePlace &place, const SpotSeen &seen)
{
    CardAsk ask = card_ask(result, place, seen);
    Kept &kept = kept_[place.id];
    if (kept.ask && kept.result_number == session.result_number && *kept.ask == ask)
        return kept.lines;
    kept.result_number = session.result_number;
    kept.lines = card_lines(place_card(result, ask.windows), ask.names);
    kept.ask = std::move(ask);
    return kept.lines;
}
