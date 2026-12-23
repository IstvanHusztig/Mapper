#pragma once
// The cards of a result's places (per-term-probes 10.6, design D40): which windows a place's card is about, and the
// cards kept while these stay the same. Without ImGui, GLFW or OpenGL.

#include "card_words.h"
#include "scene.h"
#include "spot_seen.h"

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

// what a place's card is about
struct CardAsk
{
    std::vector<std::array<int, 2>> windows; // the parts: the record's window numbers, inclusive
    std::vector<std::string> names;          // each part's, as the box numbers them; empty: a place of one part
    std::string nothing;                     // why there is no part, where that is not the record's fault
    bool operator==(const CardAsk &) const = default;
};

// a section and a found place: their windows; a spot: pass by pass (seen), and as long as the passes are not known the
// times the walk was near
CardAsk card_ask(const SavedResult &result, const ScenePlace &place, const SpotSeen &seen);

// the card in words, made again only when what it is about or the result is another
class CardBook
{
public:
    const std::vector<CardLine> &of(const Session &session, const SavedResult &result, const ScenePlace &place, const SpotSeen &seen);
    void clear() { kept_.clear(); }

private:
    struct Kept
    {
        std::uint64_t result_number = 0;
        CardAsk ask;
        std::vector<CardLine> lines;
    };
    std::map<std::string, Kept> kept_; // by the place's id
};
