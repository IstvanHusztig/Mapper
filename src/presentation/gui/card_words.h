#pragma once
// The card of a place in words (per-term-probes 10.6, design D40), without ImGui, GLFW or OpenGL.

#include <place_card.h>

#include <array>
#include <optional>
#include <string>
#include <vector>

struct CardLine
{
    std::string text;
    bool heading = false;
    std::optional<double> time_s = std::nullopt; // the window it speaks of, on the recording's clock: a click shows it
};

// part_names: what each of the card's parts is called ("Pass 2"), or empty for a place of one part; start_s: the
// recording's clock at the walk's start; nothing: what is said of a place without a part (empty: the record has no
// window there)
std::vector<CardLine> card_lines(const PlaceCard &card, const std::vector<std::string> &part_names, double start_s, const std::string &nothing = "");
