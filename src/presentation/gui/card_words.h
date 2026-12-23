#pragma once
// What the run says of a place, in a sentence or two for the person who looks at it (per-term-probes 10.6, design D40;
// the user, 2026-12-23: the numbers are for who fixes it, and they are in the result's files). Without ImGui, GLFW or
// OpenGL.

#include <place_card.h>

#include <string>
#include <vector>

struct CardLine
{
    std::string text;
    bool warning = false;
};

// part_names: what each of the card's parts is called in the box ("Pass 2"), or empty for a place of one part. Nothing to
// say: no line.
std::vector<CardLine> card_lines(const PlaceCard &card, const std::vector<std::string> &part_names);

bool warns(const std::vector<CardLine> &lines);
