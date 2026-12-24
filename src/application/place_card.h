#pragma once
// The card of a place (per-term-probes 10.6, design D40): what a saved result says about the windows there, as far as a
// person who looks at the map needs it. The words are the view's.

#include "saved_result.h"

#include <array>
#include <cstddef>
#include <optional>
#include <vector>

// one part of the place: a section's or a found place's windows, or one of a spot's passes
struct CardPart
{
    int first_window = 0, last_window = 0; // the record's numbers, inclusive
    // windows with a flag of their verdict, and those neither the scans nor the surfaces' pattern held (LidarHold)
    std::size_t bent = 0, fast = 0, bias_high = 0, not_held = 0;
    // How far the stages after the odometry moved it: between a window's last node as the odometry left it and as the map
    // is drawn from. The mean of the windows' moves, in the map: two passes' differ where one image of a wall was moved
    // against the other. The windows of a place found again are left out: the record holds their pose before the
    // odometry's own move. None: not measured.
    std::optional<Eigen::Vector3d> moved;
    std::optional<double> largest_m; // the largest window's
};

struct PlaceCard
{
    std::vector<CardPart> parts; // in the order asked, those without a window left out
};

// the first and last window (the record's numbers) that lie, also in part, between two times on the recording's clock
std::optional<std::array<int, 2>> windows_between(const SavedResult &result, double from_s, double to_s);

// the card of these windows (first and last of the record's numbers), a part for each range
PlaceCard place_card(const SavedResult &result, const std::vector<std::array<int, 2>> &ranges);
