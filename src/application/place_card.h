#pragma once
// The card of a place (per-term-probes 10.6, design D40): what a saved result holds about the windows there, stage by
// stage, as numbers. The words are the view's.

#include "saved_result.h"

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <vector>

// a value with the window it belongs to
struct CardValue
{
    double value = 0.0;
    int window = 0;      // the record's number, from 1
    double time_s = 0.0; // the window's first node, on the recording's clock
};

struct CardOdometry
{
    std::size_t windows = 0;
    std::size_t judged = 0; // with a verdict
    std::size_t bent = 0, bent_severely = 0, fast = 0, bias_high = 0; // a severely bent one is not counted as bent
    std::optional<CardValue> largest_bend_deg; // of heading, roll and pitch, without its sign
    std::optional<CardValue> highest_speed_mps;
    std::optional<CardValue> lowest_information_ratio; // of the windows not at rest
    // what held the travel (LidarHold), by window
    std::size_t held = 0, by_pattern = 0, place_found_again = 0, not_held = 0, at_rest = 0;
    // why the iterations stopped
    std::size_t converged = 0, iteration_limit = 0, time_limit = 0, forced = 0;
};

// How far the stages after the odometry moved a part of the walk: the distance between a window's last node as the
// odometry left it and as the map is drawn from.
struct CardMoved
{
    std::optional<Eigen::Vector3d> mean;     // of the measured windows' moves, in the map: two passes' differ where a
                                             // later stage moved one image of a wall against the other
    std::optional<CardValue> first_m, last_m; // at the part's first and last measured window
    std::optional<CardValue> largest_m;
    std::optional<CardValue> largest_step_m; // the largest change of the moved vector from one window to the next, the
                                             // window it arrives at; a part carried as a whole has none
    std::size_t found_again = 0;             // windows the odometry itself moved at its end (place after lost hold)
};

// one part of the place: a section's or a found place's windows, or one of a spot's passes
struct CardPart
{
    int first_window = 0, last_window = 0; // the record's numbers, inclusive
    CardMoved moved;
};

enum class CardStage
{
    LoopClosure,
    PassageFit,
    Consistency
};

struct PlaceCard
{
    std::string no_record;          // why the result has nothing about its windows; empty: it has
    CardOdometry odometry;          // of all parts together, each window once
    std::vector<CardPart> parts;    // in the order asked, those without a window left out
    std::vector<CardStage> later;   // the stages after the odometry that the settings switched on
    bool settings_read = false;     // later is known
    bool window_terms = false;      // the run had the per-term table on
};

// the first and last window (the record's numbers) that lie, also in part, between two times on the recording's clock
std::optional<std::array<int, 2>> windows_between(const SavedResult &result, double from_s, double to_s);

// the card of these windows (first and last of the record's numbers), a part for each range
PlaceCard place_card(const SavedResult &result, const std::vector<std::array<int, 2>> &ranges);
