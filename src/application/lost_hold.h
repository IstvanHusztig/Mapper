#pragma once

// What the window loop keeps to find its place again after a section in which the scans held nothing (lost_hold_step.h)

#include "place_after_lost_hold.h"

#include <cstddef>
#include <deque>
#include <optional>
#include <vector>

struct LostHold
{
    // what a held window saw above the ground, at its solved poses
    struct Seen
    {
        double time_s = 0.0;
        std::vector<Eigen::Vector3d> points;
    };
    // the section going on: from its first window without hold until the path was found right or moved, or too much time passed
    struct Section
    {
        std::size_t first = 0;
        double from_s = 0.0;
        int without_hold = 1;                // windows
        std::optional<double> held_again_s;  // the first window with hold since the last one without
        std::optional<PlaceAnswer> last;     // the last window's answer
        std::optional<PlaceAnswer> told;     // the last one that said something, for the log
        std::optional<PlaceVerdict> end_told; // what a window's second half alone last said, once two windows agreed
        bool given_up = false;               // longer than lost_hold_longest_s: only waits for hold
    };
    std::deque<Seen> seen; // the last lost_hold_kept_s with hold
    std::optional<Section> section;
    std::vector<PlaceMove> moves; // of the run; applied to the windows after the last one (apply_place_moves)
};
