#pragma once

// Finding the place again in the window loop (place_after_lost_hold.h, change place-after-lost-hold, design D2, D4). The
// step reads only the window's solved poses, its points and its readings, so a loop rebuilt from a record goes the same way.

#include "window.h"
#include "window_loop.h"
#include "window_record.h"

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

constexpr double lost_hold_information_ratio = 0.02; // a window below it is without hold
constexpr double lost_hold_kept_s = 4.0;             // of the walk before the section
constexpr double lost_hold_longest_s = 10.0;         // a longer section is left alone: the walker has moved on
constexpr double lost_hold_waits_s = 3.0;            // so long after hold is back the windows are asked
constexpr double lost_hold_agree_m = 0.10;           // two windows in a row have to agree this well

// After window i is solved: keeps what it saw, or in a section without hold compares it with what was seen before. Two
// windows in a row that count and agree, the second also with its second half alone: the path is moved from here on, by
// what that half says. The move is kept in the carry and returned, and what the next windows are matched against and how
// far their start speed is trusted follow it. The section's points stay in the map where they were put. Logs each
// section's end.
std::optional<PlaceMove> follow_lost_hold(const std::vector<Point3Di> &points, const std::vector<Window> &windows, std::size_t i,
                                          WindowLoopCarry &carry, Logger &logger);

// where the window after window i continues: its end, moved if the place was found again with it. The windows themselves
// keep their solved poses until the end of the odometry (apply_place_moves): the record holds those.
Eigen::Affine3d end_to_continue_from(const std::vector<Window> &windows, std::size_t i, const WindowLoopCarry &carry);

// the window two before window i, for the mean shift between the ends of the last two; null if there is none or the path
// was moved between them
const Window *window_before_previous(const std::vector<Window> &windows, std::size_t i, const WindowLoopCarry &carry);

// the rows of the moved sections, and only they, say that the place was found again, as their windows do after apply_place_moves
void mark_moved_sections(std::vector<WindowRecordRow> &rows, const WindowLoopCarry &carry);

// A loop rebuilt from a record, after window i of the windows before `first`: why its move and the recorded run's do not go
// together (the path of the replay would have a step there); empty: they do.
std::string why_moves_differ(const std::vector<WindowRecordRow> &rows, std::size_t i, std::size_t first, const std::optional<PlaceMove> &move);

// after the last window: the run's moves, applied to the windows
void apply_place_moves(std::vector<Window> &windows, const WindowLoopCarry &carry, ProgressReporter &progress);
