#pragma once

// The diff of two window replays of one capture (per-term-probes D31, task 18.6): `dMapper --probe diff <base> <changed>`.
// Each replay writes its windows' final poses (<prefix>window_poses.csv, 17 digits) beside its per-term rows. The diff
// names the first window whose poses differ at exact equality; per window the move of the start (what came in), of the
// hand-off (the last node) and the window's own move and turn (the response: the change of last minus first); and per
// source the change of stiffness and contribution where the two windows' travel directions agree (design D17).

#include "probe_rows.h"

#include <Eigen/Geometry>

#include <functional>
#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

struct ReplayWindowPoses
{
    int window = 0;                    // the window's number (1-based, as the per-term table's)
    std::vector<double> times;         // per node [s]
    std::vector<Eigen::Affine3d> poses; // per node, final
    bool undetermined = false;          // a solve of the window failed (a singular system): its poses are not an answer
};

struct ReplayWindowDiff
{
    int window = 0;
    bool identical = true;           // every pose equal bit for bit
    bool undetermined = false;       // undetermined in either replay: the moves below are not read
    double start_m = 0.0;            // the first node: what came in (the prepared start, held by the origin fix)
    double handoff_m = 0.0;          // the last node: what the window hands on
    double own_move_m = 0.0;         // |(last - first) changed - (last - first) base|: the window's own response
    double start_heading_deg = 0.0, handoff_heading_deg = 0.0, own_turn_deg = 0.0; // the same for the heading
};

struct ReplaySourceChange
{
    int window = 0;
    std::string unknown, source;
    std::optional<double> stiffness_base, stiffness_changed;
    double contribution_base = 0.0, contribution_changed = 0.0;
};

struct ReplayDiff
{
    std::string refused;                 // not empty: the two are not replays of the same windows (why)
    std::optional<int> first_different;  // the first window that differs; none: identical
    std::vector<ReplayWindowDiff> windows;
    std::vector<ReplaySourceChange> sources; // from the first different window on, result state, motion `motion`
    std::vector<int> not_comparable;          // windows whose travel directions do not agree (D17): sources not compared
    std::string motion;
};

// motion: the per-term table's motion the sources are compared along (the report reads stretch)
ReplayDiff diff_replays(const std::vector<ReplayWindowPoses> &base, const std::vector<ReplayWindowPoses> &changed,
                        const std::vector<ProbeRow> &base_rows, const std::vector<ProbeRow> &changed_rows, const std::string &motion = "stretch");

// dMapper --probe diff <base window_poses.csv> <changed window_poses.csv> [--motion M] [--top n] [--csv]: the diff above.
// load(poses file, poses, rows, why): the replay's poses and the per-term rows beside them (none: the sources are not
// compared, and the answer says so). Exit 0: answered (also "identical"); 1: a file cannot be read or the two are not
// replays of the same windows; 2: a wrong command line (nothing opened).
using ReplayLoader = std::function<bool(const std::string &, std::vector<ReplayWindowPoses> &, std::vector<ProbeRow> &, std::string &)>;
int run_replay_diff_command(const std::vector<std::string> &args, const ReplayLoader &load, std::ostream &out, std::ostream &err);
std::string replay_diff_usage();
