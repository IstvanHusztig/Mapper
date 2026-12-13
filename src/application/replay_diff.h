#pragma once

// The diff of two window replays of one capture (per-term-probes D31, task 18.6): `dMapper --probe diff <base> <changed>`.
// Each replay writes its windows' final poses (<prefix>window_poses.csv, 17 digits) beside its per-term rows and its
// window_features.csv. The diff names the change (from the rows' run name), the first window whose poses differ at exact
// equality; per window the move of the start (what came in), of the hand-off (the last node, also along / sideways / up
// of the window's travel) and the window's own move and turn (the response: the change of last minus first), the
// incoming velocity prior and the handed-on velocity sigma of both; for a --term-scale change the scaled source's weight
// ratio per window (the scale compounds through carried priors); and per source the change of weight, stiffness and
// contribution where the two windows' travel directions agree (design D17).

#include "probe_rows.h"

#include <Eigen/Geometry>

#include <functional>
#include <iosfwd>
#include <optional>
#include <string>
#include <vector>

// a window's velocity state as the replay's window_features.csv recorded it (none: the file or the column is not there)
struct ReplayWindowVelocity
{
    std::optional<Eigen::Vector3d> prior, prior_sigma; // prepared_velocity_prior(_sigma)_*_mps: what the window was given
    std::optional<Eigen::Vector3d> handed_sigma;       // handed_velocity_end_sigma_*_mps: what it handed on
};

struct ReplayWindowPoses
{
    int window = 0;                    // the window's number (1-based, as the per-term table's)
    std::vector<double> times;         // per node [s]
    std::vector<Eigen::Affine3d> poses; // per node, final
    bool undetermined = false;          // no step of the window could be solved (a singular system): its poses are not an answer
    ReplayWindowVelocity velocity;      // from window_features.csv beside the poses (not written to the poses file)
};

// a handed-on velocity sigma this many times the base's marks the end velocity as left open by the change (no solve
// failed, but the window no longer fixes it)
inline constexpr double kHandedSigmaBlowup = 10.0;

struct ReplayWindowDiff
{
    int window = 0;
    bool identical = true;           // every pose equal bit for bit
    bool undetermined = false;       // a solve failed in either replay: the moves below are not read
    double start_m = 0.0;            // the first node: what came in (the prepared start, held by the origin fix)
    double handoff_m = 0.0;          // the last node: what the window hands on
    double own_move_m = 0.0;         // |(last - first) changed - (last - first) base|: the window's own response
    double start_heading_deg = 0.0, handoff_heading_deg = 0.0, own_turn_deg = 0.0; // the same for the heading
    // the hand-off move along / sideways (left) / up of the base window's horizontal travel; none: it moved < 1 cm
    std::optional<Eigen::Vector3d> handoff_axes_m;
    // the incoming velocity prior: |mean changed - mean base| and the sigma's norm in both [m/s]; the handed-on sigma's norm
    std::optional<double> prior_change_mps, prior_sigma_base_mps, prior_sigma_changed_mps;
    std::optional<double> handed_sigma_base_mps, handed_sigma_changed_mps;
    bool velocity_left_open = false; // the handed-on sigma grew kHandedSigmaBlowup times or more against the base
};

struct ReplaySourceChange
{
    int window = 0;
    std::string unknown, source;
    std::optional<double> weight_base, weight_changed;
    std::optional<double> stiffness_base, stiffness_changed;
    double contribution_base = 0.0, contribution_changed = 0.0;
    // "": in both; "base only" / "changed only": the change switched the source on or off (at rest, the end velocity
    // tie ...): its values in the other replay are none and 0
    std::string presence;
};

// the scaled source's weight, changed over base, per window and unknown (result state, the diff's motion)
struct ReplayScaleRatio
{
    int window = 0;
    std::string unknown;
    std::optional<double> ratio; // none: no weight in the base
};

struct ReplayDiff
{
    std::string refused;                 // not empty: the two are not replays of the same windows (why)
    std::string base_change, change;     // from the rows' run names ("clock-free", "scale:velocity_prior=0.5", ...); empty: unknown
    std::string scale_source;            // the change's scaled source (scale:<source>=<k>); empty for another change
    std::optional<double> scale_k;
    std::optional<int> first_different;  // the first window that differs; none: identical
    std::vector<ReplayWindowDiff> windows;
    std::vector<ReplayScaleRatio> scale_ratios;  // for a scale change, every window from the first different one
    std::vector<ReplaySourceChange> sources;     // from the first different window on, result state, motion `motion`
    std::size_t sources_unchanged = 0;           // source rows left out: weight, stiffness and contribution all unchanged
    std::vector<int> not_comparable;              // windows whose travel directions do not agree (D17): sources not compared
    std::string motion;
};

// the change a run name ends with (the part after the last '/'): "clock-free", "set:...", "scale:..."; empty: none of these
std::string replay_change_of_run(const std::string &run);

// motion: the per-term table's motion the sources are compared along (the report reads stretch)
ReplayDiff diff_replays(const std::vector<ReplayWindowPoses> &base, const std::vector<ReplayWindowPoses> &changed,
                        const std::vector<ProbeRow> &base_rows, const std::vector<ProbeRow> &changed_rows, const std::string &motion = "stretch");

// dMapper --probe diff <base window_poses.csv> <changed window_poses.csv> [--motion M] [--top n] [--csv]: the diff above.
// load(poses file, poses, rows, why): the replay's poses with the velocities of its features file and the per-term rows
// beside them (none: the sources and the change's ratios are not compared, and the answer says so). Exit 0: answered
// (also "identical"); 1: a file cannot be read or the two are not replays of the same windows; 2: a wrong command line
// (nothing opened).
using ReplayLoader = std::function<bool(const std::string &, std::vector<ReplayWindowPoses> &, std::vector<ProbeRow> &, std::string &)>;
int run_replay_diff_command(const std::vector<std::string> &args, const ReplayLoader &load, std::ostream &out, std::ostream &err);
std::string replay_diff_usage();
