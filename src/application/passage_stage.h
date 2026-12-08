#pragma once

// The passage stage (change passage-fit-stage): after the loop closure it places the blind stretches of the walk along
// their passages (the stations) and fits the portions that pass a place twice, as tools/passage_chain.py does.
//
// The stations and the portions (group 4), then each portion to be fitted in the order of the walk: the fit's three
// stages (coarse, settle, fit), the carry and the witness, and the decision of design D5 (group 6).

#include "imu_sample.h"
#include "input_ports.h"
#include "odometry_config.h"
#include "output_ports.h"
#include "passage_fit_summary.h"
#include "passage_portions.h"
#include "revisit_fit.h"
#include "revisit_witness.h"
#include "run_reporting.h"
#include "service_ports.h"
#include "window.h"

#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

// What the replay asks of the stage beyond a run's (design D8); a run uses the defaults.
struct PassageStageOptions
{
    // stop after this part: "stations", "portions", "fit", or empty: the whole stage. "fit" reports the start's
    // patches, pairs and held directions per level of each portion to fit (tables passage_levels_p<n>,
    // passage_patches_p<n>_l<L>_<part>, passage_pairs_p<n>_l<L>_<part>, passage_held_p<n>_l<L>) for
    // tools/passage_port_check.py pairs, and fits nothing
    std::string parts;
    // start the fit at a state exported from the Python fit and run the one update `update` ("level.iteration"): the
    // file's name (for the log) and its arrays, read by the caller (the stage does no file I/O)
    std::string state_file;
    std::string update;
    const RevisitStateFile *state = nullptr;
    // what the stage hands back for the caller to write (named; the one update: passage_update_<L>.<I> with the stage's
    // own inputs, _python_inputs with the state's, and _after: the state after it in the form of revisit_fit.py's
    // save_state, which its fit --resume continues from; the whole stage: passage_fit_state_p<n>, each fitted portion's
    // final state in that form, for the Python's cost per term at the stage's result)
    std::vector<std::pair<std::string, RevisitStateFile>> *states_out = nullptr;
    // the process's peak memory so far [GB], read after each fitted portion for passage_result's peak_gb and the log, and
    // for nothing else (design D6: no result depends on it); empty, or no value: NOT MEASURED (an empty peak_gb)
    std::function<std::optional<double>()> peak_memory_gb;
    // the ranges the loop closure protected (LoopClosureReport::protected_ranges; change blind-edges-in-fitted-portions,
    // design D3): a portion the stage's list would fit whose blind stretches do not all lie in one of them had its loop
    // edges used, and is not fitted; a range that holds no stretch of a portion the stage fits is warned about. None: the
    // check is off (the stage run alone, its tests)
    std::optional<std::vector<PassageProtectedRange>> protected_ranges;
};

// design D3's reason for a portion whose loop edges were used
inline constexpr const char *PASSAGE_EDGES_USED_REASON = "its loop edges were used (one pass on the trajectory before the loop closure)";
// design D3 on the stage's list: each portion to be fitted whose stretches (`stretch_windows`: each stretch's first and
// last window, by the stretch's number) do not all lie in a protected range becomes not fitted with
// PASSAGE_EDGES_USED_REASON, with a warning; a protected range that holds no stretch of a portion left to fit is warned
// about. The list as it is without ranges.
std::vector<PassagePortion> passage_follow_loop_closure(const std::vector<PassagePortion> &portions, const std::vector<std::pair<int, int>> &stretch_windows,
                                                        const std::optional<std::vector<PassageProtectedRange>> &protected_ranges, Logger &logger);

// The portions' loop (design D5, D6, D7), given beside the windows: the portions in the order of the walk, per portion
// its stations along (its stretches' directions as the stations found them, and their placements; each portion turns
// them with the trajectory it starts from, passage_turned_along), the walk between the rests (the witness's bound) and
// the start: every node of the walk as the stations placed it.
struct PassageFitPlan
{
    std::vector<PassagePortion> portions;
    std::vector<RevisitAlong> along;
    std::pair<double, double> walk{0.0, 0.0};
    RevisitTrack start;
};

struct PassageFitLoop
{
    std::vector<PassagePortionOutcome> portions; // every portion's outcome, in the order of the walk
    int held_along = 0;                          // the knots held by the prior along, over the portions that were fitted
    std::string error;                           // the plan does not fit the windows: nothing was written, the windows as they came
};

// Each portion to be fitted is fitted from the trajectory the one before left, with the schedule of the settings
// (passage_fit_updates_whole per level, _capped at the finest level with the cap per knot, _damped there with reversal
// damping), then the walk beyond it is carried and the witness read on its start and on its result. A portion above
// passage_fit_max_unknowns is refused before any fit; a fit that stops by its own rule, an allocation that fails
// anywhere in the portion, or points of its range or of its witness that cannot be read stop it (what it wrote undone,
// its tables and witness rows dropped; the portions before it stay, code review R51, R54, R55). Node stamps that are not
// IMU samples fail the whole stage: an exception, as any other error, after which the caller restores the windows
// (code review R54, R52). When a portion is to be fitted, the start (the stations' trajectory with the placements of the
// to-be-fitted portions' stretches, design D4 of blind-edges-in-fitted-portions) is written to the windows first, whatever
// the portions' outcomes (the stage's base, code review R49); with none to be fitted nothing is written. A published
// portion then writes its result over it (passage_settle). Progress and a checkpoint per update.
// Tables: passage_result, passage_witness, passage_witness_judged; per fitted portion passage_fit_p<n> (the knots),
// passage_updates_p<n>, and for a published one passage_pieces_p<n>, handed to the report in that order (the pieces last,
// code review R57: the report cannot take a table back, so a report that fails on an earlier one leaves no pieces table
// for a write that is undone). A stopped portion's held knots are not counted (code review R59).
PassageFitLoop passage_fit_portions(std::vector<Window> &windows, const PassageFitPlan &plan, const OdometryConfig &config, PointStore &points,
                                    const Imu &imu, ParallelExecutor &parallel, Logger &logger, ProgressReporter &progress, PassageReport *report,
                                    const PassageStageOptions &options);

// Design D5's decision on one fitted portion (tools/passage_chain.py fit_portion): the witness read on the portion's
// start and on its written walk (none: a side is missing) judged as judge_witness does. Contradicted: nothing changes.
// Otherwise published (the reason: supported, or not judged along, never called supported): the windows' poses and
// motion-model poses take , and  becomes it.
struct PassageDecision
{
    std::string status, reason;
    RevisitWitness witness;
};
PassageDecision passage_settle(std::vector<Window> &windows, RevisitTrack &current, const RevisitTrack &written,
                               const std::optional<RevisitBetween> &on_start, const std::optional<RevisitBetween> &on_result);

// tools/revisit_fit.py stretch_along's turn (design D2; code review R50): the yaw [rad] between the stations' rotation and
// the start's at the first node at or after t0 (the last node if none); exactly 0 where the two rotations are equal
double passage_turn_at(const RevisitTrack &stations, const RevisitTrack &start, double t0);
// `along` (the stations' directions) with each stretch's direction and its station views' turned by passage_turn_at at
// the stretch's t0, turn_deg set (the fit logs it)
RevisitAlong passage_turned_along(const RevisitAlong &along, const RevisitTrack &stations, const RevisitTrack &start);

// tools/passage_chain.py's clock guard (R18, CLOCK_LIMIT_S): the stage counts the rests, the standing reading and the
// walk's bound in seconds from the first IMU sample and uses them on the windows' clock (the node times). That holds only
// when the IMU starts within the limit of that clock's zero. The chain also compares the first IMU stamp with the first
// point time of the recording; the stage sees no point before the first window, so the nodes stand in for the points:
// every node is an IMU sample of the windows' clock, so the first and the last node must lie within the IMU's span (to
// the limit). -> empty, or why the clocks are refused
std::string passage_clock_refusal(const Imu &imu, double first_node_t, double last_node_t, double limit_s = 0.1);

// Reads the windows' points only through `points`, writes no file, and changes the windows' poses only when the whole
// stage runs and a portion is to be fitted: the stations' placements of the to-be-fitted portions' stretches as its base
// (design D4 of blind-edges-in-fitted-portions), and each portion it publishes over it (design D5). With
// options.protected_ranges the stage follows the loop closure (passage_follow_loop_closure). The tables go to `report` (may be null: nothing is kept). Progress and a checkpoint per
// update of the fit, so that Pause works.
// The fit's parallel loops run through `parallel`; every sum is reduced in a fixed order, so the result does not depend on
// the executor.
PassageFitSummary run_passage_stage(std::vector<Window> &windows, const OdometryConfig &config, PointStore &points, const Imu &imu,
                                    ParallelExecutor &parallel, Logger &logger, ProgressReporter &progress, PassageReport *report,
                                    const PassageStageOptions &options = {});
