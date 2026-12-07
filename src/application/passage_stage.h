#pragma once

// The passage stage (change passage-fit-stage): after the loop closure it places the blind stretches of the walk along
// their passages (the stations) and fits the portions that pass a place twice, as tools/passage_chain.py does.
//
// Built so far: the stations and the portions (group 4); the fit's parts in the domain (revisit_*, group 5) are not yet
// run as a fit, so the stage reports "not built" after the portions and leaves the windows as they are.

#include "imu_sample.h"
#include "input_ports.h"
#include "odometry_config.h"
#include "output_ports.h"
#include "passage_fit_summary.h"
#include "revisit_fit.h"
#include "run_reporting.h"
#include "service_ports.h"
#include "window.h"

#include <string>
#include <utility>
#include <vector>

// What the replay asks of the stage beyond a run's (design D8); a run uses the defaults.
struct PassageStageOptions
{
    // stop after this part: "stations", "portions", "fit" (the fit without the carry and the witness), or empty: all.
    // Until the fit is built (tasks 5.4, 5.5), "fit" reports the start's patches, pairs and held directions per level of
    // each portion to fit (tables passage_levels_p<n>, passage_patches_p<n>_l<L>_<part>, passage_pairs_p<n>_l<L>_<part>,
    // passage_held_p<n>_l<L>) for tools/passage_port_check.py pairs
    std::string parts;
    // start the fit at a state exported from the Python fit and run the one update `update` ("level.iteration"): the
    // file's name (for the log) and its arrays, read by the caller (the stage does no file I/O)
    std::string state_file;
    std::string update;
    const RevisitStateFile *state = nullptr;
    // what the stage hands back for the caller to write (named; the one update: passage_update_<L>.<I> with the stage's
    // own inputs, _python_inputs with the state's, and _after: the state after it in the form of revisit_fit.py's
    // save_state, which its fit --resume continues from)
    std::vector<std::pair<std::string, RevisitStateFile>> *states_out = nullptr;
};

// tools/passage_chain.py's clock guard (R18, CLOCK_LIMIT_S): the stage counts the rests, the standing reading and the
// walk's bound in seconds from the first IMU sample and uses them on the windows' clock (the node times). That holds only
// when the IMU starts within the limit of that clock's zero. The chain also compares the first IMU stamp with the first
// point time of the recording; the stage sees no point before the first window, so the nodes stand in for the points:
// every node is an IMU sample of the windows' clock, so the first and the last node must lie within the IMU's span (to
// the limit). -> empty, or why the clocks are refused
std::string passage_clock_refusal(const Imu &imu, double first_node_t, double last_node_t, double limit_s = 0.1);

// Reads the windows' points only through `points`, writes no file, and changes the windows' poses only for a portion
// it publishes (design D5). The tables go to `report` (may be null: nothing is kept). Progress and a checkpoint per
// update of the fit, so that Pause works.
// The fit's parallel loops run through `parallel`; every sum is reduced in a fixed order, so the result does not depend on
// the executor.
PassageFitSummary run_passage_stage(std::vector<Window> &windows, const OdometryConfig &config, PointStore &points, const Imu &imu,
                                    ParallelExecutor &parallel, Logger &logger, ProgressReporter &progress, PassageReport *report,
                                    const PassageStageOptions &options = {});
