#pragma once

// The passage stage (change passage-fit-stage): after the loop closure it places the blind stretches of the walk along
// their passages (the stations) and fits the portions that pass a place twice, as tools/passage_chain.py does.
//
// The frame only, so far: the stage is called by the pipeline and the replay, reports that it is not built, and leaves
// the windows as they are. The parts come in groups 4 to 6 of the change.

#include "imu_sample.h"
#include "input_ports.h"
#include "odometry_config.h"
#include "output_ports.h"
#include "passage_fit_summary.h"
#include "run_reporting.h"
#include "window.h"

#include <string>
#include <vector>

// What the replay asks of the stage beyond a run's (design D8); a run uses the defaults.
struct PassageStageOptions
{
    // stop after this part: "stations", "portions", "fit" (the fit without the carry and the witness), or empty: all
    std::string parts;
    // start the fit at a state exported from the Python fit and run the one update `update` ("level.iteration")
    std::string state_file;
    std::string update;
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
PassageFitSummary run_passage_stage(std::vector<Window> &windows, const OdometryConfig &config, PointStore &points, const Imu &imu,
                                    Logger &logger, ProgressReporter &progress, PassageReport *report,
                                    const PassageStageOptions &options = {});
