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

#include <vector>

// Reads the windows' points only through `points`, writes no file, and changes the windows' poses only for a portion
// it publishes (design D5). The tables go to `report` (may be null: nothing is kept). Progress and a checkpoint per
// update of the fit, so that Pause works.
PassageFitSummary run_passage_stage(std::vector<Window> &windows, const OdometryConfig &config, PointStore &points, const Imu &imu,
                                    Logger &logger, ProgressReporter &progress, PassageReport *report);
