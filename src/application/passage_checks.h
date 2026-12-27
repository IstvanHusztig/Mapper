#pragma once

// The passage stage's checks against the Python chain (change passage-fit-stage, design D8), apart from the stage: what
// `dMapper-cmd --replay-passages` asks with --passage-parts and --passage-state, for tools/passage_port_check.py. A run
// asks none of them. A check moves no window; the stage prepares the walk as for a run (the stations, the portions) and
// hands it over.

#include "passage_stage.h"
#include "passage_stations.h"

#include <cstddef>
#include <string>
#include <utility>
#include <vector>

// the state of `options` checked whole before anything is computed (code review R47): empty, or why it is refused; empty
// without a state
std::string passage_state_refusal(const PassageStageOptions &options, std::size_t n_nodes, const Eigen::Vector3d &gyro_scale);

bool passage_check_asked(const PassageStageOptions &options);

// --passage-parts stations: the stage ends after them
PassageFitSummary passage_stations_only(const PassageStationsResult &stations, Logger &logger);

struct PassageCheckInputs
{
    const std::vector<Window> &windows;
    const PassageTrack &track;
    const PassageStationsResult &stations;
    const std::vector<PassagePortion> &portions;
    std::pair<double, double> walk; // the walk between the rests
    const Imu &imu;
    Eigen::Vector3d gyro_scale;
    const PassageWindowPoints &load;
    const RevisitParallelFor &parallel;
};
// the check asked, after the portions were listed: --passage-parts portions or fit, --update carry or L.I. A check that
// cannot be made: status "failed" with the error, not yet logged
PassageFitSummary run_passage_check(const PassageCheckInputs &inputs, const PassageStageOptions &options, PassageReport *report, Logger &logger);

// a fit's state in the names of revisit_fit.py's save_state (its load_state reads the file, and fit --resume continues
// from it: the Python fit's cost per term at the stage's state, design D8)
RevisitStateFile passage_fit_state(const RevisitFitResult &res, const RevisitTrack &start, const std::vector<std::pair<double, double>> &ranges,
                                   const std::vector<int> &stretches, const RevisitRule &rule);
