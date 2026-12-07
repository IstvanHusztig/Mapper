#pragma once

// What the passage stage did in one run (change passage-fit-stage, design D5): kept with the run's state, logged, and
// written into the results file. The tables with the numbers go through the PassageReport port (output_ports.h).

#include <string>
#include <vector>

// one portion of the walk: a range that passes a place with blind stretches
struct PassagePortionOutcome
{
    int portion = 0;        // numbered from 1, in the order of the walk
    double t_begin_s = 0.0; // the fitted range, seconds on the windows' clock (equal to seconds from the first IMU
                            // sample, which the stage's clock guard requires)
    double t_end_s = 0.0;
    std::string status;     // published | not fitted | refused | stopped | contradicted
    std::string reason;     // why it was not published, or what the witness says beside "published"
};

struct PassageFitSummary
{
    bool ran = false;   // the stage was asked for (use_passage_fit) and reached
    std::string status; // not built | no blind stretch | done | failed
    std::string error;  // with "failed": the error; the trajectory is then the loop closure's
    std::vector<PassagePortionOutcome> portions;
};
