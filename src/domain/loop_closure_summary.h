#pragma once

// What the loop closure did in one run: kept with the run's state and written into the results file, where the report
// reads it (--probe report).

#include <string>
#include <vector>

// a loop edge: a later segment tied to an earlier one (segments of loop_closure_segment_windows windows, from 0)
struct LoopClosureLink
{
    int segment_i = 0; // the earlier one
    int segment_j = 0;
    bool cross_floor = false;
};

struct LoopClosureSummary
{
    std::string outcome;                // LoopClosureReport::outcome; "applied" when the trajectory was corrected
    std::vector<LoopClosureLink> edges; // the edges applied, none with another outcome
    bool held_level = false;            // the walk was held level by gravity, also without loops
    bool applied() const { return outcome == "applied"; }
    bool started() const { return outcome != "too_few_windows"; } // false: the walk was too short to look for any
};
