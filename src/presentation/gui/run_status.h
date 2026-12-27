#pragma once

// How a Processing tab's run stands, or how its last one ended, for the run panel. No ImGui here.

#include <odometry_state.h>

#include <optional>
#include <string>
#include <vector>

enum class RunState
{
    NothingLoaded, // no recording picked
    Ready,         // a recording is picked
    Queued, // started while another tab's run goes: it runs after those before it (design D38)
    Running,
    Finished, // saved: RunStatus::summary
    Failed,   // the recording couldn't be loaded or the run stopped with an error: RunStatus::reason; nothing was saved
    Cancelled, // stopped by the user: nothing was saved
    Refused   // the settings refuse the run: RunStatus::reason
};

// a saved run, for the result card: what the run logged and saved
struct RunSummary
{
    std::string folder; // the lio_result_<n>
    double trajectory_length_m = 0.0;
    double elapsed_seconds = 0.0;       // as in the results file: without the pauses
    std::optional<int> loops_closed;    // empty: the loop closure was off
    PassageFitSummary passage_fit;      // ran = false: it was off
    std::optional<int> windows_flagged; // windows with a verdict flag; empty: no window was judged
    int windows_judged = 0;
    std::vector<std::string> warnings;  // what the user has to know about the result (OdometryState::warnings)
};

struct RunStatus
{
    RunState state = RunState::NothingLoaded;
    std::string reason;
    std::optional<RunSummary> summary;
};
