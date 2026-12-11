#pragma once

// Where the window loop hands the solve snapshots of the windows in the probe range (probe_snapshot_*; window_solve_snapshot.h,
// OpenSpec change per-term-probes, design D4). The loop only observes: nothing here feeds back into the odometry.

#include "window_solve_snapshot.h"

#include <cctype>
#include <cstddef>
#include <string>

struct WindowSolveSnapshotRecord
{
    std::string stage = "odometry";
    int window = 0;          // 1-based, as WindowTermRecord::window
    std::string state;       // "guess" or "result", as the per-term table's states
    double time_s = 0.0;     // the window's first node, from the first window's first node (WindowTermRecord::time_s)
    WindowSolveSnapshot snapshot;
};

class SolveSnapshotSink
{
public:
    virtual ~SolveSnapshotSink() = default;
    virtual void write(const WindowSolveSnapshotRecord &record) = 0;
};

// whether the settings ask for snapshots of `stage`: probe_snapshot_stages holds it (comma-separated, white space ignored; names are case-sensitive) and
// the range is valid (from_s >= 0, to_s >= from_s)
inline bool probe_snapshots_wanted(const std::string &stages, double from_s, double to_s, const std::string &stage)
{
    if (!(from_s >= 0.0) || !(to_s >= from_s))
        return false;
    std::string name;
    for (std::size_t i = 0; i <= stages.size(); i++)
    {
        if (i == stages.size() || stages[i] == ',')
        {
            if (name == stage)
                return true;
            name.clear();
        }
        else if (!std::isspace(static_cast<unsigned char>(stages[i])))
            name += stages[i];
    }
    return false;
}
