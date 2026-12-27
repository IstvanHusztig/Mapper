#pragma once

// Window capture: the window loop's state before a range of windows, the windows and their points, and what the run made
// of them (capture_windows_from_s / capture_windows_to_s). A replay (window_replay.h) runs the range again from it, in
// seconds instead of a whole run, bit for bit with the same settings, or with changed settings to see what they do there.

#include "odometry_state.h"
#include "window.h"
#include "window_loop.h"
#include <structures.h>

#include <cstddef>
#include <string>
#include <vector>

struct WindowCapture
{
    std::size_t n_windows = 0; // windows of the run
    std::size_t first = 0;     // the range: windows first..last
    std::size_t last = 0;
    Window first_window;       // the run's first window (the loop's settings are taken from it)
    // windows windows_begin .. min(last + 1, n_windows - 1) as they were before window `first`: the two before the range
    // are read by the range's first windows, the one after it is placed by its last
    std::size_t windows_begin = 0;
    std::vector<Window> windows;
    std::vector<std::vector<Point3Di>> points; // each window's points first..last, as the PointStore holds them
    OdometryState state;                      // the maps and the run state before window `first` (no initial points or paths)
    WindowLoopCarry carry;                    // what passes from window to window (without timing and convergence)
    std::string map_points_unread;            // why the map's points could not be read again; empty: they are in `carry`
    std::vector<WindowOutcome> outcomes;      // what the run made of windows first..last
    // the capturing run took the gyro bias from the rests (gyro_bias_from_rests): the captured windows' IMU values are
    // the corrected ones, and a replay cannot switch that (file format 3; false in an older file, made before the setting)
    bool gyro_bias_from_rests = false;
    bool rests_flag_in_file = false; // read from a file of format 3 on (an older file does not say)
};

// the range of windows whose first node lies within [from_s, to_s] seconds of the first window's first node; false if the
// settings are off or no window starts there
bool capture_range(const std::vector<Window> &windows, double from_s, double to_s, std::size_t &first, std::size_t &last);

// the capture of windows first..last as the loop stands before window `first` (as a run takes it; the outcomes are not
// filled): a replay from a record (per-term-probes 19.2) compares it with a run's own capture
WindowCapture capture_of_loop(const std::vector<Window> &windows, std::size_t first, std::size_t last, const WindowLoop &loop,
                              const OdometryState &state, PointStore &point_store);

// A record holds no motion-model poses (window_record.h): a loop rebuilt from one has them equal to the poses in the
// windows before the range, where a run's capture holds each window's guess. Nothing reads that field after its window
// (a replay from the rebuilt state repeats the run bit for bit, tests/window_record_test.cpp), so the known answer leaves
// it out: this sets it in `rebuilt` from `reference` for the run's first window and the captured windows before the
// range, and returns how many it set. Every other value stays to be compared.
std::size_t adopt_unrecorded_model_poses(WindowCapture &rebuilt, const WindowCapture &reference);

class WindowCaptureSink
{
public:
    virtual ~WindowCaptureSink() = default;
    // false (and `why` says why) if the capture can't be kept
    virtual bool write(const WindowCapture &capture, std::string &why) = 0;
};
