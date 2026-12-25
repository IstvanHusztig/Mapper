#pragma once

// The record of a run (per-term-probes D14, D32; tasks 11.3, 19.1): one row per window with what the loop made of it and,
// exactly, everything the loop hands from window to window. It is the light checkpoint: a replay starts at any window
// without a capture, because the map is a function of the earlier windows' points (the recording's cache), their final
// poses and the settings, and is rebuilt by adding those windows at their recorded poses without solving them
// (rebuild_window_loop, window_loop.h). The rows are kept in memory during the odometry and written after it by a
// WindowRecordSink (window_record_file.h); with write_window_record off nothing is kept.

#include "lm_solver.h"
#include "odometry_state.h"
#include "window.h"
#include "window_loop.h"
#include "window_verdict.h"

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

// what WindowLoopCarry hands to the next window, without the map's points (rebuilt from the cache) and without what only
// reports (convergence, verdicts, timing). A field added to WindowLoopCarry that a window reads belongs here too: the
// known answer of task 19.2 (the rebuilt carry equals a capture's) fails without it.
struct RecordedCarry
{
    GyroBiasState bias;
    Eigen::Vector3d acc_gravity = Eigen::Vector3d::Zero();
    Eigen::Matrix3d acc_offset_cov = Eigen::Matrix3d::Zero();
    double acc_distance = 0.0;
    int stationary_windows = 0;
    int map_rebuilds = 0;
    int acc_term_windows = 0;
    int rest_windows = 0;
    bool velocity_valid = false;
    Eigen::Vector3d velocity_mean = Eigen::Vector3d::Zero();
    Eigen::Matrix3d velocity_cov = Eigen::Matrix3d::Identity();
    double velocity_time_s = 0.0;
    bool first_window_at_rest = false;
};

RecordedCarry recorded_carry(const WindowLoopCarry &carry);
// the recorded values into `carry`; its points, convergence, verdicts and timing are left as they are
void apply_recorded_carry(const RecordedCarry &recorded, WindowLoopCarry &carry);

struct WindowRecordRow
{
    std::size_t window = 0;    // 0-based (the log's "window n" is window + 1)
    double first_time_s = 0.0; // the first and last node's timestamp, on the recording's clock
    double last_time_s = 0.0;
    std::size_t nodes = 0;
    // the solve
    int last_iteration = 0; // index of the last Levenberg-Marquardt iteration (a replay forces it)
    LmStop stop = LmStop::iteration_limit;
    int rejected_steps = 0;
    int steps_not_applied = 0;
    int big_jump_nodes = 0;
    // the hand-off: done, or cancelled (the window's distance was not a number; the run stopped there)
    bool handoff_done = false;
    bool map_rebuilt = false; // sliding_window_trajectory_length_threshold reached in this window
    // the window as the loop left it (after the hand-off's tail re-propagation)
    // The poses only: a window's motion-model poses (its guess) are read by its own solve and its own tail
    // re-propagation and by nothing after it, and the end of the odometry sets them to the poses; the record leaves them
    // out (format 2, per-term-probes 19.4).
    std::vector<Eigen::Affine3d> poses;
    GyroBiasState gyro_bias;
    VelocityState velocity;
    std::optional<WindowReadings> readings;
    // the window's verdict as the run judged it (record schema 3; empty in a record of schema 2): its four flags and the
    // readings they were judged from (bends, speed, largest bias, velocity chi2, information ratio); the evidence's other
    // fields are the row's own (stop reason, iterations, steps) or not kept (the normalised moves, the per-term readings)
    std::optional<WindowVerdict> verdict;
    // what passes on after this window
    RecordedCarry carry;
    double consecutive_distance = 0.0; // OdometryState::consecutive_distance after this window
};

// the row of window `w` as the loop leaves it at the end of finish_window
WindowRecordRow window_record_row(const Window &window, std::size_t w, const WindowLoopCarry &carry, double consecutive_distance);

// how the odometry ended for the record's manifest
enum class RecordEnd
{
    complete,  // every window of the run
    cancelled, // the run stopped at a window (its row has handoff_done = false)
    merged,    // the windows of two results joined (merged_result.h): to be looked at, not replayed from
};
const char *record_end_name(RecordEnd end);
std::optional<RecordEnd> record_end_of(const std::string &name); // empty: no such end

struct WindowRecord
{
    std::size_t n_windows = 0; // windows of the run
    RecordEnd end = RecordEnd::complete;
    std::vector<WindowRecordRow> rows; // windows 0, 1, ... in order
    std::vector<RecordedFile> recording; // the files the run read (OdometryState::recording)
};

// The record of a replay that ran from window `first` to the run's last window: the record's rows before it, whose poses
// the replay took over, and its own rows after them.
WindowRecord continued_record(const WindowRecord &record, std::size_t first, std::vector<WindowRecordRow> rows);
// Why such a record must not be written, empty if it may: its rows have to be one run's, so from window 2 on the odometry
// settings are the record's own and its rows hold verdicts (schema 3), and no term was scaled, which no settings file says.
std::string why_not_continued(std::size_t first, bool same_settings, int record_schema, bool term_scaled);

// What tells the recording read now from the one a run read, by the files' content alone (another folder or other names
// are the same recording); empty: the same. Not to be asked where either has no files (a record from before 2026-12-24).
std::string recording_differences(const std::vector<RecordedFile> &recorded, const std::vector<RecordedFile> &now);

class WindowRecordSink
{
public:
    virtual ~WindowRecordSink() = default;
    // false (and `why` says why) if the record can't be kept
    virtual bool write(const WindowRecord &record, std::string &why) = 0;
};
