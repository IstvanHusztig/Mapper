#pragma once

#include "lidar_odometry.h"
#include "odometry_snapshot.h"
#include "output_ports.h"
#include "passage_portions.h"
#include "run_reporting.h"
#include "window_capture.h"
#include "solve_snapshot_sink.h"
#include "window_term_sink.h"
#include "window_record.h"

#include <string>
#include <vector>

class LoopClosureCaptureSink; // loop_closure_capture.h (not included: loop_closure.h must not meet <windows.h>'s near/far)

// One processing run, shared by the CLI and the GUI:
//   load (load_data -> calculate_trajectory -> compute_step_1)
//   -> run_odometry (optimize_windows)
//   -> post_process (loop closure if use_loop_closure, then the passage stage if use_passage_fit, then consistency if
//      use_consistency)
//   -> save (save_result)
// Each stage is reported to the ProgressReporter (with a pause checkpoint at its start); messages go to
// the Logger. The pipeline owns the run's inputs (recording, point store, preview). The config, logger and
// reporter must outlive the pipeline. The services (the AHRS, the parallel executor) come from make_run_services. The run's data members are public because
// the GUI views them (trajectory, point cloud preview).
class OdometryPipeline
{
public:
    // initial_paths: the [paths] section loaded with the settings; the run fills in the working folders
    // inputs: from make_folder_inputs; services: from make_run_services; empty inputs or services make load() fail
    OdometryPipeline(const OdometryConfig &config, Logger &logger, ProgressReporter &progress, RunInputs inputs = {},
                     RunServices services = {}, RunPaths initial_paths = {}, bool debug = false);

    // reads the recording, estimates the IMU orientation and cuts the windows; false if loading failed
    bool load();
    // why load() failed, when the recording itself could be read (gyro_bias_from_rests without a rest); empty otherwise
    const std::string &load_refusal() const { return load_refusal_; }
    // LiDAR odometry over all windows; false on failure
    bool run_odometry();
    // where run_odometry writes a window capture (capture_windows_from_s / _to_s); none if not set
    void set_window_capture(WindowCaptureSink *sink) { capture_ = sink; }
    // where post_process writes the loop closure capture (capture_loop_closure); none if not set
    void set_loop_closure_capture(LoopClosureCaptureSink *sink) { loop_closure_capture_ = sink; }
    // where run_odometry writes each window's per-term table (log_window_terms); none if not set (the log line is written
    // without it too)
    void set_window_terms(WindowTermSink *sink) { terms_ = sink; }
    // where run_odometry writes the solve snapshots of the probe range (probe_snapshot_*); none if not set
    void set_solve_snapshots(SolveSnapshotSink *sink) { snapshots_ = sink; }
    // where run_odometry writes the record of the run (write_window_record); none if not set
    void set_window_record(WindowRecordSink *sink) { record_ = sink; }

    // A replay from a run's record (per-term-probes D32, 19.2-19.3; dMapper --replay-from), after load, in place of
    // run_odometry: the window loop's state before window `first` rebuilt from the record (rebuild_window_loop; the
    // odometry stage is reported), then
    bool rebuild_from_record(const WindowRecord &record, std::size_t first, WindowLoop &loop, std::string &why);
    // ... the state and windows first..last as a window capture holds them (outcomes not filled), or
    WindowCapture capture_of(std::size_t first, std::size_t last, const WindowLoop &loop);
    // ... windows first..last run again; when `last` is the run's last window the odometry is finished as in a run, so
    // post_process and save can follow. false: cancelled (a window's distance was not a number)
    bool replay_windows(WindowLoop &loop, std::size_t first, std::size_t last, const WindowRange &range);
    // what the later stages read from the odometry (the windows and three values of the run state)
    OdometrySnapshot snapshot() const;
    // in place of run_odometry, after load: takes the windows and run state from a snapshot of an earlier run with the same
    // recording; false (and `why` names the difference) if its window count or window timestamps differ from the loaded ones
    bool restore_odometry(const OdometrySnapshot &snapshot, std::string &why);
    // loop closure, the passage stage and the consistency pass, each only when enabled in the config. An error inside
    // the passage stage is caught here: the windows are the loop closure's again, state.passage_fit says "failed" with
    // the error, and the run goes on (the CLI ends it with exit 1 when passage_fit_strict is on)
    void post_process();
    // run_odometry + post_process; returns run_odometry's result (post-processing runs regardless, as in the CLI)
    bool run_all();
    // writes the result (session, trajectories, LAZ, parameters, results report) to the sink, and the passage stage's
    // tables to passage_report (kept in memory since the stage ran; null: not written)
    // empty when the whole result is saved, else what of it is missing
    [[nodiscard]] std::string save(ResultSink &sink, const GuiPreferences &gui, double elapsed_seconds, PassageReport *passage_report = nullptr);

    // removes the run's stored points (the GUI at exit)
    void clear_point_store();
    // a window's stored (decimated) points, e.g. for a preview; false without inputs or data
    bool load_window_points(std::size_t window, std::vector<Point3Di> &points) const;

    const OdometryConfig &config() const { return *config_; }

    std::vector<std::vector<Point3Di>> points_per_file;
    Imu imu;
    ImuTrajectory imu_trajectory; // AHRS orientation per IMU sample
    std::vector<Window> windows;
    OdometryState state;

private:
    const OdometryConfig *config_;
    Logger *logger_;
    ProgressReporter *progress_;
    bool debug_;
    WindowCaptureSink *capture_ = nullptr;
    LoopClosureCaptureSink *loop_closure_capture_ = nullptr;
    WindowTermSink *terms_ = nullptr;
    SolveSnapshotSink *snapshots_ = nullptr;
    WindowRecordSink *record_ = nullptr;
    // seconds per stage (loading, odometry, loop closure, consistency, saving, and last the passage stage) of this run,
    // < 0 for a stage that did not run; logged as one "stage durations" line at the end of save() (tools/run_health.py
    // reads it). The line names the passage stage, after the loop closure, only when use_passage_fit is on.
    double stage_seconds_[6] = {-1.0, -1.0, -1.0, -1.0, -1.0, -1.0};
    std::vector<PassageReportTable> passage_tables_; // the passage stage's tables, until save()
    // the ranges this run's loop closure protected (loop_closure_skip_blind_edges), handed to the passage stage
    std::optional<std::vector<PassageProtectedRange>> loop_closure_protected_ranges_;
    std::string load_refusal_;
    RunInputs inputs_;
    RunServices services_;
};
