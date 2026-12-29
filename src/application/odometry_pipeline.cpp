#include "odometry_pipeline.h"
#include "consistency.h"
#include "run_odometry.h"

#include "loop_closure.h"
#include "lost_hold_step.h"
#include "loop_closure_capture.h"
#include "passage_stage.h"
#include "passage_rests.h"

#include <algorithm>
#include <chrono>
#include <exception>
#include <functional>
#include <iomanip>

namespace
{
    // runs every index in order on the calling thread
    class SerialPassageExecutor : public ParallelExecutor
    {
    public:
        void for_each_index(std::size_t n, const std::function<void(std::size_t)> &body) override
        {
            for (std::size_t i = 0; i < n; i++)
                body(i);
        }
    };

    // log_stage_timing: logs "timing <step> N s" when the step ends (stop() or the end of the scope)
    class StepTiming
    {
    public:
        StepTiming(const OdometryConfig &params, Logger &logger, const char *step)
            : logger_(params.log_stage_timing ? &logger : nullptr), step_(step), start_(std::chrono::steady_clock::now())
        {
        }
        ~StepTiming() { stop(); }
        StepTiming(const StepTiming &) = delete;
        StepTiming &operator=(const StepTiming &) = delete;

        void stop()
        {
            if (!logger_)
                return;
            const std::chrono::duration<double> seconds = std::chrono::steady_clock::now() - start_;
            log_info(*logger_) << "timing " << step_ << " " << std::fixed << std::setprecision(1) << seconds.count() << " s";
            logger_ = nullptr;
        }

    private:
        Logger *logger_;
        const char *step_;
        std::chrono::steady_clock::time_point start_;
    };
    // adds the time from its construction to the end of its scope to one stage's seconds (a stage that did not run stays < 0)
    class StageClock
    {
    public:
        explicit StageClock(double &seconds) : seconds_(seconds), start_(std::chrono::steady_clock::now()) {}
        ~StageClock()
        {
            const std::chrono::duration<double> d = std::chrono::steady_clock::now() - start_;
            seconds_ = std::max(seconds_, 0.0) + d.count();
        }
        StageClock(const StageClock &) = delete;
        StageClock &operator=(const StageClock &) = delete;

    private:
        double &seconds_;
        std::chrono::steady_clock::time_point start_;
    };
    // keeps the passage stage's tables until the run is saved (the output folder is not known before)
    class CollectedPassageReport : public PassageReport
    {
    public:
        explicit CollectedPassageReport(std::vector<PassageReportTable> &tables) : tables_(tables) {}
        bool table(const PassageReportTable &table) override
        {
            tables_.push_back(table);
            return true;
        }

    private:
        std::vector<PassageReportTable> &tables_;
    };
} // namespace

OdometryPipeline::OdometryPipeline(const OdometryConfig &config, Logger &logger, ProgressReporter &progress, RunInputs inputs,
                                   RunServices services, RunPaths initial_paths, bool debug)
    : config_(&config), logger_(&logger), progress_(&progress), debug_(debug), inputs_(std::move(inputs)), services_(std::move(services))
{
    state.paths = std::move(initial_paths);
}

bool OdometryPipeline::load()
{
    StageClock clock(stage_seconds_[0]);
    const OdometryConfig &params = *config_;
    progress_->stage_started(RunStage::Loading);
    progress_->checkpoint();
    if (!inputs_.complete() || !services_.complete() || !inputs_.recording->open(*logger_))
        return false;
    inputs_.recording->set_checkpoint([progress = progress_] { progress->checkpoint(); });
    state.paths.working_directory_preview = inputs_.preview->location();
    state.paths.working_directory_cache = inputs_.points->location();
    std::vector<std::vector<Point3Di>> points_per_file; // the raw recording: only until the windows are cut
    {
        StepTiming timing(params, *logger_, "load_data");
        if (!load_data(*inputs_.recording, *inputs_.preview, params, points_per_file, imu, debug_, *services_.parallel, *logger_))
            return false;
    }
    state.warnings = inputs_.recording->problems();
    state.recording = inputs_.recording->recorded_files();
    if (state.recording.empty())
        log_warning(*logger_) << "The recording's files could not be hashed: the result does not say which recording it is from";
    for (const RecordedFile &file : state.recording)
        log_info(*logger_) << "recording: " << file.role << " " << file.name << ", " << file.bytes << " bytes, sha256 " << file.sha256;
    // gyro_bias_from_rests (passage-fit-stage, design D3): the gyro loses the bias of the rests before any later stage
    // reads it; without a rest the load fails (no uncorrected gyro goes on). Off: the samples are not touched.
    if (params.gyro_bias_from_rests &&
        !remove_gyro_bias_from_rests(imu, Eigen::Vector3d(params.gyro_scale_x, params.gyro_scale_y, params.gyro_scale_z), *logger_))
    {
        load_refusal_ = "gyro_bias_from_rests = true, and the recording has no rest of 4 s at its start or its end to take the gyro "
                        "bias from (the log says what was found). The recording can be processed with the setting off.";
        return false;
    }
    {
        StepTiming timing(params, *logger_, "calculate_trajectory");
        // with the rests' bias gone from the samples, the start-up step would only find how the hands moved, and take it
        // from the whole walk (master review 2026-12-26)
        const bool startup_bias = params.use_remove_imu_bias_from_first_stationary_scan && !params.gyro_bias_from_rests;
        calculate_trajectory(imu_trajectory, imu, params.fusionConventionNwu, params.fusionConventionEnu, params.fusionConventionNed,
                             params.ahrs_gain, debug_, startup_bias,
                             params.startup_gyro_bias_nr_samples, params.startup_gyro_bias_max_variance_deg2_s2, *services_.orientation, *logger_);
    }
    StepTiming timing(params, *logger_, "compute_step_1");
    if (!compute_step_1(points_per_file, params, state, imu_trajectory, windows, *inputs_.points, *logger_, *progress_, &imu))
        return false;
    // (before 2026-12-11 a run went on without windows: it saved an empty result, or crashed in the consistency pass)
    if (windows.empty())
    {
        log_error(*logger_) << "the recording gives no window: too short, or its points' and its IMU's times don't overlap";
        return false;
    }
    return true;
}

bool OdometryPipeline::run_odometry()
{
    StageClock clock(stage_seconds_[1]);
    progress_->stage_started(RunStage::Odometry);
    progress_->checkpoint();
    double ts_failure = 0.0;
    StepTiming timing(*config_, *logger_, "odometry");
    return optimize_windows(windows, *config_, state, ts_failure, debug_, *inputs_.points, *inputs_.preview, *logger_, *progress_, capture_, terms_, snapshots_, record_);
}

bool OdometryPipeline::rebuild_from_record(const WindowRecord &record, std::size_t first, WindowLoop &loop, std::string &why)
{
    progress_->stage_started(RunStage::Odometry);
    return rebuild_window_loop(loop, windows, first, record, *config_, state, *inputs_.points, *logger_, why);
}

WindowCapture OdometryPipeline::capture_of(std::size_t first, std::size_t last, const WindowLoop &loop)
{
    return capture_of_loop(windows, first, last, loop, state, *inputs_.points);
}

bool OdometryPipeline::replay_windows(WindowLoop &loop, std::size_t first, std::size_t last, const WindowRange &range)
{
    StageClock clock(stage_seconds_[1]);
    double ts_failure = 0.0;
    if (!process_windows(loop, windows, first, last, *config_, state, ts_failure, debug_, *inputs_.points, *inputs_.preview, *logger_,
                         *progress_, range))
        return false;
    if (last + 1 == windows.size())
        finish_window_loop(loop, windows, first, state, *config_, *logger_, *progress_);
    if (range.record)
        mark_moved_sections(*range.record, loop.carry);
    return true;
}

OdometrySnapshot OdometryPipeline::snapshot() const
{
    OdometrySnapshot s;
    s.windows = windows;
    s.m_g = state.m_g;
    s.total_length_of_calculated_trajectory = state.total_length_of_calculated_trajectory;
    s.consecutive_distance = state.consecutive_distance;
    return s;
}

bool OdometryPipeline::restore_odometry(const OdometrySnapshot &snapshot, std::string &why)
{
    StageClock clock(stage_seconds_[1]);
    progress_->stage_started(RunStage::Odometry);
    if (snapshot.windows.size() != windows.size())
    {
        why = "the snapshot has " + std::to_string(snapshot.windows.size()) + " windows, the recording " + std::to_string(windows.size());
        return false;
    }
    for (size_t i = 0; i < windows.size(); i++)
        if (snapshot.windows[i].timestamps != windows[i].timestamps)
        {
            why = "the timestamps of window " + std::to_string(i + 1) + " differ from the recording's";
            return false;
        }
    windows = snapshot.windows;
    state.m_g = snapshot.m_g;
    state.total_length_of_calculated_trajectory = snapshot.total_length_of_calculated_trajectory;
    state.consecutive_distance = snapshot.consecutive_distance;
    log_info(*logger_) << "odometry restored from the snapshot (" << windows.size() << " windows)";
    return true;
}

void OdometryPipeline::post_process()
{
    const OdometryConfig &params = *config_;
    if (params.use_loop_closure)
    {
        progress_->stage_started(RunStage::LoopClosure);
        progress_->checkpoint();
        StepTiming timing(params, *logger_, "loop_closure");
        StageClock clock(stage_seconds_[2]);
        LoopClosureReport report;
        run_loop_closure(windows, params, *inputs_.points, *logger_, params.capture_loop_closure ? loop_closure_capture_ : nullptr, &report,
                         [this] { progress_->checkpoint(); }, services_.parallel.get());
        state.loop_closure = loop_closure_summary(report);
        // the ranges the loop closure protected, for the passage stage (change blind-edges-in-fitted-portions D3)
        loop_closure_protected_ranges_ = report.protected_ranges;
    }

    if (params.use_passage_fit)
    {
        progress_->stage_started(RunStage::PassageFit);
        progress_->checkpoint();
        StepTiming timing(params, *logger_, "passage_fit");
        StageClock clock(stage_seconds_[5]);
        // the stage moves the windows only for a portion it publishes; should it throw, the loop closure's stand again
        const std::vector<Window> before = windows;
        passage_tables_.clear();
        CollectedPassageReport report(passage_tables_);
        try
        {
            // a pipeline built without services (as the tests build one) runs the stage's loops on this thread: the
            // stage's sums are reduced in a fixed order, so the result is the same
            SerialPassageExecutor serial;
            ParallelExecutor &parallel = services_.parallel ? *services_.parallel : static_cast<ParallelExecutor &>(serial);
            PassageStageOptions options;
            options.peak_memory_gb = services_.peak_memory_gb;
            options.protected_ranges = loop_closure_protected_ranges_;
            state.passage_fit = run_passage_stage(windows, params, *inputs_.points, imu, parallel, *logger_, *progress_, &report, options);
        }
        catch (const std::exception &e)
        {
            windows = before;
            // code-review R52: the tables made before the error describe portions whose poses are rolled back: dropped,
            // and one result row says that the stage failed
            passage_tables_.clear();
            passage_tables_.push_back(PassageReportTable{"passage_result", {"portion", "status", "reason"}, {{"", "failed", e.what()}}});
            state.passage_fit = PassageFitSummary{};
            state.passage_fit.ran = true;
            state.passage_fit.status = "failed";
            state.passage_fit.error = e.what();
            log_error(*logger_) << "passage fit failed: " << e.what() << "; the loop closure's trajectory stands";
            log_info(*logger_) << "passage fit summary: failed";
        }
    }

    if (params.use_consistency && params.num_constistency_iter > 0)
    {
        progress_->stage_started(RunStage::Consistency);
        progress_->checkpoint();
        StepTiming timing(params, *logger_, "consistency");
        StageClock clock(stage_seconds_[3]);
        if (std::string unsolved = run_consistency(windows, params, *inputs_.points, *logger_, [this] { progress_->checkpoint(); }); !unsolved.empty())
            state.warnings.push_back(std::move(unsolved));
    }
}

std::string OdometryPipeline::save(ResultSink &sink, const GuiPreferences &gui, double elapsed_seconds, PassageReport *passage_report)
{
    std::string missing;
    progress_->stage_started(RunStage::Saving);
    progress_->checkpoint();
    {
        StageClock clock(stage_seconds_[4]);
        StepTiming timing(*config_, *logger_, "save");
        missing = save_result(windows, *config_, state, gui, elapsed_seconds, sink, *inputs_.points, *logger_);
        if (passage_report)
            for (const PassageReportTable &table : passage_tables_)
                if (!passage_report->table(table))
                    log_error(*logger_) << "passage fit: the table " << table.name << " could not be written";
    }
    // one line with every stage's seconds (tools/run_health.py reads it); "n/a" for a stage that did not run
    auto line = log_info(*logger_);
    line << "stage durations: ";
    const char *names[6] = {"loading", "odometry", "loop closure", "consistency", "saving", "passage fit"};
    // the passage stage after the loop closure, and only when it is on: with it off the line is the one before the stage
    std::vector<int> order = {0, 1, 2, 3, 4};
    if (config_->use_passage_fit)
        order = {0, 1, 2, 5, 3, 4};
    bool first = true;
    for (const int k : order)
    {
        line << (first ? "" : ", ") << names[k] << " ";
        first = false;
        if (stage_seconds_[k] < 0.0)
            line << "n/a";
        else
            line << std::fixed << std::setprecision(1) << stage_seconds_[k];
        line << " s";
    }
    return missing;
}

void OdometryPipeline::clear_point_store()
{
    if (inputs_.points)
        inputs_.points->clear();
}

bool OdometryPipeline::load_window_points(std::size_t window, std::vector<Point3Di> &points) const
{
    return inputs_.points && inputs_.points->load(PointSet::WindowIntermediate, window, points);
}
