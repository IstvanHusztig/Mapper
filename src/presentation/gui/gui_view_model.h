#pragma once

// The GUI's state and actions (presentation layer), without ImGui, GLFW, OpenGL or file dialogs: the settings and
// where they came from and the recording of each Processing tab, the one run (pipeline, progress, how it ended) with its
// worker thread and the runs waiting for it, and the results opened. The view (app.cpp) shows it, asks the user for
// paths and draws the run's data.

#include "app_settings.h"
#include "cloud_merger.h"
#include "console_reporting.h"
#include "gui_progress.h"
#include "log_buffer.h"
#include "odometry_config.h"
#include "odometry_pipeline.h"
#include "opened_results.h"
#include "place_exporter.h"
#include "processing_setup.h"
#include "run_folder.h"
#include "run_log_file.h"
#include "run_queue.h"
#include "scan_downloader.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

class GuiViewModel
{
public:
    // run_changed is called, on the run's worker thread or the caller's, whenever there is something new to show
    explicit GuiViewModel(std::function<void()> run_changed = [] {}, ScanDownloader::Services dlidar = dlidar_services());
    ~GuiViewModel();
    GuiViewModel(const GuiViewModel &) = delete;
    GuiViewModel &operator=(const GuiViewModel &) = delete;

    // ---- the Processing tabs' setups (design D38) ----
    // The settings, the recording, Start and the status below are those of the tab selected; a new tab's setup starts as
    // tab 0's (the defaults loaded at the start), which is no tab of the window. A file changed since the tab loaded it,
    // by another tab's Apply say, is read again when another tab was selected before, and at its Start.
    void select_setup(std::uint64_t tab);
    // its tab closed: taken off the queue, its setup gone. False while its run goes.
    bool close_setup(std::uint64_t tab);
    // a tab's recording folder (empty: none, or no such tab)
    std::string recording_of(std::uint64_t tab) const;
    RunStatus status_of(std::uint64_t tab) const;
    // the tab whose run goes, or ran last; none before the first, or once it is closed
    std::optional<std::uint64_t> run_tab() const { return run_tab_; }
    // the run that goes, or went last, is the selected tab's: run(), progress() and elapsed_seconds() are about it
    bool run_here() const { return run_tab_ == selected_setup_; }
    // the selected tab's run goes or waits: its parameters and its recording are fixed
    bool busy() const { return (running() && run_here()) || queue_.place(selected_setup_) > 0; }
    // the selected tab's place in the queue (1: the next to run); 0: it doesn't wait
    std::size_t queue_place() const { return queue_.place(selected_setup_); }
    std::size_t runs_waiting() const { return queue_.size(); }
    // the selected tab off the queue, ready again; false if it didn't wait
    bool leave_queue();
    // the next run of the queue, when no run goes: true if one was started (run_tab() is its tab). The window calls it
    // once it has taken what it needs of the run before.
    bool start_waiting_run();

    // ---- settings ----
    // the GUI's defaults: a missing file leaves the built-in defaults
    void load_default_parameters(const std::filesystem::path &file);
    // the run panel's Load: the built-in defaults overlaid by a TOML file; true if it was loaded. Not while the
    // tab is busy (its run reads the settings).
    bool load_parameters(const std::string &file);
    // the settings editor's Apply: these settings from now on, and saved in the loaded file. If that fails, or
    // none is loaded, active_parameters() ends in " (edited)". False while the tab is busy (its run reads them).
    bool edit_settings(const OdometryConfig &settings);
    // edited settings that the loaded file does not have yet, as saving them failed: Apply tries again
    bool settings_unsaved() const;
    const OdometryConfig &config() const { return setup().config; }
    // what the next run also computes; as it was if a run is going
    void set_analysis(const AnalysisOptions &analysis);
    const GuiPreferences &preferences() const { return setup().preferences; }
    // where the current settings came from ("built-in defaults" or a file)
    const std::string &active_parameters() const { return setup().active_parameters; }
    // what is wrong with the settings: the last file that couldn't be loaded, or a version that doesn't fit; or empty
    const std::string &parameters_warning() const { return setup().parameters_warning; }

    // ---- a run ----
    // the recording to process; nothing starts. False if the folder doesn't exist, holds more than one laz or csv, or the
    // tab is busy; recording_problem() then says why (not for a busy tab) until a folder is picked. With more than one
    // laz or csv no recording is picked any more.
    bool pick_recording(const std::string &folder);
    // the picked recording's folder (empty before one)
    const std::string &recording() const { return setup().recording; }
    // why the last folder picked wasn't taken (empty: it was, or none was picked)
    const std::string &recording_problem() const { return setup().recording_problem; }
    bool can_start() const { return !setup().recording.empty() && !busy(); }
    // Starts a fresh run on the picked recording (nothing from a previous one carries over; the [paths] loaded with the
    // settings do): loads, processes and saves it on a worker thread. While another tab's run goes it waits in the queue
    // (status() Queued). False if none is picked, the tab is busy, the settings refuse it (status() then says why) or the
    // folder holds more than one recording by now (recording_problem()); what is being read then goes on.
    bool start_run();
    // waits until the worker thread has finished (tests)
    void wait_for_run();
    // a run is going, in any tab
    bool running() const { return running_.load(); }
    // how the run stands, or how the last one ended
    RunStatus status() const;
    // seconds since the current run started, without its pauses
    double elapsed_seconds() const;
    GuiProgress &progress() { return progress_; }
    // the folder of the current run's files (empty before one)
    const std::string &working_directory() const { return working_directory_; }
    // the current run's data, for drawing
    const OdometryPipeline &run() const { return pipeline_; }
    // its settings: those loaded when it started, with the analysis options
    const OdometryConfig &run_config() const { return run_config_; }
    // removes the run's stored points (at exit); left while a run is still going
    void clear_point_store();
    // where every message goes: the console and the log panel
    Logger &log() { return log_; }
    // the messages since the last run's start, for the log panel
    const LogBuffer &log_buffer() const { return log_buffer_; }
    // every message from now on also in this file (the window's session log; the one before kept beside it); false when
    // it can't be made
    bool write_log_to(const std::filesystem::path &file) { return log_file_.open(file); }

    // ---- the saved results opened (the result view, per-term-probes 10.2; one per Results tab, design D38) ----
    OpenedResults &results() { return results_; }
    const OpenedResults &results() const { return results_; }
    // the selected Results tab's
    OpenResult &result() { return results_.front(); }
    const OpenResult &result() const { return results_.front(); }
    // The run waits at its next checkpoint; what it holds back (results, marked sections, exports) goes on meanwhile.
    void pause_run() { progress_.set_paused(true); }
    // What is read or written stops first; the run goes on when it has (continue_run): it would slow the run's next
    // window, and a window at its time limit gives another result.
    void resume_run();
    // The run ends at its next step, also a paused one: status() Cancelled, nothing of it is saved, and a result folder it
    // had begun is deleted. Nothing when none goes.
    void cancel_run();
    // resumed, but something is still stopping
    bool resuming() const { return resuming_; }
    // once a frame: a resumed run goes on as soon as nothing is read or written any more
    void continue_run();
    // Scans are copied or processed, or wait for their turn: the PC must not go to sleep. Not for a paused run.
    bool must_stay_awake() const;
    // no run computes: none goes, or it is paused and has come to its checkpoint
    bool may_read() const { return !resuming_ && (!running() || progress_.parked()); }
    // what is asked of a result waits: a run computes, or one waits to start and none is paused
    bool results_held() const { return !may_read() || (!running() && queue_.size() > 0); }
    // Unless results_held: the marked sections and the exports a run held back go on, and the next
    // result waiting is read; true if a load was started.
    bool open_next_result();
    // writes places of the results as clouds of their own; held while a run goes
    PlaceExporter &exporter() { return exporter_; }
    // merges two results; held while a run goes
    CloudMerger &merger() { return merger_; }
    // fetches scans from a dLidar; held while a run goes
    ScanDownloader &downloader() { return downloader_; }

private:
    // the messages: to the console and the log panel, and the last error kept, to say why a recording couldn't be loaded
    class RunLog : public Logger
    {
    public:
        RunLog(Logger &console, LogBuffer &buffer, LogFile &file, const std::function<void()> &changed, const std::atomic<bool> &running)
            : console_(&console), buffer_(&buffer), file_(&file), changed_(&changed), running_(&running)
        {
        }
        void write(LogLevel level, std::string_view message) override;
        void clear();
        // the run's last error: while it goes, one of the window's thread is another tab's (a refused Start there)
        std::string last_error() const;

    private:
        Logger *console_;
        LogBuffer *buffer_;
        LogFile *file_;
        const std::function<void()> *changed_;
        const std::atomic<bool> *running_;
        const std::thread::id window_thread_ = std::this_thread::get_id();
        mutable std::mutex mutex_;
        std::string last_error_;
    };

    // what reads or writes beside the runs stops, or goes on
    void hold_others();
    void release_others();
    void process();
    // what run_and_save leaves for the run's end
    struct SavedRun
    {
        std::filesystem::path folder;
        double elapsed_seconds = 0.0; // without the pauses
        bool odometry_complete = false;
    };
    // on the worker thread, the recording loaded: the stages and the result. Every file is closed and nothing holds the
    // pipeline any more when it returns: the window may close as soon as the run reports it is over (the threading check
    // of 2026-12-17)
    SavedRun run_and_save();
    // on the worker thread: the run was cancelled; its folder is deleted
    void end_cancelled();
    // on the worker thread: the recording can't be processed, the reason logged
    void end_not_loaded();
    // on the worker thread: an error ended the run; one that was stopped before ends as cancelled
    void end_with_error(const std::string &error);
    // on the worker thread: the run's log, with its settings beside it, stays in the folder named as failed
    void keep_failed_run();
    RunSummary summary(const std::filesystem::path &folder, double elapsed_seconds) const;
    ProcessingSetup &setup() { return *setups_.at(selected_setup_); }
    const ProcessingSetup &setup() const { return *setups_.at(selected_setup_); }
    void set_status(ProcessingSetup &setup, RunStatus status);
    // the selected tab's settings are those its file holds now, unless it is busy or has edits the file hasn't got
    void follow_parameters_file();
    // a new recording or other settings: how the last run ended, or why it was refused, no longer counts
    void ready_again();
    void begin_run(std::uint64_t tab);
    // on the worker thread: the run is over
    void end_run(RunStatus status);

    std::function<void()> run_changed_;
    // declared in this order: the log, the progress and the pipeline report to the console, the pipeline reads the run's config
    ConsoleReporter console_;
    LogBuffer log_buffer_;
    LogFile log_file_;
    std::atomic<bool> running_{false};
    RunLog log_{console_, log_buffer_, log_file_, run_changed_, running_};
    GuiProgress progress_{console_, run_changed_};
    AnalysisOptions analysis_;
    OdometryConfig run_config_;
    // the run's own messages and stages, also to the log in its result folder
    RunLogFile run_log_file_;
    RunFolder run_folder_{run_log_file_};
    TeeLogger run_log_{log_, run_log_file_};
    StagesInLog run_progress_{progress_, run_log_file_};
    OdometryPipeline pipeline_{run_config_, run_log_, run_progress_};
    std::map<std::uint64_t, std::unique_ptr<ProcessingSetup>> setups_; // by tab; 0: the defaults
    std::uint64_t selected_setup_ = 0;
    RunQueue queue_;
    bool resuming_ = false; // the window's thread only
    std::optional<std::uint64_t> run_tab_;
    ProcessingSetup *run_setup_ = nullptr; // run_tab_'s, for the run's thread: it stays while the run goes
    std::string working_directory_;
    mutable std::mutex status_mutex_;
    std::chrono::time_point<std::chrono::system_clock> start_time_;
    std::thread worker_;

    // declared after the log and the running flag it reads; destroyed first, waiting for its threads
    OpenedResults results_{log_, run_changed_, [this] { return !may_read(); }};
    PlaceExporter exporter_{log_, run_changed_};
    CloudMerger merger_{log_, run_changed_};
    ScanDownloader downloader_;
};
