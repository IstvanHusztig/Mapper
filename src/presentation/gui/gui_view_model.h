#pragma once

// The GUI's state and actions (presentation layer), without ImGui, GLFW, OpenGL or file dialogs: the settings and
// where they came from, the recording, the current run (pipeline, progress, how it ended) and its worker thread. The
// view (app.cpp) shows it, asks the user for paths and draws the run's data.

#include "app_settings.h"
#include "console_reporting.h"
#include "gui_progress.h"
#include "log_buffer.h"
#include "odometry_config.h"
#include "odometry_pipeline.h"
#include "full_density.h"
#include "saved_result.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

enum class RunState
{
    NothingLoaded, // no recording picked
    Ready,         // a recording is picked
    Running,
    Finished, // saved: RunStatus::summary
    Failed,   // the recording couldn't be loaded or the run stopped with an error: RunStatus::reason; nothing was saved
    Refused   // the settings refuse the run: RunStatus::reason
};

// a saved run, for the result card: what the run logged and saved
struct RunSummary
{
    std::string folder; // the lio_result_<n>
    double trajectory_length_m = 0.0;
    double elapsed_seconds = 0.0;       // as in the results file
    std::optional<int> loops_closed;    // empty: the loop closure was off
    PassageFitSummary passage_fit;      // ran = false: it was off
    std::optional<int> windows_flagged; // windows with a verdict flag; empty: no window was judged
    int windows_judged = 0;
};

struct RunStatus
{
    RunState state = RunState::NothingLoaded;
    std::string reason;
    std::optional<RunSummary> summary;
};

struct SavedResultProgress; // saved_result_folder.h

class GuiViewModel
{
public:
    // run_changed is called, on the run's worker thread or the caller's, whenever there is something new to show
    explicit GuiViewModel(std::function<void()> run_changed = [] {});
    ~GuiViewModel();
    GuiViewModel(const GuiViewModel &) = delete;
    GuiViewModel &operator=(const GuiViewModel &) = delete;

    // ---- settings ----
    // the GUI's defaults: a missing file leaves the built-in defaults
    void load_default_parameters(const std::filesystem::path &file);
    // the run panel's Load: the built-in defaults overlaid by a TOML file; true if it was loaded. Not while a run is
    // going (it reads the settings).
    bool load_parameters(const std::string &file);
    // the settings editor's Apply: these settings from now on, and saved in the loaded file. If that fails, or
    // none is loaded, active_parameters() ends in " (edited)". False while a run is going (it reads the settings).
    bool edit_settings(const OdometryConfig &settings);
    // edited settings that the loaded file does not have yet, as saving them failed: Apply tries again
    bool settings_unsaved() const;
    const OdometryConfig &config() const { return config_; }
    // what the next run also computes; as it was if a run is going
    void set_analysis(const AnalysisOptions &analysis);
    // how the next opened result is thinned
    void set_result_view(const ResultViewOptions &options);
    const GuiPreferences &preferences() const { return preferences_; }
    // where the current settings came from ("built-in defaults" or a file)
    const std::string &active_parameters() const { return active_parameters_; }
    // active_parameters() when the current run started
    const std::string &run_parameters() const { return run_parameters_; }
    // what is wrong with the settings: the last file that couldn't be loaded, or a version that doesn't fit; or empty
    const std::string &parameters_warning() const { return parameters_warning_; }

    // ---- a run ----
    // the recording to process; nothing starts. False if the folder doesn't exist or a run is going; a folder that
    // doesn't exist is named in recording_problem() until a folder is picked.
    bool pick_recording(const std::string &folder);
    // the picked recording's folder (empty before one)
    const std::string &recording() const { return recording_; }
    // why the last folder picked wasn't taken (empty: it was, or none was picked)
    const std::string &recording_problem() const { return recording_problem_; }
    bool can_start() const { return !recording_.empty() && !running(); }
    // Starts a fresh run on the picked recording (nothing from a previous one carries over; the [paths] loaded with the
    // settings do): loads, processes and saves it on a worker thread. False if none is picked, a run is going or the
    // settings refuse it (status() then says why).
    bool start_run();
    // waits until the worker thread has finished (tests)
    void wait_for_run();
    // a run is going
    bool running() const { return running_.load(); }
    // how the run stands, or how the last one ended
    RunStatus status() const;
    // seconds since the current run started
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

    // ---- a saved result (the result view, per-term-probes 10.2) ----
    // Opens a saved result's folder on a thread of its own, from the folder alone (no recording, no cache). A newer open
    // or a run's start overtakes it: its answer is then dropped. The open's number (see shown_result), or 0 if the folder
    // does not exist or a run is going.
    std::uint64_t open_result(const std::string &folder);
    // the result the view shows: the latest one read whole, and its number (each open gets a higher one); none before
    struct ShownResult
    {
        std::shared_ptr<const SavedResult> result;
        std::uint64_t number = 0;
    };
    ShownResult shown_result() const;
    // the shown result's folder (the run panel's Result field); empty when none is shown
    std::string shown_result_folder() const;
    // writes the shown result's places to check as the user left them into its folder (places_to_check.json,
    // per-term-probes 10.3b; the user's notes); empty on success, else why (also logged)
    std::string save_place_notes(const PlaceNotes &notes, std::uint64_t result_number);
    // the shown result's list is not written by this window until the result is opened again (the file can't be read,
    // or another window or program changed it); a save that failed otherwise is tried again
    bool place_notes_refused() const;
    // ---- full density for marked sections (design D28; the user, 2026-12-15) ----
    // Loads a section of the shown result's walk, [from_s, to_s] on the recording's clock, at full density on a thread
    // of its own: only the chunk clouds covering it are read, and only its points kept (a spot's pass: those within the
    // detail around a spot of it, app setting, as it is when read; at most the marked points, app setting; more thinned
    // evenly). The decisions are SectionBook's (full_density.h): over the marked points a section waits for the user's
    // consent (load_over_limit; the user, 2026-12-17: nothing is swapped out), one with no room even then waits until
    // room is made. Returns the section's number, or 0 when the option is off, no result is shown or a run is going.
    // The sections belong to the result shown: another one shown (a newer open read, or a run started) drops them;
    // a refused start or an open that fails leaves them.
    std::uint64_t load_section(double from_s, double to_s, std::uint64_t result_number, const std::optional<Eigen::Vector3f> &spot = std::nullopt);
    struct LoadedSection
    {
        std::uint64_t id = 0;
        double from_s = 0.0, to_s = 0.0;
        std::optional<SectionBall> ball;
        std::vector<SavedPoint> points;
    };
    FullDensityState full_density_state() const;
    // the user agreed, told that the rest of the cloud gets thinner until sections are removed: the waiting sections
    // are loaded, and later ones over the limit too, within the room (for the shown result only)
    void load_over_limit();
    // the points the sections may have in all with the overview whole (their limit, section_limit) and at its coarsest
    // (their room, section_room), measured by the window; no section is read before the first
    void set_section_frame(std::size_t limit, std::size_t room);
    struct SectionChanges
    {
        std::vector<std::shared_ptr<const LoadedSection>> added;
        std::vector<std::uint64_t> dropped;
    };
    // the sections loaded and dropped since the last call, for the result of this number (others' are dropped)
    SectionChanges take_sections(std::uint64_t result_number);
    // a marked section deleted (per-term-probes 10.4): its points go at once, or it is not loaded if still waiting
    void drop_section(std::uint64_t section);
    // the section is asked for, read, waits over the limit or is loaded; false once it was dropped or given up
    bool section_wanted(std::uint64_t section) const;
    // a loaded section shown or hidden (10.4d): hidden, it is not drawn and not counted; shown again, Fits when it is
    // shown now, else why not (the user's consent, or no room). The window shows or hides it in the scene by the answer.
    SectionFit show_section(std::uint64_t section, bool shown);
    SectionStatus section_status(std::uint64_t section) const;
    // tests: called on the reader's thread with the section's number before it is read, so a test can hold it there;
    // set only while no section loads (before the first load_section, or after wait_for_sections)
    void set_section_read_hook(std::function<void(std::uint64_t)> hook) { section_read_hook_ = std::move(hook); }
    // one line on the marked sections' full density ("" before any)
    std::string section_state() const;
    // waits until the sections asked for are loaded (tests)
    void wait_for_sections();
    // the folder being read (empty when none is), and why the last open failed (empty if it didn't)
    std::string result_loading() const;
    // how far the open being read has come (step empty when none is)
    struct LoadingProgress
    {
        std::string folder, step;
        std::size_t chunks_done = 0, chunks = 0;
        bool counting_chunks = false; // the step reads the chunk clouds
        double elapsed_s = 0.0;
    };
    LoadingProgress loading_progress() const;
    std::string result_error() const;
    // the number of the last open that failed (0: none), so the view can tell its own open failed
    std::uint64_t result_failed() const;
    // the open of this number is still being read: its answer can still come (false once it is shown, failed, or
    // overtaken by a newer open or a run's start)
    bool result_pending(std::uint64_t number) const;
    // waits until the result being read is read (tests)
    void wait_for_result();

private:
    // the messages: to the console and the log panel, and the last error kept, to say why a recording couldn't be loaded
    class RunLog : public Logger
    {
    public:
        RunLog(Logger &console, LogBuffer &buffer, LogFile &file, const std::function<void()> &changed)
            : console_(&console), buffer_(&buffer), file_(&file), changed_(&changed)
        {
        }
        void write(LogLevel level, std::string_view message) override;
        void clear();
        std::string last_error() const;

    private:
        Logger *console_;
        LogBuffer *buffer_;
        LogFile *file_;
        const std::function<void()> *changed_;
        mutable std::mutex mutex_;
        std::string last_error_;
    };

    void process();
    RunSummary summary(const std::filesystem::path &folder, double elapsed_seconds) const;
    void set_status(RunStatus status);
    // on the worker thread: the run is over
    void end_run(RunStatus status);

    std::function<void()> run_changed_;
    // declared in this order: the log, the progress and the pipeline report to the console, the pipeline reads the run's config
    ConsoleReporter console_;
    LogBuffer log_buffer_;
    LogFile log_file_;
    RunLog log_{console_, log_buffer_, log_file_, run_changed_};
    GuiProgress progress_{console_, run_changed_};
    OdometryConfig config_;
    AnalysisOptions analysis_;
    ResultViewOptions result_view_;
    std::optional<std::size_t> section_limit_; // under section_mutex_
    OdometryConfig run_config_;
    GuiPreferences preferences_;
    OdometryPipeline pipeline_{run_config_, log_, progress_};
    std::string active_parameters_ = "built-in defaults";
    std::string parameters_file_;   // the loaded file, or empty
    OdometryConfig file_config_;    // the settings as they are in it
    std::string parameters_warning_;
    std::string run_parameters_;
    std::string recording_;
    std::string recording_problem_;
    std::string working_directory_;
    std::atomic<bool> running_{false};
    mutable std::mutex status_mutex_;
    RunStatus status_;
    std::chrono::time_point<std::chrono::system_clock> start_time_;
    std::thread worker_;

    // the result view's loader: one thread at a time; a newer open cancels the older one and drops its answer
    void forget_result_loading();
    mutable std::mutex result_mutex_;
    ShownResult shown_;
    std::uint64_t result_opened_ = 0; // the number of the latest open; an answer of another number is dropped
    std::string result_loading_;
    std::shared_ptr<SavedResultProgress> loading_;
    std::chrono::steady_clock::time_point loading_since_;
    std::string result_error_;
    std::uint64_t result_failed_ = 0;
    std::shared_ptr<std::atomic<bool>> result_cancel_;
    std::string shown_folder_; // the shown result's folder

    // the marked sections' loader: one thread, reading what the book asks in order; the book decides (section_mutex_)
    void section_worker_loop();
    // reads one section's points from its chunk clouds (no lock held); the error that stopped it, or ""
    // reads it, counting the chunk files into reading_chunks_ (under section_mutex_)
    std::string read_section(const std::string &folder, const SectionRead &read, LoadedSection &section, std::size_t &chunks_read);
    std::size_t reading_chunks_done_ = 0, reading_chunks_ = 0; // under section_mutex_
    // with section_mutex_ held: the worker started if it isn't running and there is something to read; true when the
    // caller must start it (after the lock)
    bool section_worker_needed();
    void start_section_worker();
    // with section_mutex_ held: the sections belong to this result (and its folder) from now on
    void sections_belong_to(std::uint64_t result, const std::string &folder);
    // with section_mutex_ held: the line of section_state()
    void note_sections();
    mutable std::mutex section_mutex_;
    SectionBook sections_;
    std::string sections_folder_;
    bool section_worker_busy_ = false;
    std::atomic<bool> sections_cancel_{false}; // at exit
    std::thread section_worker_;
    SectionChanges section_changes_;
    std::function<void(std::uint64_t)> section_read_hook_;
    // the fingerprint of the shown result's list file as last read or written here (result_mutex_)
    std::int64_t place_notes_stamp_ = 0;
    // refused until the result is opened again (result_mutex_)
    bool place_notes_lasting_ = false;
    // the last save's reason, logged once; save_place_notes is called on the main thread only
    std::string last_save_error_;
    std::string section_state_;
    std::thread result_worker_;
};
