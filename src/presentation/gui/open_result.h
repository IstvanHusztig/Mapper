#pragma once

// One opened saved result (the result view, per-term-probes 10.2; one per Results tab, design D38): its folder read on
// a thread of its own, the result shown, the user's places to check saved into its folder, and the marked sections
// loaded at full density (design D28). No ImGui, GLFW or OpenGL: the view shows it, the tests drive it.

#include "read_turn.h"
#include "app_settings.h"
#include "cloud_cubes.h"
#include "full_density.h"
#include "memory_budget.h"
#include "run_reporting.h"
#include "saved_result.h"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

struct SavedResultProgress; // saved_result_folder.h

class OpenResult
{
public:
    // changed is called, on any thread, whenever there is something new to show; reading_held says whether nothing may be read now (a run computes)
    // (nothing is opened or loaded at full density then: it would slow the run, whose time limit changes its result);
    // section_turn: shared by the results open side by side, whose sections are read one at a time
    OpenResult(Logger &log, std::function<void()> changed, std::function<bool()> reading_held, std::shared_ptr<ReadTurn> section_turn = std::make_shared<ReadTurn>());
    ~OpenResult();
    OpenResult(const OpenResult &) = delete;
    OpenResult &operator=(const OpenResult &) = delete;

    // how the next open is thinned, and whether marked sections are loaded at full density
    void set_result_view(const ResultViewOptions &options);
    // where its messages go (the window's log; PlaceMarks writes a lost save there)
    Logger &log() { return log_; }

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
    // the shown result's folder (the Result field); empty when none is shown
    std::string shown_result_folder() const;
    // writes the shown result's places to check as the user left them into its folder (places_to_check.json,
    // per-term-probes 10.3b; the user's notes); empty on success, else why (also logged)
    std::string save_place_notes(const PlaceNotes &notes, std::uint64_t result_number);
    // writes their report beside it (places_report.txt, 10.7); without a mark of the user's only over one that is there.
    // Why it could not be written is logged; the list is saved all the same
    void save_places_report(const std::string &text, bool marks, std::uint64_t result_number);
    // the report as it is in the shown result's folder; empty: none
    std::string saved_places_report(std::uint64_t result_number) const;
    // the shown result's list is not written by this window until the result is opened again (the file can't be read,
    // or another window or program changed it); a save that failed otherwise is tried again
    bool place_notes_refused() const;

    // ---- full density for marked sections (design D28; the user, 2026-12-15) ----
    // Loads a section of the shown result's walk, [from_s, to_s] on the recording's clock, at full density on a thread
    // of its own: only the chunk clouds covering it are read, and only its points kept (a spot's pass: those within the
    // detail around a spot of it, app setting, as it is when read). The decisions are SectionBook's (full_density.h): a
    // section is loaded with every point, or not at all when the free memory does not hold it (the log says so, its box
    // offers to try again). Returns the section's number, or 0 when the option is off, no result is shown or a run is
    // going. The sections belong to the result shown: another one shown (a newer open read) drops
    // them; a refused start or an open that fails leaves them.
    std::uint64_t load_section(double from_s, double to_s, std::uint64_t result_number, const std::optional<Eigen::Vector3f> &spot = std::nullopt);
    struct LoadedSection
    {
        std::uint64_t id = 0;
        double from_s = 0.0, to_s = 0.0;
        std::optional<SectionBall> ball;
        std::vector<SavedPoint> points; // in the order of their cubes
        std::vector<CloudCube> cubes;
        std::vector<std::array<double, 2>> no_cloud; // parts of its time whose chunk cloud is missing
    };
    FullDensityState full_density_state() const;
    // tests: the points the memory holds for one more section (section_points_for_memory of the free memory)
    void set_section_memory(std::function<std::size_t()> points) { section_memory_ = std::move(points); }
    struct SectionChanges
    {
        std::vector<std::shared_ptr<const LoadedSection>> added;
        std::vector<std::uint64_t> dropped;
    };
    // the sections loaded and dropped since the last call, for the result of this number (others' are dropped)
    SectionChanges take_sections(std::uint64_t result_number);
    // a marked section deleted (per-term-probes 10.4): its points go at once, or it is not loaded if only asked
    void drop_section(std::uint64_t section);
    // the section is asked for, read, was tried or is loaded; false once it was dropped or given up
    bool section_wanted(std::uint64_t section) const;
    // a section shown or hidden (10.4d): hidden, it stays in memory and is not drawn
    void show_section(std::uint64_t section, bool shown);
    SectionStatus section_status(std::uint64_t section) const;
    // tests: called on the reader's thread with the section's number before it is read, so a test can hold it there;
    // set only while no section loads (before the first load_section, or after wait_for_sections)
    void set_section_read_hook(std::function<void(std::uint64_t)> hook) { section_read_hook_ = std::move(hook); }
    // A run starts or goes on: the section being read is stopped and asked again, none is read until release_sections (design
    // D38). Called again until the reader has stopped, that reads them on.
    void hold_sections();
    void release_sections();
    // one line on the marked sections' full density ("" before any)
    std::string section_state() const;
    // waits until the sections asked for are loaded (tests)
    void wait_for_sections();

    // the folder being read (empty when none is)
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
    // why the last open failed (empty if it didn't)
    std::string result_error() const;
    // the number of the last open that failed (0: none), so the view can tell its own open failed
    std::uint64_t result_failed() const;
    // waits until the result being read is read (tests)
    void wait_for_result();

    // a run starts or goes on: the open being read is cancelled (nothing is read from disk while a run computes); the result
    // shown and its sections stay, in their own tab (design D38)
    void cancel_loading();
    // a result or a marked section is being read, a cancelled one too until it has stopped
    bool reading() const;
    // the result's reader still works, a cancelled one too: open_result would wait for it
    bool result_being_read() const { return result_worker_busy_.load(); }

private:
    Logger &log_;
    std::function<void()> changed_;
    std::function<bool()> reading_held_;
    std::shared_ptr<ReadTurn> section_turn_;
    ResultViewOptions result_view_;

    // the loader: one thread at a time; a newer open cancels the older one and drops its answer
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
    // the fingerprint of the shown result's list file as last read or written here (result_mutex_)
    std::int64_t place_notes_stamp_ = 0;
    // refused until the result is opened again (result_mutex_)
    bool place_notes_lasting_ = false;
    // the last save's reason, logged once; save_place_notes is called on the main thread only
    std::string last_save_error_;
    std::string last_report_error_; // the same for the report
    // what the reader brought, unless a newer open or a run overtook it (false: dropped)
    bool take_result(const std::shared_ptr<const SavedResult> &result, const std::string &error, std::uint64_t number, const std::string &folder);

    std::thread result_worker_;
    std::atomic<bool> result_worker_busy_{false};

    // the marked sections' loader: one thread, reading what the book asks in order; the book decides (section_mutex_)
    void section_worker_loop();
    // false: nothing more to read, or stopped
    bool read_next_section();
    // reads one section's points from its chunk clouds (no lock held), counting the chunk files into reading_chunks_
    // (under section_mutex_); the error that stopped it, or ""
    std::string read_section(const std::string &folder, const SectionRead &read, LoadedSection &section, std::size_t &chunks_read);
    // with section_mutex_ held: the worker started if it isn't running and there is something to read; true when the
    // caller must start it (after the lock)
    bool section_worker_needed();
    void start_section_worker();
    // with section_mutex_ held: the sections belong to this result (and its folder) from now on
    void sections_belong_to(std::uint64_t result, const std::string &folder);
    // with section_mutex_ held: the line of section_state()
    void note_sections();
    std::size_t reading_chunks_done_ = 0, reading_chunks_ = 0; // under section_mutex_
    mutable std::mutex section_mutex_;
    SectionBook sections_;
    std::function<std::size_t()> section_memory_ = [] { return section_points_for_memory(free_memory_bytes()); };
    std::string sections_folder_;
    bool section_worker_busy_ = false;
    std::atomic<bool> sections_stop_{false}; // while a run computes or waits to start, and at exit
    std::thread section_worker_;
    SectionChanges section_changes_;
    std::function<void(std::uint64_t)> section_read_hook_;
    std::string section_state_;
};
