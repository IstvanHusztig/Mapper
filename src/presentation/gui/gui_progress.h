#pragma once

// The GUI's ProgressReporter (presentation layer).

#include "run_reporting.h"
#include "stage_model.h"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <functional>
#include <mutex>
#include <utility>
#include <vector>

// Progress of the current run for the run panel (its stages, the fraction done) and Pause/Resume:
// while paused, the run blocks at its next checkpoint. Stages and progress are also forwarded to the console.
class GuiProgress : public ProgressReporter
{
public:
    // changed is called, on the run's thread, whenever there is something new to show
    explicit GuiProgress(ProgressReporter &console, std::function<void()> changed = [] {}) : console_(&console), changed_(std::move(changed)) {}

    // a new run of these stages starts with Loading, not paused
    void reset(const std::vector<RunStage> &planned = {})
    {
        set_paused(false);
        cancelled_.store(false);
        windows_done_.store(0);
        model_.plan(planned);
        start_stage(RunStage::Loading);
    }

    void stage_started(RunStage stage) override
    {
        {
            // waits for a view that is reading finished windows (read_finished_windows)
            std::lock_guard<std::mutex> lock(windows_mutex_);
            start_stage(stage);
        }
        console_->stage_started(stage);
        changed_();
    }
    void progress(std::size_t done, std::size_t total) override
    {
        fraction_.store(total > 0 ? static_cast<float>(done) / static_cast<float>(total) : 0.0f);
        if (stage_.load() == RunStage::Odometry)
            windows_done_.store(done);
        model_.progress(done, total);
        console_->progress(done, total);
        changed_();
    }
    void checkpoint() override
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (cancelled_.load())
                throw RunCancelled();
            if (!paused_)
                return;
            parked_ = true;
            model_.pause(seconds_now()); // the clock stands while nothing is computed
        }
        changed_(); // what a run holds back may go on now
        std::unique_lock<std::mutex> lock(mutex_);
        resumed_.wait(lock, [this] { return !paused_ || cancelled_.load(); });
        parked_ = false;
        if (cancelled_.load())
            throw RunCancelled();
    }

    void change_finished_windows(const std::function<void()> &change) override
    {
        std::lock_guard<std::mutex> lock(windows_mutex_); // waits for a view that is reading them
        change();
    }

    void set_paused(bool paused)
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            paused_ = paused;
            if (!paused)
                model_.resume(seconds_now());
        }
        resumed_.notify_all();
    }
    // the run ends at its next checkpoint, also when it is paused
    void cancel()
    {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            cancelled_.store(true);
        }
        resumed_.notify_all();
    }
    bool cancelled() const { return cancelled_.load(); }
    bool paused() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return paused_;
    }
    // paused, and the run has come to its checkpoint: it computes nothing until it is resumed
    bool parked() const
    {
        std::lock_guard<std::mutex> lock(mutex_);
        return paused_ && parked_ && !cancelled_.load();
    }

    // the run is over: its last stage done, or stopped by an error
    void finish(bool ok) { model_.finish(ok, seconds_now()); }
    // the run's stages with their times, for the stage list
    std::vector<StageEntry> stages() const { return model_.stages(seconds_now()); }
    // of the current run, in all: it computed nothing then
    double paused_seconds() const { return model_.paused_seconds(seconds_now()); }

    RunStage stage() const { return stage_.load(); }
    float fraction() const { return fraction_.load(); }
    // windows the odometry has finished in the current run (their trajectory is final until post-processing)
    std::size_t windows_done() const { return windows_done_.load(); }
    // Calls read(windows_done()) if the odometry is the current stage, under a lock that a stage change takes too.
    // The run changes their poses again only after it announced the next stage or in change_finished_windows (the same
    // lock), so the windows below windows_done() don't change while read runs. Keep read short: the run waits for it at its next stage change.
    template <class Read> void read_finished_windows(Read read)
    {
        std::lock_guard<std::mutex> lock(windows_mutex_);
        if (stage_.load() == RunStage::Odometry)
            read(windows_done_.load());
    }

private:
    void start_stage(RunStage stage)
    {
        model_.start(stage, seconds_now());
        fraction_.store(0.0f);
        stage_.store(stage);
    }

    static double seconds_now() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

    ProgressReporter *console_;
    std::function<void()> changed_;
    std::atomic<RunStage> stage_{RunStage::Loading};
    std::atomic<float> fraction_{0.0f};
    std::atomic<std::size_t> windows_done_{0};
    StageModel model_;
    mutable std::mutex mutex_;
    std::mutex windows_mutex_; // read_finished_windows against stage changes
    std::condition_variable resumed_;
    bool paused_ = false;
    bool parked_ = false; // the run waits at a checkpoint
    std::atomic<bool> cancelled_{false};
};
