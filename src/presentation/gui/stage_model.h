#pragma once

// The stages of a run with their times, for the run panel's stage list (presentation layer). Without ImGui, GLFW or
// OpenGL. Every time is in seconds on one clock. Safe to call from any thread.

#include "run_reporting.h"

#include <algorithm>
#include <cstddef>
#include <mutex>
#include <optional>
#include <vector>

struct StageEntry
{
    enum class State
    {
        ToCome,
        Running,
        Done,
        Stopped // the run ended in it with an error
    };
    RunStage stage = RunStage::Loading;
    State state = State::ToCome;
    double seconds = 0.0;              // since it started, or how long it took
    std::size_t done = 0, total = 0;   // its progress; total 0: it reported none
};

class StageModel
{
public:
    // a new run with these stages, none started
    void plan(const std::vector<RunStage> &stages)
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        entries_.clear();
        paused_at_.reset();
        paused_s_ = 0.0;
        for (const RunStage stage : stages)
            entries_.push_back({{stage}, 0.0});
    }
    // The run reports a stage: the one before it is done. A stage the plan doesn't name goes after those started so far.
    void start(RunStage stage, double now)
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        const auto found = std::find_if(entries_.begin(), entries_.end(), [&](const Timed &t) { return t.entry.stage == stage; });
        if (found != entries_.end() && found->entry.state == StageEntry::State::Running)
            return;
        end_running(StageEntry::State::Done, now);
        auto place = found;
        if (place == entries_.end())
        {
            const auto first_to_come = std::find_if(entries_.begin(), entries_.end(), [](const Timed &t) { return t.entry.state == StageEntry::State::ToCome; });
            place = entries_.insert(first_to_come, Timed{{stage}, 0.0});
        }
        place->entry = {stage, StageEntry::State::Running};
        place->started = now;
    }
    void progress(std::size_t done, std::size_t total)
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        for (Timed &t : entries_)
            if (t.entry.state == StageEntry::State::Running)
            {
                t.entry.done = done;
                t.entry.total = total;
            }
    }
    // the run computes nothing from now on, until resume: the time between doesn't count. Twice in a row: once.
    void pause(double now)
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        if (!paused_at_)
            paused_at_ = now;
    }
    void resume(double now)
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        end_pause(now);
    }
    // of the run so far, in all
    double paused_seconds(double now) const
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        return paused_s_ + (paused_at_ ? now - *paused_at_ : 0.0);
    }
    // the run is over: its last stage done, or stopped by an error
    void finish(bool ok, double now)
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        end_pause(now);
        end_running(ok ? StageEntry::State::Done : StageEntry::State::Stopped, now);
    }
    std::vector<StageEntry> stages(double now) const
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        std::vector<StageEntry> result;
        for (const Timed &t : entries_)
        {
            result.push_back(t.entry);
            if (t.entry.state == StageEntry::State::Running)
                result.back().seconds = paused_at_.value_or(now) - t.started;
        }
        return result;
    }

private:
    struct Timed
    {
        StageEntry entry;
        double started = 0.0;
    };
    void end_pause(double now)
    {
        if (!paused_at_)
            return;
        const double length = now - *paused_at_;
        for (Timed &t : entries_)
            if (t.entry.state == StageEntry::State::Running)
                t.started += length;
        paused_s_ += length;
        paused_at_.reset();
    }
    void end_running(StageEntry::State state, double now)
    {
        for (Timed &t : entries_)
            if (t.entry.state == StageEntry::State::Running)
            {
                t.entry.state = state;
                t.entry.seconds = now - t.started;
            }
    }

    mutable std::mutex mutex_;
    std::vector<Timed> entries_;
    std::optional<double> paused_at_;
    double paused_s_ = 0.0;
};
