#pragma once
// Merges two saved results on a thread of its own (change merge-two-clouds): reads the points around the marked spots, fits,
// and after the user's look writes the merged result. While a run computes it waits, as an export does. Without ImGui, GLFW
// or OpenGL.

#include "merged_result.h"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

class Logger;

struct MergeAsk
{
    std::filesystem::path first, second; // the results' folders; the first one keeps its place
    cloud_merge::SpotPairs pairs;
};

struct MergeState
{
    enum class Step
    {
        None,
        Fitting, // the points read, then fitted
        Fitted,  // to be looked at
        Saving,
        Saved
    };
    Step step = Step::None;
    MergeAsk ask;                  // from Fitted on its pairs as they belong together
    cloud_merge::MergeFit fit;     // from Fitted on
    cloud_merge::Pairing pairing = cloud_merge::Pairing::AsMarked; // from Fitted on
    bool waits = false;            // fitting or saving, held back by scan processing
    std::size_t done = 0, of = 0;  // files read or written; of 0: not counted
    std::string error;             // why the last fit (None) or save (Fitted) failed
    std::filesystem::path folder;  // Saved: the merged result
    bool busy() const { return step == Step::Fitting || step == Step::Saving; }
};

class CloudMerger
{
public:
    // changed: called on the merger's thread when its state has changed
    CloudMerger(Logger &log, std::function<void()> changed) : log_(log), changed_(std::move(changed)) {}
    ~CloudMerger() { close(); }
    CloudMerger(const CloudMerger &) = delete;
    CloudMerger &operator=(const CloudMerger &) = delete;

    // a new merge in place of the one before, which is stopped
    void fit(const MergeAsk &ask);
    // the fitted one written into a folder beside the first result; nothing unless it is Fitted
    void save();
    // discarded, or its result taken over: nothing is left of it (a save going on is stopped, its folder removed)
    void forget();
    // A run starts or goes on: what goes on is stopped and done again after release. Doesn't wait.
    void hold();
    void release();
    // the window closes: stopped and waited for
    void close();

    MergeState state() const;
    // its thread still reads, fits or writes, a stopped one too until it has ended
    bool working() const;
    // waits until what was asked is done (tests)
    void wait();

private:
    void start_worker(); // unless it runs, is held or has nothing to do
    void work();
    bool take(MergeState &job, std::uint64_t &number);
    void do_job(const MergeState &job, std::uint64_t number);
    // what became of the job, unless another one was asked meanwhile
    void finish(std::uint64_t number, const std::function<void(MergeState &)> &change);
    void count(std::uint64_t number, std::size_t done, std::size_t of);

    Logger &log_;
    std::function<void()> changed_;
    std::atomic<bool> stop_{false}; // the job going on; the worker takes it back when it takes the next one
    mutable std::mutex mutex_;      // of what follows
    MergeState state_;
    std::uint64_t number_ = 0; // of the merge asked last
    bool held_ = false, closing_ = false, running_ = false;
    std::thread worker_; // the main thread's
};
