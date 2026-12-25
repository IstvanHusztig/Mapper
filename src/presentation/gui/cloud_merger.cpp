#include "cloud_merger.h"

#include <run_reporting.h>

#include <exception>
#include <stdexcept>

namespace fs = std::filesystem;

namespace
{
    std::string named(const fs::path &path)
    {
        const std::u8string name = path.filename().u8string();
        return std::string(name.begin(), name.end());
    }
}

void CloudMerger::fit(const MergeAsk &ask)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true; // the one before
        number_++;
        state_ = MergeState();
        state_.step = MergeState::Step::Fitting;
        state_.ask = ask;
    }
    start_worker();
}

void CloudMerger::save()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (state_.step != MergeState::Step::Fitted)
            return;
        state_.step = MergeState::Step::Saving;
        state_.error.clear();
        state_.done = state_.of = 0;
    }
    start_worker();
}

void CloudMerger::forget()
{
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
    number_++;
    state_ = MergeState();
}

void CloudMerger::hold()
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (held_)
        return;
    held_ = true;
    stop_ = true;
    if (state_.busy())
        log_info(log_) << "merge: waits for scan processing";
}

void CloudMerger::release()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!held_)
            return;
        held_ = false;
    }
    start_worker();
}

void CloudMerger::close()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        closing_ = true;
        stop_ = true;
    }
    wait();
}

void CloudMerger::wait()
{
    if (worker_.joinable())
        worker_.join();
}

MergeState CloudMerger::state() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    MergeState state = state_;
    state.waits = held_ && state.busy();
    return state;
}

bool CloudMerger::working() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return running_;
}

void CloudMerger::start_worker()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (running_ || held_ || closing_ || !state_.busy())
            return; // a worker still stopping takes it up itself
        running_ = true;
    }
    wait(); // the one before has ended
    worker_ = std::thread([this] { work(); });
}

void CloudMerger::work()
{
    MergeState job;
    for (std::uint64_t number = 0; take(job, number);)
    {
        changed_();
        do_job(job, number);
        changed_();
    }
    changed_();
}

bool CloudMerger::take(MergeState &job, std::uint64_t &number)
{
    std::lock_guard<std::mutex> lock(mutex_);
    running_ = !held_ && !closing_ && state_.busy();
    if (!running_)
        return false;
    stop_ = false;
    job = state_;
    number = number_;
    return true;
}

void CloudMerger::finish(std::uint64_t number, const std::function<void(MergeState &)> &change)
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (number == number_)
        change(state_);
}

void CloudMerger::count(std::uint64_t number, std::size_t done, std::size_t of)
{
    finish(number, [&](MergeState &s) {
        s.done = done;
        s.of = of;
    });
    changed_();
}

void CloudMerger::do_job(const MergeState &job, std::uint64_t number)
{
    const auto counted = [&](std::size_t done, std::size_t of) { count(number, done, of); };
    const bool fitting = job.step == MergeState::Step::Fitting;
    try
    {
        if (fitting)
        {
            const cloud_merge::PairedFit found = cloud_merge::fit_either_way(read_merge_pieces(job.ask.first, job.ask.second, job.ask.pairs, &stop_, counted), job.ask.pairs);
            const cloud_merge::MergeFit &fit = found.fit;
            log_info(log_) << "merge: " << named(job.ask.second) << " fitted onto " << named(job.ask.first) << ": " << 100.0 * fit.share << " % of the shared surface together ("
                           << 100.0 * fit.share_at_start << " % by the marks alone), median distance " << fit.median_distance_m << " m, moved " << fit.moved_m << " m and "
                           << fit.turned_deg << " deg from the marks, the surfaces fix the place to " << fit.held_to_m << " m in the direction they fix it least, " << 100.0 * fit.share_at_spots << " % of the points at the spots together";
            if (cloud_merge::state_of(fit) == cloud_merge::FitState::Wrong)
                throw std::runtime_error("the two clouds do not lie on each other at the spots; check that each pair marks the same thing in both");
            if (found.pairing == cloud_merge::Pairing::Swapped)
                log_info(log_) << "merge: the two spots were marked in the opposite order in the two clouds; paired the other way round";
            finish(number, [&](MergeState &s) {
                s.ask.pairs = found.pairs;
                s.fit = fit;
                s.pairing = found.pairing;
                s.step = MergeState::Step::Fitted;
            });
            return;
        }
        const fs::path out = next_merged_result(job.ask.first);
        write_merged_result({job.ask.first, job.ask.second, out, job.ask.pairs, job.fit}, &stop_, counted, log_);
        finish(number, [&](MergeState &s) {
            s.folder = out;
            s.step = MergeState::Step::Saved;
        });
    }
    catch (const std::exception &e)
    {
        if (stop_)
            return; // held back or given up, not a fault of its own
        log_error(log_) << "merge: " << (fitting ? "no fit: " : "not saved: ") << e.what();
        finish(number, [&](MergeState &s) {
            s.error = e.what();
            s.step = fitting ? MergeState::Step::None : MergeState::Step::Fitted;
        });
    }
}
