#pragma once

// The result folder of a run of the window, from the run's start to its end (per-term-probes 11.10), with the run's log
// in it: lio_result_<n>_running while it computes, lio_result_<n> once its result is saved, lio_result_<n>_failed when an
// error ended it; a stopped run leaves nothing. A program that ends in between leaves the folder named _running.

#include "run_log_file.h"

#include <filesystem>
#include <string>
#include <system_error>

// the next free <recording>/lio_result_<n>; a number whose folder is named _running or _failed is taken
std::filesystem::path get_next_result_path(const std::string &recording);

class RunFolder
{
public:
    explicit RunFolder(RunLogFile &log) : log_(&log) {}

    // false: the folder or the log can't be made there; the run goes on without a log of its own
    bool start(const std::filesystem::path &recording, const std::string &settings_file);
    // the folder to save the result to; the log goes on there
    std::filesystem::path begin_result();
    // the result is saved: the log is closed
    void finished();
    // the log is closed, and what there is stays in lio_result_<n>_failed: that folder, or the one that could not be renamed
    std::filesystem::path failed();
    // nothing of the run stays: its own folder is deleted, no other
    std::error_code stopped();
    // what of the run's folder is not as it should be, for the window to say (from its start on); empty: all of it is
    const std::string &problem() const { return problem_; }

private:
    RunLogFile *log_;
    std::filesystem::path recording_, result_;
    std::filesystem::path now_; // the folder as it is named now; empty: this run has none
    bool result_begun_ = false;
    std::filesystem::path left_; // the _running folder that could not be deleted: another program has its log open
    std::string problem_;
    // left_ once more, at the run's end
    void delete_left();
};
