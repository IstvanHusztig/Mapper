#pragma once

// The log of one run as a file in its result folder (per-term-probes 11.10): dMapper_log_<version>_<date-time>.txt, every
// message with its time, written as the run goes, so that a crash keeps it. Whoever is sent the result folder reads in it
// what the run did; paths are written from the recording's and the result's folder on, without the folders above them.

#include "run_reporting.h"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

inline constexpr const char *run_log_prefix = "dMapper_log_";

// 14:03:27, local time
std::string time_of_day(std::chrono::system_clock::time_point time);
// "" for information, else the level's name
const char *level_name(LogLevel level);

// Texts with the folders above some files and folders cut out of their paths, the user's home folder written as ~
class PathShortener
{
public:
    PathShortener() : PathShortener(std::vector<std::filesystem::path>{}) {}
    // of these the last part of the path is kept: "C:\a\b\rec\imu.csv" with "C:\a\b\rec" becomes "rec\imu.csv"
    explicit PathShortener(const std::vector<std::filesystem::path> &named);
    std::string shortened(std::string text) const;

private:
    void cut(const std::filesystem::path &folder, const std::string &instead);
    std::vector<std::pair<std::string, std::string>> cuts_; // a folder in lower case, "/" after each part, and what stands for it
};

class RunLogFile : public Logger
{
public:
    // starts the file in the folder (made if missing) with the program's version, the date, the recording's folder and the
    // settings file (empty: the built-in settings), both by name; false: it can't be made, and nothing is written
    bool open(const std::filesystem::path &folder, const std::filesystem::path &recording, const std::filesystem::path &settings_file);
    // a message of several lines is written as several, each with the time; without an open file nothing
    void write(LogLevel level, std::string_view message) override;
    // goes on in this folder (made if missing), with what was written before; the old file is deleted, or stays as a copy
    // where another program holds it open; false: it goes on where it is
    bool move_to(const std::filesystem::path &folder);
    void close();
    // closed and deleted: the run was stopped and nothing of it stays
    void discard();

private:
    std::mutex mutex_;
    std::filesystem::path file_;
    std::ofstream out_;
    PathShortener paths_;
};

// every message to both
class TeeLogger : public Logger
{
public:
    TeeLogger(Logger &first, Logger &second) : first_(&first), second_(&second) {}
    void write(LogLevel level, std::string_view message) override
    {
        first_->write(level, message);
        second_->write(level, message);
    }

private:
    Logger *first_, *second_;
};

// A run's progress reported on, its stages also named in the log ("[stage] Odometry", as the console prints them)
class StagesInLog : public ProgressReporter
{
public:
    StagesInLog(ProgressReporter &progress, Logger &log) : progress_(&progress), log_(&log) {}
    void stage_started(RunStage stage) override
    {
        log_->write(LogLevel::Info, std::string("[stage] ") + run_stage_name(stage));
        progress_->stage_started(stage);
    }
    void progress(std::size_t done, std::size_t total) override { progress_->progress(done, total); }
    void checkpoint() override { progress_->checkpoint(); }
    void change_finished_windows(const std::function<void()> &change) override { progress_->change_finished_windows(change); }

private:
    ProgressReporter *progress_;
    Logger *log_;
};
