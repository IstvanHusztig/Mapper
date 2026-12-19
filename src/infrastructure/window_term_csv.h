#pragma once

// The per-term window tables on disk (log_window_terms): <prefix>window_terms.csv (one row per window, state and term:
// cost, residuals, and weight and pull for every motion and direction) and <prefix>window_features.csv (one row per
// window: what the loop knew of it, and its change from guess to result in the twelve motion numbers), and
// <prefix>probe_rows.csv: the same tables in the probes' row form (probe_rows.h, exact values) with each window's travel
// direction, for `dMapper --probe`. All are opened on the first window and flushed after each one, so a run that stops
// keeps what it had.

#include "probe_rows.h"
#include "run_reporting.h"
#include "window_term_sink.h"

#include <filesystem>
#include <fstream>
#include <string>

class FolderWindowTermSink : public WindowTermSink
{
public:
    // config: the run's settings, for the rows' settings hash (none: "not recorded"); run_name: the rows' run name
    // (a replay with a change: <capture>/<params>/<change>); empty: from the folder and the prefix
    FolderWindowTermSink(std::filesystem::path folder, std::string prefix = "", const OdometryConfig *config = nullptr,
                         const std::string &run_name = "");
    void write(const WindowTermRecord &record) override;

    std::filesystem::path terms_file() const { return folder_ / (prefix_ + "window_terms.csv"); }
    std::filesystem::path features_file() const { return folder_ / (prefix_ + "window_features.csv"); }
    std::filesystem::path rows_file() const { return folder_ / (prefix_ + "probe_rows.csv"); }
    const ProbeRunInfo &run() const { return run_; }
    // false when the files could not be written (the caller reports it; the run itself goes on)
    bool ok() const { return !failed_; }

private:
    std::filesystem::path folder_;
    std::string prefix_;
    std::ofstream terms_;
    std::ofstream features_;
    std::ofstream rows_;
    ProbeRunInfo run_;
    bool failed_ = false;
};

// a warning when the tables were asked for and could not be written
void warn_if_not_written(const FolderWindowTermSink &terms, Logger &logger);
