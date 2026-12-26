#pragma once

// What a processing run leaves in its result folder, in one place for the window and the command line: a new output is
// added here. (The replays, --replay and --replay-from, attach their own sinks.)
//
// The command line knows its folder from the start: every output is written there as the run goes, so a run that ends early
// keeps what it had. The window's folder gets its name when the result is saved: the per-term table and the window record
// are kept in memory until then. The large outputs for the replays (window capture, loop closure capture, solve snapshots,
// odometry snapshot) are not kept in memory; only a run that knows its folder makes them.

#include "odometry_config.h"
#include "run_reporting.h"

#include <filesystem>
#include <memory>
#include <optional>
#include <string>

class OdometryPipeline;

class RunOutputs
{
public:
    // folder: where the run writes from its start on; none: kept until use_folder names it. The settings and the logger
    // must outlive this.
    RunOutputs(const OdometryConfig &config, Logger &logger, std::optional<std::filesystem::path> folder = std::nullopt);
    ~RunOutputs(); // the pipeline writes nothing here any more
    RunOutputs(const RunOutputs &) = delete;
    RunOutputs &operator=(const RunOutputs &) = delete;

    // The run in its order: attach once the recording is loaded and before the odometry; odometry_ran after the odometry;
    // save after the later stages. The pipeline must outlive this.
    // odometry_runs: false when its windows come from a snapshot: there is no window record then
    void attach(OdometryPipeline &pipeline, bool odometry_runs = true);
    void odometry_ran();
    // only for a run whose folder was not known at the start
    void use_folder(std::filesystem::path folder);
    // the result and what was kept; empty when the whole result is saved, else what of it is missing
    [[nodiscard]] std::string save(const GuiPreferences &gui, double elapsed_seconds);

private:
    struct Written; // the outputs written as the run goes
    struct Kept;    // those kept until the folder has its name

    void write_kept();

    const OdometryConfig *config_;
    Logger *logger_;
    std::filesystem::path folder_;
    std::unique_ptr<Written> written_; // one of the two
    std::unique_ptr<Kept> kept_;
    OdometryPipeline *pipeline_ = nullptr;
};

// the result alone: the session, the trajectories, the clouds, the settings, the report and the passage stage's tables;
// empty when all of it is saved, else what is missing
[[nodiscard]] std::string save_run_result(OdometryPipeline &pipeline, const std::filesystem::path &folder, const GuiPreferences &gui,
                                          double elapsed_seconds, Logger &logger);

// the settings of a run that came to no result
void save_run_settings(const std::filesystem::path &folder, const OdometryConfig &config, const RunPaths &paths, const GuiPreferences &gui, Logger &logger);
