#include "run_outputs.h"

#include "folder_passage_report.h"
#include "folder_result_sink.h"
#include "iteration_table_csv.h"
#include "loop_closure_capture_file.h"
#include "odometry_pipeline.h"
#include "odometry_snapshot_file.h"
#include "solve_snapshot_file.h"
#include "toml_config_repository.h"
#include "window_capture_file.h"
#include "window_record_file.h"
#include "window_term_csv.h"

#include <optional>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    struct KeptTerms : WindowTermSink
    {
        std::vector<WindowTermRecord> records;
        void write(const WindowTermRecord &record) override { records.push_back(record); }
    };

    struct KeptRecord : WindowRecordSink
    {
        std::optional<WindowRecord> record;
        bool write(const WindowRecord &r, std::string &) override
        {
            record = r;
            return true;
        }
    };

    // the tables of the odometry: the iteration table, and whether the per-term table could be written
    void finish_tables(const fs::path &folder, const OdometryPipeline &pipeline, const FolderWindowTermSink &terms, Logger &logger)
    {
        save_iteration_table(folder, "", pipeline.state.window_iterations, logger);
        warn_if_not_written(terms, logger);
    }

    void save_odometry_snapshot(const fs::path &folder, const OdometryPipeline &pipeline, const OdometryConfig &config, Logger &logger)
    {
        const fs::path file = folder / "odometry_snapshot.bin";
        std::string why;
        if (write_odometry_snapshot(file, pipeline.snapshot(), config, why))
            log_info(logger) << "odometry snapshot written to " << file.string();
        else
            log_error(logger) << "odometry snapshot not written: " << why;
    }
}

struct RunOutputs::Written
{
    Written(const fs::path &folder, const OdometryConfig &config)
        : capture(folder, config), loop_closure_capture(folder, config), terms(folder, "", &config), snapshots(folder, config), record(folder, config)
    {
    }
    FolderWindowCaptureSink capture;                   // capture_windows_*: window_capture_<from>-<to>s.bin
    FolderLoopClosureCaptureSink loop_closure_capture; // capture_loop_closure: loop_closure_capture.bin
    FolderWindowTermSink terms;                        // log_window_terms: window_terms.csv, window_features.csv, probe_rows.csv
    FolderSolveSnapshotSink snapshots;                 // probe_snapshot_*: solve_snapshots.bin
    FolderWindowRecordSink record;                     // write_window_record: record_<date-time>/
};

struct RunOutputs::Kept
{
    KeptTerms terms;
    KeptRecord record;
};

RunOutputs::RunOutputs(const OdometryConfig &config, Logger &logger, std::optional<fs::path> folder)
    : config_(&config), logger_(&logger), folder_(folder.value_or(fs::path()))
{
    if (folder)
        written_ = std::make_unique<Written>(folder_, config);
    else
        kept_ = std::make_unique<Kept>();
}

RunOutputs::~RunOutputs()
{
    if (!pipeline_)
        return;
    pipeline_->set_window_capture(nullptr);
    pipeline_->set_loop_closure_capture(nullptr);
    pipeline_->set_window_terms(nullptr);
    pipeline_->set_solve_snapshots(nullptr);
    pipeline_->set_window_record(nullptr);
}

void RunOutputs::attach(OdometryPipeline &pipeline, bool odometry_runs)
{
    pipeline_ = &pipeline;
    if (config_->log_window_terms)
        pipeline.set_window_terms(written_ ? static_cast<WindowTermSink *>(&written_->terms) : &kept_->terms);
    if (written_)
    {
        pipeline.set_window_capture(&written_->capture);
        pipeline.set_loop_closure_capture(&written_->loop_closure_capture);
        pipeline.set_solve_snapshots(&written_->snapshots);
    }

    if (!config_->write_window_record)
        return;
    if (!odometry_runs)
    {
        log_info(*logger_) << "write_window_record: no record, the odometry comes from the snapshot";
        return;
    }
    // reserved once the recording is loaded and only where the odometry runs: a load that fails or a run from a snapshot
    // left an empty record folder before (master review 2026-12-13)
    if (written_)
        written_->record.reserve(); // before the odometry starts (per-term-probes D14)
    pipeline.set_window_record(written_ ? static_cast<WindowRecordSink *>(&written_->record) : &kept_->record);
}

void RunOutputs::odometry_ran()
{
    if (!written_)
        return;
    finish_tables(folder_, *pipeline_, written_->terms, *logger_);
    report_probe_snapshots(*config_, written_->snapshots, *logger_);
    if (config_->save_odometry_snapshot)
        save_odometry_snapshot(folder_, *pipeline_, *config_, *logger_);
}

void RunOutputs::use_folder(fs::path folder)
{
    folder_ = std::move(folder);
}

std::string RunOutputs::save(const GuiPreferences &gui, double elapsed_seconds)
{
    const std::string missing = save_run_result(*pipeline_, folder_, gui, elapsed_seconds, *logger_);
    if (missing.empty() && kept_)
        write_kept();
    return missing;
}

void RunOutputs::write_kept()
{
    if (kept_->record.record)
    {
        FolderWindowRecordSink record(folder_, *config_);
        std::string why;
        if (!record.write(*kept_->record.record, why))
            log_warning(*logger_) << "The window record could not be written: " << why;
    }
    FolderWindowTermSink terms(folder_, "", config_);
    for (const WindowTermRecord &window : kept_->terms.records)
        terms.write(window);
    finish_tables(folder_, *pipeline_, terms, *logger_);
}

std::string save_run_result(OdometryPipeline &pipeline, const fs::path &folder, const GuiPreferences &gui, double elapsed_seconds, Logger &logger)
{
    TomlConfigRepository config_repository;
    FolderResultSink sink(folder, config_repository, logger);
    FolderPassageReport passage_report(folder); // use_passage_fit: the stage's tables, passage_*.csv
    return pipeline.save(sink, gui, elapsed_seconds, &passage_report);
}

void save_run_settings(const fs::path &folder, const OdometryConfig &config, const RunPaths &paths, const GuiPreferences &gui, Logger &logger)
{
    TomlConfigRepository config_repository;
    FolderResultSink(folder, config_repository, logger).parameters(config, paths, gui);
}
