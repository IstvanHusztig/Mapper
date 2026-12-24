#include "cli.h"

#include "console_reporting.h"
#include "folder_inputs.h"
#include "folder_passage_report.h"
#include "folder_result_sink.h"
#include "format_time.h"
#include "loop_closure_capture_file.h"
#include "odometry_config.h"
#include "odometry_pipeline.h"
#include "odometry_snapshot_file.h"
#include "run_log_file.h"
#include "run_services.h"
#include "iteration_table_csv.h"
#include "settings_refusals.h"
#include "toml_config_repository.h"
#include "window_capture_file.h"
#include "window_term_csv.h"
#include "window_replay.h"
#include "replay_command.h"
#include "replay_poses_csv.h"
#include "setting_list.h"
#include "setting_reach.h"
#include "window_noise_model.h"
#include "solve_snapshot_file.h"
#include "window_record_file.h"

#include <chrono>
#include <ctime>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    // probe_snapshot_*: what was written, or, when a key is set and nothing was, why
    void report_probe_snapshots(const OdometryConfig &config, const FolderSolveSnapshotSink &snapshots, Logger &logger)
    {
        const bool asked = config.probe_snapshot_from_s >= 0.0 || config.probe_snapshot_to_s >= 0.0 || !config.probe_snapshot_stages.empty();
        if (!asked)
            return;
        if (!snapshots.ok())
            log_warning(logger) << "probe snapshots: " << snapshots.file().string() << " could not be written (" << snapshots.records()
                                << " records written before)";
        else if (snapshots.records() > 0)
            log_info(logger) << "probe snapshots: " << snapshots.records() << " records in " << snapshots.file().string();
        else
        {
            log_warning(logger) << "probe snapshots: none written: "
                                << (!(config.probe_snapshot_from_s >= 0.0) || !(config.probe_snapshot_to_s >= config.probe_snapshot_from_s)
                                        ? "probe_snapshot_from_s / _to_s is not a range (from >= 0, to >= from)"
                                    : !probe_snapshots_wanted(config.probe_snapshot_stages, 0.0, 0.0, "odometry")
                                        ? "probe_snapshot_stages names no stage that writes snapshots (odometry)"
                                        : "no window starts in the range");
        }
    }

    // the program's exit code once the result is saved: 1 when it is a part only, as the odometry stopped early or
    // something could not be saved (missing, else empty)
    int exit_code_of_run(bool odometry_complete, const std::string &missing, Logger &logger)
    {
        if (!missing.empty())
            log_error(logger) << "The result is not complete, this could not be saved: " << missing;
        if (odometry_complete)
            return missing.empty() ? 0 : 1;
        log_error(logger) << "the odometry stopped before the end of the recording (the reason is above); the result saved is not complete";
        return 1;
    }

    // what the command line names, and the settings read from its parameters file
    struct CliRun
    {
        std::string recording, output;
        std::string snapshot; // --from-snapshot; empty: the odometry runs
        OdometryConfig config;
        RunPaths paths;
        GuiPreferences gui;
    };

    // the run itself; saved: whether it came to its result. The exit code.
    int process_recording(const CliRun &run, TomlConfigRepository &config_repository, Logger &logger, ProgressReporter &progress, bool &saved);
}

int run_cli(int argc, char *argv[])
{
    CliRun run{argv[1], argv[3], argc == 6 ? argv[5] : "", {}, {}, {}};
    // CLI settings: built-in defaults + the given file only (independent of the working directory)
    TomlConfigRepository config_repository;
    if (!fs::is_regular_file(argv[2]) || !config_repository.load(argv[2], run.config, run.paths, run.gui))
    {
        std::cerr << "Cannot load parameters from: '" << argv[2] << "'" << std::endl;
        return 1;
    }
    std::cout << "Parameters loaded OK from: " << argv[2] << std::endl;
    // settings a stage has never run with: refused before any data is read
    const std::vector<std::string> refusals = settings_refusals(run.config);
    for (const std::string &refusal : refusals)
        std::cerr << "Settings refused: " << refusal << std::endl;
    if (!refusals.empty())
        return 1;

    // every message also to a log in the output folder, which an error leaves there with the settings
    ConsoleReporter reporter;
    RunLogFile log_file;
    if (!log_file.open(run.output, run.recording, argv[2]))
        log_warning(reporter) << "the run's log can't be written in '" << run.output << "'; the run goes on without it";
    TeeLogger logger(reporter, log_file);
    StagesInLog progress(reporter, log_file);
    bool saved = false;
    const auto save_settings = [&] { FolderResultSink(run.output, config_repository, logger).parameters(run.config, run.paths, run.gui); };
    try
    {
        const int code = process_recording(run, config_repository, logger, progress, saved);
        if (!saved)
            save_settings();
        return code;
    }
    catch (const std::exception &e)
    {
        log_error(log_file) << "run failed: " << e.what(); // main names it on the console
        if (!saved)
            save_settings();
        throw;
    }
}

namespace
{
// false, with the reason logged: nothing can be processed
bool load_recording(OdometryPipeline &pipeline, const std::string &recording, Logger &logger)
{
    if (pipeline.load())
        return true;
    // (before 2026-12-06 the run went on without data and crashed in a later stage)
    if (!pipeline.load_refusal().empty())
        log_error(logger) << pipeline.load_refusal() << " Nothing is processed.";
    else
        log_error(logger) << "the recording could not be loaded from '" << recording << "'; nothing is processed";
    return false;
}

int process_recording(const CliRun &run, TomlConfigRepository &config_repository, Logger &logger, ProgressReporter &progress, bool &saved)
{
    const OdometryConfig &config = run.config;
    std::chrono::time_point<std::chrono::system_clock> start, end;
    start = std::chrono::system_clock::now();

    std::vector<std::string> input_file_names;
    for (const auto &entry : fs::directory_iterator(run.recording))
    {
        if (!entry.is_directory())
        {
            std::cout << entry.path() << std::endl;
            input_file_names.push_back(entry.path().string());
        }
    }

    OdometryPipeline pipeline(config, logger, progress, make_folder_inputs(input_file_names, logger), make_run_services(), run.paths);
    FolderWindowCaptureSink capture(run.output, config);
    pipeline.set_window_capture(&capture);
    FolderLoopClosureCaptureSink loop_closure_capture(run.output, config); // capture_loop_closure: loop_closure_capture.bin
    pipeline.set_loop_closure_capture(&loop_closure_capture);
    FolderWindowTermSink terms(run.output, "", &config); // log_window_terms: window_terms.csv, window_features.csv, probe_rows.csv in the output folder
    if (config.log_window_terms)
        pipeline.set_window_terms(&terms);
    FolderSolveSnapshotSink snapshots(run.output, config); // probe_snapshot_*: solve_snapshots.bin in the output folder
    pipeline.set_solve_snapshots(&snapshots);
    FolderWindowRecordSink record(run.output, config); // write_window_record: record_<date-time>/ in the output folder
    if (!load_recording(pipeline, run.recording, logger))
        return 1;
    log_info(logger) << "step_1_done";
    if (config.write_window_record && run.snapshot.empty())
    {
        // reserved once the recording is loaded and only where the odometry runs: a load that fails or a run from a
        // snapshot left an empty record folder before (master review 2026-12-13)
        record.reserve(); // before the odometry starts (per-term-probes D14)
        pipeline.set_window_record(&record);
    }
    else if (config.write_window_record)
        log_info(logger) << "write_window_record: no record, the odometry comes from the snapshot";

    bool odometry_complete = true;
    if (!run.snapshot.empty())
    {
        // the odometry from an earlier run's snapshot
        OdometrySnapshot snapshot;
        std::string why;
        if (!read_odometry_snapshot(run.snapshot, config, snapshot, why) || !pipeline.restore_odometry(snapshot, why))
        {
            log_error(logger) << "Cannot use the odometry snapshot '" << run.snapshot << "': " << why;
            return 1;
        }
    }
    else
    {
        odometry_complete = pipeline.run_odometry();
        save_iteration_table(run.output, "", pipeline.state.window_iterations, logger);
        warn_if_not_written(terms, logger);
        report_probe_snapshots(config, snapshots, logger);
        if (config.save_odometry_snapshot)
        {
            const fs::path file = fs::path(run.output) / "odometry_snapshot.bin";
            std::string why;
            if (write_odometry_snapshot(file, pipeline.snapshot(), config, why))
                log_info(logger) << "odometry snapshot written to " << file.string();
            else
                log_error(logger) << "odometry snapshot not written: " << why;
        }
    }
    pipeline.post_process();
    if (config.passage_fit_strict && pipeline.state.passage_fit.status == "failed")
    {
        log_error(logger) << "passage_fit_strict: the passage stage failed (" << pipeline.state.passage_fit.error << "); nothing is saved";
        return 1;
    }

    end = std::chrono::system_clock::now();
    std::chrono::duration<double> elapsed_seconds = end - start;
    std::time_t end_time = std::chrono::system_clock::to_time_t(end);
    std::cout << "calculations finished computation at "
              << std::ctime(&end_time)
              << "Elapsed time: " << formatTime(elapsed_seconds.count()).c_str() << "s\n";

    FolderResultSink sink(run.output, config_repository, logger);
    FolderPassageReport passage_report(run.output); // use_passage_fit: the stage's tables, passage_*.csv
    const std::string missing = pipeline.save(sink, run.gui, elapsed_seconds.count(), &passage_report);
    saved = true;
    return exit_code_of_run(odometry_complete, missing, logger);
}
} // namespace

int run_replay(const std::vector<std::string> &args)
{
    // the command line first (per-term-probes D31): nothing is opened before it is understood
    ReplayCommand cmd;
    std::string why;
    if (parse_replay_command(args, cmd, why) != 0)
    {
        std::cerr << "dMapper --replay: " << why << "\n" << replay_usage();
        for (const std::string &s : scalable_term_sources())
            std::cerr << " " << s;
        std::cerr << std::endl;
        return 2;
    }
    if (!cmd.set_key.empty())
    {
        const std::optional<SettingReach> reach = setting_reach(cmd.set_key);
        OdometryConfig probe{};
        if (!reach || (*reach == SettingReach::replayable && !set_setting_from_text(probe, cmd.set_key, cmd.set_value, why)))
        {
            std::cerr << "dMapper --replay: --set: " << (reach ? why : "'" + cmd.set_key + "' is not a key of the parameters file") << std::endl;
            return 2;
        }
        if (*reach != SettingReach::replayable)
        {
            std::cerr << "dMapper --replay: --set " << cmd.set_key << ": " << setting_reach_name(*reach)
                      << "; a window replay cannot show its effect" << std::endl;
            return 1;
        }
    }
    const char *capture_file = cmd.capture.c_str(), *params_file = cmd.params.c_str();

    OdometryConfig config{};
    RunPaths paths;
    GuiPreferences gui;
    TomlConfigRepository config_repository;
    if (!fs::is_regular_file(params_file) || !config_repository.load(params_file, config, paths, gui))
    {
        std::cerr << "Cannot load parameters from: '" << params_file << "'" << std::endl;
        return 1;
    }
    if (!cmd.set_key.empty() && !set_setting_from_text(config, cmd.set_key, cmd.set_value, why))
    {
        std::cerr << "dMapper --replay: --set: " << why << std::endl;
        return 2;
    }
    ConsoleReporter reporter;
    WindowCapture capture;
    std::uint64_t hash = 0;
    if (!read_window_capture(capture_file, capture, hash, why))
    {
        log_error(reporter) << "Cannot read the window capture: " << why;
        return 1;
    }
    if (const std::string refusal = capture_replay_refusal(capture, hash, config); !refusal.empty())
    {
        log_error(reporter) << refusal;
        return 1;
    }
    const bool same_settings = hash == odometry_settings_hash(config);
    const std::size_t n = capture.last - capture.first + 1;
    log_info(reporter) << "replay of windows " << capture.first + 1 << " to " << capture.last + 1 << " of " << capture.n_windows << " ("
                       << (same_settings ? "the capture's own odometry settings" : "OTHER odometry settings than the capture's")
                       << (cmd.clock_free ? "; clock-free: no time limit" : same_settings ? ": iterations as captured" : "")
                       << (cmd.has_change() ? "; change " + cmd.change_name() : std::string()) << ")";
    // the files: next to the capture (or in --out), prefixed with the parameters' name and, for a clock-free replay, its
    // mode or change; the rows' run is <capture folder>/<params>/<change or clock-free>
    const fs::path folder = cmd.out.empty() ? fs::path(capture_file).parent_path() : fs::path(cmd.out);
    std::string prefix = fs::path(params_file).stem().string() + "_", run_name;
    if (cmd.clock_free)
    {
        std::string tag = cmd.has_change() ? cmd.change_name() : std::string("clock-free");
        for (char &ch : tag)
            if (ch == ':' || ch == '=' || ch == '/' || ch == '\\' || ch == '*' || ch == '?' || ch == '"' || ch == '<' || ch == '>' || ch == '|')
                ch = '-';
        prefix += tag + "_";
        run_name = fs::absolute(capture_file).parent_path().filename().string() + "/" + fs::path(params_file).stem().string() + "/" +
                   (cmd.has_change() ? cmd.change_name() : std::string("clock-free"));
    }
    else if (!cmd.out.empty()) // a plain replay into another folder is still named after its capture, as a clock-free one
        run_name = fs::absolute(capture_file).parent_path().filename().string() + "/" + fs::path(params_file).stem().string();
    const auto start = std::chrono::steady_clock::now();
    // log_window_terms: <prefix>window_terms.csv, _window_features.csv and _probe_rows.csv
    FolderWindowTermSink terms(folder, prefix, &config, run_name);
    // probe_snapshot_*: <prefix>solve_snapshots.bin
    FolderSolveSnapshotSink snapshots(folder, config, prefix, run_name); // the same run name as the rows
    ReplayOptions options;
    options.clock_free = cmd.clock_free;
    options.scale_source = cmd.scale_source;
    options.scale_k = cmd.scale_k;
    const WindowReplayResult r =
        replay_window_capture(capture, config, same_settings, reporter, config.log_window_terms ? &terms : nullptr, &snapshots, options);
    report_probe_snapshots(config, snapshots, reporter);
    save_iteration_table(folder, prefix, r.iterations, reporter);
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    warn_if_not_written(terms, reporter);

    // the windows' final poses beside the rows, for dMapper --probe diff (17 digits)
    std::vector<ReplayWindowPoses> poses;
    for (std::size_t k = 0; k < r.outcomes.size(); k++)
    {
        const Window &w = capture.windows[capture.first + k - capture.windows_begin]; // the capture holds two windows before the range
        // undetermined: no step of the window could be solved, so its poses are the guess, not an answer
        ReplayWindowPoses p{static_cast<int>(capture.first + k + 1), {}, r.outcomes[k].poses, window_undetermined(r.outcomes[k])};
        for (const auto &t : w.timestamps)
            p.times.push_back(t.first);
        poses.push_back(std::move(p));
    }
    const fs::path poses_file = folder / (prefix + "window_poses.csv");
    if (!write_replay_poses(poses_file, poses, why))
        log_warning(reporter) << "replay: " << why;

    std::size_t iterations_differ = 0;
    for (int d : r.iteration_differences)
        iterations_differ += d != 0;
    log_info(reporter) << "replay: " << r.outcomes.size() << " of " << n << " windows in " << std::fixed << std::setprecision(1) << seconds
                       << " s" << (r.cancelled ? " (cancelled)" : "") << "; identical with the capture: " << r.identical << " of " << n
                       << "; largest difference " << std::setprecision(6) << r.largest_position_difference_m << " m / "
                       << r.largest_rotation_difference_deg << " deg" << "; last iteration differs in " << iterations_differ << " windows";
    if (r.first_different_window >= 0)
        log_info(reporter) << "replay: first window that differs: " << r.first_different_window + 1;
    if (cmd.clock_free && !cmd.has_change())
        log_info(reporter) << "replay: control: this clock-free base against the capture's time-limited run (the line above; the time "
                              "limit's share in the run). The windows' poses: "
                           << poses_file.string();
    else if (cmd.has_change())
        log_info(reporter) << "replay: the line above compares with the capture's time-limited run; the change is read against the "
                              "clock-free base: dMapper-cmd --replay "
                           << cmd.capture << " " << cmd.params << " --clock-free, then dMapper-cmd --probe diff <base poses> " << poses_file.string();
    // a window none of whose steps could be solved (a singular system: the change took away what determined it) is
    // undetermined, not a number; one where only some failed moved by the others, and its count is named
    std::string undetermined, some_failed;
    for (std::size_t k = 0; k < r.outcomes.size(); k++)
    {
        const int failed = r.outcomes[k].steps_not_applied, steps = r.outcomes[k].last_iteration + 1;
        if (failed <= 0)
            continue;
        (window_undetermined(r.outcomes[k]) ? undetermined : some_failed) +=
            " " + std::to_string(capture.first + k + 1) + " (" + std::to_string(failed) + " of " + std::to_string(steps) + " steps)";
    }
    const std::string under = cmd.has_change() ? " under " + cmd.change_name() : std::string();
    if (!undetermined.empty())
        log_info(reporter) << "replay: undetermined" << under << " (no step could be solved, the poses are the guess):" << undetermined;
    if (!some_failed.empty())
        log_info(reporter) << "replay: steps not solved" << under << " (the window moved by the others):" << some_failed;
    if (same_settings && !cmd.clock_free && (r.identical != n || r.cancelled))
    {
        log_error(reporter) << "replay: the capture's own settings did not reproduce the run";
        return 1;
    }
    return 0;
}
