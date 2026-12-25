// dMapper --replay-from (per-term-probes D32, tasks 19.2-19.3): a replay that starts at any window of a run, from the
// run's record and its recording, without a capture made in advance.

#include "cli.h"

#include "console_reporting.h"
#include "folder_inputs.h"
#include "folder_passage_report.h"
#include "folder_result_sink.h"
#include "odometry_pipeline.h"
#include "probe_rows_csv.h"
#include "replay_command.h"
#include "replay_poses_csv.h"
#include "run_services.h"
#include "setting_list.h"
#include "setting_reach.h"
#include "iteration_table_csv.h"
#include "settings_refusals.h"
#include "solve_snapshot_file.h"
#include "toml_config_repository.h"
#include "window_capture_file.h"
#include "window_noise_model.h"
#include "window_record_file.h"
#include "window_replay.h"
#include "window_term_csv.h"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    // a run's record; that of two results joined is none
    bool read_run_record(const fs::path &path, fs::path &folder, WindowRecord &record, WindowRecordManifest &manifest, std::string &why)
    {
        if (!find_window_record(path, folder, why) || !read_window_record(folder, record, manifest, why))
            return false;
        if (record.end != RecordEnd::merged)
            return true;
        why = "it is a merged result, not one run's; replay from one of the results it was made from";
        return false;
    }

    // the windows whose steps could not be solved: all of them (the poses are the guess) or some
    void log_unsolved_steps(const WindowReplayResult &r, std::size_t first, const ReplayCommand &cmd, Logger &logger)
    {
        std::string undetermined, some_failed;
        for (std::size_t k = 0; k < r.outcomes.size(); k++)
            if (r.outcomes[k].steps_not_applied > 0)
                (window_undetermined(r.outcomes[k]) ? undetermined : some_failed) +=
                    " " + std::to_string(first + k + 1) + " (" + std::to_string(r.outcomes[k].steps_not_applied) + " of " +
                    std::to_string(r.outcomes[k].last_iteration + 1) + " steps)";
        const std::string under = cmd.has_change() ? " under " + cmd.change_name() : std::string();
        if (!undetermined.empty())
            log_info(logger) << "replay: undetermined" << under << " (no step could be solved, the poses are the guess):" << undetermined;
        if (!some_failed.empty())
            log_info(logger) << "replay: steps not solved" << under << " (the window moved by the others):" << some_failed;
    }

    // a replay on another recording than the record's says nothing about the run
    void warn_of_another_recording(const std::vector<RecordedFile> &recorded, const std::vector<RecordedFile> &now, Logger &logger)
    {
        if (recorded.empty() || now.empty())
        {
            log_warning(logger) << "replay from the record: not checked whether the recording is the one the run read: "
                                << (now.empty() ? "its files could not be hashed" : "the record does not hold the hashes of the run's files");
            return;
        }
        const std::string differences = recording_differences(recorded, now);
        if (differences.empty())
            log_info(logger) << "replay from the record: the recording is the one the run read";
        else
            log_warning(logger) << "replay from the record: another recording than the run's: " << differences;
    }

    // false, with the reason logged: the recording can't be loaded. The record's files are then those read here, which a
    // result saved by the replay comes from.
    bool load_recording(OdometryPipeline &pipeline, const std::string &recording, WindowRecord &record, Logger &logger)
    {
        if (!pipeline.load())
        {
            log_error(logger) << (pipeline.load_refusal().empty() ? "the recording could not be loaded from '" + recording + "'" : pipeline.load_refusal());
            return false;
        }
        warn_of_another_recording(record.recording, pipeline.state.recording, logger);
        record.recording = pipeline.state.recording;
        return true;
    }

    // The later stages and the result, as a run makes them; the result's window record too, or, when there is
    // none to write (no_record says why), a warning: without it the result view cannot judge the windows. false: not saved, or not all of it.
    bool save_result_to_end(OdometryPipeline &pipeline, const std::string &out, const OdometryConfig &config, const GuiPreferences &gui,
                            std::chrono::steady_clock::time_point start, const WindowRecord &record, const std::string &no_record, Logger &logger)
    {
        pipeline.post_process();
        if (config.passage_fit_strict && pipeline.state.passage_fit.status == "failed")
        {
            log_error(logger) << "passage_fit_strict: the passage stage failed (" << pipeline.state.passage_fit.error << "); nothing is saved";
            return false;
        }
        TomlConfigRepository config_repository;
        FolderResultSink sink(out, config_repository, logger);
        FolderPassageReport passage_report(out);
        const std::string missing = pipeline.save(sink, gui, std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(), &passage_report);
        if (!missing.empty())
        {
            log_error(logger) << "The result is not complete, this could not be saved: " << missing;
            return false;
        }
        log_info(logger) << "replay from the record: the result saved to " << out;
        FolderWindowRecordSink record_files(out, config);
        std::string why;
        if (!no_record.empty())
            log_warning(logger) << "replay from the record: the result has no window record: " << no_record
                                << "; the result view cannot judge its windows";
        else if (!record_files.write(record, why))
            log_warning(logger) << "replay from the record: the window record could not be written: " << why;
        return true;
    }
}

int run_replay_from(const std::vector<std::string> &args)
{
    // the command line first: nothing is opened before it is understood
    ReplayCommand cmd;
    std::string why;
    if (parse_replay_from_command(args, cmd, why) != 0)
    {
        std::cerr << "dMapper --replay-from: " << why << "\n" << replay_from_usage();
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
            std::cerr << "dMapper --replay-from: --set: " << (reach ? why : "'" + cmd.set_key + "' is not a key of the parameters file") << std::endl;
            return 2;
        }
        if (*reach != SettingReach::replayable)
        {
            std::cerr << "dMapper --replay-from: --set " << cmd.set_key << ": " << setting_reach_name(*reach)
                      << "; a window replay cannot show its effect" << std::endl;
            return 1;
        }
    }

    OdometryConfig config{};
    RunPaths paths;
    GuiPreferences gui;
    TomlConfigRepository config_repository;
    if (!fs::is_regular_file(cmd.params) || !config_repository.load(cmd.params, config, paths, gui))
    {
        std::cerr << "Cannot load parameters from: '" << cmd.params << "'" << std::endl;
        return 1;
    }
    if (!cmd.set_key.empty() && !set_setting_from_text(config, cmd.set_key, cmd.set_value, why))
    {
        std::cerr << "dMapper --replay-from: --set: " << why << std::endl;
        return 2;
    }
    if (cmd.to_end)
    {
        const std::vector<std::string> refusals = settings_refusals(config);
        for (const std::string &refusal : refusals)
            std::cerr << "Settings refused: " << refusal << std::endl;
        if (!refusals.empty())
            return 1;
    }

    ConsoleReporter reporter;
    fs::path record_folder;
    WindowRecord record;
    WindowRecordManifest manifest;
    if (!read_run_record(cmd.record, record_folder, record, manifest, why))
    {
        log_error(reporter) << "Cannot read the run's record: " << why;
        return 1;
    }
    const bool same_settings = manifest.settings_hash == this_build_run_info("", config).settings_hash;
    // a build with uncommitted changes names only its commit: two such builds may differ in code (master review 2026-12-13)
    if (const std::string build = this_build_run_info("", config).commit;
        manifest.commit != build || build.find("+changes") != std::string::npos)
        log_warning(reporter) << "replay from the record: the record was written by commit " << manifest.commit << ", this build is "
                              << build
                              << (manifest.commit == build ? " (both with uncommitted changes, which may differ)" : "")
                              << "; with the same settings a difference may come from the code";
    WindowCapture against;
    if (!cmd.against.empty())
    {
        std::uint64_t hash = 0;
        if (!read_window_capture(cmd.against, against, hash, why))
        {
            log_error(reporter) << "Cannot read the window capture: " << why;
            return 1;
        }
    }

    std::vector<std::string> input_file_names;
    std::error_code ec;
    for (const auto &entry : fs::directory_iterator(cmd.recording, ec))
        if (!entry.is_directory())
            input_file_names.push_back(entry.path().string());
    if (ec)
    {
        log_error(reporter) << "Cannot read the recording folder '" << cmd.recording << "': " << ec.message();
        return 1;
    }
    OdometryPipeline pipeline(config, reporter, reporter, make_folder_inputs(input_file_names, reporter), make_run_services(), paths);
    if (!load_recording(pipeline, cmd.recording, record, reporter))
        return 1;
    const std::size_t n_windows = pipeline.windows.size();
    const std::size_t first = cmd.against.empty() ? cmd.first : against.first;
    const std::size_t last = cmd.against.empty() ? std::min(cmd.last, n_windows - 1) : against.last;
    if (first >= n_windows || last >= n_windows)
    {
        log_error(reporter) << "replay from the record: the recording has " << n_windows << " windows, window " << std::max(first, last) + 1
                            << " is not one of them";
        return 1;
    }

    const auto start = std::chrono::steady_clock::now();
    WindowLoop loop;
    if (!pipeline.rebuild_from_record(record, first, loop, why))
    {
        log_error(reporter) << "replay from the record: " << why;
        return 1;
    }
    log_info(reporter) << "replay from the record: state before window " << first + 1 << " rebuilt in " << std::fixed << std::setprecision(1)
                       << std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count() << " s ("
                       << (same_settings ? "the record's own odometry settings" : "OTHER odometry settings than the record's") << ")";
    const auto recorded_outcomes = [&](std::size_t a, std::size_t b)
    {
        std::vector<WindowOutcome> out;
        for (std::size_t i = a; i <= b && i < record.rows.size(); i++)
        {
            const WindowRecordRow &row = record.rows[i];
            out.push_back(WindowOutcome{row.last_iteration, row.poses, row.rejected_steps, row.steps_not_applied});
        }
        return out;
    };

    if (!cmd.against.empty())
    {
        // the known answer (task 19.2): the state rebuilt from the record against the run's own capture, part by part
        WindowCapture rebuilt = pipeline.capture_of(first, last, loop);
        rebuilt.outcomes = recorded_outcomes(first, last);
        // the one field the record does not hold and nothing reads after its window (window_capture.h)
        const std::size_t adopted = adopt_unrecorded_model_poses(rebuilt, against);
        const std::vector<std::string> differ = window_capture_differences(rebuilt, against);
        if (differ.empty())
        {
            log_info(reporter) << "replay from the record: the state before window " << first + 1 << " and windows " << first + 1 << " to "
                               << last + 1 << " equal the capture's, bit for bit (windows, points, maps, carry, outcomes; not compared: the "
                               << "motion-model poses of " << adopted << " windows before the range, which the record does not hold)";
            return 0;
        }
        std::string list;
        for (const std::string &d : differ)
            list += (list.empty() ? "" : ", ") + d;
        log_error(reporter) << "replay from the record: differs from the capture in: " << list;
        return 1;
    }

    // the files: in --out or beside the record, prefixed with the parameters' name and, for a clock-free replay, its mode or
    // change; the rows' run is <result folder>/<params>/<change or clock-free>
    const fs::path folder = cmd.out.empty() ? record_folder : fs::path(cmd.out);
    fs::create_directories(folder, ec);
    const std::string stem = fs::path(cmd.params).stem().string();
    std::string prefix = stem + "_from_" + std::to_string(first + 1) + "_";
    std::string tag = cmd.clock_free ? (cmd.has_change() ? cmd.change_name() : std::string("clock-free")) : std::string();
    for (char &ch : tag)
        if (ch == ':' || ch == '=' || ch == '/' || ch == '\\' || ch == '*' || ch == '?' || ch == '"' || ch == '<' || ch == '>' || ch == '|')
            ch = '-';
    if (!tag.empty())
        prefix += tag + "_";
    const std::string result_name = fs::absolute(record_folder).parent_path().filename().string();
    const std::string run_name = result_name + "/" + stem + "/" + (cmd.clock_free ? (cmd.has_change() ? cmd.change_name() : "clock-free") : "as run");
    FolderWindowTermSink terms(folder, prefix, &config, run_name);
    FolderSolveSnapshotSink snapshots(folder, config, prefix, run_name);

    std::vector<int> forced;
    for (const WindowOutcome &o : recorded_outcomes(first, last))
        forced.push_back(o.last_iteration);
    const bool forcing = same_settings && !cmd.clock_free;
    if (forcing && forced.size() < last - first + 1)
    {
        log_error(reporter) << "replay from the record: the record ends at window " << record.rows.size() << " (" << record_end_name(record.end)
                            << "); with the record's own settings the iterations are forced from it up to window " << last + 1;
        return 1;
    }
    WindowReplayResult r;
    WindowRange range;
    range.outcomes = &r.outcomes;
    std::vector<WindowRecordRow> rows;
    range.record = &rows; // for a replay to the end, whose result gets a record of its own
    range.terms = config.log_window_terms ? &terms : nullptr;
    range.snapshots = &snapshots;
    if (forcing)
        range.forced_last_iteration = &forced;
    range.clock_free = cmd.clock_free;
    range.scale_source = cmd.scale_source;
    range.scale_k = cmd.scale_k;
    log_info(reporter) << "replay of windows " << first + 1 << " to " << last + 1 << " of " << n_windows << " from the record"
                       << (cmd.clock_free ? "; clock-free: no time limit" : forcing ? "; iterations as recorded" : "")
                       << (cmd.has_change() ? "; change " + cmd.change_name() : std::string());
    const auto replay_start = std::chrono::steady_clock::now();
    r.cancelled = !pipeline.replay_windows(loop, first, last, range);
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - replay_start).count();
    save_iteration_table(folder, prefix, loop.carry.iterations, reporter);
    compare_replayed(r, recorded_outcomes(first, last), first);
    warn_if_not_written(terms, reporter);

    // the windows' final poses, for dMapper --probe diff (17 digits)
    std::vector<ReplayWindowPoses> poses;
    for (std::size_t k = 0; k < r.outcomes.size(); k++)
    {
        const Window &w = pipeline.windows[first + k];
        const WindowOutcome &o = r.outcomes[k];
        ReplayWindowPoses p{static_cast<int>(first + k + 1), {}, o.poses, window_undetermined(o)};
        for (const auto &t : w.timestamps)
            p.times.push_back(t.first);
        poses.push_back(std::move(p));
    }
    const fs::path poses_file = folder / (prefix + "window_poses.csv");
    if (!write_replay_poses(poses_file, poses, why))
        log_warning(reporter) << "replay: " << why;

    const std::size_t n = last - first + 1;
    std::size_t iterations_differ = 0;
    for (int d : r.iteration_differences)
        iterations_differ += d != 0;
    log_info(reporter) << "replay: " << r.outcomes.size() << " of " << n << " windows in " << std::fixed << std::setprecision(1) << seconds
                       << " s" << (r.cancelled ? " (cancelled)" : "") << "; identical with the record: " << r.identical << " of "
                       << std::min(n, record.rows.size() > first ? record.rows.size() - first : 0) << "; largest difference "
                       << std::setprecision(6) << r.largest_position_difference_m << " m / " << r.largest_rotation_difference_deg << " deg"
                       << "; last iteration differs in " << iterations_differ << " windows";
    if (r.first_different_window >= 0)
        log_info(reporter) << "replay: first window that differs: " << r.first_different_window + 1;
    log_info(reporter) << "replay: the windows' poses: " << poses_file.string();
    log_unsolved_steps(r, first, cmd, reporter);

    if (cmd.to_end && r.cancelled)
    {
        log_error(reporter) << "replay from the record: the odometry stopped before the last window; nothing is saved";
        return 1;
    }
    if (cmd.to_end)
    {
        const std::string no_record = !config.write_window_record ? "write_window_record is off"
                                                                  : why_not_continued(first, same_settings, manifest.schema_version, !cmd.scale_source.empty());
        if (!save_result_to_end(pipeline, cmd.out, config, gui, start, continued_record(record, first, std::move(rows)), no_record, reporter))
            return 1;
    }
    if (forcing && !cmd.has_change() && (r.identical != n || r.cancelled))
    {
        log_error(reporter) << "replay: the record's own settings did not reproduce the run";
        return 1;
    }
    return 0;
}
