#include "cli.h"

#include "console_reporting.h"
#include "disk_point_store.h"
#include "folder_inputs.h"
#include "folder_passage_report.h"
#include "folder_result_sink.h"
#include "loop_closure_capture_file.h"
#include "loop_closure_replay.h"
#include "passage_rests.h"
#include "passage_stage.h"
#include "passage_state_file.h"
#include "run_services.h"
#include "settings_refusals.h"
#include "toml_config_repository.h"

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    // the console, and a copy of every line in a file (the replay's loop log)
    class TeeLogger : public Logger
    {
    public:
        TeeLogger(Logger &console, const fs::path &file) : console_(console), file_(file) {}
        void write(LogLevel level, std::string_view message) override
        {
            console_.write(level, message);
            const std::lock_guard<std::mutex> lock(mutex_);
            file_ << message << "\n";
        }
        bool ok() const { return static_cast<bool>(file_); }

    private:
        Logger &console_;
        std::ofstream file_;
        std::mutex mutex_;
    };

    std::string joined(const std::vector<std::string> &names)
    {
        std::string s;
        for (const auto &n : names)
            s += (s.empty() ? "" : ", ") + n;
        return s;
    }
    // what runs between the loop closure's replay and the writing of its trajectory (the passage stage's replay): it
    // may move the windows; false ends the replay with exit 1 and nothing written
    using AfterLoopClosure = std::function<bool(std::vector<Window> &, const OdometryConfig &, Logger &, const LoopClosureReport &)>;
    // asked before anything is read: false ends the replay with exit 1
    using SettingsCheck = std::function<bool(const OdometryConfig &, Logger &)>;

    namespace
{
    // the outcomes of a loop closure its settings or its capture kept from running
    bool not_run(const std::string &outcome)
    {
        const auto starts = [&](const char *with) { return outcome.rfind(with, 0) == 0; };
        return outcome == "readings_missing" || outcome == "level_bad_sigma" || starts("match_check_") || starts("fine_time_") ||
               starts("skip_blind_edges_") || starts("time_support_");
    }
}

int loop_closure_replay(const char *capture_file, const char *params_file, const char *output_folder, const char *reject_tries,
                            const SettingsCheck &settings_check, const AfterLoopClosure &after);
} // namespace

int run_loop_closure_replay(const char *capture_file, const char *params_file, const char *output_folder, const char *reject_tries)
{
    return loop_closure_replay(capture_file, params_file, output_folder, reject_tries, nullptr, nullptr);
}

namespace
{
int loop_closure_replay(const char *capture_file, const char *params_file, const char *output_folder, const char *reject_tries,
                        const SettingsCheck &settings_check, const AfterLoopClosure &after)
{
    OdometryConfig config{};
    RunPaths paths;
    GuiPreferences gui;
    TomlConfigRepository config_repository;
    if (!fs::is_regular_file(params_file) || !config_repository.load(params_file, config, paths, gui))
    {
        std::cerr << "Cannot load parameters from: '" << params_file << "'" << std::endl;
        return 1;
    }
    ConsoleReporter reporter;
    if (settings_check && !settings_check(config, reporter))
        return 1;
    std::vector<std::pair<int, int>> reject;
    std::string why;
    if (reject_tries && !parse_loop_try_names(reject_tries, reject, why))
    {
        log_error(reporter) << "--reject-tries: " << why;
        return 1;
    }
    LoopClosureCapture capture;
    std::map<std::string, std::string> captured_settings;
    if (!read_loop_closure_capture(capture_file, capture, captured_settings, why))
    {
        log_error(reporter) << "Cannot read the loop closure capture: " << why;
        return 1;
    }
    const LoopClosureSettingsDifference settings = loop_closure_replay_settings(captured_settings, config);
    if (!settings.refused.empty())
    {
        log_error(reporter) << "loop closure replay refused: these settings change the odometry, the segments or a registration, "
                               "which the capture can't replay: "
                            << joined(settings.refused);
        return 1;
    }
    const bool own_settings = settings.changed.empty();
    std::error_code ec;
    fs::create_directories(output_folder, ec);
    TeeLogger logger(reporter, fs::path(output_folder) / "loop_closure_log.txt");
    log_info(logger) << "loop closure replay of " << capture.windows.size() << " windows, " << capture.segments.size() << " segments, "
                     << capture.tries.size() << " captured registrations ("
                     << (own_settings ? "the capture's own loop closure settings" : "changed settings: " + joined(settings.changed)) << ")";
    if (!reject.empty())
    {
        std::vector<std::string> names;
        for (const auto &t : reject)
            names.push_back(loop_try_name(t));
        log_info(logger) << "loop closure replay: tries counted as rejected (--reject-tries): " << joined(names);
    }

    const auto start = std::chrono::steady_clock::now();
    const LoopClosureReplayResult r = replay_loop_closure(capture, config, logger, reject);
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    if (!r.segments_match)
    {
        log_error(logger) << "loop closure replay: the capture's windows don't give the capture's segments with these settings";
        return 1;
    }
    if (not_run(r.report.outcome))
    {
        log_error(logger) << "loop closure replay: loop closure not run (" << r.report.outcome << "), no trajectory written";
        return 1;
    }
    if (!r.rejected_not_in_capture.empty())
    {
        log_error(logger) << "loop closure replay: --reject-tries names tries the capture doesn't hold, nothing run: " << joined(r.rejected_not_in_capture);
        return 1;
    }
    if (!reject.empty())
        log_info(logger) << "loop closure replay: rejected " << (r.rejected.empty() ? std::string("none") : joined(r.rejected))
                         << (r.rejected_not_asked.empty() ? std::string() : "; named but never asked for (no effect): " + joined(r.rejected_not_asked));
    if (!r.missing.empty())
    {
        log_error(logger) << "loop closure replay: the settings ask for " << r.missing.size()
                          << " registration(s) the capture doesn't hold, no trajectory written: " << joined(r.missing);
        return 1;
    }
    log_info(logger) << "loop closure replay: " << r.loops << " loop(s) in " << std::fixed << std::setprecision(2) << seconds
                     << " s; against the capturing run: identical nodes " << r.identical_nodes << " of " << r.nodes << ", largest difference "
                     << std::setprecision(6) << r.largest_position_difference_m << " m / " << r.largest_rotation_difference_deg << " deg";

    // the passage stage's replay: on the loop closure's windows, before the trajectory is written
    std::vector<Window> windows = r.windows;
    if (after && !after(windows, config, logger, r.report))
        return 1;

    // the result's trajectory files, so that the tools reading a result folder read a replay
    FolderResultSink sink(output_folder, config_repository, reporter);
    sink.begin();
    const std::vector<TrajectoryChunk> chunks = trajectory_chunks(windows, config);
    std::vector<Eigen::Affine3d> first_poses;
    for (size_t k = 0; k < chunks.size(); k++)
    {
        if (!sink.chunk_trajectory(k, chunks[k].rows))
            return 1;
        first_poses.push_back(chunks[k].first_pose);
    }
    sink.chunk_poses(first_poses);
    sink.parameters(config, paths, gui);
    const fs::path json = fs::path(output_folder) / "loop_closure_edges.json";
    if (!write_loop_closure_replay_json(json, r, settings, config, why))
    {
        log_error(logger) << "loop closure replay: " << why;
        return 1;
    }
    if (r.report.fine_time.ran && !write_loop_fine_time_csv(fs::path(output_folder) / "loop_fine_time.csv", r.report.fine_time, why))
    {
        log_error(logger) << "loop closure replay: " << why;
        return 1;
    }
    if (!logger.ok())
        log_warning(reporter) << "loop closure replay: the loop log could not be written to " << output_folder;
    if (own_settings && reject.empty() && !r.identity_not_claimed.empty())
    {
        log_info(logger) << "loop closure replay: identity with the capturing run not checked: " << r.identity_not_claimed;
        return 0;
    }
    if (own_settings && reject.empty() && r.protected_ranges_differ)
    {
        log_error(logger) << "loop closure replay: the capture's own settings did not reproduce the run's protected ranges";
        return 1;
    }
    if (own_settings && reject.empty() && r.identical_nodes != r.nodes)
    {
        log_error(logger) << "loop closure replay: the capture's own settings did not reproduce the run";
        return 1;
    }
    return 0;
}
} // namespace

int run_passage_replay(const char *capture_file, const char *recording_folder, const char *params_file, const char *output_folder,
                       const char *parts, const char *state_file, const char *update)
{
    PassageStageOptions options;
    options.parts = parts ? parts : "";
    options.state_file = state_file ? state_file : "";
    options.update = update ? update : "";
    if (!options.parts.empty() && options.parts != "stations" && options.parts != "portions" && options.parts != "fit")
    {
        std::cerr << "--passage-parts: '" << options.parts << "' is not one of stations, portions, fit" << std::endl;
        return 1;
    }
    if (options.state_file.empty() != options.update.empty())
    {
        std::cerr << "--passage-state and --update go together" << std::endl;
        return 1;
    }
    // the state exported by tools/revisit_fit.py (--export-update), read here: the stage does no file I/O
    RevisitStateFile state;
    if (!options.state_file.empty())
    {
        std::string error;
        if (!read_passage_state(options.state_file, state, error))
        {
            std::cerr << "--passage-state: " << error << std::endl;
            return 1;
        }
        options.state = &state;
    }
    std::vector<std::pair<std::string, RevisitStateFile>> states_out;
    options.states_out = &states_out;

    const SettingsCheck settings_check = [](const OdometryConfig &config, Logger &logger)
    {
        if (!config.use_passage_fit)
        {
            log_error(logger) << "passage replay: use_passage_fit is off in the given parameters; nothing to replay";
            return false;
        }
        const std::vector<std::string> refusals = settings_refusals(config, SettingsUse::PassageReplay);
        for (const std::string &refusal : refusals)
            log_error(logger) << "Settings refused: " << refusal;
        return refusals.empty();
    };
    const AfterLoopClosure stage = [&](std::vector<Window> &windows, const OdometryConfig &config, Logger &logger, const LoopClosureReport &loop_closure)
    {
        // the ranges the loop closure protected (change blind-edges-in-fitted-portions D3): the stage follows them
        options.protected_ranges = loop_closure.protected_ranges;
        // the windows' points: the cache the run that made the capture left in the recording folder
        DiskPointStore points(fs::path(recording_folder) / "cache");
        for (std::size_t w = 0; w < windows.size(); w++)
        {
            const fs::path file = points.file_name(PointSet::WindowIntermediate, w);
            if (!fs::is_regular_file(file))
            {
                log_error(logger) << "passage replay: the cache file of window " << w << " is missing: " << file.string();
                return false;
            }
        }
        // the IMU: the recording folder's files, with the gyro scale of the settings, as the load reads them
        std::vector<std::string> names;
        std::error_code ec;
        for (const auto &entry : fs::directory_iterator(recording_folder, ec))
            if (entry.is_regular_file())
                names.push_back(entry.path().string());
        RunInputs inputs = make_folder_inputs(names, logger);
        if (!inputs.recording || !inputs.recording->open(logger))
        {
            log_error(logger) << "passage replay: the recording's IMU cannot be read from " << recording_folder;
            return false;
        }
        ImuCalibration calibration;
        calibration.gyro_scale = Eigen::Vector3d(config.gyro_scale_x, config.gyro_scale_y, config.gyro_scale_z);
        Imu imu;
        for (std::size_t chunk = 0; chunk < inputs.recording->chunk_count(); chunk++)
        {
            const Imu part = inputs.recording->read_imu(chunk, calibration, logger);
            imu.insert(imu.end(), part.begin(), part.end());
        }
        if (imu.empty())
        {
            log_error(logger) << "passage replay: no IMU samples in " << recording_folder;
            return false;
        }
        // as the load does: the samples in time order, and with gyro_bias_from_rests (the capture's own setting: another
        // value is refused above) the gyro without the bias of the rests, so that the stage sees the gyro of the run
        std::sort(imu.begin(), imu.end(), [](const ImuSample &a, const ImuSample &b) { return a.timestamps.first < b.timestamps.first; });
        if (config.gyro_bias_from_rests && !remove_gyro_bias_from_rests(imu, calibration.gyro_scale, logger))
            return false;
        log_info(logger) << "passage replay: " << windows.size() << " windows, their points from " << points.location() << ", " << imu.size()
                         << " IMU samples" << (options.parts.empty() ? std::string() : "; parts up to: " + options.parts)
                         << (options.state_file.empty() ? std::string() : "; one update " + options.update + " from " + options.state_file);

        ConsoleReporter progress;
        FolderPassageReport report(output_folder);
        RunServices services = make_run_services();
        const auto start = std::chrono::steady_clock::now();
        PassageFitSummary summary;
        try
        {
            options.peak_memory_gb = services.peak_memory_gb;
            summary = run_passage_stage(windows, config, points, imu, *services.parallel, logger, progress, &report, options);
        }
        catch (const std::exception &e)
        {
            log_error(logger) << "passage replay: the stage failed: " << e.what();
            return false;
        }
        const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        log_info(logger) << "passage replay: " << summary.status << ", " << summary.portions.size() << " portion(s) in " << std::fixed
                         << std::setprecision(1) << seconds << " s";
        for (const std::string &name : report.failed())
            log_error(logger) << "passage replay: the table " << name << " could not be written";
        for (const auto &[name, arrays] : states_out)
        {
            std::string error;
            const std::string path = (fs::path(output_folder) / (name + ".bin")).string();
            if (!write_passage_state(path, arrays, error))
            {
                log_error(logger) << "passage replay: " << error;
                return false;
            }
            log_info(logger) << "passage replay: written " << path;
        }
        return report.failed().empty() && summary.status != "failed";
    };
    return loop_closure_replay(capture_file, params_file, output_folder, nullptr, settings_check, stage);
}
