#include "gui_view_model.h"

#include "folder_inputs.h"
#include "folder_passage_report.h"
#include "folder_result_sink.h"
#include "planned_stages.h"
#include "run_services.h"
#include "settings_refusals.h"
#include "toml_config_repository.h"

#include <algorithm>
#include <exception>
#include <iostream>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

GuiViewModel::GuiViewModel(std::function<void()> run_changed) : run_changed_(std::move(run_changed)) {}

GuiViewModel::~GuiViewModel()
{
    // as before: closing the program doesn't wait for a run
    if (worker_.joinable())
        worker_.detach();
}

void GuiViewModel::load_default_parameters(const fs::path &file)
{
    if (!fs::is_regular_file(file))
    {
        std::cout << "Default settings not found: '" << file.string() << "' (using built-in defaults)" << std::endl;
        return;
    }
    TomlConfigRepository config_repository;
    if (config_repository.load(file.string(), config_, pipeline_.state.paths, preferences_))
    {
        active_parameters_ = file.string();
        parameters_warning_ = config_repository.version_warning(file.string());
        std::cout << "Default settings loaded from: '" << file.string() << "'" << std::endl;
    }
}

bool GuiViewModel::load_parameters(const std::string &file)
{
    if (running())
        return false;
    bool loaded = false;
    try
    {
        // from the built-in defaults, as the CLI does: a setting the file doesn't name must not keep the value an earlier
        // file gave it. Only the last run's point store location isn't a setting.
        OdometryConfig config;
        GuiPreferences preferences;
        RunPaths paths;
        paths.working_directory_cache = pipeline_.state.paths.working_directory_cache;
        TomlConfigRepository config_repository;
        if (config_repository.load(file, config, paths, preferences))
        {
            config_ = config;
            preferences_ = preferences;
            pipeline_.state.paths = paths;
            active_parameters_ = file;
            parameters_warning_ = config_repository.version_warning(file);
            loaded = true;
            std::cout << "Parameters loaded from: " << file << std::endl;
        }
    }
    catch (const std::exception &e)
    {
        std::cerr << "Error loading TOML file: " << e.what() << std::endl;
    }
    if (!loaded)
    {
        parameters_warning_ = fs::path(file).filename().string() + " could not be loaded (the console says why); the settings are as before.";
        return false;
    }
    // the settings a run was refused for, or failed with, are gone
    const RunState state = status().state;
    if (state == RunState::Refused || state == RunState::Failed)
        set_status({recording_.empty() ? RunState::NothingLoaded : RunState::Ready});
    return true;
}

bool GuiViewModel::pick_recording(const std::string &folder)
{
    std::error_code error;
    if (running() || !fs::is_directory(folder, error))
        return false;
    recording_ = folder;
    set_status({RunState::Ready});
    return true;
}

bool GuiViewModel::start_run()
{
    if (!can_start())
        return false;
    std::cout << "Selected folder: '" << recording_ << "'" << std::endl;

    // settings a stage has never run with: refused before anything is loaded, as the CLI does
    const std::vector<std::string> refusals = settings_refusals(config_);
    if (!refusals.empty())
    {
        std::string reason;
        for (const std::string &refusal : refusals)
        {
            log_error(console_) << "Settings refused: " << refusal;
            reason += (reason.empty() ? "" : "\n") + refusal;
        }
        set_status({RunState::Refused, reason});
        return false;
    }

    std::error_code error;
    std::vector<std::string> input_file_names;
    for (const auto &entry : fs::directory_iterator(recording_, error))
        if (entry.is_regular_file())
            input_file_names.push_back(entry.path().string());
    if (!input_file_names.empty())
        working_directory_ = fs::path(input_file_names[0]).parent_path().string();

    // the last run's thread has nothing left to do
    wait_for_run();
    log_.clear();
    progress_.reset(planned_stages(config_));
    pipeline_ = OdometryPipeline(config_, log_, progress_, make_folder_inputs(input_file_names, console_), make_run_services(),
                                 pipeline_.state.paths);

    // loading runs on the worker thread too, so the window stays alive
    running_.store(true);
    set_status({RunState::Running});
    start_time_ = std::chrono::system_clock::now();
    run_parameters_ = active_parameters_;
    worker_ = std::thread([this]() { process(); });
    return true;
}

RunStatus GuiViewModel::status() const
{
    const std::lock_guard<std::mutex> lock(status_mutex_);
    return status_;
}

void GuiViewModel::set_status(RunStatus status)
{
    const std::lock_guard<std::mutex> lock(status_mutex_);
    status_ = std::move(status);
}

void GuiViewModel::end_run(RunStatus status)
{
    progress_.finish(status.state == RunState::Finished);
    set_status(std::move(status));
    running_ = false;
    run_changed_();
}

void GuiViewModel::process()
{
    // An error anywhere ends the run with its reason instead of std::terminate on this worker thread (the CLI reports it
    // in main and exits 1).
    try
    {
        if (!pipeline_.load())
        {
            // the recording was read, but the settings cannot be applied to it: say why (code-review R43)
            if (!pipeline_.load_refusal().empty())
            {
                log_error(log_) << "Settings refused: " << pipeline_.load_refusal();
                end_run({RunState::Refused, pipeline_.load_refusal()});
                return;
            }
            const std::string cause = log_.last_error();
            const std::string reason = "The recording in '" + recording_ + "' could not be loaded: " +
                                       (cause.empty() ? "it needs lidar*.laz files, each with its imu*.csv." : cause);
            log_error(log_) << reason;
            end_run({RunState::Failed, reason});
            return;
        }

        // odometry + post-processing (loop closure, passage fit, consistency), the same stages as the CLI
        const auto start = std::chrono::system_clock::now();
        pipeline_.run_all();
        const std::chrono::duration<double> elapsed_seconds = std::chrono::system_clock::now() - start;

        // writes the run to the next free lio_result_<n> in the recording's folder
        const fs::path folder = get_next_result_path(working_directory_);
        TomlConfigRepository config_repository;
        FolderResultSink sink(folder, config_repository, console_);
        FolderPassageReport passage_report(folder); // use_passage_fit: the stage's tables, passage_*.csv
        pipeline_.save(sink, preferences_, elapsed_seconds.count(), &passage_report);

        end_run({RunState::Finished, "", summary(folder, elapsed_seconds.count())});
    }
    catch (const std::exception &e)
    {
        log_error(log_) << "run failed: " << e.what();
        end_run({RunState::Failed, std::string("The run stopped with an error: ") + e.what()});
    }
}

RunSummary GuiViewModel::summary(const fs::path &folder, double elapsed_seconds) const
{
    const OdometryState &state = pipeline_.state;
    RunSummary s;
    s.folder = folder.string();
    s.trajectory_length_m = state.total_length_of_calculated_trajectory;
    s.elapsed_seconds = elapsed_seconds;
    s.loops_closed = state.loops_closed;
    s.passage_fit = state.passage_fit;
    s.windows_judged = static_cast<int>(state.window_verdicts.size());
    if (s.windows_judged > 0)
        s.windows_flagged = static_cast<int>(std::count_if(state.window_verdicts.begin(), state.window_verdicts.end(), [](const WindowVerdict &w) { return w.any(); }));
    return s;
}

void GuiViewModel::RunLog::write(LogLevel level, std::string_view message)
{
    if (level == LogLevel::Error)
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        last_error_ = message;
    }
    console_->write(level, message);
}

void GuiViewModel::RunLog::clear()
{
    const std::lock_guard<std::mutex> lock(mutex_);
    last_error_.clear();
}

std::string GuiViewModel::RunLog::last_error() const
{
    const std::lock_guard<std::mutex> lock(mutex_);
    return last_error_;
}

void GuiViewModel::wait_for_run()
{
    if (worker_.joinable())
        worker_.join();
}

double GuiViewModel::elapsed_seconds() const
{
    return std::chrono::duration<double>(std::chrono::system_clock::now() - start_time_).count();
}

void GuiViewModel::clear_point_store()
{
    // remove cache
    std::cout << "remove cache: '" << pipeline_.state.paths.working_directory_cache << "' START" << std::endl;
    pipeline_.clear_point_store();
    std::cout << "remove cache: '" << pipeline_.state.paths.working_directory_cache << "' FINISHED" << std::endl;
}
