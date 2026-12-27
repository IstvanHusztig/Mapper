#include "gui_view_model.h"

#include "recording_files.h"

#include "folder_inputs.h"
#include "place_notes_file.h"
#include "planned_stages.h"
#include "run_outputs.h"
#include "run_services.h"
#include "saved_result_folder.h"
#include "setting_file.h"
#include "setting_list.h"
#include "settings_refusals.h"
#include "toml_config_repository.h"

#include <algorithm>
#include <cmath>
#include <exception>
#include <iomanip>
#include <optional>
#include <utility>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    // the settings of a file over the built-in defaults, as the CLI reads them: a setting the file doesn't name must not
    // keep the value an earlier file gave it. False, with the setup as it was, if it can't be read; why then says it.
    bool read_parameters(const std::string &file, ProcessingSetup &setup, std::string &why, Logger &logger)
    {
        OdometryConfig config;
        GuiPreferences preferences;
        RunPaths paths;
        TomlConfigRepository repository;
        try
        {
            if (!repository.load(file, config, paths, preferences))
            {
                why = repository.load_error();
                return false;
            }
            for (const std::string &key : repository.ignored_keys())
                log_warning(logger) << "Settings file " << file << ": " << key;
            setup.parameters_warning = repository.version_warning(file);
        }
        catch (const std::exception &e)
        {
            why = e.what();
            return false;
        }
        setup.config = setup.file_config = config;
        setup.preferences = preferences;
        setup.paths = paths;
        setup.active_parameters = setup.parameters_file = file;
        return true;
    }

    std::vector<std::string> files_in(const std::string &folder)
    {
        std::error_code error;
        std::vector<std::string> names;
        for (const auto &entry : fs::directory_iterator(folder, error))
            if (entry.is_regular_file())
                names.push_back(entry.path().string());
        return names;
    }

    std::string in_a_row(const std::vector<std::string> &names)
    {
        std::string row;
        for (const std::string &name : names)
            row += (row.empty() ? "" : ", ") + name;
        return row;
    }
}

GuiViewModel::GuiViewModel(std::function<void()> run_changed, ScanDownloader::Services dlidar)
    : run_changed_(std::move(run_changed)), downloader_(std::move(dlidar), log_, run_changed_)
{
    setups_[0] = std::make_unique<ProcessingSetup>();
}

GuiViewModel::~GuiViewModel()
{
    // as before: closing the program doesn't wait for a run
    if (worker_.joinable())
        worker_.detach();
    // the open results' threads are cancelled and waited for by their own destructors
}

void GuiViewModel::select_setup(std::uint64_t tab)
{
    std::unique_ptr<ProcessingSetup> &setup = setups_[tab];
    if (!setup)
        setup = std::make_unique<ProcessingSetup>(*setups_.at(0));
    if (std::exchange(selected_setup_, tab) != tab) // the window selects the tab in front again in every frame
        follow_parameters_file();
}

void GuiViewModel::follow_parameters_file()
{
    ProcessingSetup &tab = setup();
    if (tab.parameters_file.empty() || busy() || settings_unsaved())
        return;
    ProcessingSetup now;
    std::string why;
    if (!read_parameters(tab.parameters_file, now, why, log_))
    {
        log_warning(log_) << "The parameter file " << tab.parameters_file << " is not read again (" << why << "); the settings are those loaded before";
        return;
    }
    const std::vector<std::string> names = changed_settings(tab.config, now.config);
    if (names.empty())
        return;
    tab.config = tab.file_config = now.config;
    tab.preferences = now.preferences;
    tab.paths = now.paths;
    tab.parameters_warning = now.parameters_warning;
    log_info(log_) << "The parameter file " << tab.parameters_file << " was changed since this tab loaded it, read again: " << in_a_row(names);
    ready_again();
}

bool GuiViewModel::close_setup(std::uint64_t tab)
{
    if (tab == 0 || (running() && run_tab_ == tab))
        return false;
    queue_.take_out(tab);
    if (run_tab_ == tab)
    {
        wait_for_run(); // it has ended; its thread's last lines may not have
        run_tab_.reset();
        run_setup_ = nullptr;
    }
    if (selected_setup_ == tab)
        selected_setup_ = 0;
    setups_.erase(tab);
    return true;
}

std::string GuiViewModel::recording_of(std::uint64_t tab) const
{
    const auto it = setups_.find(tab);
    return it == setups_.end() ? std::string() : it->second->recording;
}

RunStatus GuiViewModel::status_of(std::uint64_t tab) const
{
    const std::lock_guard<std::mutex> lock(status_mutex_);
    const auto it = setups_.find(tab);
    return it == setups_.end() ? RunStatus() : it->second->status;
}

bool GuiViewModel::leave_queue()
{
    if (!queue_.take_out(selected_setup_))
        return false;
    set_status(setup(), {RunState::Ready});
    return true;
}

void GuiViewModel::load_default_parameters(const fs::path &file)
{
    if (!fs::is_regular_file(file))
    {
        log_info(log_) << "Default settings not found: '" << file.string() << "' (using built-in defaults)";
        return;
    }
    TomlConfigRepository config_repository;
    if (config_repository.load(file.string(), setup().config, setup().paths, setup().preferences))
    {
        setup().active_parameters = setup().parameters_file = file.string();
        setup().file_config = setup().config;
        setup().parameters_warning = config_repository.version_warning(file.string());
        log_info(log_) << "Default settings loaded from: '" << file.string() << "'";
        for (const std::string &key : config_repository.ignored_keys())
            log_warning(log_) << "Settings file " << file.string() << ": " << key;
    }
    else
        log_error(log_) << "Default settings not loaded: " << config_repository.load_error();
}

bool GuiViewModel::load_parameters(const std::string &file)
{
    if (busy())
        return false;
    std::string why;
    if (!read_parameters(file, setup(), why, log_))
    {
        log_error(log_) << "Error loading TOML file: " << why;
        setup().parameters_warning = fs::path(file).filename().string() + " could not be loaded (the log says why); the settings are as before.";
        return false;
    }
    log_info(log_) << "Parameters loaded from: " << file;
    ready_again(); // the settings a run was refused for, or failed with, are gone
    return true;
}

void GuiViewModel::ready_again()
{
    const RunState state = status().state;
    if (state == RunState::Refused || state == RunState::Failed)
        set_status(setup(), {setup().recording.empty() ? RunState::NothingLoaded : RunState::Ready});
}

bool GuiViewModel::edit_settings(const OdometryConfig &settings)
{
    ProcessingSetup &tab = setup();
    if (busy())
        return false;
    const std::string names = in_a_row(changed_settings(tab.config, settings));
    if (names.empty() && !settings_unsaved())
        return true;
    tab.config = settings;
    if (!names.empty())
        log_info(log_) << "Settings edited: " << names;
    std::string why = "no file is loaded";
    if (!tab.parameters_file.empty() && save_changed_settings(tab.parameters_file, tab.file_config, settings, why))
    {
        tab.file_config = settings;
        tab.active_parameters = tab.parameters_file;
        tab.parameters_warning = TomlConfigRepository().version_warning(tab.parameters_file);
        log_info(log_) << "Saved in " << tab.parameters_file;
    }
    else
    {
        tab.active_parameters = (tab.parameters_file.empty() ? "built-in defaults" : tab.parameters_file) + " (edited)";
        tab.parameters_warning = "The edited settings are not saved: " + why + ".";
        log_warning(log_) << tab.parameters_warning;
    }
    ready_again();
    return true;
}

bool GuiViewModel::settings_unsaved() const
{
    return !setup().parameters_file.empty() && !changed_settings(setup().file_config, setup().config).empty();
}

void GuiViewModel::set_analysis(const AnalysisOptions &analysis)
{
    if (!running())
        analysis_ = analysis;
}

bool GuiViewModel::pick_recording(const std::string &folder)
{
    std::error_code error;
    if (busy())
        return false;
    if (!fs::is_directory(folder, error))
    {
        setup().recording_problem = "No folder " + folder;
        return false;
    }
    setup().recording_problem = more_than_one_recording(files_in(folder));
    if (!setup().recording_problem.empty())
    {
        // the one picked before goes too, or Start would process it under this error (the user, 2026-12-23)
        setup().recording.clear();
        set_status(setup(), {});
        return false;
    }
    setup().recording = folder;
    set_status(setup(), {RunState::Ready});
    return true;
}

bool GuiViewModel::start_run()
{
    if (!can_start())
        return false;
    // counted again: files may have come since the folder was picked. Before anything that is read is stopped for the run
    setup().recording_problem = more_than_one_recording(files_in(setup().recording));
    if (!setup().recording_problem.empty())
        return false;
    const bool wait = running() || queue_.size() > 0;
    if (!wait)
        log_.clear();
    log_info(log_) << "Selected folder: '" << setup().recording << "'";
    follow_parameters_file(); // the run uses what the file it names says now

    // settings a stage has never run with: refused before anything is loaded, as the CLI does
    const std::vector<std::string> refusals = settings_refusals(setup().config);
    if (!refusals.empty())
    {
        std::string reason;
        for (const std::string &refusal : refusals)
        {
            log_error(log_) << "Settings refused: " << refusal;
            reason += (reason.empty() ? "" : "\n") + refusal;
        }
        set_status(setup(), {RunState::Refused, reason});
        return false;
    }
    if (wait)
    {
        queue_.add(selected_setup_);
        set_status(setup(), {RunState::Queued});
        log_info(log_) << "Queued: it runs after the " << (queue_.size() > 1 ? "runs" : "run") << " before it";
        return true;
    }
    begin_run(selected_setup_);
    return true;
}

bool GuiViewModel::start_waiting_run()
{
    if (running())
        return false;
    const std::optional<std::uint64_t> tab = queue_.next();
    if (!tab)
        return false;
    log_.clear();
    log_info(log_) << "Next in the queue: '" << recording_of(*tab) << "'";
    begin_run(*tab);
    return true;
}

void GuiViewModel::hold_others()
{
    results_.hold();
    exporter_.hold();
    merger_.hold();
    downloader_.hold();
}

void GuiViewModel::release_others()
{
    results_.release();
    exporter_.release();
    merger_.release();
    downloader_.release();
}

void GuiViewModel::begin_run(std::uint64_t tab)
{
    // nothing is read for a result while a run goes; the results shown stay, in their own tabs (design D38)
    hold_others();
    // the last run's thread has nothing left to do
    wait_for_run();
    run_tab_ = tab;
    run_setup_ = setups_.at(tab).get();

    const std::vector<std::string> input_file_names = files_in(run_setup_->recording);
    if (!input_file_names.empty())
        working_directory_ = fs::path(input_file_names[0]).parent_path().string();

    std::vector<std::string> ignored;
    run_config_ = with_analysis(run_setup_->config, analysis_, &ignored);
    if (!run_folder_.start(run_setup_->recording, run_setup_->parameters_file))
        log_warning(log_) << "The run's log can't be written in '" << run_setup_->recording << "'; the run goes on without it";
    if (!ignored.empty())
        log_info(run_log_) << "Ignored in the parameter file (the Analysis menu decides here): " << in_a_row(ignored);
    progress_.reset(planned_stages(run_config_));
    pipeline_ = OdometryPipeline(run_config_, run_log_, run_progress_, make_folder_inputs(input_file_names, run_log_), make_run_services(),
                                 run_setup_->paths);

    // loading runs on the worker thread too, so the window stays alive
    running_.store(true);
    set_status(*run_setup_, {RunState::Running});
    start_time_ = std::chrono::system_clock::now();
    worker_ = std::thread([this]() { process(); });
}

bool GuiViewModel::open_next_result()
{
    results_.let_go_closed();
    if (results_held())
        return false;
    release_others();
    return results_.open_next();
}

void GuiViewModel::resume_run()
{
    if (!progress_.paused())
        return;
    resuming_ = true;
    hold_others();
    continue_run();
}

void GuiViewModel::cancel_run()
{
    if (!running() || progress_.cancelled())
        return;
    log_info(log_) << "The run is stopped: its tab was closed";
    resuming_ = false;
    progress_.cancel();
}

void GuiViewModel::continue_run()
{
    if (!resuming_ || results_.reading() || exporter_.progress().running || merger_.working() || downloader_.working())
        return;
    resuming_ = false;
    progress_.set_paused(false);
}

bool GuiViewModel::must_stay_awake() const
{
    const bool processes = running() ? !progress_.paused() || resuming_ : queue_.size() > 0;
    return processes || downloader_.copying();
}

RunStatus GuiViewModel::status() const
{
    const std::lock_guard<std::mutex> lock(status_mutex_);
    return setup().status;
}

void GuiViewModel::set_status(ProcessingSetup &setup, RunStatus status)
{
    const std::lock_guard<std::mutex> lock(status_mutex_);
    setup.status = std::move(status);
}

void GuiViewModel::end_run(RunStatus status)
{
    if (!run_folder_.problem().empty())
        log_warning(log_) << run_folder_.problem();
    progress_.finish(status.state == RunState::Finished);
    set_status(*run_setup_, std::move(status));
    running_ = false;
    run_changed_();
}

void GuiViewModel::end_cancelled()
{
    if (const std::error_code error = run_folder_.stopped())
        log_warning(log_) << "The stopped run's folder could not be deleted: " << error.message();
    log_info(log_) << "The run was stopped; nothing was saved";
    end_run({RunState::Cancelled});
}

void GuiViewModel::keep_failed_run()
{
    const fs::path folder = run_folder_.failed();
    if (folder.empty())
        return;
    save_run_settings(folder, run_config_, pipeline_.state.paths, run_setup_->preferences, log_);
    log_info(log_) << "The failed run's log is in " << folder.string();
}

void GuiViewModel::end_not_loaded()
{
    RunStatus status{RunState::Refused, pipeline_.load_refusal()};
    // the recording was read, but the settings cannot be applied to it: say why (code-review R43)
    if (!status.reason.empty())
        log_error(run_log_) << "Settings refused: " << status.reason;
    else
    {
        const std::string cause = log_.last_error();
        status = {RunState::Failed, "The recording in '" + run_setup_->recording + "' could not be loaded: " +
                                        (cause.empty() ? "it needs lidar*.laz files, each with its imu*.csv." : cause)};
        log_error(run_log_) << status.reason;
    }
    if (progress_.cancelled()) // stopped, and then it could not be loaded: its folder goes all the same
    {
        end_cancelled();
        return;
    }
    keep_failed_run();
    end_run(std::move(status));
}

void GuiViewModel::end_with_error(const std::string &error)
{
    log_error(run_log_) << "run failed: " << error;
    if (progress_.cancelled()) // stopped, and then it failed: its folder goes all the same
    {
        end_cancelled();
        return;
    }
    keep_failed_run();
    end_run({RunState::Failed, "The run stopped with an error: " + error});
}

GuiViewModel::SavedRun GuiViewModel::run_and_save()
{
    // odometry + post-processing (loop closure, passage fit, consistency), the same stages as the CLI
    RunOutputs outputs(run_config_, run_log_);
    outputs.attach(pipeline_);
    if (!run_config_.write_window_record) // an app settings file saved before it was on by default keeps it off
        log_info(run_log_) << "Window record: off (Analysis menu); no section of this result can be replayed from it";
    const auto start = std::chrono::system_clock::now();
    const double paused_before = progress_.paused_seconds(); // while the recording was read
    SavedRun saved;
    saved.odometry_complete = pipeline_.run_odometry();
    outputs.odometry_ran();
    pipeline_.post_process();
    const std::chrono::duration<double> wall = std::chrono::system_clock::now() - start;
    saved.elapsed_seconds = wall.count() - (progress_.paused_seconds() - paused_before);

    // the next free lio_result_<n> in the recording's folder
    progress_.checkpoint();
    saved.folder = run_folder_.begin_result();
    outputs.use_folder(saved.folder);
    const std::string missing = outputs.save(run_setup_->preferences, saved.elapsed_seconds);
    if (!missing.empty())
        throw std::runtime_error("The result is not complete, this could not be saved: " + missing);
    return saved;
}

void GuiViewModel::process()
{
    // An error anywhere ends the run with its reason instead of std::terminate on this worker thread (the CLI reports it
    // in main and exits 1).
    try
    {
        if (!pipeline_.load())
        {
            end_not_loaded();
            return;
        }

        const SavedRun saved = run_and_save();
        if (progress_.cancelled()) // while it was saved: the folder goes
            throw RunCancelled();
        if (!saved.odometry_complete)
        {
            const std::string reason = "The odometry stopped before the end of the recording (see the log); what it reached is saved in " + saved.folder.string();
            log_error(run_log_) << reason;
            run_folder_.finished();
            end_run({RunState::Failed, reason, summary(saved.folder, saved.elapsed_seconds)});
            return;
        }
        run_folder_.finished();
        end_run({RunState::Finished, "", summary(saved.folder, saved.elapsed_seconds)});
    }
    catch (const RunCancelled &)
    {
        end_cancelled();
    }
    catch (const std::exception &e)
    {
        end_with_error(e.what());
    }
}

RunSummary GuiViewModel::summary(const fs::path &folder, double elapsed_seconds) const
{
    const OdometryState &state = pipeline_.state;
    RunSummary s;
    s.folder = folder.string();
    s.trajectory_length_m = state.total_length_of_calculated_trajectory;
    s.elapsed_seconds = elapsed_seconds;
    if (state.loop_closure)
        s.loops_closed = static_cast<int>(state.loop_closure->edges.size());
    s.passage_fit = state.passage_fit;
    s.warnings = state.warnings;
    s.windows_judged = static_cast<int>(state.window_verdicts.size());
    if (s.windows_judged > 0)
        s.windows_flagged = static_cast<int>(std::count_if(state.window_verdicts.begin(), state.window_verdicts.end(), [](const WindowVerdict &w) { return w.any(); }));
    return s;
}

void GuiViewModel::RunLog::write(LogLevel level, std::string_view message)
{
    if (level == LogLevel::Error && !(running_->load() && std::this_thread::get_id() == window_thread_))
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        last_error_ = message;
    }
    console_->write(level, message);
    buffer_->write(level, message);
    file_->write(level, message);
    (*changed_)();
}

void GuiViewModel::RunLog::clear()
{
    const std::lock_guard<std::mutex> lock(mutex_);
    last_error_.clear();
    buffer_->clear();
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
    return std::chrono::duration<double>(std::chrono::system_clock::now() - start_time_).count() - progress_.paused_seconds();
}

void GuiViewModel::clear_point_store()
{
    // not under a run still going (closing the window doesn't wait for it): the folder is left in the recording's
    // folder (a later run writes its windows over it)
    if (running())
    {
        log_info(log_) << "remove cache: '" << pipeline_.state.paths.working_directory_cache << "' left, a run is still going";
        return;
    }
    // remove cache
    log_info(log_) << "remove cache: '" << pipeline_.state.paths.working_directory_cache << "' START";
    pipeline_.clear_point_store();
    log_info(log_) << "remove cache: '" << pipeline_.state.paths.working_directory_cache << "' FINISHED";
}
