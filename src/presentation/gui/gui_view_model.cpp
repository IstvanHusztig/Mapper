#include "gui_view_model.h"

#include "folder_inputs.h"
#include "folder_passage_report.h"
#include "folder_result_sink.h"
#include "place_notes_file.h"
#include "planned_stages.h"
#include "run_services.h"
#include "saved_result_folder.h"
#include "setting_file.h"
#include "setting_list.h"
#include "settings_refusals.h"
#include "toml_config_repository.h"
#include "window_record_file.h"
#include "window_term_csv.h"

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
    // the per-term tables of a run, until its result folder is made
    struct KeptTerms : WindowTermSink
    {
        std::vector<WindowTermRecord> records;
        void write(const WindowTermRecord &record) override { records.push_back(record); }
    };

    // the record of a run (write_window_record), until its result folder is made
    struct KeptRecord : WindowRecordSink
    {
        std::optional<WindowRecord> record;
        bool write(const WindowRecord &r, std::string &) override
        {
            record = r;
            return true;
        }
    };
}

GuiViewModel::GuiViewModel(std::function<void()> run_changed) : run_changed_(std::move(run_changed)) {}

GuiViewModel::~GuiViewModel()
{
    // as before: closing the program doesn't wait for a run
    if (worker_.joinable())
        worker_.detach();
    // the result being read is cancelled and waited for: it reports to members
    forget_result_loading();
    if (result_worker_.joinable())
        result_worker_.join();
    // so is a marked section being read
    sections_cancel_.store(true);
    {
        std::lock_guard<std::mutex> lock(section_mutex_);
        section_requests_.clear();
    }
    if (section_worker_.joinable())
        section_worker_.join();
}

std::uint64_t GuiViewModel::open_result(const std::string &folder)
{
    if (running())
        return 0;
    std::error_code ec;
    if (!fs::is_directory(folder, ec))
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        result_error_ = "not a folder: " + folder;
        return 0;
    }
    forget_result_loading();
    if (result_worker_.joinable())
        result_worker_.join(); // cancelled: it stops within a few thousand points
    auto cancel = std::make_shared<std::atomic<bool>>(false);
    std::uint64_t number = 0;
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        number = ++result_opened_;
        result_cancel_ = cancel;
        result_loading_ = folder;
        result_error_.clear();
        loading_ = std::make_shared<SavedResultProgress>();
        loading_->changed = run_changed_;
        loading_since_ = std::chrono::steady_clock::now();
    }
    log_info(log_) << "Opening the result '" << folder << "'";
    run_changed_();
    // a coarsest grid below the finest is the finest: a uniform grid
    const double finest_m = result_view_.overview_finest_cm / 100.0;
    const double coarsest_m = std::max(finest_m, result_view_.overview_coarsest_cm / 100.0);
    const SavedResultOptions options{finest_m, coarsest_m, static_cast<std::size_t>(result_view_.overview_million_points * 1e6)};
    std::shared_ptr<SavedResultProgress> progress;
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        progress = loading_;
    }
    result_worker_ = std::thread([this, folder, cancel, number, options, progress] {
        std::shared_ptr<const SavedResult> result;
        std::string error;
        try
        {
            result = std::make_shared<const SavedResult>(read_saved_result(folder, options, cancel.get(), log_, progress.get()));
        }
        catch (const std::exception &e)
        {
            error = e.what();
        }
        {
            std::lock_guard<std::mutex> lock(result_mutex_);
            if (number != result_opened_)
                return; // overtaken by a newer open or a run: dropped, nothing reported
            result_loading_.clear();
            if (result)
            {
                shown_ = ShownResult{result, number};
                shown_folder_ = folder;
                place_notes_stamp_ = result->place_notes_stamp;
                // a list that can't be read: save_place_notes says why (place_notes_note), and no save is tried again
                place_notes_lasting_ = !result->place_notes_note.empty();
            }
            else
            {
                result_error_ = error;
                result_failed_ = number;
            }
        }
        if (!result)
            log_error(log_) << "The result '" << folder << "' cannot be shown: " << error;
        run_changed_();
    });
    return number;
}

std::uint64_t GuiViewModel::load_section(double from_s, double to_s, std::uint64_t result_number, const std::optional<SectionBall> &ball)
{
    if (running() || !result_view_.marked_full_density)
        return 0;
    std::string folder;
    {
        // the result the places belong to, not a newer one already read (master review of 606386d4)
        std::lock_guard<std::mutex> lock(result_mutex_);
        if (!shown_.result || shown_.number != result_number)
            return 0;
        folder = shown_folder_;
    }
    const auto limit = static_cast<std::size_t>(std::llround(result_view_.marked_million_points * 1e6));
    std::uint64_t id = 0;
    {
        std::lock_guard<std::mutex> lock(section_mutex_);
        id = ++next_section_;
        section_requests_.push_back({id, result_number, folder, std::min(from_s, to_s), std::max(from_s, to_s), limit, ball});
        log_debug(log_) << std::fixed << std::setprecision(3) << "result view: section " << id << " asked, " << std::min(from_s, to_s)
                        << " to " << std::max(from_s, to_s) << " s" << (ball ? ", within " + std::to_string(ball->radius_m) + " m of a spot" : "");
        if (!section_worker_needed())
            return id;
    }
    start_section_worker();
    return id;
}

bool GuiViewModel::section_worker_needed()
{
    if (section_worker_busy_ || section_requests_.empty())
        return false;
    section_worker_busy_ = true;
    return true;
}

void GuiViewModel::start_section_worker()
{
    if (section_worker_.joinable())
        section_worker_.join(); // it has ended: busy was false
    section_worker_ = std::thread([this] { section_worker_loop(); });
}

FullDensityState GuiViewModel::full_density_state() const
{
    std::lock_guard<std::mutex> lock(section_mutex_);
    FullDensityState state;
    state.limit = static_cast<std::size_t>(std::llround(result_view_.marked_million_points * 1e6));
    state.loaded_points = loaded_sections_ ? loaded_sections_->points() : 0;
    state.over_limit = sections_over_limit_;
    for (const WaitingSection &w : sections_waiting_)
    {
        (w.no_room ? state.no_room : state.waiting) += 1;
        if (!w.no_room)
            state.waiting_points += w.points;
    }
    return state;
}

void GuiViewModel::load_over_limit()
{
    {
        std::lock_guard<std::mutex> lock(section_mutex_);
        sections_over_limit_ = true;
        for (auto it = sections_waiting_.begin(); it != sections_waiting_.end();)
            if (it->no_room)
                ++it;
            else
            {
                section_requests_.push_back(it->request); // read again: a waiting section keeps no points
                it = sections_waiting_.erase(it);
            }
        log_info(log_) << "result view: full density over the limit agreed; the rest of the cloud is drawn thinner until sections are removed";
        if (!section_worker_needed())
            return;
    }
    start_section_worker();
}

void GuiViewModel::set_section_room(std::size_t points)
{
    std::lock_guard<std::mutex> lock(section_mutex_);
    section_room_ = points;
}

void GuiViewModel::drop_section(std::uint64_t section)
{
    if (section == 0)
        return;
    log_debug(log_) << "result view: section " << section << " dropped (its mark deleted or changed)";
    {
        std::lock_guard<std::mutex> lock(section_mutex_);
        if (!remove_section(section))
            return;
        // room freed: back under the limit the next section over it asks again; the waiting ones are judged again
        if (loaded_sections_->points() <= static_cast<std::size_t>(std::llround(result_view_.marked_million_points * 1e6)))
            sections_over_limit_ = false;
        for (const WaitingSection &w : sections_waiting_)
            section_requests_.push_back(w.request);
        sections_waiting_.clear();
        if (!section_worker_needed())
            return;
    }
    start_section_worker();
}

bool GuiViewModel::remove_section(std::uint64_t section)
{
    const auto asked = std::find_if(section_requests_.begin(), section_requests_.end(), [&](const SectionRequest &r) { return r.id == section; });
    if (asked != section_requests_.end())
    {
        section_requests_.erase(asked);
        return false;
    }
    const auto waiting = std::find_if(sections_waiting_.begin(), sections_waiting_.end(), [&](const WaitingSection &w) { return w.request.id == section; });
    if (waiting != sections_waiting_.end())
    {
        sections_waiting_.erase(waiting);
        return false;
    }
    const auto added = std::find_if(section_changes_.added.begin(), section_changes_.added.end(), [&](const auto &s) { return s->id == section; });
    if (added != section_changes_.added.end())
        section_changes_.added.erase(added); // not yet taken by the view
    if (loaded_sections_ && loaded_sections_->remove(section))
    {
        section_changes_.dropped.push_back(section);
        section_state_ = "full density: " + std::to_string(loaded_sections_->points()) + " points in the marked sections";
        return true;
    }
    if (added == section_changes_.added.end() && section_reading_ == section &&
        std::find(sections_given_up_.begin(), sections_given_up_.end(), section) == sections_given_up_.end())
        sections_given_up_.push_back(section); // being read now
    return false;
}

void GuiViewModel::section_worker_loop()
{
    for (;;)
    {
        SectionRequest request;
        {
            std::lock_guard<std::mutex> lock(section_mutex_);
            if (section_requests_.empty())
            {
                section_worker_busy_ = false;
                return;
            }
            request = section_requests_.front();
            section_requests_.erase(section_requests_.begin());
            section_reading_ = request.id;
            section_state_ = "full density: loading a marked section";
        }
        if (section_read_hook_)
            section_read_hook_(request.id);
        auto section = std::make_shared<LoadedSection>();
        section->id = request.id;
        section->from_s = request.from_s;
        section->to_s = request.to_s;
        std::string error;
        std::size_t chunks_read = 0;
        SectionFit fit = SectionFit::Fits;
        std::size_t points_now = 0, room_now = 0; // read under the lock, logged after it
        try
        {
            const FullDensityReader reader{std::filesystem::path(request.folder)};
            std::vector<SavedPoint> points;
            for (const std::size_t c : chunks_covering(reader.times(), request.from_s, request.to_s))
            {
                const std::vector<SavedPoint> chunk = reader.read(c, &sections_cancel_);
                points.insert(points.end(), chunk.begin(), chunk.end());
                chunks_read++;
            }
            section->ball = request.ball;
            section->points = section_points(points, request.from_s, request.to_s, request.limit, request.ball);
        }
        catch (const std::exception &e)
        {
            error = e.what();
        }
        {
            std::lock_guard<std::mutex> lock(section_mutex_);
            section_reading_ = 0;
            const auto given_up = std::find(sections_given_up_.begin(), sections_given_up_.end(), section->id);
            if (given_up != sections_given_up_.end())
                sections_given_up_.erase(given_up); // its mark was deleted while it was read
            else if (!error.empty())
                section_state_ = "full density: a marked section cannot be read: " + error;
            else
            {
                fit = file_section(request, section);
                points_now = loaded_sections_->points();
                room_now = section_room_;
            }
        }
        if (sections_cancel_.load())
        {
            std::lock_guard<std::mutex> lock(section_mutex_);
            section_worker_busy_ = false;
            return;
        }
        if (error.empty())
            log_info(log_) << std::fixed << std::setprecision(3) << "result view: section " << section->id << " (" << request.from_s << " to "
                           << request.to_s << " s" << (request.ball ? ", a spot's pass" : "") << "), " << section->points.size()
                           << " points from " << chunks_read << " chunk clouds: "
                           << (fit == SectionFit::Fits           ? "loaded"
                               : fit == SectionFit::NeedsConsent ? "waits, over the limit (the user's consent)"
                                                                 : "not loaded, no room even with the rest of the cloud at its coarsest")
                           << "; " << points_now << " points loaded in all, the limit " << request.limit << ", the room " << room_now;
        else
            log_error(log_) << "result view: a marked section cannot be read: " << error;
        run_changed_();
    }
}

SectionFit GuiViewModel::file_section(const SectionRequest &request, const std::shared_ptr<LoadedSection> &section)
{
    if (request.result_number != sections_result_ || !loaded_sections_)
    {
        // the first section of this result: the sections of another result went with its cloud
        sections_result_ = request.result_number;
        loaded_sections_ = std::make_unique<LoadedSections>();
        section_changes_ = SectionChanges();
        sections_waiting_.clear();
        sections_over_limit_ = false;
    }
    const SectionFit fit = section_fit(loaded_sections_->points(), section->points.size(), request.limit, section_room_, sections_over_limit_);
    if (fit == SectionFit::Fits)
    {
        loaded_sections_->add(section->id, section->points.size());
        section_changes_.added.push_back(section);
    }
    else
        sections_waiting_.push_back({request, section->points.size(), fit == SectionFit::NoRoom});
    section_state_ = "full density: " + std::to_string(loaded_sections_->points()) + " points in the marked sections" +
                     (sections_waiting_.empty() ? "" : ", " + std::to_string(sections_waiting_.size()) + " waiting over the limit");
    return fit;
}

GuiViewModel::SectionChanges GuiViewModel::take_sections(std::uint64_t result_number)
{
    std::lock_guard<std::mutex> lock(section_mutex_);
    SectionChanges out;
    if (result_number == sections_result_)
        std::swap(out, section_changes_);
    return out;
}

std::string GuiViewModel::section_state() const
{
    std::lock_guard<std::mutex> lock(section_mutex_);
    return section_state_;
}

void GuiViewModel::wait_for_sections()
{
    for (;;)
    {
        {
            std::lock_guard<std::mutex> lock(section_mutex_);
            if (!section_worker_busy_)
                break;
        }
        std::this_thread::yield();
    }
    if (section_worker_.joinable())
        section_worker_.join();
}

void GuiViewModel::forget_result_loading()
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    if (result_cancel_)
        result_cancel_->store(true);
    result_cancel_.reset();
    ++result_opened_;
    result_loading_.clear();
    // the sections asked for the result shown so far are no longer wanted, the one being read neither (master review of
    // 606386d4: it showed in the next run's view)
    std::lock_guard<std::mutex> sections(section_mutex_);
    section_requests_.clear();
    sections_waiting_.clear();
    sections_over_limit_ = false;
    if (section_reading_ != 0 && std::find(sections_given_up_.begin(), sections_given_up_.end(), section_reading_) == sections_given_up_.end())
        sections_given_up_.push_back(section_reading_);
}

bool GuiViewModel::section_wanted(std::uint64_t section) const
{
    std::lock_guard<std::mutex> lock(section_mutex_);
    if (std::find(sections_given_up_.begin(), sections_given_up_.end(), section) != sections_given_up_.end())
        return false; // being read, but never shown
    if (section == section_reading_ || std::any_of(section_requests_.begin(), section_requests_.end(), [&](const SectionRequest &r) { return r.id == section; }) ||
        std::any_of(sections_waiting_.begin(), sections_waiting_.end(), [&](const WaitingSection &w) { return w.request.id == section; }))
        return true;
    return loaded_sections_ && loaded_sections_->holds(section);
}

GuiViewModel::ShownResult GuiViewModel::shown_result() const
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    return shown_;
}

std::string GuiViewModel::shown_result_folder() const
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    return shown_.result ? shown_folder_ : std::string();
}

std::string GuiViewModel::save_place_notes(const PlaceNotes &notes, std::uint64_t result_number)
{
    std::string folder, unusable;
    std::int64_t stamp = 0;
    {
        // only into the folder of the result the places belong to (master review of 606386d4: in the frame a newer open
        // ends, the session still holds the older result's places)
        std::lock_guard<std::mutex> lock(result_mutex_);
        if (shown_.result && shown_.number == result_number)
        {
            folder = shown_folder_;
            unusable = shown_.result->place_notes_note;
            stamp = place_notes_stamp_;
        }
    }
    if (folder.empty())
        return "no saved result is shown";
    // a list that could not be read is never written over (master review of 606386d4): the user's notes are in it
    if (!unusable.empty())
        return unusable + "; it is left as it is, so changes here are not saved";
    const std::int64_t known = stamp;
    const std::string error = write_place_notes(std::filesystem::path(folder), notes, &stamp);
    // changed elsewhere: refused until the result is opened again; a write that failed is tried again (the file read
    // before the lock: the loader takes it too)
    const std::optional<std::int64_t> now = error.empty() ? std::optional<std::int64_t>(stamp) : place_notes_stamp(std::filesystem::path(folder));
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        if (shown_.number == result_number)
        {
            place_notes_stamp_ = stamp;
            place_notes_lasting_ = place_notes_lasting_ || (!error.empty() && now && *now != known);
        }
    }
    // once per reason, not at every keystroke or retry (master review of aec82b41)
    if (!error.empty() && error != last_save_error_)
        log_warning(log()) << "result view: the places to check were not saved: " << error;
    last_save_error_ = error;
    return error;
}

bool GuiViewModel::place_notes_refused() const
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    return place_notes_lasting_;
}

std::string GuiViewModel::result_loading() const
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    return result_loading_;
}

GuiViewModel::LoadingProgress GuiViewModel::loading_progress() const
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    LoadingProgress p;
    if (result_loading_.empty() || !loading_)
        return p;
    p.folder = result_loading_;
    const int step = loading_->step;
    p.step = progress_step_words(step);
    p.chunks_done = loading_->chunks_done;
    p.chunks = loading_->chunks;
    p.counting_chunks = step == SavedResultProgress::ChunkClouds;
    p.elapsed_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - loading_since_).count();
    return p;
}

std::string GuiViewModel::result_error() const
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    return result_error_;
}

std::uint64_t GuiViewModel::result_failed() const
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    return result_failed_;
}

bool GuiViewModel::result_pending(std::uint64_t number) const
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    return number != 0 && number == result_opened_ && !result_loading_.empty();
}

void GuiViewModel::wait_for_result()
{
    if (result_worker_.joinable())
        result_worker_.join();
}

void GuiViewModel::load_default_parameters(const fs::path &file)
{
    if (!fs::is_regular_file(file))
    {
        log_info(log_) << "Default settings not found: '" << file.string() << "' (using built-in defaults)";
        return;
    }
    TomlConfigRepository config_repository;
    if (config_repository.load(file.string(), config_, pipeline_.state.paths, preferences_))
    {
        active_parameters_ = parameters_file_ = file.string();
        file_config_ = config_;
        parameters_warning_ = config_repository.version_warning(file.string());
        log_info(log_) << "Default settings loaded from: '" << file.string() << "'";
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
            active_parameters_ = parameters_file_ = file;
            file_config_ = config;
            parameters_warning_ = config_repository.version_warning(file);
            loaded = true;
            log_info(log_) << "Parameters loaded from: " << file;
        }
    }
    catch (const std::exception &e)
    {
        log_error(log_) << "Error loading TOML file: " << e.what();
    }
    if (!loaded)
    {
        parameters_warning_ = fs::path(file).filename().string() + " could not be loaded (the log says why); the settings are as before.";
        return false;
    }
    // the settings a run was refused for, or failed with, are gone
    const RunState state = status().state;
    if (state == RunState::Refused || state == RunState::Failed)
        set_status({recording_.empty() ? RunState::NothingLoaded : RunState::Ready});
    return true;
}

bool GuiViewModel::edit_settings(const OdometryConfig &settings)
{
    if (running())
        return false;
    std::string names;
    for (const std::string &name : changed_settings(config_, settings))
        names += (names.empty() ? "" : ", ") + name;
    if (names.empty() && !settings_unsaved())
        return true;
    config_ = settings;
    if (!names.empty())
        log_info(log_) << "Settings edited: " << names;
    std::string why = "no file is loaded";
    if (!parameters_file_.empty() && save_changed_settings(parameters_file_, file_config_, settings, why))
    {
        file_config_ = settings;
        active_parameters_ = parameters_file_;
        parameters_warning_ = TomlConfigRepository().version_warning(parameters_file_);
        log_info(log_) << "Saved in " << parameters_file_;
    }
    else
    {
        active_parameters_ = (parameters_file_.empty() ? "built-in defaults" : parameters_file_) + " (edited)";
        parameters_warning_ = "The edited settings are not saved: " + why + ".";
        log_warning(log_) << parameters_warning_;
    }
    const RunState state = status().state;
    if (state == RunState::Refused || state == RunState::Failed)
        set_status({recording_.empty() ? RunState::NothingLoaded : RunState::Ready});
    return true;
}

bool GuiViewModel::settings_unsaved() const
{
    return !parameters_file_.empty() && !changed_settings(file_config_, config_).empty();
}

void GuiViewModel::set_analysis(const AnalysisOptions &analysis)
{
    if (!running())
        analysis_ = analysis;
}

bool GuiViewModel::pick_recording(const std::string &folder)
{
    std::error_code error;
    if (running())
        return false;
    if (!fs::is_directory(folder, error))
    {
        recording_problem_ = "No folder " + folder +
                             " (a name with a letter that Windows' code page for programs doesn't hold can't be opened yet: rename it)";
        return false;
    }
    recording_problem_.clear();
    recording_ = folder;
    set_status({RunState::Ready});
    return true;
}

bool GuiViewModel::start_run()
{
    if (!can_start())
        return false;
    log_.clear();
    // a result still being read, or read and not yet taken by the view, is not shown over the run (master review)
    forget_result_loading();
    log_info(log_) << "Selected folder: '" << recording_ << "'";

    // settings a stage has never run with: refused before anything is loaded, as the CLI does
    const std::vector<std::string> refusals = settings_refusals(config_);
    if (!refusals.empty())
    {
        std::string reason;
        for (const std::string &refusal : refusals)
        {
            log_error(log_) << "Settings refused: " << refusal;
            reason += (reason.empty() ? "" : "\n") + refusal;
        }
        set_status({RunState::Refused, reason});
        return false;
    }
    {
        // the result shown goes only now: a refused start leaves it, editable (master review of aec82b41)
        std::lock_guard<std::mutex> lock(result_mutex_);
        shown_ = ShownResult{};
        place_notes_stamp_ = 0;
        place_notes_lasting_ = false;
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
    std::vector<std::string> ignored;
    run_config_ = with_analysis(config_, analysis_, &ignored);
    if (!ignored.empty())
    {
        std::string names;
        for (const std::string &name : ignored)
            names += (names.empty() ? "" : ", ") + name;
        log_info(log_) << "Ignored in the parameter file (the Analysis menu decides here): " << names;
    }
    progress_.reset(planned_stages(run_config_));
    pipeline_ = OdometryPipeline(run_config_, log_, progress_, make_folder_inputs(input_file_names, log_), make_run_services(),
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
        KeptTerms terms;
        pipeline_.set_window_terms(run_config_.log_window_terms ? &terms : nullptr);
        KeptRecord record;
        pipeline_.set_window_record(run_config_.write_window_record ? &record : nullptr);
        if (!run_config_.write_window_record) // an app settings file saved before it was on by default keeps it off
            log_info(log_) << "Window record: off (Analysis menu); no section of this result can be replayed from it";
        const auto start = std::chrono::system_clock::now();
        pipeline_.run_all();
        const std::chrono::duration<double> elapsed_seconds = std::chrono::system_clock::now() - start;

        // writes the run to the next free lio_result_<n> in the recording's folder
        const fs::path folder = get_next_result_path(working_directory_);
        TomlConfigRepository config_repository;
        FolderResultSink sink(folder, config_repository, log_);
        FolderPassageReport passage_report(folder); // use_passage_fit: the stage's tables, passage_*.csv
        pipeline_.save(sink, preferences_, elapsed_seconds.count(), &passage_report);

        pipeline_.set_window_record(nullptr);
        if (record.record)
        {
            FolderWindowRecordSink record_files(folder, run_config_); // record_<date-time>/ in the result folder
            std::string why;
            if (!record_files.write(*record.record, why))
                log_warning(log_) << "The window record could not be written: " << why;
        }

        pipeline_.set_window_terms(nullptr);
        FolderWindowTermSink term_files(folder, "", &run_config_); // window_terms.csv, window_features.csv, probe_rows.csv
        for (const WindowTermRecord &record : terms.records)
            term_files.write(record);
        if (!term_files.ok())
            log_warning(log_) << "The per-term table " << term_files.terms_file().string() << " could not be written";

        end_run({RunState::Finished, "", summary(folder, elapsed_seconds.count())});
    }
    catch (const std::exception &e)
    {
        pipeline_.set_window_terms(nullptr); // its records are gone
        pipeline_.set_window_record(nullptr);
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
    return std::chrono::duration<double>(std::chrono::system_clock::now() - start_time_).count();
}

void GuiViewModel::clear_point_store()
{
    // remove cache
    log_info(log_) << "remove cache: '" << pipeline_.state.paths.working_directory_cache << "' START";
    pipeline_.clear_point_store();
    log_info(log_) << "remove cache: '" << pipeline_.state.paths.working_directory_cache << "' FINISHED";
}
