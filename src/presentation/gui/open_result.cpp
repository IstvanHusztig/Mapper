#include "open_result.h"

#include "place_notes_file.h"
#include "saved_result_folder.h"

#include <algorithm>
#include <filesystem>
#include <iomanip>
#include <utility>

namespace fs = std::filesystem;

OpenResult::OpenResult(Logger &log, std::function<void()> changed, std::function<bool()> reading_held, std::shared_ptr<ReadTurn> section_turn)
    : log_(log), changed_(std::move(changed)), reading_held_(std::move(reading_held)), section_turn_(std::move(section_turn))
{
}

OpenResult::~OpenResult()
{
    // the result being read is cancelled and waited for: it reports to members
    cancel_loading();
    if (result_worker_.joinable())
        result_worker_.join();
    // so is a marked section being read
    sections_stop_.store(true);
    {
        std::lock_guard<std::mutex> lock(section_mutex_);
        sections_.belong_to(0);
    }
    if (section_worker_.joinable())
        section_worker_.join();
}

std::uint64_t OpenResult::open_result(const std::string &folder)
{
    if (reading_held_())
        return 0;
    std::error_code ec;
    if (!fs::is_directory(folder, ec))
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        result_error_ = "not a folder: " + folder;
        return 0;
    }
    cancel_loading();
    if (result_worker_.joinable())
        result_worker_.join(); // at its end already where result_being_read() was asked first
    auto cancel = std::make_shared<std::atomic<bool>>(false);
    std::uint64_t number = 0;
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        number = ++result_opened_;
        result_cancel_ = cancel;
        result_loading_ = folder;
        result_error_.clear();
        loading_ = std::make_shared<SavedResultProgress>();
        loading_->changed = changed_;
        loading_since_ = std::chrono::steady_clock::now();
    }
    log_info(log_) << "Opening the result '" << folder << "'";
    changed_();
    const OverviewDensity density = overview_density_of(result_view_);
    const SavedResultOptions options{density.finest_m, density.coarsest_m, 0}; // most points: from the free memory
    std::shared_ptr<SavedResultProgress> progress;
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        progress = loading_;
    }
    result_worker_busy_ = true;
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
        const bool wanted = take_result(result, error, number, folder);
        result_worker_busy_ = false;
        if (wanted && !result)
            log_error(log_) << "The result '" << folder << "' cannot be shown: " << error;
        changed_(); // also when dropped: a run resumed may be waiting for it
    });
    return number;
}

bool OpenResult::take_result(const std::shared_ptr<const SavedResult> &result, const std::string &error, std::uint64_t number, const std::string &folder)
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    if (number != result_opened_)
        return false;
    result_loading_.clear();
    if (!result)
    {
        result_error_ = error;
        result_failed_ = number;
        return true;
    }
    shown_ = ShownResult{result, number};
    shown_folder_ = folder;
    // the marked sections are the shown result's: those of the one before go (master review of eee39258: not when an
    // open is merely asked, which may fail)
    std::lock_guard<std::mutex> sections(section_mutex_);
    sections_belong_to(number, folder);
    place_notes_stamp_ = result->place_notes_stamp;
    // a list that can't be read: save_place_notes says why (place_notes_note), and no save is tried again
    place_notes_lasting_ = !result->place_notes_note.empty();
    return true;
}

bool OpenResult::reading() const
{
    if (result_worker_busy_.load())
        return true;
    std::lock_guard<std::mutex> lock(section_mutex_);
    return section_worker_busy_;
}

std::uint64_t OpenResult::load_section(double from_s, double to_s, std::uint64_t result_number, const std::optional<Eigen::Vector3f> &spot)
{
    if (reading_held_() || sections_stop_.load() || !result_view_.marked_full_density)
        return 0;
    {
        // the result the places belong to, not a newer one already read (master review of 606386d4)
        std::lock_guard<std::mutex> lock(result_mutex_);
        if (!shown_.result || shown_.number != result_number)
            return 0;
    }
    std::uint64_t id = 0;
    {
        std::lock_guard<std::mutex> lock(section_mutex_);
        id = sections_.ask(result_number, from_s, to_s, spot);
        if (id == 0)
            return 0;
        log_debug(log_) << std::fixed << std::setprecision(3) << "result view: section " << id << " asked, " << std::min(from_s, to_s) << " to "
                        << std::max(from_s, to_s) << " s" << (spot ? ", a spot's pass" : "");
        if (!section_worker_needed())
            return id;
    }
    start_section_worker();
    return id;
}

void OpenResult::set_result_view(const ResultViewOptions &options)
{
    result_view_ = options;
    std::lock_guard<std::mutex> lock(section_mutex_);
    sections_.set_spot_radius(options.spot_detail_m);
}

bool OpenResult::section_worker_needed()
{
    if (section_worker_busy_ || !sections_.has_requests())
        return false;
    section_worker_busy_ = true;
    return true;
}

void OpenResult::start_section_worker()
{
    if (section_worker_.joinable())
        section_worker_.join(); // it has ended: busy was false
    section_worker_ = std::thread([this] { section_worker_loop(); });
}

void OpenResult::hold_sections()
{
    sections_stop_.store(true);
}

void OpenResult::release_sections()
{
    if (!sections_stop_.load())
        return;
    {
        std::lock_guard<std::mutex> lock(section_mutex_);
        if (section_worker_busy_)
            return; // still stopping: it reports when it has, and this is asked again
        sections_stop_.store(false);
        if (!section_worker_needed())
            return;
    }
    start_section_worker();
}

void OpenResult::sections_belong_to(std::uint64_t result, const std::string &folder)
{
    if (sections_.result() != result)
        section_changes_ = SectionChanges();
    sections_.belong_to(result);
    sections_folder_ = folder;
    section_state_.clear();
}

FullDensityState OpenResult::full_density_state() const
{
    std::lock_guard<std::mutex> lock(section_mutex_);
    FullDensityState s = sections_.state();
    if (sections_.reading())
    {
        s.chunks_done = reading_chunks_done_;
        s.chunks = reading_chunks_;
    }
    return s;
}

void OpenResult::show_section(std::uint64_t section, bool shown)
{
    std::lock_guard<std::mutex> lock(section_mutex_);
    sections_.set_shown(section, shown);
}

SectionStatus OpenResult::section_status(std::uint64_t section) const
{
    std::lock_guard<std::mutex> lock(section_mutex_);
    return sections_.status(section);
}

void OpenResult::drop_section(std::uint64_t section)
{
    if (section == 0)
        return;
    log_debug(log_) << "result view: section " << section << " dropped (its mark deleted or changed)";
    std::lock_guard<std::mutex> lock(section_mutex_);
    std::erase_if(section_changes_.added, [&](const auto &s) { return s->id == section; }); // not yet taken by the view
    if (sections_.drop(section))
    {
        section_changes_.dropped.push_back(section);
        note_sections();
    }
}

void OpenResult::note_sections()
{
    section_state_ = "full density: " + std::to_string(sections_.state().loaded_points) + " points in the marked sections";
}

// every point of it, chunk by chunk, laid in cubes for the view; stopped once it has more than the memory holds
std::string OpenResult::read_section(const std::string &folder, const SectionRead &read, LoadedSection &section, std::size_t &chunks_read)
{
    const auto count = [&](std::size_t done, std::size_t of) {
        {
            std::lock_guard<std::mutex> lock(section_mutex_);
            reading_chunks_done_ = done;
            reading_chunks_ = of;
        }
        changed_(); // the places list's bar
    };
    try
    {
        const FullDensityReader reader{std::filesystem::path(folder)};
        const std::vector<std::size_t> chunks = chunks_covering(reader.times(), read.from_s, read.to_s);
        count(0, chunks.size());
        for (const std::size_t c : chunks)
        {
            const std::vector<SavedPoint> chunk = reader.read(c, &sections_stop_);
            if (chunk.empty())
                section.no_cloud.push_back({std::max(read.from_s, reader.times()[c].first_s), std::min(read.to_s, reader.times()[c].last_s)});
            const std::vector<SavedPoint> inside = section_points(chunk, read.from_s, read.to_s, read.ball);
            section.points.insert(section.points.end(), inside.begin(), inside.end());
            count(++chunks_read, chunks.size());
            if (section.points.size() > read.most_points)
                return {};
        }
        section.cubes = lay_in_cubes(section.points, section_finest_m);
    }
    catch (const std::exception &e)
    {
        return e.what();
    }
    return {};
}

namespace
{
    const char *filed_words(SectionFiled filed)
    {
        switch (filed)
        {
        case SectionFiled::Loaded: return "loaded";
        case SectionFiled::NoMemory: return "not loaded, more points than the free memory holds: unload or delete another section, then try again in its box";
        case SectionFiled::GivenUp: return "not loaded, its mark deleted while it was read";
        case SectionFiled::OtherResult: return "not loaded, another result is shown now";
        case SectionFiled::Failed: return "cannot be read";
        }
        return "";
    }
}

void OpenResult::section_worker_loop()
{
    while (read_next_section())
    {
    }
    if (sections_stop_.load())
        changed_(); // release_sections may be waiting for it
}

bool OpenResult::read_next_section()
{
    // before the memory is measured; not got: stopped, and it ends below
    const ReadTurn::Hold turn(*section_turn_, sections_stop_);
    SectionRead read;
    std::string folder;
    {
        std::lock_guard<std::mutex> lock(section_mutex_);
        const std::optional<SectionRead> next = sections_stop_.load() ? std::nullopt : sections_.next(section_memory_());
        if (!next)
        {
            section_worker_busy_ = false;
            return false;
        }
        read = *next;
        folder = sections_folder_;
        reading_chunks_done_ = reading_chunks_ = 0; // not the last section's bar
        section_state_ = "full density: loading a marked section";
    }
    if (section_read_hook_)
        section_read_hook_(read.id);
    auto section = std::make_shared<LoadedSection>();
    section->id = read.id;
    section->from_s = read.from_s;
    section->to_s = read.to_s;
    section->ball = read.ball;
    std::size_t chunks_read = 0;
    const std::string error = read_section(folder, read, *section, chunks_read);
    SectionFiled filed = SectionFiled::Failed;
    FullDensityState after; // read under the lock, logged after it
    {
        std::lock_guard<std::mutex> lock(section_mutex_);
        if (sections_stop_.load() && !error.empty())
        {
            sections_.put_back(read); // stopped by a run's start: read when no run goes any more
            note_sections();
            return true;
        }
        filed = sections_.file(read, section->points.size(), error);
        if (filed == SectionFiled::Loaded)
            section_changes_.added.push_back(section);
        if (filed == SectionFiled::Failed)
            section_state_ = "full density: a marked section cannot be read: " + error;
        else if (filed != SectionFiled::OtherResult)
            note_sections();
        after = sections_.state();
    }
    if (filed == SectionFiled::Failed)
        log_error(log_) << "result view: section " << read.id << " cannot be read: " << error;
    else if (filed == SectionFiled::GivenUp || filed == SectionFiled::OtherResult)
        log_debug(log_) << "result view: section " << read.id << " " << filed_words(filed);
    else if (filed == SectionFiled::NoMemory)
        log_warning(log_) << "result view: section " << read.id << " (over " << read.most_points << " points) " << filed_words(filed);
    else
        log_info(log_) << std::fixed << std::setprecision(3) << "result view: section " << read.id << " (" << read.from_s << " to " << read.to_s
                       << " s" << (read.ball ? ", a spot's pass within " + std::to_string(read.ball->radius_m) + " m" : "") << "), "
                       << section->points.size() << " points from " << chunks_read << " chunk clouds: " << filed_words(filed) << "; "
                       << after.loaded_points << " points loaded in all";
    changed_();
    return true;
}

OpenResult::SectionChanges OpenResult::take_sections(std::uint64_t result_number)
{
    std::lock_guard<std::mutex> lock(section_mutex_);
    SectionChanges out;
    if (result_number == sections_.result())
        std::swap(out, section_changes_);
    return out;
}

std::string OpenResult::section_state() const
{
    std::lock_guard<std::mutex> lock(section_mutex_);
    return section_state_;
}

void OpenResult::wait_for_sections()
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

void OpenResult::cancel_loading()
{
    // the open being read is cancelled; the marked sections stay with the result still shown (master review of
    // eee39258: a refused start or a failed open cleared them, and their places kept numbers never asked again). They
    // go when another result is shown (sections_belong_to).
    std::lock_guard<std::mutex> lock(result_mutex_);
    if (result_cancel_)
        result_cancel_->store(true);
    result_cancel_.reset();
    ++result_opened_;
    result_loading_.clear();
}

bool OpenResult::section_wanted(std::uint64_t section) const
{
    std::lock_guard<std::mutex> lock(section_mutex_);
    return sections_.wanted(section);
}

OpenResult::ShownResult OpenResult::shown_result() const
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    return shown_;
}

std::string OpenResult::shown_result_folder() const
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    return shown_.result ? shown_folder_ : std::string();
}

std::string OpenResult::save_place_notes(const PlaceNotes &notes, std::uint64_t result_number)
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
        log_warning(log_) << "result view: the places to check were not saved: " << error;
    last_save_error_ = error;
    return error;
}

void OpenResult::save_places_report(const std::string &text, bool marks, std::uint64_t result_number)
{
    std::filesystem::path folder;
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        if (!shown_.result || shown_.number != result_number)
            return;
        folder = shown_folder_;
    }
    const std::string error = write_places_report(folder, text, !marks);
    if (!error.empty() && error != last_report_error_) // once per reason, as the list's
        log_warning(log_) << "result view: the report of the places was not written: " << error;
    last_report_error_ = error;
}

std::string OpenResult::saved_places_report(std::uint64_t result_number) const
{
    std::filesystem::path folder;
    {
        std::lock_guard<std::mutex> lock(result_mutex_);
        if (!shown_.result || shown_.number != result_number)
            return {};
        folder = shown_folder_;
    }
    return read_places_report(folder);
}

bool OpenResult::place_notes_refused() const
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    return place_notes_lasting_;
}

std::string OpenResult::result_loading() const
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    return result_loading_;
}

OpenResult::LoadingProgress OpenResult::loading_progress() const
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

std::string OpenResult::result_error() const
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    return result_error_;
}

std::uint64_t OpenResult::result_failed() const
{
    std::lock_guard<std::mutex> lock(result_mutex_);
    return result_failed_;
}

void OpenResult::wait_for_result()
{
    if (result_worker_.joinable())
        result_worker_.join();
}
