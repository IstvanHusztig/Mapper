#include "place_exporter.h"

#include "memory_budget.h"

#include <run_reporting.h>

#include <exception>

void PlaceExporter::close()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        closing_ = true;
        stop_ = true;
    }
    wait();
    std::lock_guard<std::mutex> lock(mutex_);
    for (const PlaceExport &place : asked_) // named, so the log says why the file is not there (master review of bc66114a)
        log_warning(log_) << "result view: " << place.name << " was not exported: dMapper was closed first";
    asked_.clear();
}

void PlaceExporter::wait()
{
    if (worker_.joinable())
        worker_.join();
}

void PlaceExporter::start(const PlaceExport &place)
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        asked_.push_back(place);
        if (held_)
            log_info(log_) << "result view: " << place.name << " is exported when the run is paused or has ended";
        if (held_ || progress_.running)
            return; // release starts it, or the worker takes it next
        progress_.running = true;
    }
    start_worker();
}

void PlaceExporter::hold()
{
    std::lock_guard<std::mutex> lock(mutex_);
    if (held_)
        return;
    held_ = true;
    stop_ = true;
    if (progress_.running || !asked_.empty())
        log_info(log_) << "result view: the export waits until the run is paused or has ended";
}

void PlaceExporter::release()
{
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!held_)
            return;
        held_ = false;
        if (asked_.empty() || progress_.running)
            return; // a worker still stopping takes it up again itself
        progress_.running = true;
    }
    start_worker();
}

void PlaceExporter::start_worker()
{
    wait(); // the one before has ended: it was not running
    worker_ = std::thread([this] { work(); });
}

PlaceExporter::Progress PlaceExporter::progress() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    Progress progress = progress_;
    if (held_)
        progress.held = asked_.size();
    return progress;
}

std::vector<std::filesystem::path> PlaceExporter::files() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<std::filesystem::path> files;
    if (!writing_.empty())
        files.push_back(writing_);
    for (const PlaceExport &place : asked_)
        files.push_back(place.file);
    return files;
}

void PlaceExporter::work()
{
    for (PlaceExport place; take_next(place);)
    {
        changed_();
        export_one(place);
    }
    changed_();
}

bool PlaceExporter::take_next(PlaceExport &place)
{
    std::lock_guard<std::mutex> lock(mutex_);
    writing_.clear();
    progress_ = Progress();
    if (asked_.empty() || held_ || closing_)
        return false;
    stop_ = false;
    place = std::move(asked_.front());
    asked_.pop_front();
    progress_.running = true;
    progress_.name = place.name;
    writing_ = place.file;
    return true;
}

void PlaceExporter::export_one(const PlaceExport &place)
{
    const auto count = [this](std::size_t done, std::size_t of) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            progress_.chunks_done = done;
            progress_.chunks = of;
        }
        changed_();
    };
    try
    {
        const PlaceExported done = export_place(place, section_points_for_memory(free_memory_bytes()), &stop_, count);
        const std::u8string file = place.file.u8string();
        log_info(log_) << "result view: " << place.name << " exported, " << done.points << " points: " << std::string(file.begin(), file.end());
        if (done.empty_chunks > 0)
            log_warning(log_) << "result view: " << place.name << ": " << done.empty_chunks
                              << " of the result's chunk clouds gave no points (missing files?); the exported cloud lacks them";
    }
    catch (const std::exception &e)
    {
        std::lock_guard<std::mutex> lock(mutex_);
        if (stop_) // by a run's start or the window's end, not by a fault of its own
        {
            asked_.push_front(place);
            return;
        }
        log_error(log_) << "result view: " << place.name << " cannot be exported: " << e.what();
    }
}
