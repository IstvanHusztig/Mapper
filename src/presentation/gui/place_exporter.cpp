#include "place_exporter.h"

#include "memory_budget.h"

#include <run_reporting.h>

#include <exception>

PlaceExporter::~PlaceExporter()
{
    cancel_ = true;
    wait();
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
        if (progress_.running)
            return; // the worker takes it next
        progress_.running = true;
    }
    wait(); // it has ended: not running
    worker_ = std::thread([this] { work(); });
}

PlaceExporter::Progress PlaceExporter::progress() const
{
    std::lock_guard<std::mutex> lock(mutex_);
    return progress_;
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
    std::deque<PlaceExport> dropped; // asked for and not written: only when the window closes
    for (;;)
    {
        PlaceExport place;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (asked_.empty() || cancel_)
            {
                dropped.swap(asked_);
                progress_ = Progress();
                writing_.clear();
                break;
            }
            place = std::move(asked_.front());
            asked_.pop_front();
            progress_ = {true, place.name, 0, 0};
            writing_ = place.file;
        }
        changed_();
        export_one(place);
    }
    for (const PlaceExport &place : dropped) // named, so the log says why the file is not there (master review of bc66114a)
        log_warning(log_) << "result view: " << place.name << " was not exported: dMapper was closed first";
    changed_();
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
        const PlaceExported done = export_place(place, section_points_for_memory(free_memory_bytes()), &cancel_, count);
        const std::u8string file = place.file.u8string(); // a name the system's code page may not hold
        log_info(log_) << "result view: " << place.name << " exported, " << done.points << " points: " << std::string(file.begin(), file.end());
        if (done.empty_chunks > 0)
            log_warning(log_) << "result view: " << place.name << ": " << done.empty_chunks
                              << " of the result's chunk clouds gave no points (missing files?); the exported cloud lacks them";
    }
    catch (const std::exception &e)
    {
        log_error(log_) << "result view: " << place.name << " cannot be exported: " << e.what();
    }
}
