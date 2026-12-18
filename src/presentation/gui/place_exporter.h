#pragma once
// Exports places to check on a thread of its own (per-term-probes 10.6h), one after the other; what became of each is
// in the log. Without ImGui, GLFW or OpenGL.

#include "place_export.h"

#include <atomic>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>

class Logger;

class PlaceExporter
{
public:
    // changed: called on the exporter's thread when its progress has changed
    PlaceExporter(Logger &log, std::function<void()> changed) : log_(log), changed_(std::move(changed)) {}
    // the one being read or written is cancelled and waited for; one being put in its place is finished
    ~PlaceExporter();
    PlaceExporter(const PlaceExporter &) = delete;
    PlaceExporter &operator=(const PlaceExporter &) = delete;

    void start(const PlaceExport &place);

    struct Progress
    {
        bool running = false;
        std::string name;
        std::size_t chunks_done = 0, chunks = 0;
    };
    Progress progress() const;
    // waits until every one asked is done (tests)
    void wait();

private:
    void work();
    void export_one(const PlaceExport &place);

    Logger &log_;
    std::function<void()> changed_;
    std::atomic<bool> cancel_{false};
    mutable std::mutex mutex_; // of what follows
    std::deque<PlaceExport> asked_;
    Progress progress_;
    std::thread worker_; // the main thread's
};
