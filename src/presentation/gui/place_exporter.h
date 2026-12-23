#pragma once
// Exports places to check on a thread of its own (per-term-probes 10.6h), one after the other; what became of each is
// in the log. While a run computes nothing is exported (10.6k): the load could change the run through the time limit of its
// windows. Without ImGui, GLFW or OpenGL.

#include "place_export.h"

#include <atomic>
#include <deque>
#include <filesystem>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

class Logger;

class PlaceExporter
{
public:
    // changed: called on the exporter's thread when its progress has changed
    PlaceExporter(Logger &log, std::function<void()> changed) : log_(log), changed_(std::move(changed)) {}
    ~PlaceExporter() { close(); }
    PlaceExporter(const PlaceExporter &) = delete;
    PlaceExporter &operator=(const PlaceExporter &) = delete;

    void start(const PlaceExport &place);
    // A run starts or goes on: the export going on is stopped and asked again, first of all; none starts until release. An
    // export whose file is complete already is finished. Doesn't wait.
    void hold();
    void release();
    // the window closes: the one being read or written is stopped and waited for; those not exported are named in the log
    void close();

    struct Progress
    {
        bool running = false;
        std::string name;
        std::size_t chunks_done = 0, chunks = 0;
        std::size_t held = 0; // exports that wait for the run to pause or end
    };
    Progress progress() const;
    // where the exports not finished yet go: the one being written and those waiting
    std::vector<std::filesystem::path> files() const;
    // waits until every one asked is done (tests)
    void wait();

private:
    void work();
    // the next one to export; false, and the worker ends: none is left, or they are held
    bool take_next(PlaceExport &place);
    void export_one(const PlaceExport &place);
    void start_worker();

    Logger &log_;
    std::function<void()> changed_;
    std::atomic<bool> stop_{false}; // the export going on; the worker takes it back when it takes the next one
    mutable std::mutex mutex_;      // of what follows
    bool held_ = false;
    bool closing_ = false;
    std::deque<PlaceExport> asked_;
    std::filesystem::path writing_; // the file of the one being exported; empty when none is
    Progress progress_;
    std::thread worker_; // the main thread's
};
