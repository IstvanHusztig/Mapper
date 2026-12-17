#pragma once

// The messages of the current run for the GUI's log panel (presentation layer), without ImGui, GLFW or OpenGL.

#include "run_reporting.h"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

struct LogEntry
{
    std::uint64_t sequence = 0; // counts on over the buffer's life
    LogLevel level = LogLevel::Info;
    std::chrono::system_clock::time_point time;
    std::string text;
};

// The last messages, from any thread.
class LogBuffer : public Logger
{
public:
    explicit LogBuffer(std::size_t capacity = 10000) : capacity_(capacity) {}

    void write(LogLevel level, std::string_view message) override;
    // forgets every message, and the count of the dropped ones
    void clear();

    struct News
    {
        std::vector<LogEntry> entries; // from the sequence number asked for on
        std::uint64_t first = 0;       // the oldest message kept: what a reader has from before it is gone
        std::uint64_t next = 0;        // to ask for the next time
        std::uint64_t dropped = 0;     // since the last clear
    };
    News read(std::uint64_t from) const;

private:
    const std::size_t capacity_;
    mutable std::mutex mutex_;
    std::deque<LogEntry> entries_;
    std::uint64_t next_ = 0;
    std::uint64_t dropped_ = 0;
};

// Every message also in a file (the user, 2026-12-17: the window's log must be readable after it is closed): one line
// each as one_line gives it, flushed at once, from any thread. The file of the session before is kept beside it as
// "<name>.previous<ext>". What comes before the first open is kept (up to 1000 lines) and written at it; open again
// moves to another file.
class LogFile : public Logger
{
public:
    // false, and nothing written, when the file can't be made
    bool open(const std::filesystem::path &file);
    void write(LogLevel level, std::string_view message) override;

private:
    std::mutex mutex_;
    std::ofstream out_;
    std::vector<std::string> before_open_;
    bool opened_ = false;
};

enum class LogFilter
{
    All,
    Information,
    Warnings,
    Errors
};
bool passes(LogFilter filter, LogLevel level);

// 14:03:27, local time
std::string time_of_day(std::chrono::system_clock::time_point time);
// "" for information, else the level's name
const char *level_name(LogLevel level);
// the message as one line, as it is copied
std::string one_line(const LogEntry &entry);
