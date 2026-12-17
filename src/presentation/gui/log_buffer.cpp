#include "log_buffer.h"

#include <algorithm>
#include <ctime>

void LogBuffer::write(LogLevel level, std::string_view message)
{
    const std::lock_guard<std::mutex> lock(mutex_);
    entries_.push_back({next_++, level, std::chrono::system_clock::now(), std::string(message)});
    if (entries_.size() > capacity_)
    {
        entries_.pop_front();
        dropped_++;
    }
}

void LogBuffer::clear()
{
    const std::lock_guard<std::mutex> lock(mutex_);
    entries_.clear();
    dropped_ = 0;
}

LogBuffer::News LogBuffer::read(std::uint64_t from) const
{
    const std::lock_guard<std::mutex> lock(mutex_);
    News news;
    news.first = next_ - entries_.size();
    news.next = next_;
    news.dropped = dropped_;
    const std::uint64_t start = std::clamp(from, news.first, next_);
    news.entries.assign(entries_.begin() + static_cast<std::ptrdiff_t>(start - news.first), entries_.end());
    return news;
}

bool passes(LogFilter filter, LogLevel level)
{
    switch (filter)
    {
    case LogFilter::All: return true;
    case LogFilter::Information: return level == LogLevel::Info || level == LogLevel::Debug;
    case LogFilter::Warnings: return level == LogLevel::Warning;
    case LogFilter::Errors: return level == LogLevel::Error;
    }
    return true;
}

std::string time_of_day(std::chrono::system_clock::time_point time)
{
    const std::time_t seconds = std::chrono::system_clock::to_time_t(time);
    std::tm local{};
#ifdef _WIN32
    localtime_s(&local, &seconds);
#else
    localtime_r(&seconds, &local);
#endif
    char text[16];
    std::strftime(text, sizeof(text), "%H:%M:%S", &local);
    return text;
}

const char *level_name(LogLevel level)
{
    switch (level)
    {
    case LogLevel::Debug: return "DEBUG";
    case LogLevel::Info: return "";
    case LogLevel::Warning: return "WARNING";
    case LogLevel::Error: return "ERROR";
    }
    return "";
}

std::string one_line(const LogEntry &entry)
{
    std::string line = time_of_day(entry.time) + " ";
    if (*level_name(entry.level))
        line += std::string(level_name(entry.level)) + " ";
    for (const char c : entry.text)
        if (c != '\r')
            line += c == '\n' ? ' ' : c;
    return line;
}

bool LogFile::open(const std::filesystem::path &file)
{
    std::error_code error;
    std::filesystem::create_directories(file.parent_path(), error);
    if (std::filesystem::exists(file, error))
    {
        std::filesystem::path previous = file;
        previous.replace_extension(".previous" + file.extension().string());
        std::filesystem::rename(file, previous, error);
    }
    const std::lock_guard<std::mutex> lock(mutex_);
    if (out_.is_open())
        out_.close();
    out_.open(file, std::ios::binary | std::ios::trunc);
    if (!out_.is_open())
        return false;
    if (!opened_)
        for (const std::string &line : before_open_)
            out_ << line << '\n';
    before_open_.clear();
    opened_ = true;
    out_.flush();
    return true;
}

void LogFile::write(LogLevel level, std::string_view message)
{
    LogEntry entry;
    entry.level = level;
    entry.time = std::chrono::system_clock::now();
    entry.text = message;
    const std::string line = one_line(entry);
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!out_.is_open())
    {
        if (!opened_ && before_open_.size() < 1000)
            before_open_.push_back(line);
        return;
    }
    out_ << line << '\n';
    out_.flush();
}
