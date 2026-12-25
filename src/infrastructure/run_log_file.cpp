#include "run_log_file.h"

#include "build_info.h"

#include <dmapper_version.h>

#include <algorithm>
#include <cstdlib>
#include <ctime>
#include <system_error>

namespace fs = std::filesystem;

namespace
{
    std::string formatted(std::chrono::system_clock::time_point time, const char *format)
    {
        const std::time_t seconds = std::chrono::system_clock::to_time_t(time);
        std::tm local{};
#ifdef _WIN32
        localtime_s(&local, &seconds);
#else
        localtime_r(&seconds, &local);
#endif
        char text[32];
        std::strftime(text, sizeof(text), format, &local);
        return text;
    }

    // the letters a path may be written with in either case on Windows
    std::string lower(std::string text)
    {
        for (char &c : text)
            if (c >= 'A' && c <= 'Z')
                c = static_cast<char>(c - 'A' + 'a');
        return text;
    }

    // the separator of a path at `at`: /, \ or, in a quoted path (what << gives for one), \\; 0: none
    std::size_t separator_at(const std::string &text, std::size_t at)
    {
        if (at >= text.size() || (text[at] != '/' && text[at] != '\\'))
            return 0;
        return text[at] == '\\' && at + 1 < text.size() && text[at + 1] == '\\' ? 2 : 1;
    }

    std::size_t separator_ending(const std::string &text, std::size_t end)
    {
        return end >= 2 && text[end - 1] == '\\' && text[end - 2] == '\\' ? 2 : 1;
    }

    // how long the folder ("/" after each part) is where it is written at `at`, its separators in any form; 0: not there
    std::size_t length_of(const std::string &folder, const std::string &text, std::size_t at)
    {
        const std::size_t start = at;
        for (const char c : folder)
        {
            const std::size_t length = c == '/' ? separator_at(text, at) : at < text.size() && text[at] == c ? 1 : 0;
            if (length == 0)
                return 0;
            at += length;
        }
        return at - start;
    }

    std::string with_all(std::string text, const std::string &what, const std::string &instead)
    {
        for (std::size_t at = text.find(what); at != std::string::npos; at = text.find(what, at + instead.size()))
            text.replace(at, what.size(), instead);
        return text;
    }
}

std::string time_of_day(std::chrono::system_clock::time_point time)
{
    return formatted(time, "%H:%M:%S");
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

PathShortener::PathShortener(const std::vector<fs::path> &named)
{
    std::error_code error;
    for (const fs::path &path : named)
    {
        fs::path whole = path.empty() ? fs::path() : fs::absolute(path, error).lexically_normal();
        if (!whole.has_filename()) // written with a separator at its end
            whole = whole.parent_path();
        if (whole.has_filename())
            cut(whole.parent_path(), "");
    }
    for (const char *name : {"USERPROFILE", "HOME"})
        if (const char *home = std::getenv(name); home && *home)
            cut(fs::path(home), "~");
    // the longest first: a folder inside another one named is cut whole
    std::stable_sort(cuts_.begin(), cuts_.end(), [](const auto &a, const auto &b) { return a.first.size() > b.first.size(); });
}

void PathShortener::cut(const fs::path &folder, const std::string &instead)
{
    std::string generic = lower(folder.generic_string());
    while (!generic.empty() && generic.back() == '/')
        generic.pop_back();
    if (generic.empty())
        return;
    cuts_.emplace_back(generic + "/", instead);
}

std::string PathShortener::shortened(std::string text) const
{
    for (const auto &[folder, instead] : cuts_)
    {
        std::string in_lower = lower(text);
        for (std::size_t at = 0; at < in_lower.size();)
        {
            std::size_t length = length_of(folder, in_lower, at);
            if (length == 0)
            {
                at++;
                continue;
            }
            if (!instead.empty()) // it stands before the last separator
                length -= separator_ending(in_lower, at + length);
            text.replace(at, length, instead);
            in_lower.replace(at, length, instead);
            at += instead.size();
        }
    }
    return text;
}

bool RunLogFile::open(const fs::path &folder, const fs::path &recording, const fs::path &settings_file)
{
    const auto now = std::chrono::system_clock::now();
    {
        const std::lock_guard<std::mutex> lock(mutex_);
        out_.close();
        out_.clear();
        std::error_code error;
        fs::create_directories(folder, error);
        file_ = folder / (run_log_prefix + dmapper_version() + "_" + formatted(now, "%Y-%m-%d_%H-%M-%S") + ".txt");
        paths_ = PathShortener({folder, recording, settings_file});
        out_.open(file_, std::ios::binary | std::ios::trunc);
        if (!out_.is_open())
        {
            file_.clear();
            return false;
        }
    }
    const std::string changes = std::string(DMAPPER_GIT_UNCOMMITTED_CHANGES) == "true" ? "+changes" : "";
    write(LogLevel::Info, "dMapper " + dmapper_version() + " (" + DMAPPER_GIT_COMMIT + changes + "), run started " + formatted(now, "%Y-%m-%d %H:%M:%S"));
    write(LogLevel::Info, "recording folder: " + recording.string());
    write(LogLevel::Info, "settings: " + (settings_file.empty() ? std::string("built-in") : settings_file.string()));
    return true;
}

void RunLogFile::write(LogLevel level, std::string_view message)
{
    std::string head = time_of_day(std::chrono::system_clock::now()) + " ";
    if (*level_name(level))
        head += std::string(level_name(level)) + " ";
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!out_.is_open())
        return;
    std::string text = paths_.shortened(std::string(message));
    std::erase(text, '\r');
    out_ << head << with_all(std::move(text), "\n", "\n" + head) << '\n';
    out_.flush();
}

bool RunLogFile::move_to(const fs::path &folder)
{
    const std::lock_guard<std::mutex> lock(mutex_);
    if (file_.empty())
        return false;
    out_.close();
    out_.clear();
    std::error_code error;
    fs::create_directories(folder, error);
    const fs::path there = folder / file_.filename();
    fs::rename(file_, there, error);
    if (error) // another program has it open
        fs::copy_file(file_, there, error);
    if (!error)
        file_ = there;
    out_.open(file_, std::ios::binary | std::ios::app);
    return !error && out_.is_open();
}

void RunLogFile::close()
{
    const std::lock_guard<std::mutex> lock(mutex_);
    out_.close();
    file_.clear();
}

void RunLogFile::discard()
{
    const std::lock_guard<std::mutex> lock(mutex_);
    out_.close();
    std::error_code error;
    if (!file_.empty())
        fs::remove(file_, error);
    file_.clear();
}
