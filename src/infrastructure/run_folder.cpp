#include "run_folder.h"

#include <algorithm>
#include <exception>
#include <regex>

namespace fs = std::filesystem;

namespace
{
    fs::path with_ending(const fs::path &folder, const char *ending)
    {
        return folder.parent_path() / (folder.filename().string() + ending);
    }
}

fs::path get_next_result_path(const std::string &recording)
{
    const std::regex pattern(R"(lio_result_(\d+)(_running|_failed)?)");
    int max_number = -1;
    for (const auto &entry : fs::directory_iterator(recording))
    {
        std::smatch match;
        const std::string name = entry.path().filename().string();
        if (entry.is_directory() && std::regex_match(name, match, pattern))
            max_number = std::max(max_number, std::stoi(match[1].str()));
    }
    return fs::path(recording) / ("lio_result_" + std::to_string(max_number + 1));
}

bool RunFolder::start(const fs::path &recording, const std::string &settings_file)
{
    recording_ = recording;
    result_begun_ = false;
    result_.clear();
    now_.clear();
    left_.clear();
    problem_.clear();
    std::error_code error;
    try
    {
        result_ = get_next_result_path(recording.string());
    }
    catch (const std::exception &) // the folder can't be listed: the run says so when it reads it
    {
        return false;
    }
    const fs::path running = with_ending(result_, "_running");
    if (!fs::create_directory(running, error))
        return false;
    now_ = running;
    return log_->open(running, recording, settings_file);
}

fs::path RunFolder::begin_result()
{
    std::error_code error;
    if (result_.empty() || fs::exists(result_, error)) // made by another program meanwhile: that one stays as it is
        result_ = get_next_result_path(recording_.string());
    fs::create_directory(result_, error);
    if (!log_->move_to(result_) && !now_.empty())
        problem_ = "The log could not be moved into " + result_.string() + ": it stays in " + now_.string();
    else if (!now_.empty() && !fs::remove(now_, error)) // empty, unless another program has the log open
        left_ = now_;
    now_ = result_;
    result_begun_ = true;
    return result_;
}

void RunFolder::delete_left()
{
    if (left_.empty())
        return;
    std::error_code error;
    for (const auto &entry : fs::directory_iterator(left_, error))
        if (entry.path().filename().string().starts_with(run_log_prefix)) // its copy is in the result
        {
            std::error_code held;
            fs::remove(entry.path(), held);
        }
    if (!fs::remove(left_, error))
        problem_ = left_.string() + " could not be deleted, another program has the log in it open. It can be deleted.";
    left_.clear();
}

void RunFolder::finished()
{
    log_->close();
    delete_left();
    now_.clear(); // a saved result is not renamed or deleted by anything later
}

fs::path RunFolder::failed()
{
    log_->close();
    delete_left();
    if (now_.empty())
        return {};
    const fs::path named = with_ending(result_, "_failed");
    std::error_code error;
    fs::rename(now_, named, error);
    if (!error)
        now_ = named;
    return now_;
}

std::error_code RunFolder::stopped()
{
    log_->discard();
    delete_left();
    std::error_code error;
    if (now_.empty())
        return error;
    if (result_begun_)
        fs::remove_all(now_, error);
    else
        fs::remove(now_, error);
    now_.clear();
    return error;
}
