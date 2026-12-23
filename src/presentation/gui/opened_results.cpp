#include "opened_results.h"

#include <algorithm>

OpenedResults::OpenedResults(Logger &log, std::function<void()> changed, std::function<bool()> reading_held)
    : log_(log), changed_(std::move(changed)), reading_held_(std::move(reading_held))
{
    select(0);
}

OpenResult &OpenedResults::of(std::uint64_t tab)
{
    std::unique_ptr<OpenResult> &result = results_[tab];
    if (!result)
    {
        result = std::make_unique<OpenResult>(log_, changed_, reading_held_, section_turn_);
        result->set_result_view(view_);
    }
    return *result;
}

const OpenResult *OpenedResults::find(std::uint64_t tab) const
{
    const auto it = results_.find(tab);
    return it == results_.end() ? nullptr : it->second.get();
}

void OpenedResults::select(std::uint64_t tab)
{
    of(tab);
    selected_ = tab;
}

void OpenedResults::close(std::uint64_t tab)
{
    if (tab == 0)
        return;
    std::erase_if(waiting_, [&](const auto &w) { return w.first == tab; });
    if (selected_ == tab)
        select(0);
    const auto it = results_.find(tab);
    if (it == results_.end())
        return;
    it->second->cancel_loading();
    it->second->hold_sections();
    closed_.push_back(std::move(it->second));
    results_.erase(it);
    let_go_closed();
}

void OpenedResults::let_go_closed()
{
    std::erase_if(closed_, [](const auto &r) { return !r->reading(); });
}

void OpenedResults::set_result_view(const ResultViewOptions &options)
{
    view_ = options;
    for (const auto &[tab, result] : results_)
        result->set_result_view(options);
}

void OpenedResults::ask(std::uint64_t tab, const std::string &folder)
{
    of(tab).cancel_loading();
    std::erase_if(waiting_, [&](const auto &w) { return w.first == tab; });
    waiting_.emplace_back(tab, folder);
}

std::string OpenedResults::waiting(std::uint64_t tab) const
{
    const auto it = std::find_if(waiting_.begin(), waiting_.end(), [&](const auto &w) { return w.first == tab; });
    return it == waiting_.end() ? std::string() : it->second;
}

std::string OpenedResults::folder(std::uint64_t tab) const
{
    if (const std::string asked = waiting(tab); !asked.empty())
        return asked;
    const OpenResult *result = find(tab);
    if (!result)
        return {};
    const std::string loading = result->result_loading();
    return loading.empty() ? result->shown_result_folder() : loading;
}

bool OpenedResults::open_next()
{
    let_go_closed();
    // one at a time; a cancelled one has to stop first, and the window doesn't wait for it (the user, 2026-12-23: it froze)
    if (waiting_.empty() || !closed_.empty() ||
        std::any_of(results_.begin(), results_.end(), [](const auto &r) { return !r.second->result_loading().empty() || r.second->result_being_read(); }))
        return false;
    auto next = std::find_if(waiting_.begin(), waiting_.end(), [&](const auto &w) { return w.first == selected_; });
    if (next == waiting_.end())
        next = waiting_.begin();
    const auto [tab, folder] = *next;
    waiting_.erase(next);
    return of(tab).open_result(folder) != 0;
}

void OpenedResults::hold()
{
    for (const auto &[tab, result] : results_)
    {
        result->hold_sections();
        if (const std::string loading = result->result_loading(); !loading.empty())
        {
            result->cancel_loading();
            if (waiting(tab).empty())
                waiting_.emplace_back(tab, loading);
        }
    }
}

bool OpenedResults::reading() const
{
    return std::any_of(results_.begin(), results_.end(), [](const auto &r) { return r.second->reading(); }) ||
           std::any_of(closed_.begin(), closed_.end(), [](const auto &r) { return r->reading(); });
}

void OpenedResults::release()
{
    for (const auto &[tab, result] : results_)
        result->release_sections();
}
