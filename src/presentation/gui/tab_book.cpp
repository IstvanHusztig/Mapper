#include "tab_book.h"

#include <algorithm>
#include <filesystem>
#include <stdexcept>
#include <system_error>
#include <utility>

std::vector<std::string> default_tab_types()
{
    return {"Processing", "Results", downloader_tab_type};
}

TabBook::TabBook(std::vector<std::string> types) : types_(std::move(types))
{
    if (types_.empty())
        throw std::invalid_argument("TabBook: no tab type");
    chosen_type_ = types_.front();
    add();
}

const Tab &TabBook::front() const
{
    return tabs_[index_of(front_)];
}

std::optional<std::uint64_t> TabBook::before() const
{
    if (seen_.size() < 2)
        return std::nullopt;
    return seen_[seen_.size() - 2];
}

std::size_t TabBook::index_of(std::uint64_t id) const
{
    const auto it = std::find_if(tabs_.begin(), tabs_.end(), [&](const Tab &t) { return t.id == id; });
    return static_cast<std::size_t>(it - tabs_.begin());
}

const Tab *TabBook::find(std::uint64_t id) const
{
    const std::size_t i = index_of(id);
    return i < tabs_.size() ? &tabs_[i] : nullptr;
}

bool TabBook::has(const std::string &type) const
{
    return std::any_of(tabs_.begin(), tabs_.end(), [&](const Tab &t) { return t.type == type; });
}

const Tab *TabBook::find(const std::string &type, const std::string &key) const
{
    if (key.empty())
        return nullptr;
    const auto it = std::find_if(tabs_.begin(), tabs_.end(), [&](const Tab &t) { return t.type == type && t.key == key; });
    return it != tabs_.end() ? &*it : nullptr;
}

const Tab *TabBook::find_folder(const std::string &type, const std::string &folder) const
{
    const auto it = std::find_if(tabs_.begin(), tabs_.end(), [&](const Tab &t) {
        std::error_code none; // a folder that is gone is no other's
        return t.type == type && !t.key.empty() && (t.key == folder || std::filesystem::equivalent(t.key, folder, none));
    });
    return it != tabs_.end() ? &*it : nullptr;
}

void TabBook::make_front(std::uint64_t id)
{
    front_ = id;
    std::erase(seen_, id);
    seen_.push_back(id);
    Tab &tab = tabs_[index_of(id)];
    tab.marked_new = false;
    if (std::find(types_.begin(), types_.end(), tab.type) != types_.end()) // a merge's preview is none of them
        chosen_type_ = tab.type;
}

std::uint64_t TabBook::insert(const Tab &tab, std::size_t at)
{
    Tab t = tab;
    t.id = next_id_++;
    tabs_.insert(tabs_.begin() + static_cast<std::ptrdiff_t>(std::min(at, tabs_.size())), t);
    return t.id;
}

const Tab *TabBook::only_one() const
{
    const auto it = std::find_if(tabs_.begin(), tabs_.end(), [&](const Tab &t) { return t.type == downloader_tab_type; });
    return chosen_type_ == downloader_tab_type && it != tabs_.end() ? &*it : nullptr;
}

std::uint64_t TabBook::add()
{
    if (const Tab *there = only_one())
    {
        make_front(there->id);
        return front_;
    }
    Tab tab;
    tab.type = chosen_type_;
    tab.title = tab.type;
    const std::uint64_t id = insert(tab, tabs_.size());
    make_front(id);
    return id;
}

bool TabBook::bring_to_front(std::uint64_t id)
{
    if (!find(id))
        return false;
    make_front(id);
    return true;
}

bool TabBook::choose_type(const std::string &type)
{
    if (std::find(types_.begin(), types_.end(), type) == types_.end())
        return false;
    chosen_type_ = type;
    if (const Tab *there = only_one())
    {
        make_front(there->id);
        return true;
    }
    if (Tab &tab = tabs_[index_of(front_)]; tab.empty())
    {
        tab.type = type;
        tab.title = type;
    }
    return true;
}

namespace
{
    std::string title_of(const Tab &tab, const std::string &name)
    {
        return tab.key.empty() ? tab.type : tab.type + "-" + name;
    }
}

void TabBook::fill(std::uint64_t id, const std::string &key, const std::string &name)
{
    const std::size_t i = index_of(id);
    if (i == tabs_.size())
        return;
    tabs_[i].key = key;
    tabs_[i].title = title_of(tabs_[i], name);
}

void TabBook::set_busy(std::uint64_t id, bool busy)
{
    const std::size_t i = index_of(id);
    if (i < tabs_.size())
        tabs_[i].busy = busy;
}

bool TabBook::close(std::uint64_t id)
{
    const std::size_t i = index_of(id);
    if (i == tabs_.size() || tabs_[i].busy)
        return false;
    tabs_.erase(tabs_.begin() + static_cast<std::ptrdiff_t>(i));
    std::erase(seen_, id);
    if (tabs_.empty())
    {
        chosen_type_ = types_.front();
        add();
        return true;
    }
    if (front_ != id)
        return true;
    // the one in front before, else the neighbour that took its place (or the last)
    const std::uint64_t next = !seen_.empty() ? seen_.back() : tabs_[std::min(i, tabs_.size() - 1)].id;
    make_front(next);
    return true;
}

std::uint64_t TabBook::add_result_of(std::uint64_t run_tab, const std::string &type, const std::string &key, const std::string &name)
{
    std::uint64_t id = 0;
    if (const Tab *open = find(type, key))
        id = open->id;
    else
    {
        Tab tab;
        tab.type = type;
        tab.key = key;
        tab.title = title_of(tab, name);
        const std::size_t run = index_of(run_tab);
        id = insert(tab, run < tabs_.size() ? run + 1 : tabs_.size());
    }
    if (id != front_) // the user is looking at it already: nothing to mark
        tabs_[index_of(id)].marked_new = true;
    return id;
}

std::uint64_t TabBook::add_behind(const std::string &type, const std::string &key, const std::string &name)
{
    Tab tab;
    tab.type = type;
    tab.key = key;
    tab.title = title_of(tab, name);
    tab.marked_new = true;
    return insert(tab, tabs_.size());
}

bool TabBook::result_ready(std::uint64_t run_tab, std::uint64_t result_tab)
{
    if (front_ != run_tab || !find(result_tab))
        return false;
    make_front(result_tab);
    return true;
}
