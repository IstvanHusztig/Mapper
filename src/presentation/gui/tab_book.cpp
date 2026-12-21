#include "tab_book.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

std::vector<std::string> default_tab_types()
{
    return {"Processing", "Results"};
}

TabBook::TabBook(std::vector<std::string> types, bool one_per_type) : types_(std::move(types)), one_per_type_(one_per_type)
{
    if (types_.empty())
        throw std::invalid_argument("TabBook: no tab type");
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

const Tab *TabBook::find(const std::string &type, const std::string &key) const
{
    if (key.empty())
        return nullptr;
    const auto it = std::find_if(tabs_.begin(), tabs_.end(), [&](const Tab &t) { return t.type == type && t.key == key; });
    return it != tabs_.end() ? &*it : nullptr;
}

void TabBook::make_front(std::uint64_t id)
{
    front_ = id;
    std::erase(seen_, id);
    seen_.push_back(id);
    tabs_[index_of(id)].marked_new = false;
}

bool TabBook::type_taken(const std::string &type, std::uint64_t except) const
{
    return std::any_of(tabs_.begin(), tabs_.end(), [&](const Tab &t) { return t.id != except && t.type == type; });
}

std::uint64_t TabBook::insert(const Tab &tab, std::size_t at)
{
    Tab t = tab;
    t.id = next_id_++;
    tabs_.insert(tabs_.begin() + static_cast<std::ptrdiff_t>(std::min(at, tabs_.size())), t);
    return t.id;
}

std::optional<std::uint64_t> TabBook::add()
{
    const auto free = std::find_if(types_.begin(), types_.end(), [&](const std::string &type) { return !one_per_type_ || !type_taken(type, 0); });
    if (free == types_.end())
        return std::nullopt;
    Tab tab;
    tab.type = *free;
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

bool TabBook::set_type(const std::string &type)
{
    Tab &tab = tabs_[index_of(front_)];
    if (!tab.empty() || std::find(types_.begin(), types_.end(), type) == types_.end() || (one_per_type_ && type_taken(type, tab.id)))
        return false;
    tab.type = type;
    tab.title = type;
    return true;
}

void TabBook::fill(std::uint64_t id, const std::string &key, const std::string &title)
{
    const std::size_t i = index_of(id);
    if (i == tabs_.size())
        return;
    tabs_[i].key = key;
    tabs_[i].title = key.empty() ? tabs_[i].type : title;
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

std::uint64_t TabBook::add_result_of(std::uint64_t run_tab, const std::string &type, const std::string &key, const std::string &title)
{
    const bool watching = front_ == run_tab;
    std::uint64_t id = 0;
    const auto of_type = std::find_if(tabs_.begin(), tabs_.end(), [&](const Tab &t) { return t.type == type; });
    if (const Tab *open = find(type, key))
        id = open->id;
    else if (one_per_type_ && of_type != tabs_.end())
    {
        id = of_type->id;
        fill(id, key, title);
    }
    else
    {
        Tab tab;
        tab.type = type;
        tab.key = key;
        tab.title = title;
        const std::size_t run = index_of(run_tab);
        id = insert(tab, run < tabs_.size() ? run + 1 : tabs_.size());
    }
    if (watching)
        make_front(id);
    else if (id != front_) // the user is looking at it already: nothing to mark
        tabs_[index_of(id)].marked_new = true;
    return id;
}
