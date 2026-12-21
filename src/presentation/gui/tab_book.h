#pragma once

// The window's tabs (per-term-probes 10.6d, design D38; the user's layout, 2026-12-21): a row of tabs under the
// toolbar, "+" adding a tab of the first type (Processing), a type dropdown that sets the type of the tab in front while
// it is still empty. A tab's type decides its left panel and what the view shows. This is only the order and the rules;
// what each tab holds (its camera, its run's setup, its opened result) is kept by the window per tab number. No ImGui.

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

// the tab types in the dropdown's order; the first is what "+" adds. A type is one row: one more (Download) is one more
// name here and one more panel in the window, nothing else.
std::vector<std::string> default_tab_types();

struct Tab
{
    std::uint64_t id = 0; // never changes, never reused
    std::string type;
    std::string key;   // what it holds: the recording or result folder; empty while nothing is picked
    std::string title; // the name on the tab
    bool busy = false; // a run going or queued in it: it cannot be closed
    bool marked_new = false; // opened by itself (a finished run's result) and not yet looked at
    bool empty() const { return key.empty() && !busy; }
};

class TabBook
{
public:
    // starts with one tab of the first type, in front. one_per_type: at most one tab of each type (10.6d step 2, while
    // there is one run and one opened result; later steps lift it)
    explicit TabBook(std::vector<std::string> types = default_tab_types(), bool one_per_type = false);

    const std::vector<std::string> &types() const { return types_; }
    const std::vector<Tab> &tabs() const { return tabs_; }
    const Tab &front() const;
    // the tab that was in front before the one in front now (none: nullopt)
    std::optional<std::uint64_t> before() const;
    const Tab *find(std::uint64_t id) const;
    // a tab of this type holding this key (a result's folder): it is not opened twice
    const Tab *find(const std::string &type, const std::string &key) const;

    // "+": a new tab of the first type, empty, in front; its number. With one_per_type the first type no tab has yet,
    // and nothing (nullopt) when every type has one
    std::optional<std::uint64_t> add();
    // a tab other than this one has this type, so with one_per_type it can't be had
    bool type_taken(const std::string &type, std::uint64_t except) const;
    // false if there is no such tab
    bool bring_to_front(std::uint64_t id);
    // the dropdown: the type of the tab in front, only while it is empty, the type is one of the table and (with
    // one_per_type) no other tab has it
    bool set_type(const std::string &type);
    // something picked in a tab (its folder): its type is fixed from now on, and it is named after it
    void fill(std::uint64_t id, const std::string &key, const std::string &title);
    // a run going or queued in it, or not
    void set_busy(std::uint64_t id, bool busy);
    // closes a tab that is not busy; the one in front before comes to the front if it was the one in front, else the
    // neighbour; the last one closed leaves a new tab of the first type. False if busy or not there.
    bool close(std::uint64_t id);
    // A finished run's result, from the tab that ran it (design D38): its own tab of the given type next to the run's,
    // in front only when the run's tab is in front, otherwise marked new; a tab holding it already is used instead, and
    // with one_per_type the tab of that type (filled with it). The result's tab number.
    std::uint64_t add_result_of(std::uint64_t run_tab, const std::string &type, const std::string &key, const std::string &title);

private:
    std::size_t index_of(std::uint64_t id) const; // tabs_.size() if not there
    void make_front(std::uint64_t id);

    std::uint64_t insert(const Tab &tab, std::size_t at); // a new tab with the next number at this place
    std::vector<std::string> types_;
    bool one_per_type_ = false;
    std::vector<Tab> tabs_;
    std::uint64_t front_ = 0;
    std::vector<std::uint64_t> seen_; // the tabs by when they were last in front, the latest last
    std::uint64_t next_id_ = 1;
};
