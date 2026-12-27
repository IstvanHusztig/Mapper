#pragma once

// The window's tabs (per-term-probes 10.6d, design D38; the user's layout, 2026-12-21): a row of tabs under the
// toolbar, and a type dropdown: "+" adds a tab of the type chosen there (the user, 2026-12-22), which is also the type of
// the tab in front while that is still empty. A tab's type decides its left panel and what the view shows. This is only the order and the rules;
// what each tab holds (its camera, its run's setup, its opened result) is kept by the window per tab number. No ImGui.

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

// the tab types in the dropdown's order (Processing, Results, Downloader); the first is the window's first tab's. A type is one
// row: one more is one more name here and one more panel in the window, nothing else.
std::vector<std::string> default_tab_types();
// one dLidar at a time (change scan-downloader): of this type there is one tab; asked for again, it comes to the front
inline const std::string downloader_tab_type = "Downloader";

struct Tab
{
    std::uint64_t id = 0; // never changes, never reused
    std::string type;
    std::string key;   // what it holds: the recording or result folder; empty while nothing is picked
    std::string title; // the name on the tab: its type, and what it holds: "Processing-MyPointcloud" (the user, 2026-12-22)
    bool busy = false; // a run going in it: it closes only when that has ended (TabClosing)
    bool marked_new = false; // opened by itself (a finished run's result) and not yet looked at
    bool empty() const { return key.empty() && !busy; }
};

class TabBook
{
public:
    // starts with one tab of the first type, in front
    explicit TabBook(std::vector<std::string> types = default_tab_types());

    const std::vector<std::string> &types() const { return types_; }
    const std::vector<Tab> &tabs() const { return tabs_; }
    const Tab &front() const;
    // the tab that was in front before the one in front now (none: nullopt)
    std::optional<std::uint64_t> before() const;
    const Tab *find(std::uint64_t id) const;
    // a tab of this type is there
    bool has(const std::string &type) const;
    // a tab of this type holding this key (a result's folder): it is not opened twice
    const Tab *find(const std::string &type, const std::string &key) const;
    // the same by the folder itself, however its path is written
    const Tab *find_folder(const std::string &type, const std::string &folder) const;

    // the type the dropdown shows: the one chosen last, or that of the tab brought to the front since
    const std::string &chosen_type() const { return chosen_type_; }
    // the dropdown: what "+" adds from now on, and the type of the tab in front if that is still empty (a tab that holds
    // something keeps its type, the user, 2026-12-21). False if the type is none of the table
    bool choose_type(const std::string &type);
    // "+": a new tab of the chosen type, empty, in front; its number
    std::uint64_t add();
    // false if there is no such tab
    bool bring_to_front(std::uint64_t id);
    // something picked in a tab (its folder): its type is fixed from now on, and it is named after it
    void fill(std::uint64_t id, const std::string &key, const std::string &name);
    // a run going in it, or not
    void set_busy(std::uint64_t id, bool busy);
    // closes a tab that is not busy; the one in front before comes to the front if it was the one in front, else the
    // neighbour; the last one closed leaves a new tab of the first type. False if busy or not there.
    bool close(std::uint64_t id);
    // A finished run's result, from the tab that ran it (design D38): its own tab of the given type next to the run's,
    // marked new unless it is in front; a tab holding it already is used instead. The result's tab number.
    std::uint64_t add_result_of(std::uint64_t run_tab, const std::string &type, const std::string &key, const std::string &name);
    // a tab that holds this already, marked new; the one in front stays (a scan the Downloader has copied)
    std::uint64_t add_behind(const std::string &type, const std::string &key, const std::string &name);
    // that result can be looked at now: in front if the run's tab still is (the user was watching the run). True then
    bool result_ready(std::uint64_t run_tab, std::uint64_t result_tab);

private:
    std::size_t index_of(std::uint64_t id) const; // tabs_.size() if not there
    void make_front(std::uint64_t id);

    // the Downloader's tab, if the chosen type is that and it is there; nullptr
    const Tab *only_one() const;
    std::uint64_t insert(const Tab &tab, std::size_t at); // a new tab with the next number at this place
    std::vector<std::string> types_;
    std::string chosen_type_;
    std::vector<Tab> tabs_;
    std::uint64_t front_ = 0;
    std::vector<std::uint64_t> seen_; // the tabs by when they were last in front, the latest last
    std::uint64_t next_id_ = 1;
};
