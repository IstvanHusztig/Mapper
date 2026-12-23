#pragma once

// The Results tabs' contents (design D38): one OpenResult per tab, their loads one after the other (each is thinned to a
// share of the memory free when it starts, so two at once would share the same memory out twice), the tab in front's
// first, and none while a run computes. Main thread only, except what OpenResult does on its own.

#include "open_result.h"

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>
#include <vector>

class OpenedResults
{
public:
    OpenedResults(Logger &log, std::function<void()> changed, std::function<bool()> reading_held);

    // The tab whose result the panels and the view work on (made when it is new). 0: no Results tab is in front, an
    // empty result that is always there.
    void select(std::uint64_t tab);
    std::uint64_t selected() const { return selected_; }
    OpenResult &front() { return *results_.at(selected_); }
    const OpenResult &front() const { return *results_.at(selected_); }
    // a tab's result (made when it is new)
    OpenResult &of(std::uint64_t tab);
    // nullptr: no such tab
    const OpenResult *find(std::uint64_t tab) const;
    // its tab closed: what is being read for it is cancelled, its points go as soon as that has stopped (let_go_closed);
    // the window doesn't wait for it
    void close(std::uint64_t tab);
    // the closed tabs whose reading has stopped are let go; asked every frame, also while a run computes
    void let_go_closed();

    // how the next opens are thinned, in every tab
    void set_result_view(const ResultViewOptions &options);

    // this folder into this tab as soon as nothing else is read (open_next); a load of the tab still going is overtaken
    void ask(std::uint64_t tab, const std::string &folder);
    // the folder a tab waits to load; empty: none
    std::string waiting(std::uint64_t tab) const;
    // the folder a tab stands for: waited for, being read or shown; empty: none
    std::string folder(std::uint64_t tab) const;
    // starts the next load, the selected tab's first, unless one is being read; true if one was started. Not to be called
    // while a run computes or waits to start.
    bool open_next();
    // a run starts or goes on: loads and marked sections being read are cancelled and wait for its end or its pause;
    // reading() says when they have stopped
    void hold();
    // a load or a marked section is still being read, a cancelled one too until it has stopped
    bool reading() const;
    // no run computes any more: the marked sections are read on (the loads: open_next)
    void release();

private:
    Logger &log_;
    std::function<void()> changed_;
    std::function<bool()> reading_held_;
    ResultViewOptions view_;
    std::shared_ptr<ReadTurn> section_turn_ = std::make_shared<ReadTurn>();
    std::map<std::uint64_t, std::unique_ptr<OpenResult>> results_;
    std::vector<std::unique_ptr<OpenResult>> closed_; // tabs closed, their reading still stopping
    std::vector<std::pair<std::uint64_t, std::string>> waiting_; // tab, folder
    std::uint64_t selected_ = 0;
};
