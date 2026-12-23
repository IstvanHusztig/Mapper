#pragma once

// What follows a run (design D38): one that ended gives its result a tab, the next one waiting starts, and the results
// asked for are read once no run computes. Without ImGui, GLFW or OpenGL; the window calls it, also while it is minimized.
// Tests: tests/gui_run_queue_test.cpp.

#include "gui_view_model.h"
#include "run_view.h"
#include "tab_book.h"

#include <cstdint>
#include <string>
#include <vector>

class RunFollower
{
public:
    // results_type: the type of the tabs the results go into
    RunFollower(GuiViewModel &view_model, RunView &view, TabBook &tabs, std::string results_type);

    // Start pressed in the selected Processing tab: its run begins, or waits in the queue
    void start();
    // Once a frame. It can bring another tab to the front (a watched run's result). True if there is more to do soon.
    // visible: false while the window is minimized: a run's preview then waits, nobody looks at it.
    bool update(bool visible = true);
    // a run goes, or has ended and was not taken yet: its tab cannot be closed
    bool run_to_take() const { return run_to_take_; }

private:
    void run_started();
    // the run that just ended: its final trajectory in its tab, its result asked for in a tab of its own
    void take_ended_run();
    // the finished runs' results that are read now: in front if their run's tab still is
    void show_run_results();

    GuiViewModel &view_model_;
    RunView &view_;
    TabBook &tabs_;
    std::string results_type_;
    bool run_to_take_ = false;
    // a finished run's result still to be read: the run's tab gives up its preview once it is shown
    struct RunResult
    {
        std::uint64_t run_tab = 0, result_tab = 0;
    };
    std::vector<RunResult> run_results_;
};
