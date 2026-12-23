#include "run_follower.h"

#include <filesystem>
#include <utility>

RunFollower::RunFollower(GuiViewModel &view_model, RunView &view, TabBook &tabs, std::string results_type)
    : view_model_(view_model), view_(view), tabs_(tabs), results_type_(std::move(results_type))
{
}

void RunFollower::start()
{
    take_ended_run(); // one that ended since the last update: its data goes when the next run begins
    if (view_model_.start_run() && view_model_.queue_place() == 0)
        run_started();
}

void RunFollower::run_started()
{
    run_to_take_ = true;
    const std::uint64_t tab = *view_model_.run_tab();
    // the tab shows the new run from now on: a result of its run before no longer takes its preview or its place in front
    std::erase_if(run_results_, [&](const RunResult &r) { return r.run_tab == tab; });
    view_.run_started(tab, view_model_.recording_of(tab));
}

bool RunFollower::update(bool visible)
{
    take_ended_run();
    show_run_results();
    if (!view_.rebuilding() && view_model_.start_waiting_run())
        run_started();
    view_model_.continue_run();
    view_model_.open_next_result();
    const bool running = view_model_.running();
    if (running && !visible)
        return false;
    // the run's data is not read while it is loaded: the worker thread is still growing its vectors
    const bool run_loading = running && view_model_.progress().stage() == RunStage::Loading;
    return view_.update(view_model_, run_loading) || (view_model_.runs_waiting() > 0 && !running);
}

void RunFollower::take_ended_run()
{
    if (!run_to_take_ || view_model_.running())
        return;
    run_to_take_ = false;
    const std::uint64_t run = *view_model_.run_tab(); // its tab could not be closed
    const RunStatus status = view_model_.status_of(run);
    const bool saved = status.state == RunState::Finished && status.summary;
    // its result is read when the last run of the queue has ended; until then the run's tab shows its final preview
    if (status.state == RunState::Cancelled)
        return; // its tab closes
    view_.run_ended(view_model_, !saved || view_model_.runs_waiting() > 0);
    if (!saved)
        return;
    const std::string &folder = status.summary->folder;
    const std::uint64_t result = tabs_.add_result_of(run, results_type_, folder, std::filesystem::path(folder).filename().string());
    view_model_.results().ask(result, folder);
    run_results_.push_back({run, result});
}

void RunFollower::show_run_results()
{
    std::erase_if(run_results_, [this](const RunResult &r) {
        const OpenResult *opened = view_model_.results().find(r.result_tab);
        if (opened && !(view_model_.results().waiting(r.result_tab).empty() && opened->result_loading().empty()))
            return false; // still to be read
        if (opened && opened->shown_result().result)
        {
            view_.drop_preview(r.run_tab);
            tabs_.result_ready(r.run_tab, r.result_tab);
        }
        else if (view_model_.run_tab() == r.run_tab && !view_model_.running())
            view_.rebuild_preview(r.run_tab); // it can't be read, or its tab was closed: the preview stays, as the run ended
        return true;
    });
}
