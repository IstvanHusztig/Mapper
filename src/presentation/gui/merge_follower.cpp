#include "merge_follower.h"

#include <algorithm>
#include <utility>

MergeFollower::MergeFollower(GuiViewModel &view_model, RunView &view, TabBook &tabs, std::string results_type)
    : view_model_(view_model), view_(view), tabs_(tabs), results_type_(std::move(results_type))
{
}

std::vector<MergeCloud> MergeFollower::clouds()
{
    std::vector<MergeCloud> clouds;
    for (const Tab &tab : tabs_.tabs())
    {
        const OpenResult *const opened = tab.type == results_type_ ? view_model_.results().find(tab.id) : nullptr;
        if (!opened || !view_.has_result(tab.id))
            continue;
        const std::string folder = opened->shown_result_folder();
        const Session &session = view_.result_session(tab.id);
        if (folder.empty() || session.result_number != opened->shown_result().number)
            continue; // still read, or not in the view yet
        MergeCloud cloud{tab.id, tab.title, folder, {}};
        for (const ScenePlace &place : session.places)
            if (place.merging && place.spot)
                cloud.spots.push_back({place.id, place.title, place.spot->cast<double>()});
        clouds.push_back(std::move(cloud));
    }
    return clouds;
}

void MergeFollower::start(const MergeAsk &ask, const std::array<std::uint64_t, 2> &tabs)
{
    discard();
    of_ = tabs;
    for (std::size_t k = 0; k < tabs.size(); k++)
        names_[k] = tabs_.find(tabs[k]) ? tabs_.find(tabs[k])->title : std::string();
    view_model_.merger().fit(ask);
}

void MergeFollower::discard()
{
    view_model_.merger().forget();
    if (const std::uint64_t tab = std::exchange(preview_, 0))
        tabs_.close(tab);
}

void MergeFollower::tab_closed(std::uint64_t tab)
{
    if (tab != preview_ || tab == 0)
        return;
    preview_ = 0;
    view_model_.merger().forget();
}

bool MergeFollower::shown_results_there(const MergeAsk &ask) const
{
    const auto shows = [this](std::uint64_t tab, const std::filesystem::path &folder) {
        const OpenResult *const opened = view_model_.results().find(tab);
        return opened && opened->shown_result_folder() == folder.string();
    };
    return shows(of_[0], ask.first) && shows(of_[1], ask.second);
}

std::size_t MergeFollower::results_open() const
{
    return static_cast<std::size_t>(std::count_if(tabs_.tabs().begin(), tabs_.tabs().end(), [this](const Tab &tab) {
        const OpenResult *const opened = tab.type == results_type_ ? view_model_.results().find(tab.id) : nullptr;
        return opened && !opened->shown_result_folder().empty();
    }));
}

bool MergeFollower::update()
{
    const MergeState state = view_model_.merger().state();
    if (state.step == MergeState::Step::Saved)
    {
        open_merged(state.folder.string());
        return false;
    }
    if (state.step != MergeState::Step::Fitted)
        return false; // a save going on needs the folders only
    if (!shown_results_there(state.ask))
    {
        log_info(view_model_.log()) << "merge: given up, one of the two results is no longer open";
        discard();
        return false;
    }
    if (preview_ != 0)
        return false;
    preview_ = tabs_.add_result_of(of_[1], preview_type, "preview of a merge", "preview");
    return tabs_.bring_to_front(preview_);
}

void MergeFollower::open_merged(const std::string &folder)
{
    const bool in_front = tabs_.front().id == preview_;
    const std::uint64_t result = tabs_.add_result_of(preview_, results_type_, folder, std::filesystem::path(folder).filename().string());
    view_model_.results().ask(result, folder);
    discard();
    if (in_front)
        tabs_.bring_to_front(result);
}

void MergeFollower::show()
{
    const MergeState state = view_model_.merger().state();
    const std::array<std::uint64_t, 2> none{}; // tab 0's, empty
    view_.show_merge(shown_results_there(state.ask) ? of_ : none, state.fit.second_in_first.cast<float>());
}
