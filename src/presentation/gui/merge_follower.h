#pragma once
// The merge of two opened results in the window's tabs (change merge-two-clouds): its preview gets a tab that shows both
// results' clouds, the second one where the fit puts it; saved, the merged result opens in its place. Without ImGui, GLFW
// or OpenGL.

#include "gui_view_model.h"
#include "merge_choice.h"
#include "run_view.h"
#include "tab_book.h"

#include <array>
#include <cstdint>
#include <string>
#include <vector>

class MergeFollower
{
public:
    static inline const std::string preview_type = "Merge"; // of its tab; not in the dropdown

    MergeFollower(GuiViewModel &view_model, RunView &view, TabBook &tabs, std::string results_type);

    // the results open and read, with their merging spots
    std::vector<MergeCloud> clouds();
    // how many results are open and read
    std::size_t results_open() const;
    // these two results' tabs, first the one that keeps its place; a preview before it goes
    void start(const MergeAsk &ask, const std::array<std::uint64_t, 2> &tabs);
    void save() { view_model_.merger().save(); }
    // the preview's tab goes, and what was fitted
    void discard();
    // Once a frame: the preview in front once it is fitted, the merged result in its place once it is saved. True when
    // the preview came to the front in this call.
    bool update();
    // the tab closed by the user: the merge ends
    void tab_closed(std::uint64_t tab);
    // both clouds into the view (the preview's tab is in front)
    void show();
    // the names of the two clouds, first the one that keeps its place
    const std::array<std::string, 2> &names() const { return names_; }

private:
    // the two tabs still show what was fitted (closed, or another result loaded there: not)
    bool shown_results_there(const MergeAsk &ask) const;
    void open_merged(const std::string &folder);

    GuiViewModel &view_model_;
    RunView &view_;
    TabBook &tabs_;
    std::string results_type_;
    std::array<std::uint64_t, 2> of_{}; // the results' tabs
    std::array<std::string, 2> names_;
    std::uint64_t preview_ = 0; // its tab; 0: none
};
