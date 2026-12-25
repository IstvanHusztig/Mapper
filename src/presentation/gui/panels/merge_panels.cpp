// Merging two results (change merge-two-clouds): the dialog that chooses the clouds and the pairs of merging spots, and
// the left panel of the preview's tab. What is offered and said comes from merge_choice.h.
#include "panels.h"

#include <algorithm>

namespace
{
    // the choice of one cloud among the open results
    void cloud_choice(const char *id, std::uint64_t &tab, const std::vector<MergeCloud> &clouds)
    {
        const MergeCloud *const chosen = cloud_of(clouds, tab);
        ImGui::SetNextItemWidth(-1.0f);
        if (!ImGui::BeginCombo(id, chosen ? chosen->name.c_str() : "none"))
            return;
        for (const MergeCloud &cloud : clouds)
        {
            ImGui::PushID(static_cast<int>(cloud.tab));
            if (ImGui::Selectable(cloud.name.c_str(), cloud.tab == tab))
                tab = cloud.tab;
            ImGui::PopID();
        }
        ImGui::EndCombo();
    }

    // the choice of a merging spot of one cloud
    void spot_choice(const char *id, std::string &spot, const MergeCloud *cloud)
    {
        const std::vector<MergeSpot> none;
        const std::vector<MergeSpot> &spots = cloud ? cloud->spots : none;
        const auto chosen = std::find_if(spots.begin(), spots.end(), [&](const MergeSpot &s) { return s.id == spot; });
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::BeginDisabled(spots.empty());
        if (ImGui::BeginCombo(id, chosen != spots.end() ? chosen->title.c_str() : "no merging spot"))
        {
            for (const MergeSpot &s : spots)
            {
                ImGui::PushID(s.id.c_str());
                if (ImGui::Selectable(s.title.c_str(), s.id == spot))
                    spot = s.id;
                ImGui::PopID();
            }
            ImGui::EndCombo();
        }
        ImGui::EndDisabled();
    }

    void row_name(const char *name)
    {
        ImGui::TableNextRow();
        ImGui::TableNextColumn();
        ImGui::AlignTextToFramePadding();
        ImGui::TextUnformatted(name);
        ImGui::TableNextColumn();
    }

    void choice_table(MergeChoice &choice, const std::vector<MergeCloud> &clouds)
    {
        if (!ImGui::BeginTable("##choice", 3, ImGuiTableFlags_SizingStretchSame))
            return;
        ImGui::TableSetupColumn("##name", ImGuiTableColumnFlags_WidthFixed, px(60.0f));
        row_name("Cloud");
        cloud_choice("##first", choice.tabs[0], clouds);
        tooltip("Cloud 1 keeps its place");
        ImGui::TableNextColumn();
        cloud_choice("##second", choice.tabs[1], clouds);
        tooltip("Cloud 2 is moved onto cloud 1, as one piece");
        for (std::size_t pair = 0; pair < choice.spots.size(); pair++)
        {
            ImGui::PushID(static_cast<int>(pair));
            row_name(pair == 0 ? "Pair 1" : "Pair 2");
            for (std::size_t side = 0; side < 2; side++)
            {
                if (side == 1)
                    ImGui::TableNextColumn();
                spot_choice(side == 0 ? "##one" : "##two", choice.spots[pair][side], cloud_of(clouds, choice.tabs[side]));
                tooltip("The same rock or corner, marked in both clouds");
            }
            ImGui::PopID();
        }
        ImGui::EndTable();
    }

    void merge_progress(const Look &look, const MergeState &state)
    {
        if (state.waits)
        {
            note(look.theme, look.fonts, Note::Info, "Waiting for scan processing.");
            return;
        }
        const bool counted = state.of > 0 && state.done < state.of;
        small_text(look.fonts, look.theme.muted, merge_step_words(state));
        progress_bar(counted ? static_cast<float>(state.done) / static_cast<float>(state.of) : -1.0f, "");
    }

    void cloud_name(const Look &look, const Colour &colour, const std::string &name, const char *what)
    {
        const float side = ImGui::GetFontSize();
        const ImVec2 at = ImGui::GetCursorScreenPos();
        ImGui::GetWindowDrawList()->AddRectFilled(at, ImVec2(at.x + side, at.y + side), u32(colour), px(3.0f));
        ImGui::Dummy(ImVec2(side, side));
        ImGui::SameLine();
        ImGui::PushTextWrapPos(0.0f);
        ImGui::TextUnformatted(name.c_str());
        ImGui::PopTextWrapPos();
        small_text(look.fonts, look.theme.muted, what);
        ImGui::Spacing();
    }
}

ViewArea merge_dialog(const Look &look, bool &open, MergeChoice &choice, const std::vector<MergeCloud> &clouds, const MergeState &state, Request &request)
{
    if (!open)
        return {};
    ImGui::SetNextWindowSize(ImVec2(px(620.0f), 0.0f), ImGuiCond_FirstUseEver);
    const ImGuiViewport *const screen = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(ImVec2(screen->WorkPos.x + screen->WorkSize.x * 0.5f, screen->WorkPos.y + px(120.0f)), ImGuiCond_FirstUseEver, ImVec2(0.5f, 0.0f));
    const bool shown = ImGui::Begin("Merge cloud", &open, ImGuiWindowFlags_NoCollapse);
    const ViewArea area{ImGui::GetWindowPos().x, ImGui::GetWindowPos().y, ImGui::GetWindowSize().x, ImGui::GetWindowSize().y};
    if (!shown)
    {
        ImGui::End();
        return area;
    }
    small_text(look.fonts, look.theme.muted, "Mark the same two things in both clouds as merging spots (right-click the cloud). Spots of the same name become a pair. This window stays open while you switch tabs.");
    ImGui::Spacing();
    settle(choice, clouds);
    ImGui::BeginDisabled(state.busy());
    choice_table(choice, clouds);
    ImGui::EndDisabled();
    ImGui::Spacing();
    const MergeReady ready = merge_ready(choice, clouds);
    if (state.busy())
        merge_progress(look, state);
    else
        note(look.theme, look.fonts, ready.warning ? Note::Warning : Note::Info, ready.words);
    if (state.step == MergeState::Step::None && !state.error.empty())
        note(look.theme, look.fonts, Note::Error, "Not merged: " + state.error + ".");
    ImGui::Spacing();
    if (icon_button(look.theme, "Merge", Icon::None, 0.0f, true, ready.ask && !state.busy()) && ready.ask)
        request.merge = MergeStart{*ready.ask, choice.tabs};
    tooltip("Fits cloud 2 onto cloud 1 and shows it in a tab of its own; nothing is saved yet");
    const float height = ImGui::GetItemRectSize().y;
    if (state.step == MergeState::Step::Fitting)
    {
        ImGui::SameLine();
        if (ImGui::Button("Cancel", ImVec2(0.0f, height)))
            request.discard_merge = true;
    }
    ImGui::End();
    return area;
}

void merge_preview_panel(const Look &look, const ViewArea &area, const MergeState &state, const std::array<std::string, 2> &names, Request &request)
{
    begin_panel("Merge preview", area, look.theme.panel);
    heading(look.theme, look.fonts, "MERGE PREVIEW");
    cloud_name(look, merge_colours[0], names[0], "keeps its place");
    cloud_name(look, merge_colours[1], names[1], "moved onto it");
    const FitWords words = fit_words(state.fit, state.pairing);
    ImGui::PushTextWrapPos(0.0f);
    ImGui::TextUnformatted(words.found.c_str());
    ImGui::PopTextWrapPos();
    if (!words.pairing.empty())
        note(look.theme, look.fonts, state.pairing == cloud_merge::Pairing::Unclear ? Note::Warning : Note::Info, words.pairing);
    if (!words.warning.empty())
        note(look.theme, look.fonts, Note::Warning, words.warning);
    ImGui::Spacing();
    heading(look.theme, look.fonts, "LOOK AT");
    for (std::size_t pair = 0; pair < state.ask.pairs.size(); pair++)
    {
        if (pair > 0)
            ImGui::SameLine();
        if (ImGui::Button(pair == 0 ? "Pair 1" : "Pair 2"))
            request.look_at = state.ask.pairs[pair].first.cast<float>();
        tooltip("Show this pair of merging spots in the view");
    }
    ImGui::Spacing();
    if (state.step == MergeState::Step::Saving)
        merge_progress(look, state);
    if (!state.error.empty())
        note(look.theme, look.fonts, Note::Error, "Not saved: " + state.error + ".");
    const bool can_save = state.step == MergeState::Step::Fitted;
    if (icon_button(look.theme, "Save", Icon::None, 0.0f, true, can_save) && can_save)
        request.save_merge = true;
    tooltip("Saves the two clouds as one new result beside cloud 1's; the two results stay as they are");
    ImGui::SameLine();
    if (icon_button(look.theme, "Discard", Icon::None, 0.0f, true))
        request.discard_merge = true;
    tooltip("Closes the preview; nothing is saved");
    ImGui::End();
}
