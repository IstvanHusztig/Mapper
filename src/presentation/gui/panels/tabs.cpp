// The tabs (per-term-probes 10.6d, design D38; the user's layout, 2026-12-21): the type "+" adds in the upper
// left corner, the row of tabs under the toolbar with a close button each and "+" at its end.

#include "panels.h"

#include <algorithm>
#include <string>

void tab_type_dropdown(const Look &look, const ViewArea &area, const TabBook &tabs, Request &request)
{
    const Theme &t = look.theme;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(px(12.0f), (area.height - ImGui::GetFrameHeight()) * 0.5f));
    begin_panel("Tab type", area, t.panel);
    ImGui::PopStyleVar();
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
    if (ImGui::BeginCombo("##tab_type", tabs.chosen_type().c_str()))
    {
        for (const std::string &type : tabs.types())
            if (ImGui::Selectable(type.c_str(), type == tabs.chosen_type()))
                request.tab_type = type;
        ImGui::EndCombo();
    }
    tooltip("What + opens: Processing (run a recording), Results (look at a saved result) or Downloader (fetch scans from dLidar). A tab still empty changes to it too");
    ImGui::GetWindowDrawList()->AddLine(ImVec2(area.x, area.y + area.height - 1.0f), ImVec2(area.x + area.width, area.y + area.height - 1.0f), u32(t.border));
    ImGui::End();
}

namespace
{
    // one tab: its name (the one in front stronger, one opened by itself marked) and a close button
    void tab_button(const Look &look, const Tab &tab, bool in_front, float height, Request &request)
    {
        const Theme &t = look.theme;
        const std::string name = (tab.marked_new ? "\xe2\x97\x8f " : "") + utf8(tab.title);
        const ImVec2 text = ImGui::CalcTextSize(name.c_str());
        const float close = height * 0.6f, pad = px(10.0f);
        const float width = std::min(text.x + 2.0f * pad + close + px(4.0f), px(340.0f));
        const ImVec2 at = ImGui::GetCursorScreenPos();
        ImDrawList *const d = ImGui::GetWindowDrawList();
        ImGui::PushID(static_cast<int>(tab.id));
        // the close button lies on the tab: without this the tab takes its clicks
        ImGui::SetNextItemAllowOverlap();
        if (ImGui::InvisibleButton("tab", ImVec2(width, height)))
            request.tab_front = tab.id;
        const bool hovered = ImGui::IsItemHovered();
        tooltip((tab.type + ": " + utf8(tab.key.empty() ? "nothing opened yet" : tab.key)).c_str());
        const ImU32 back = in_front ? u32(t.view) : hovered ? u32(t.border) : u32(t.panel);
        d->AddRectFilled(at, ImVec2(at.x + width, at.y + height), back, px(4.0f), ImDrawFlags_RoundCornersTop);
        if (in_front)
            d->AddLine(ImVec2(at.x, at.y + 1.0f), ImVec2(at.x + width, at.y + 1.0f), u32(t.accent), std::max(1.0f, px(2.0f)));
        ImGui::PushClipRect(at, ImVec2(at.x + width - (close + px(4.0f)), at.y + height), true);
        d->AddText(ImVec2(at.x + pad, at.y + (height - text.y) * 0.5f), u32(in_front ? t.text : t.muted), name.c_str());
        ImGui::PopClipRect();
        const ImVec2 c(at.x + width - pad * 0.5f - close * 0.5f, at.y + height * 0.5f);
        ImGui::SetCursorScreenPos(ImVec2(c.x - close * 0.5f, c.y - close * 0.5f));
        if (ImGui::InvisibleButton("close", ImVec2(close, close)))
            request.tab_close = tab.id;
        tooltip(tab.busy ? "Stop this processing and close the tab; you have 5 seconds to change your mind" : "Close this tab (its notes are already saved)");
        const float r = close * 0.25f;
        const ImU32 colour = ImGui::IsItemHovered() ? u32(t.text) : u32(t.muted);
        d->AddLine(ImVec2(c.x - r, c.y - r), ImVec2(c.x + r, c.y + r), colour, std::max(1.0f, px(1.2f)));
        d->AddLine(ImVec2(c.x - r, c.y + r), ImVec2(c.x + r, c.y - r), colour, std::max(1.0f, px(1.2f)));
        ImGui::PopID();
        ImGui::SetCursorScreenPos(ImVec2(at.x + width + px(2.0f), at.y));
    }
}

ViewArea tab_strip(const Look &look, const ViewArea &area, const TabBook &tabs, Request &request)
{
    const Theme &t = look.theme;
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(px(6.0f), px(3.0f)));
    begin_panel("Tabs", area, t.panel);
    ImGui::PopStyleVar();
    const float height = area.height - px(3.0f);
    ImGui::SetCursorScreenPos(ImVec2(area.x + px(6.0f), area.y + px(3.0f)));
    for (const Tab &tab : tabs.tabs())
        tab_button(look, tab, tab.id == tabs.front().id, height, request);
    const ImVec2 at = ImGui::GetCursorScreenPos();
    if (ImGui::Button("+", ImVec2(height, height)))
        request.tab_add = true;
    tooltip(("A new " + tabs.chosen_type() + " tab (the type chosen in the upper left corner)").c_str());
    const float empty_from = at.x + height + px(4.0f);
    ImGui::GetWindowDrawList()->AddLine(ImVec2(area.x, area.y + area.height - 1.0f), ImVec2(area.x + area.width, area.y + area.height - 1.0f), u32(t.border));
    ImGui::End();
    return {empty_from, area.y, std::max(area.x + area.width - empty_from, 0.0f), area.height};
}

void tab_closing_box(const Look &look, const ViewArea &view, const TabClosing &closing, const std::string &title, int seconds_left, Request &request)
{
    if (!closing.tab())
        return;
    const Theme &t = look.theme;
    ImGui::SetNextWindowPos(ImVec2(view.x + view.width * 0.5f, view.y + px(16.0f)), ImGuiCond_Always, ImVec2(0.5f, 0.0f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(px(16.0f), px(12.0f)));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, std::max(1.0f, px(1.0f)));
    ImGui::PushStyleColor(ImGuiCol_WindowBg, vec4(t.panel));
    ImGui::PushStyleColor(ImGuiCol_Border, vec4(t.warning));
    ImGui::Begin("Closing a tab", nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_AlwaysAutoResize);
    ImGui::PopStyleColor(2);
    ImGui::PopStyleVar(2);
    ImGui::TextUnformatted((utf8(title) + (closing.stopping() ? " is being stopped" : " is still processing")).c_str());
    if (closing.stopping())
        ImGui::TextUnformatted("The tab closes after the step it is at.");
    else
    {
        ImGui::TextUnformatted(("It stops and closes in " + std::to_string(seconds_left) + " s; nothing of this run is saved.").c_str());
        if (ImGui::Button(("Cancel (" + std::to_string(seconds_left) + ")###keep").c_str(), ImVec2(px(140.0f), px(32.0f))))
            request.keep_tab = true;
        tooltip("The tab stays and the processing goes on");
    }
    ImGui::End();
}
