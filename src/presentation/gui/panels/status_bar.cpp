#include "panels.h"

#include <dmapper_version.h>

#include <cstdio>

void status_bar(const Look &look, const ViewArea &area, const GuiViewModel &view_model, std::size_t points, const NodeFacts *picked)
{
    ImGui::PushFont(look.fonts.text, small_text_size);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(px(12.0f), (area.height - ImGui::GetTextLineHeight()) * 0.5f));
    ImGui::PushStyleVar(ImGuiStyleVar_WindowMinSize, ImVec2(1.0f, 1.0f));
    begin_panel("Status", area, look.theme.chrome);
    ImGui::PopStyleVar(2);

    char text[64];
    if (points >= 1000000)
        snprintf(text, sizeof(text), "%.2f M points", static_cast<double>(points) / 1e6);
    else if (points >= 1000)
        snprintf(text, sizeof(text), "%.1f k points", static_cast<double>(points) / 1e3);
    else
        snprintf(text, sizeof(text), "%zu points", points);
    ImGui::TextColored(vec4(look.theme.muted), "%s", text);
    if (picked)
    {
        ImGui::SameLine(0.0f, px(24.0f));
        ImGui::TextColored(vec4(look.theme.text), "%s at %s", picked->window.c_str(), picked->time.c_str());
    }

    if (view_model.running())
    {
        std::string run = "Running: " + utf8(short_name(view_model.recording_of(*view_model.run_tab())));
        if (view_model.runs_waiting() > 0)
            run += ", " + std::to_string(view_model.runs_waiting()) + " waiting";
        ImGui::SameLine(0.0f, px(24.0f));
        ImGui::TextColored(vec4(look.theme.text), "%s", run.c_str());
    }

    const std::string &parameters = view_model.active_parameters();
    const std::string right = utf8(short_name(parameters)) + "     dMapper " + dmapper_version();
    ImGui::SameLine();
    const float space = ImGui::GetContentRegionAvail().x - ImGui::CalcTextSize(right.c_str()).x;
    if (space > 0.0f)
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + space);
    ImGui::TextColored(vec4(look.theme.muted), "%s", right.c_str());
    tooltip(utf8(parameters).c_str());
    ImGui::End();
    ImGui::PopFont();
}
