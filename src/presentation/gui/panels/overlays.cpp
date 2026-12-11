#include "panels.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

void corner_axes(const Look &look, const ViewArea &area, const Camera &camera)
{
    const float size_px = px(200.0f);
    const ImVec2 center(area.x + size_px / 2.0f, area.y + area.height - size_px / 2.0f);
    const float unit_px = size_px / 3.0f; // the corner shows 3 units from side to side

    // Snap ruler length to a "nice" round number (1, 2, or 5 x 10^n)
    const float raw_length_m = 0.1f * std::max(std::abs(camera.pose().translation.z()), 0.01f); // what one unit stands for
    const float base = std::pow(10.0f, std::floor(std::log10(raw_length_m)));
    const float normalized = raw_length_m / base;
    const float length_m = base * (normalized < 2.0f ? 1.0f : normalized < 5.0f ? 2.0f : 5.0f);
    const float length = length_m / raw_length_m; // in units

    const Eigen::Matrix3f rotation = camera.rotation();
    const auto on_screen = [&](const Eigen::Vector3f &point) {
        const Eigen::Vector3f turned = rotation * point;
        return ImVec2(center.x + unit_px * turned.x(), center.y - unit_px * turned.y());
    };
    ImDrawList *const draw_list = ImGui::GetBackgroundDrawList();
    draw_list->PushClipRect(ImVec2(area.x, area.y), ImVec2(area.x + area.width, area.y + area.height));
    const auto label = [&](const Eigen::Vector3f &point, ImU32 colour, const char *text) {
        const ImVec2 at = on_screen(point);
        draw_list->AddText(ImVec2(at.x, at.y - ImGui::GetFontSize()), colour, text);
    };

    const char *const names[3] = {"X (long.)", "Y (lat.)", "Z (vert.)"};
    for (int axis = 0; axis < 3; axis++)
    {
        const Eigen::Vector3f direction = Eigen::Vector3f::Unit(axis);
        const ImU32 colour = u32(look.theme.axis[axis]);
        draw_list->AddLine(center, on_screen(direction * length), colour, px(2.0f));
        label(direction * (length + 0.2f), colour, names[axis]);
    }

    char text[24];
    if (length_m >= 1000.0f)
        snprintf(text, sizeof(text), "%.0f [km]", length_m / 1000.0f);
    else if (length_m >= 1.0f)
        snprintf(text, sizeof(text), "%.0f [m]", length_m);
    else if (length_m >= 0.01f)
        snprintf(text, sizeof(text), "%.0f [cm]", length_m * 100.0f);
    else
        snprintf(text, sizeof(text), "<1 [cm]");
    label(Eigen::Vector3f::Constant(length / 2.0f), u32(look.theme.overlay_text), text);
    draw_list->PopClipRect();
}

void scroll_hint()
{
    const ImVec2 mouse = ImGui::GetMousePos();
    ImGui::SetNextWindowPos(ImVec2(mouse.x + px(20.0f), mouse.y - px(40.0f)));
    ImGui::SetTooltip("Tip: hold Shift to scroll faster");
}

void rotation_center_dialog(Camera &camera, bool open)
{
    static Eigen::Vector3f center = Eigen::Vector3f::Zero(); // as it is edited
    if (open)
    {
        center = camera.pose().rotation_center;
        ImGui::OpenPopup("Center of rotation");
    }
    if (!ImGui::BeginPopupModal("Center of rotation", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
        return;

    ImGui::TextUnformatted("Select new center of rotation [m]:");
    ImGui::PushItemWidth(px(120.0f));
    ImGui::InputFloat("X", &center.x(), 0.0f, 0.0f, "%.3f");
    tooltip("Longitudinal (forward/backward)");
    ImGui::SameLine();
    ImGui::InputFloat("Y", &center.y(), 0.0f, 0.0f, "%.3f");
    tooltip("Lateral (left/right)");
    ImGui::SameLine();
    ImGui::InputFloat("Z", &center.z(), 0.0f, 0.0f, "%.3f");
    tooltip("Vertical (up/down)");
    ImGui::PopItemWidth();
    ImGui::Separator();
    if (ImGui::Button("Set"))
    {
        camera.set_rotation_center(center);
        ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    if (ImGui::Button("Cancel"))
        ImGui::CloseCurrentPopup();
    ImGui::EndPopup();
}
