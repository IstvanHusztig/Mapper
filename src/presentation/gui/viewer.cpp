#include "viewer.h"

#include <imgui.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>

void Viewer::handle_input()
{
    const ImGuiIO &io = ImGui::GetIO();
    camera.update(io.DeltaTime);
    handle_mouse();
    if (io.MouseWheel != 0.0f && !io.WantCaptureMouse)
        handle_wheel(io.MouseWheel);
    if (!io.WantCaptureKeyboard)
        handle_keys();
}

void Viewer::handle_mouse()
{
    const ImGuiIO &io = ImGui::GetIO();

    for (const ImGuiMouseButton button : {ImGuiMouseButton_Right, ImGuiMouseButton_Middle})
        if (ImGui::IsMouseClicked(button) && io.KeyCtrl && !io.WantCaptureMouse)
        {
            const Eigen::Vector3f center = camera.ground_point(io.MousePos.x, io.MousePos.y, io.DisplaySize.x, io.DisplaySize.y);
            std::cout << "Setting new rotation center to:\n" << center << std::endl;
            camera.set_rotation_center(center);
        }

    for (const ImGuiMouseButton button : {ImGuiMouseButton_Left, ImGuiMouseButton_Right})
    {
        const bool clicked = ImGui::IsMouseClicked(button);
        if (clicked && !io.WantCaptureMouse)
            dragging_[button] = true;
        if (!io.MouseDown[button])
            dragging_[button] = false;
        // in the click's own frame the mouse may still have moved before the click
        if (!dragging_[button] || clicked || io.WantCaptureMouse || (io.MouseDelta.x == 0.0f && io.MouseDelta.y == 0.0f))
            continue;
        if (button == ImGuiMouseButton_Left)
            camera.drag_rotate(io.MouseDelta.x, io.MouseDelta.y);
        else
            camera.drag_shift(io.MouseDelta.x, io.MouseDelta.y);
    }
}

void Viewer::handle_wheel(float steps)
{
    const ImGuiIO &io = ImGui::GetIO();
    camera.zoom(steps, io.KeyShift);

    if (!scroll_hint_enabled_)
        return;
    if (!scroll_hint_shown_)
    {
        scrolled_ += std::abs(steps);
        if (scrolled_ > 30.0f) // tweak threshold
        {
            scrolled_ = 0.0f;
            scroll_hint_shown_ = true;
            scroll_hint_count_++;
        }
    }
    if (scroll_hint_shown_)
        last_scroll_time_ = ImGui::GetTime();

    // no more hints once Shift is used
    if (io.KeyShift || scroll_hint_count_ > 3)
    {
        scroll_hint_shown_ = false;
        scroll_hint_enabled_ = false;
    }
}

void Viewer::handle_keys()
{
    const ImGuiIO &io = ImGui::GetIO();

    const auto pressed = [](ImGuiKey key) { return ImGui::IsKeyPressed(key, true) ? 1.0f : 0.0f; };
    const float right = pressed(ImGuiKey_RightArrow) - pressed(ImGuiKey_LeftArrow);
    const float up = pressed(ImGuiKey_UpArrow) - pressed(ImGuiKey_DownArrow);
    if (right != 0.0f || up != 0.0f)
    {
        if (io.KeyShift)
            camera.key_shift(right, up);
        if (io.KeyCtrl)
            camera.key_rotate(right, up);
    }

    if (io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_R, false))
        open_rotation_center_dialog_ = true;

    if (io.KeyShift && ImGui::IsKeyPressed(ImGuiKey_Z, false) && !camera.orthographic())
        camera.set_lock_z(!camera.lock_z());

    // only checking for single key press (no modifiers) from this point
    if (io.KeyCtrl || io.KeyAlt || io.KeyShift)
        return;

    if (ImGui::IsKeyPressed(ImGuiKey_B))
        camera.look(CameraView::Back);
    if (ImGui::IsKeyPressed(ImGuiKey_F))
        camera.look(CameraView::Front);
    if (ImGui::IsKeyPressed(ImGuiKey_I))
        camera.look(CameraView::Isometric);
    if (ImGui::IsKeyPressed(ImGuiKey_L))
        camera.look(CameraView::Left);
    if (ImGui::IsKeyPressed(ImGuiKey_R))
        camera.look(CameraView::Right);
    if (ImGui::IsKeyPressed(ImGuiKey_T))
        camera.look(CameraView::Top);
    if (ImGui::IsKeyPressed(ImGuiKey_U))
        camera.look(CameraView::Bottom);
    if (ImGui::IsKeyPressed(ImGuiKey_Z))
        camera.look(CameraView::Reset);

    if (ImGui::IsKeyPressed(ImGuiKey_C, false))
        show_compass = !show_compass;
    if (ImGui::IsKeyPressed(ImGuiKey_O, false))
        camera.toggle_orthographic();
    if (ImGui::IsKeyPressed(ImGuiKey_X, false))
        show_axes_ = !show_axes_;
}

void Viewer::view_menu()
{
    if (ImGui::BeginMenu("View"))
    {
        ImGui::MenuItem("Show point cloud", nullptr, &show_point_cloud);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("Live preview of the map, coloured by height (rebuilt from the final trajectory after a run)");
        ImGui::MenuItem("Show trajectory", nullptr, &show_trajectory);
        ImGui::MenuItem("Show compass/ruler", "key C", &show_compass);

        if (ImGui::MenuItem("Lock Z", "Shift + Z", camera.lock_z(), !camera.orthographic()))
            camera.set_lock_z(!camera.lock_z());

        ImGui::EndMenu();
    }
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Scene view relevant parameters");
}

void Viewer::camera_menu()
{
    if (ImGui::BeginMenu("Camera"))
    {
        if (ImGui::MenuItem("Front (yz view)", "key F"))
            camera.look(CameraView::Front);
        if (ImGui::MenuItem("Back", "key B"))
            camera.look(CameraView::Back);
        if (ImGui::MenuItem("Left (xz view)", "key L"))
            camera.look(CameraView::Left);
        if (ImGui::MenuItem("Right", "key R"))
            camera.look(CameraView::Right);
        if (ImGui::MenuItem("Top (xy view)", "key T"))
            camera.look(CameraView::Top);
        if (ImGui::MenuItem("Bottom", "key U"))
            camera.look(CameraView::Bottom);
        if (ImGui::MenuItem("Isometric", "key I"))
            camera.look(CameraView::Isometric);
        ImGui::Separator();
        if (ImGui::MenuItem("Reset", "key Z"))
            camera.look(CameraView::Reset);

        ImGui::EndMenu();
    }
    if (ImGui::IsItemHovered())
    {
        ImGui::BeginTooltip();
        ImGui::Text("Change camera view to fixed positions");
        ImGui::Separator();
        ImGui::Text("Metrics:");
        if (ImGui::BeginTable("Metrics", 4))
        {
            for (const char *column : {"Coord", "rotate", "translate", "rot center"})
                ImGui::TableSetupColumn(column);
            ImGui::TableHeadersRow();

            const Camera::Pose &pose = camera.pose();
            const float rotate[2] = {pose.rotate_x_deg, pose.rotate_y_deg};
            const char *const names[3] = {"X", "Y", "Z"};
            for (int axis = 0; axis < 3; axis++)
            {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0);
                const float centered = ImGui::GetColumnWidth() - ImGui::CalcTextSize(names[axis]).x;
                ImGui::SetCursorPosX(ImGui::GetCursorPosX() + centered * 0.5f);
                ImGui::Text("%s", names[axis]);
                if (axis < 2)
                {
                    ImGui::TableSetColumnIndex(1);
                    ImGui::Text("%.3f", rotate[axis]);
                }
                ImGui::TableSetColumnIndex(2);
                ImGui::Text("%.3f", pose.translation[axis]);
                ImGui::TableSetColumnIndex(3);
                ImGui::Text("%.3f", pose.rotation_center[axis]);
            }
            ImGui::EndTable();
        }
        ImGui::Text("Mouse sensitivity: %.4f", camera.mouse_sensitivity());

        ImGui::EndTooltip();
    }

    scroll_hint();
}

void Viewer::scroll_hint()
{
    if (!scroll_hint_shown_)
        return;
    const ImVec2 mouse = ImGui::GetMousePos();
    ImGui::SetNextWindowPos(ImVec2(mouse.x + 20, mouse.y - 40));
    ImGui::SetNextWindowBgAlpha(0.7f);
    ImGui::BeginTooltip();
    ImGui::Text("Tip: To accelerate hold Shift + scroll");
    ImGui::EndTooltip();

    // gone once the user stops scrolling
    if (ImGui::GetTime() - last_scroll_time_ > 1.0)
        scroll_hint_shown_ = false;
}

void Viewer::rotation_center_dialog()
{
    if (open_rotation_center_dialog_)
    {
        open_rotation_center_dialog_ = false;
        new_rotation_center_ = camera.pose().rotation_center;
        ImGui::OpenPopup("Center of rotation");
    }

    if (!ImGui::BeginPopupModal("Center of rotation", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
        return;

    ImGui::Text("Select new center of rotation [m]:");
    ImGui::PushItemWidth(120.0f * ImGui::GetStyle().FontScaleDpi);
    ImGui::InputFloat("X", &new_rotation_center_.x(), 0.0, 0.0, "%.3f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Longitudinal (forward/backward)");
    ImGui::SameLine();
    ImGui::InputFloat("Y", &new_rotation_center_.y(), 0.0, 0.0, "%.3f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Lateral (left/right)");
    ImGui::SameLine();
    ImGui::InputFloat("Z", &new_rotation_center_.z(), 0.0, 0.0, "%.3f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Vertical (up/down)");
    ImGui::PopItemWidth();

    ImGui::Separator();

    if (ImGui::Button("Set"))
    {
        camera.set_rotation_center(new_rotation_center_);
        ImGui::CloseCurrentPopup();
    }
    ImGui::SameLine();
    if (ImGui::Button("Cancel"))
        ImGui::CloseCurrentPopup();

    ImGui::EndPopup();
}

void Viewer::draw_compass() const
{
    const float size_px = 200.0f * ImGui::GetStyle().FontScaleDpi;
    const ImVec2 center(size_px / 2.0f, ImGui::GetIO().DisplaySize.y - size_px / 2.0f);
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
    const auto label = [&](const Eigen::Vector3f &point, ImU32 colour, const char *text) {
        const ImVec2 at = on_screen(point);
        draw_list->AddText(ImVec2(at.x, at.y - ImGui::GetFontSize()), colour, text);
    };

    const ImU32 colours[3] = {IM_COL32(255, 0, 0, 255), IM_COL32(0, 255, 0, 255), IM_COL32(0, 0, 255, 255)};
    const char *const names[3] = {"X (long.)", "Y (lat.)", "Z (vert.)"};
    for (int axis = 0; axis < 3; axis++)
    {
        const Eigen::Vector3f direction = Eigen::Vector3f::Unit(axis);
        draw_list->AddLine(center, on_screen(direction * length), colours[axis], 2.0f);
        label(direction * (length + 0.2f), colours[axis], names[axis]);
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
    const Eigen::Vector3f contrast = Eigen::Vector3f::Ones() - background;
    label(Eigen::Vector3f::Constant(length / 2.0f), ImGui::ColorConvertFloat4ToU32(ImVec4(contrast.x(), contrast.y(), contrast.z(), 1.0f)), text);
}

std::vector<Vertex> Viewer::axes() const
{
    if (!show_axes_ && !ImGui::GetIO().KeyCtrl)
        return {};
    std::vector<Vertex> lines;
    const Eigen::Vector3f &center = camera.pose().rotation_center;
    for (int axis = 0; axis < 3; axis++)
    {
        const Eigen::Vector3f direction = Eigen::Vector3f::Unit(axis);
        // the rotation centre, and the map's axes from its origin
        lines.push_back({center - direction, Eigen::Vector3f::Ones()});
        lines.push_back({center + direction, Eigen::Vector3f::Ones()});
        lines.push_back({Eigen::Vector3f::Zero(), direction});
        lines.push_back({direction * 100.0f, direction});
    }
    return lines;
}
