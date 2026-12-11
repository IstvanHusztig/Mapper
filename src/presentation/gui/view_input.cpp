#include "view_input.h"

#include <imgui.h>

#include <cmath>
#include <iostream>

void ViewInput::handle(Camera &camera, ViewOptions &options, const ViewArea &area)
{
    const ImGuiIO &io = ImGui::GetIO();
    camera.update(io.DeltaTime);
    handle_mouse(camera, area);
    if (io.MouseWheel != 0.0f && !io.WantCaptureMouse)
        handle_wheel(camera, io.MouseWheel);
    // also after a click on a panel: no panel uses these keys, only a text field or a dialog does
    if (!io.WantTextInput && !ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopup))
        handle_keys(camera, options);
    // the hint goes once the user stops scrolling
    if (scroll_hint_shown_ && ImGui::GetTime() - last_scroll_time_ > 1.0)
        scroll_hint_shown_ = false;
}

std::optional<Eigen::Vector2f> ViewInput::take_click()
{
    const std::optional<Eigen::Vector2f> click = click_;
    click_.reset();
    return click;
}

bool ViewInput::take_rotation_center_request()
{
    const bool requested = rotation_center_requested_;
    rotation_center_requested_ = false;
    return requested;
}

void ViewInput::handle_mouse(Camera &camera, const ViewArea &area)
{
    const ImGuiIO &io = ImGui::GetIO();

    for (const ImGuiMouseButton button : {ImGuiMouseButton_Right, ImGuiMouseButton_Middle})
        if (ImGui::IsMouseClicked(button) && io.KeyCtrl && !io.WantCaptureMouse)
        {
            const Eigen::Vector3f center = camera.ground_point(io.MousePos.x - area.x, io.MousePos.y - area.y, area.width, area.height);
            std::cout << "Setting new rotation center to:\n" << center << std::endl;
            camera.set_rotation_center(center);
        }

    // no drag: the mouse stayed within ImGui's drag threshold
    const ImVec2 dragged = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left);
    if (dragging_[ImGuiMouseButton_Left] && ImGui::IsMouseReleased(ImGuiMouseButton_Left) && !io.KeyCtrl && dragged.x == 0.0f && dragged.y == 0.0f)
        click_ = Eigen::Vector2f(io.MousePos.x - area.x, io.MousePos.y - area.y);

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

void ViewInput::handle_wheel(Camera &camera, float steps)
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

void ViewInput::handle_keys(Camera &camera, ViewOptions &options)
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
        rotation_center_requested_ = true;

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
        options.view_cube = !options.view_cube;
    if (ImGui::IsKeyPressed(ImGuiKey_O, false))
        camera.toggle_orthographic();
    if (ImGui::IsKeyPressed(ImGuiKey_X, false))
        options.map_axes = !options.map_axes;
}
