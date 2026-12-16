#include "view_input.h"

#include <imgui.h>

#include <cmath>
#include <string>

namespace
{
    ImGuiKey imgui_key(const std::string &key)
    {
        if (key.size() == 1 && key[0] >= 'A' && key[0] <= 'Z')
            return static_cast<ImGuiKey>(ImGuiKey_A + (key[0] - 'A'));
        if (key.size() == 1 && key[0] >= '0' && key[0] <= '9')
            return static_cast<ImGuiKey>(ImGuiKey_0 + (key[0] - '0'));
        if (valid_key(key) && key[0] == 'F')
            return static_cast<ImGuiKey>(ImGuiKey_F1 + (std::stoi(key.substr(1)) - 1));
        return ImGuiKey_None;
    }

    // pressed now, with exactly its modifiers
    bool pressed(const Shortcut &shortcut)
    {
        const ImGuiIO &io = ImGui::GetIO();
        const ImGuiKey key = imgui_key(shortcut.key);
        return key != ImGuiKey_None && io.KeyCtrl == shortcut.ctrl && io.KeyShift == shortcut.shift && io.KeyAlt == shortcut.alt &&
               ImGui::IsKeyPressed(key, false);
    }
}

void ViewInput::handle(Camera &camera, ViewOptions &options, const ViewArea &area, const Shortcuts &shortcuts)
{
    const ImGuiIO &io = ImGui::GetIO();
    camera.update(io.DeltaTime);
    handle_mouse(camera, area);
    if (io.MouseWheel != 0.0f && !io.WantCaptureMouse)
        handle_wheel(camera, io.MouseWheel);
    // also after a click on a panel: no panel uses these keys, only a text field or a dialog does
    if (!io.WantTextInput && !ImGui::IsPopupOpen("", ImGuiPopupFlags_AnyPopup) && !keys_paused_)
        handle_keys(camera, options, shortcuts);
    // the hint goes once the user stops scrolling
    if (scroll_hint_shown_ && ImGui::GetTime() - last_scroll_time_ > 1.0)
        scroll_hint_shown_ = false;
}

std::optional<Eigen::Vector2f> ViewInput::take_menu_click()
{
    const std::optional<Eigen::Vector2f> click = menu_click_;
    menu_click_.reset();
    return click;
}

std::optional<Eigen::Vector2f> ViewInput::take_click()
{
    const std::optional<Eigen::Vector2f> click = click_;
    click_.reset();
    return click;
}

bool ViewInput::take(Action action)
{
    const bool requested = requested_[static_cast<std::size_t>(action)];
    requested_[static_cast<std::size_t>(action)] = false;
    return requested;
}

std::optional<Eigen::Vector2f> ViewInput::take_rotation_click()
{
    const std::optional<Eigen::Vector2f> click = rotation_click_;
    rotation_click_.reset();
    return click;
}

void ViewInput::handle_mouse(Camera &camera, const ViewArea &area)
{
    const ImGuiIO &io = ImGui::GetIO();

    for (const ImGuiMouseButton button : {ImGuiMouseButton_Right, ImGuiMouseButton_Middle})
        if (ImGui::IsMouseClicked(button) && io.KeyCtrl && !io.WantCaptureMouse)
            rotation_click_ = Eigen::Vector2f(io.MousePos.x - area.x, io.MousePos.y - area.y);

    // no drag: the mouse stayed within ImGui's drag threshold
    const ImVec2 dragged = ImGui::GetMouseDragDelta(ImGuiMouseButton_Left);
    if (dragging_[ImGuiMouseButton_Left] && ImGui::IsMouseReleased(ImGuiMouseButton_Left) && !io.KeyCtrl && dragged.x == 0.0f && dragged.y == 0.0f)
        click_ = Eigen::Vector2f(io.MousePos.x - area.x, io.MousePos.y - area.y);
    const ImVec2 dragged_right = ImGui::GetMouseDragDelta(ImGuiMouseButton_Right);
    if (dragging_[ImGuiMouseButton_Right] && ImGui::IsMouseReleased(ImGuiMouseButton_Right) && !io.KeyCtrl && dragged_right.x == 0.0f && dragged_right.y == 0.0f)
        menu_click_ = Eigen::Vector2f(io.MousePos.x - area.x, io.MousePos.y - area.y);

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

void ViewInput::handle_keys(Camera &camera, ViewOptions &options, const Shortcuts &shortcuts)
{
    const ImGuiIO &io = ImGui::GetIO();

    const auto held = [](ImGuiKey key) { return ImGui::IsKeyPressed(key, true) ? 1.0f : 0.0f; };
    const float right = held(ImGuiKey_RightArrow) - held(ImGuiKey_LeftArrow);
    const float up = held(ImGuiKey_UpArrow) - held(ImGuiKey_DownArrow);
    if (right != 0.0f || up != 0.0f)
    {
        if (io.KeyShift)
            camera.key_shift(right, up);
        if (io.KeyCtrl)
            camera.key_rotate(right, up);
    }

    // the fixed directions are the view cube's only (the user, 2026-12-15); every key here is a shortcut of the settings
    for (const Action action : {Action::RotateAroundPickedNode, Action::RotationPointDialog, Action::LoadRecording})
        if (pressed(shortcuts.of(action)))
            requested_[static_cast<std::size_t>(action)] = true;
    if (pressed(shortcuts.of(Action::LockZ)) && !camera.orthographic())
        camera.set_lock_z(!camera.lock_z());
    if (pressed(shortcuts.of(Action::ResetView)))
        camera.look(CameraView::Reset);
    if (pressed(shortcuts.of(Action::ViewCube)))
        options.view_cube = !options.view_cube;
    if (pressed(shortcuts.of(Action::Orthographic)))
        camera.toggle_orthographic();
    if (pressed(shortcuts.of(Action::MapAxes)))
        options.map_axes = !options.map_axes;
}
