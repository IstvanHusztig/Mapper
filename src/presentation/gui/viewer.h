#pragma once

// The view of the map (presentation layer): the camera and what is shown, the mouse and the keys that move it, its menus
// and overlays. Taken over from HDMapping core's utils (retire-core). Every function is called within an ImGui frame.

#include "camera.h"
#include "renderer.h"

#include <vector>

class Viewer
{
public:
    // the mouse, the wheel and the keys, and the camera's own moves
    void handle_input();

    void view_menu();
    void camera_menu();
    // Shift+R: the dialog for a new rotation centre, while it is open
    void rotation_center_dialog();
    // the map's axes and a length, in the window's lower left corner
    void draw_compass() const;

    // the axes drawn in the map, as lines; empty if they are switched off
    std::vector<Vertex> axes() const;

    Camera camera;
    Eigen::Vector3f background = Eigen::Vector3f::Zero();
    bool show_point_cloud = true;
    bool show_trajectory = true;
    bool show_compass = true;

    bool scroll_hint_shown() const { return scroll_hint_shown_; }

private:
    void handle_mouse();
    void handle_wheel(float steps);
    void handle_keys();
    void scroll_hint();

    bool show_axes_ = true;
    bool open_rotation_center_dialog_ = false;
    Eigen::Vector3f new_rotation_center_ = Eigen::Vector3f::Zero(); // in the dialog
    bool dragging_[2] = {false, false};                             // left, right: pressed in the view

    // "hold Shift to scroll faster", shown to who scrolls a lot
    bool scroll_hint_enabled_ = true;
    bool scroll_hint_shown_ = false;
    int scroll_hint_count_ = 0;
    float scrolled_ = 0.0f;
    double last_scroll_time_ = 0.0;
};
