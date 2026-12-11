#pragma once

// The mouse and the keys in the map's view (presentation layer): they move the camera and switch what is shown.

#include "camera.h"
#include "colour.h"

#include <Eigen/Core>

#include <optional>

// what the view shows
struct ViewOptions
{
    bool point_cloud = true;
    bool trajectory = true;
    bool view_cube = true;   // and, in orthographic projection, the scale bar
    bool map_axes = true;    // the axes drawn in the map
    ColourMode colour_mode = ColourMode::Height; // the point cloud's
    bool trajectory_by_window = true;            // the trajectory coloured by its windows' verdicts
    float edge_shading = 0.4f;                   // 0 (none) to 1
    float point_size_px = 2.0f;                  // the point cloud's
    bool dark = true;        // the theme

    bool operator==(const ViewOptions &) const = default;
};

// the view's place in the window, in pixels from its upper left corner
struct ViewArea
{
    float x = 0.0f, y = 0.0f, width = 0.0f, height = 0.0f;
};

class ViewInput
{
public:
    // call once within every ImGui frame
    void handle(Camera &camera, ViewOptions &options, const ViewArea &area);

    // "hold Shift to scroll faster", shown to who scrolls a lot
    bool scroll_hint_shown() const { return scroll_hint_shown_; }
    // where the view was clicked on (pressed and released without a move) since the last call, in pixels from its upper
    // left corner
    std::optional<Eigen::Vector2f> take_click();
    // Shift+R was pressed since the last call
    bool take_rotation_center_request();

private:
    void handle_mouse(Camera &camera, const ViewArea &area);
    void handle_wheel(Camera &camera, float steps);
    void handle_keys(Camera &camera, ViewOptions &options);

    bool rotation_center_requested_ = false;
    std::optional<Eigen::Vector2f> click_;
    bool dragging_[2] = {false, false}; // left, right: pressed in the view

    bool scroll_hint_enabled_ = true;
    bool scroll_hint_shown_ = false;
    int scroll_hint_count_ = 0;
    float scrolled_ = 0.0f;
    double last_scroll_time_ = 0.0;
};
