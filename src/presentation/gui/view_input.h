#pragma once

// The mouse and the keys in the map's view (presentation layer): they move the camera and switch what is shown.

#include "camera.h"
#include "colour.h"
#include "shortcuts.h"

#include <Eigen/Core>

#include <array>
#include <optional>
#include <utility>

// the ends of ViewOptions::disc_size
constexpr float web_reach_least = 0.5f, web_reach_most = 2.0f, web_width_most_px = 4.0f; // ViewOptions::web_reach, web_width_px
constexpr float disc_size_least = 0.25f, disc_size_most = 1.0f; // a disc's radius over the distance to the neighbour

// the ends of ViewOptions::hide_gap_m and hide_margin_m
constexpr float hide_gap_least_m = 0.02f, hide_gap_most_m = 0.50f, hide_margin_least_m = 0.02f, hide_margin_most_m = 1.0f;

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
    // The points on a surface drawn as discs lying in it, so a wall looks closed (per-term-probes 10.6l); off: nothing
    // of it is computed or kept. disc_size: the disc's radius as a share of the points' spacing there; 0.5 reaches
    // halfway to the neighbours, 0.71 closes a surface whose points stand unevenly.
    bool surface_discs = false;
    // A web of lines between a saved result's neighbouring points (10.6l, a test round): a wall is not looked through,
    // every point stays as it is. Off: nothing of it is computed or kept.
    bool point_web = false;
    float web_reach = 1.5f;    // the longest line drawn, in steps of the cloud's grid
    float web_width_px = 1.0f; // the lines' width
    float disc_size = 0.5f;
    // Points behind a surface are not drawn (10.6m; CloudHiding in renderer.h): the surface is the plane between points in
    // front at most hide_gap_m apart, and what lies at least hide_margin_m behind it is hidden.
    bool hide_behind = false;
    float hide_gap_m = 0.04f, hide_margin_m = 0.10f;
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
    void handle(Camera &camera, ViewOptions &options, const ViewArea &area, const Shortcuts &shortcuts);
    // the keys do nothing meanwhile (a shortcut being changed in the Settings window)
    void pause_keys(bool paused) { keys_paused_ = paused; }

    // "hold Shift to scroll faster", shown to who scrolls a lot
    bool scroll_hint_shown() const { return scroll_hint_shown_; }
    // where the view was clicked on (pressed and released without a move) since the last call, in pixels from its upper
    // left corner
    std::optional<Eigen::Vector2f> take_click();
    // the shortcut of this action was pressed since the last call (the actions the app carries out: the rotation point
    // dialog, the picked node as the rotation point, picking a recording)
    bool take(Action action);
    // where the right button was clicked without Ctrl and without a move, since the last call: the menu of the
    // trajectory's marks opens there (per-term-probes 10.4, the user 2026-12-16)
    std::optional<Eigen::Vector2f> take_menu_click();
    // where the right button was pressed in the view since the last call: what is there goes with the mouse (Camera::grab)
    std::optional<Eigen::Vector2f> take_grab() { return std::exchange(grab_, std::nullopt); }

private:
    void handle_mouse(Camera &camera, const ViewArea &area);
    void take_clicks(const ViewArea &area);
    void drag(Camera &camera, const ViewArea &area, int button); // an ImGuiMouseButton
    void handle_wheel(Camera &camera, float steps);
    void handle_keys(Camera &camera, ViewOptions &options, const Shortcuts &shortcuts);

    std::array<bool, action_count> requested_{};
    bool keys_paused_ = false;
    std::optional<Eigen::Vector2f> click_, menu_click_;
    std::optional<Eigen::Vector2f> grab_;
    bool dragging_[2] = {false, false}; // left, right: pressed in the view

    bool scroll_hint_enabled_ = true;
    bool scroll_hint_shown_ = false;
    int scroll_hint_count_ = 0;
    float scrolled_ = 0.0f;
    double last_scroll_time_ = 0.0;
};
