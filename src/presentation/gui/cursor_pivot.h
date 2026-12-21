#pragma once

// The rotation point under the cursor in the live preview (presentation layer; per-term-probes 10.6r, the user
// 2026-12-20): while a run is shown live, the view turns about the drawn surface under the cursor, and the point follows
// the cursor. Without ImGui, GLFW or OpenGL: the depths come in as blocks read from the frame (Renderer::depths_around).

#include <Eigen/Core>

#include <functional>
#include <optional>
#include <vector>

// The depths (0 to 1) of a block of the view's pixels, as drawn; 1 where nothing is drawn.
struct DepthBlock
{
    int left = 0, top = 0; // its first pixel, from the view's upper left corner
    int width = 0, height = 0;
    std::vector<float> depths; // row by row from the top
    float at(int x, int y) const { return depths[static_cast<std::size_t>(y) * static_cast<std::size_t>(width) + static_cast<std::size_t>(x)]; }
};

// The depth the rotation point takes for a cursor at this place of the view: the nearest thing drawn within under_px
// pixels of it (a surface under the cursor, as Renderer::depth_at reads one), else that of the drawn pixel nearest to
// it on the screen (the nearer one of equally near pixels); none where the block holds nothing drawn.
std::optional<float> cursor_depth(const DepthBlock &block, const Eigen::Vector2f &cursor, int under_px);

// The place of the map at this place of a width x height view (from its upper left corner) and depth; map_to_clip: the
// camera's projection times its view.
Eigen::Vector3f unproject(const Eigen::Matrix4f &map_to_clip, const Eigen::Vector2f &at, float depth, float width, float height);

struct CursorPivotFrame
{
    std::optional<Eigen::Vector2f> cursor; // in the view; none outside it or over a panel
    bool live = false;                     // a run's preview is shown (only there: the result view stays as it is)
    bool held = false;                     // a turn or a shift goes on, or the camera moves on its own: the point stays
    bool orthographic = false;             // nothing turns there
    Eigen::Matrix4f map_to_clip = Eigen::Matrix4f::Identity();
    float width = 0.0f, height = 0.0f;
};

// how far around the cursor the depths are read, one block after the other until one holds something drawn
struct CursorPivotRule
{
    int under_px = 6;
    std::vector<int> reaches_px = {6, 64}; // then the whole view
};

// The rotation point for this frame, for Camera::pivot_at (which keeps the picture still): the place under the cursor at
// the depth of cursor_depth; none where the point stays (not live, held, orthographic, no cursor, nothing drawn in the
// view). read(reach) gives the block of pixels within reach of the cursor; it is called only when a point is wanted.
std::optional<Eigen::Vector3f> cursor_pivot(const CursorPivotFrame &frame, const std::function<DepthBlock(int reach_px)> &read,
                                            const CursorPivotRule &rule = {});
