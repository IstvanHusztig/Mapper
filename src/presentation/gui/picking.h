#pragma once

// Which node of a trajectory is under the mouse (presentation layer), without ImGui, GLFW or OpenGL.

#include "scene.h"

#include <Eigen/Core>

#include <cmath>

#include <functional>
#include <optional>
#include <vector>

// where a point of the scene is in a view of this size, in pixels from its upper left corner; none if it is not in front
// of the camera. map_to_clip: the camera's projection times its view.
std::optional<Eigen::Vector2f> pixel_of(const Eigen::Vector3f &point, const Eigen::Matrix4f &map_to_clip, float width, float height);

// the node nearest to the cursor on the screen, at most radius_px away; of nodes at the same pixel the one nearest to the
// camera. Also a node hidden behind the point cloud.
std::optional<NodePick> pick_node(const Scene &scene, const Eigen::Matrix4f &map_to_clip, float width, float height, const Eigen::Vector2f &cursor, float radius_px);

// every node at most radius_px from the cursor, in pick_node's order (the first is its node), one per pixel: for a click
// that may only take a node in sight
std::vector<NodePick> nodes_near(const Scene &scene, const Eigen::Matrix4f &map_to_clip, float width, float height, const Eigen::Vector2f &cursor, float radius_px);

// What is drawn of the clouds now: the toolbar's Cloud, and how the overview is thinned (design D37): one point every
// spacing_px pixels at each cube's distance; 0: every point.
struct DrawnCloud
{
    bool shown = true;
    float spacing_px = 0.0f;
};

// a run of a cloud's points
struct PointRun
{
    std::uint32_t first = 0, count = 0;
};

// the runs of these points drawn in this view (CubeView, of their session): the parts of its cubes, or all of them
// while they are not cut
void drawn_runs(const CubedPoints &points, const CubeView &view, double finest_m, std::vector<PointRun> &runs);

// what is drawn of one chunk of a session's cloud, or of one of its sections
struct DrawnPart
{
    std::size_t session = 0;
    std::size_t chunk = 0;                 // Session::cloud's, when it is no section
    const SectionCloud *section = nullptr;
    const CubedPoints &points;
    const std::vector<PointRun> &runs;     // never empty
};
// Everything drawn in a view (its height in pixels): of the shown sessions the cloud's chunks (if it is shown) and the
// shown sections, all thinned by their distance. The window draws these and the crosshair finds its surfaces on them.
void for_each_drawn_run(const Scene &scene, const DrawnCloud &drawn, const Eigen::Matrix4f &map_to_clip, float height,
                        const std::function<void(const DrawnPart &part)> &visit);

// a point in clip space as a pixel of a view of this size (x, y from its upper left corner) and its depth in clip space
// over w; none if it is behind the camera or beyond the near or far plane
inline std::optional<Eigen::Vector3f> clip_to_pixel(const Eigen::Vector4f &clip, float width, float height)
{
    if (clip.w() <= 0.0f || std::abs(clip.z()) > clip.w())
        return std::nullopt;
    return Eigen::Vector3f((clip.x() / clip.w() + 1.0f) * 0.5f * width, (1.0f - clip.y() / clip.w()) * 0.5f * height, clip.z() / clip.w());
}
