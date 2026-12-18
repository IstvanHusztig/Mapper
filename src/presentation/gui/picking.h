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

// a point of the cloud hit by the cursor (per-term-probes 10.4, design D35)
struct PointPick
{
    std::size_t session = 0;
    Eigen::Vector3f position; // in the map, as drawn (the session's placement applied)
    float time_s = 0.0f;      // as CloudPoint::time_s: since the session's first node
};

// What is drawn of the clouds now: the toolbar's Cloud, and how the overview is thinned (design D37): one point every
// spacing_px pixels at each cube's distance; 0: every point. (overview_level: one level for all of it, points with
// coarser >= level; the benches' and pick_point's only.)
struct DrawnCloud
{
    std::size_t overview_level = 0;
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

// every cloud drawn in this frame, with its session and the level its points are drawn from (points with coarser >= level):
// the shown sessions' overview chunks at the overview's level, and every loaded section's points whole. One rule for
// all who ask what is drawn (SurfacePicker; pick_point).
void for_each_drawn_cloud(const Scene &scene, const DrawnCloud &drawn,
                          const std::function<void(std::size_t session, const std::vector<CloudPoint> &points, std::size_t level)> &visit);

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

// The old click rule (10.4, D35): the app uses the crosshair's surface rule instead (10.4b, D36); kept as the
// comparison of render_bench --surface and its tests, and deleted when 10.4b closes.
// Of the points drawn in this frame (shown sessions; the overview's points of the level drawn; every loaded section's
// points), those within radius_px of the cursor; of them the one nearest to the camera, ties to the one nearest to the
// cursor. A point cloud has no surfaces: "nearest within the radius" stands for the depth buffer.
std::optional<PointPick> pick_point(const Scene &scene, const DrawnCloud &drawn, const Eigen::Matrix4f &map_to_clip, float width, float height,
                                    const Eigen::Vector2f &cursor, float radius_px);
