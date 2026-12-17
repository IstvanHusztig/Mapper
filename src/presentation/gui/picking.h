#pragma once

// Which node of a trajectory is under the mouse (presentation layer), without ImGui, GLFW or OpenGL.

#include "scene.h"

#include <Eigen/Core>

#include <optional>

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

// what pick_point takes as drawn: the overview's level drawn now (points with coarser >= level are drawn) and the
// toolbar's Cloud
struct DrawnCloud
{
    std::size_t overview_level = 0;
    bool shown = true;
};

// of the points drawn in this frame (shown sessions; the overview's points of the level drawn; every loaded section's
// points), those within radius_px of the cursor; of them the one nearest to the camera, ties to the one nearest to the
// cursor. A point cloud has no surfaces: "nearest within the radius" stands for the depth buffer.
std::optional<PointPick> pick_point(const Scene &scene, const DrawnCloud &drawn, const Eigen::Matrix4f &map_to_clip, float width, float height,
                                    const Eigen::Vector2f &cursor, float radius_px);
