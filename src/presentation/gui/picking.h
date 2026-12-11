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
