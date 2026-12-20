#pragma once

// The marks of sections and spots while points behind surfaces are hidden (presentation layer; per-term-probes 10.6p),
// without ImGui, GLFW or OpenGL: they are hidden where a surface covers their place, as the trajectory is.

#include "scene.h"

#include <Eigen/Core>

#include <functional>
#include <vector>

// the place moved by metres towards the eye, in perspective and in orthographic projection
Eigen::Vector3f towards_eye(const Eigen::Vector3f &place, const Eigen::Matrix4f &view, bool orthographic, float metres);

// The part of the trajectory a section covers as points of the map, close enough on the screen (step_px) to read as a
// line: its nodes, with more between two of them that stand further apart.
std::vector<Eigen::Vector3f> section_line(const Session &session, const ScenePlace &section, const Eigen::Matrix4f &map_to_clip, float width, float height, float step_px);

// For each of the session's places: whether its number is hidden, covered(its place in the map) saying so; a place that
// is not located is not.
std::vector<bool> hidden_places(const Session &session, const std::function<bool(const Eigen::Vector3f &)> &covered);
