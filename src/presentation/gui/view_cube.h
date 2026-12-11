#pragma once

// The view cube's geometry (presentation layer), without ImGui, GLFW or OpenGL: a cube that turns with the map, each face
// standing for a fixed view. Positions on the screen are in half edges of the cube from its centre, x right and y up.

#include "camera.h"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <optional>

struct CubeFace
{
    CameraView view;
    const char *name;
    // in the map's axes: out of the cube, and what is up in the face's view
    Eigen::Vector3f normal, up;
    // what is right in the face's view
    Eigen::Vector3f right() const { return up.cross(normal); }
};

// the cube's centre to its corners, the most it can reach
constexpr float cube_radius = 1.7320508f;

const std::array<CubeFace, 6> &cube_faces();
// rotation: Camera::rotation()
bool face_visible(const CubeFace &face, const Eigen::Matrix3f &rotation);
// a point of the cube on the screen
Eigen::Vector2f on_screen(const Eigen::Vector3f &point, const Eigen::Matrix3f &rotation);
// its four corners on the screen: lower left, lower right, upper right and upper left as its view shows them
std::array<Eigen::Vector2f, 4> face_corners(const CubeFace &face, const Eigen::Matrix3f &rotation);
// the visible face at a point of the screen
std::optional<CameraView> face_at(const Eigen::Vector2f &point, const Eigen::Matrix3f &rotation);

// the largest of 1, 2 or 5 times a power of ten that isn't longer, for a scale bar
float nice_length(float longest);
