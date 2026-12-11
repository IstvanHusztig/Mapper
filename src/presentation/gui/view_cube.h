#pragma once

// The view cube's geometry (presentation layer), without ImGui, GLFW or OpenGL: a cube that turns with the map, each face
// standing for a fixed view and each corner, which is cut, for the isometric view from there. Positions on the screen are in half edges of the cube from its centre, x right and y up.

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

// how much of an edge the cut takes at either end
constexpr float corner_cut = 0.45f;
// the cube's centre to the ends of a cut, the most it can reach
constexpr float cube_radius = 1.5174650f;

const std::array<CubeFace, 6> &cube_faces();
// rotation: Camera::rotation()
bool face_visible(const CubeFace &face, const Eigen::Matrix3f &rotation);
// a point of the cube on the screen
Eigen::Vector2f on_screen(const Eigen::Vector3f &point, const Eigen::Matrix3f &rotation);
// its outline on the screen, clockwise as its view shows it
std::array<Eigen::Vector2f, 8> face_outline(const CubeFace &face, const Eigen::Matrix3f &rotation);

// the cube's eight corners: -1 or 1 along each axis
const std::array<Eigen::Vector3f, 8> &cube_corners();
bool corner_visible(const Eigen::Vector3f &corner, const Eigen::Matrix3f &rotation);
// the cut's outline on the screen; clockwise where it is visible
std::array<Eigen::Vector2f, 3> corner_outline(const Eigen::Vector3f &corner, const Eigen::Matrix3f &rotation);

// a face or a corner
struct CubePart
{
    Eigen::Vector3f direction;      // the face's normal, or the corner
    std::optional<CameraView> view; // the face's
};
// the visible one at a point of the screen
std::optional<CubePart> part_at(const Eigen::Vector2f &point, const Eigen::Matrix3f &rotation);

// the largest of 1, 2 or 5 times a power of ten that isn't longer, for a scale bar
float nice_length(float longest);
