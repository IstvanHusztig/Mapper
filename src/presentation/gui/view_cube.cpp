#include "view_cube.h"

#include <Eigen/LU>

#include <cmath>

const std::array<CubeFace, 6> &cube_faces()
{
    static const Eigen::Vector3f x = Eigen::Vector3f::UnitX(), y = Eigen::Vector3f::UnitY(), z = Eigen::Vector3f::UnitZ();
    // the front view looks along the map's x axis, so it sees the cube's face at -x
    static const std::array<CubeFace, 6> faces = {CubeFace{CameraView::Front, "FRONT", -x, z}, CubeFace{CameraView::Back, "BACK", x, z},
                                                  CubeFace{CameraView::Left, "LEFT", y, z},    CubeFace{CameraView::Right, "RIGHT", -y, z},
                                                  CubeFace{CameraView::Top, "TOP", z, x},      CubeFace{CameraView::Bottom, "BOTTOM", -z, x}};
    return faces;
}

bool face_visible(const CubeFace &face, const Eigen::Matrix3f &rotation)
{
    return (rotation * face.normal).z() > 0.02f;
}

Eigen::Vector2f on_screen(const Eigen::Vector3f &point, const Eigen::Matrix3f &rotation)
{
    return (rotation * point).head<2>();
}

std::array<Eigen::Vector2f, 4> face_corners(const CubeFace &face, const Eigen::Matrix3f &rotation)
{
    const Eigen::Vector3f right = face.right();
    return {on_screen(face.normal - right - face.up, rotation), on_screen(face.normal + right - face.up, rotation),
            on_screen(face.normal + right + face.up, rotation), on_screen(face.normal - right + face.up, rotation)};
}

std::optional<CameraView> face_at(const Eigen::Vector2f &point, const Eigen::Matrix3f &rotation)
{
    for (const CubeFace &face : cube_faces())
    {
        if (!face_visible(face, rotation))
            continue;
        // the point in the face's own directions, -1 to 1 within it
        Eigen::Matrix2f edges;
        edges << on_screen(face.right(), rotation), on_screen(face.up, rotation);
        const Eigen::Vector2f in_face = edges.inverse() * (point - on_screen(face.normal, rotation));
        if (std::abs(in_face.x()) <= 1.0f && std::abs(in_face.y()) <= 1.0f)
            return face.view;
    }
    return std::nullopt;
}

float nice_length(float longest)
{
    const float power = std::pow(10.0f, std::floor(std::log10(longest)));
    const float times = longest / power * 1.0001f; // 2 in floating point may be a little less
    return power * (times < 2.0f ? 1.0f : times < 5.0f ? 2.0f : 5.0f);
}
