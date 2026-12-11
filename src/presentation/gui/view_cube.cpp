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

std::array<Eigen::Vector2f, 8> face_outline(const CubeFace &face, const Eigen::Matrix3f &rotation)
{
    const Eigen::Vector3f right = face.right();
    const float in = 1.0f - corner_cut;
    const float at[8][2] = {{-in, 1}, {in, 1}, {1, in}, {1, -in}, {in, -1}, {-in, -1}, {-1, -in}, {-1, in}};
    std::array<Eigen::Vector2f, 8> outline;
    for (int k = 0; k < 8; k++)
        outline[k] = on_screen(face.normal + at[k][0] * right + at[k][1] * face.up, rotation);
    return outline;
}

const std::array<Eigen::Vector3f, 8> &cube_corners()
{
    static const std::array<Eigen::Vector3f, 8> corners = [] {
        std::array<Eigen::Vector3f, 8> c;
        for (int k = 0; k < 8; k++)
            c[k] = {k & 1 ? 1.0f : -1.0f, k & 2 ? 1.0f : -1.0f, k & 4 ? 1.0f : -1.0f};
        return c;
    }();
    return corners;
}

bool corner_visible(const Eigen::Vector3f &corner, const Eigen::Matrix3f &rotation)
{
    return (rotation * corner).z() > 0.02f;
}

std::array<Eigen::Vector2f, 3> corner_outline(const Eigen::Vector3f &corner, const Eigen::Matrix3f &rotation)
{
    // seen from outside, the cuts of the x, y and z edges run counterclockwise at 1, 1, 1 and the other way round after
    // each reflection
    const bool counterclockwise = corner.prod() > 0.0f;
    const int order[3] = {0, counterclockwise ? 2 : 1, counterclockwise ? 1 : 2};
    std::array<Eigen::Vector2f, 3> outline;
    for (int k = 0; k < 3; k++)
        outline[k] = on_screen(corner - corner_cut * corner[order[k]] * Eigen::Vector3f::Unit(order[k]), rotation);
    return outline;
}

std::optional<CubePart> part_at(const Eigen::Vector2f &point, const Eigen::Matrix3f &rotation)
{
    for (const Eigen::Vector3f &corner : cube_corners())
    {
        if (!corner_visible(corner, rotation))
            continue;
        // the point in the triangle's two edges from its first end
        const std::array<Eigen::Vector2f, 3> p = corner_outline(corner, rotation);
        Eigen::Matrix2f edges;
        edges << p[1] - p[0], p[2] - p[0];
        const Eigen::Vector2f in = edges.inverse() * (point - p[0]);
        if (in.x() >= 0.0f && in.y() >= 0.0f && in.sum() <= 1.0f)
            return CubePart{corner, std::nullopt};
    }
    for (const CubeFace &face : cube_faces())
    {
        if (!face_visible(face, rotation))
            continue;
        // the point in the face's own directions, -1 to 1 within it
        Eigen::Matrix2f edges;
        edges << on_screen(face.right(), rotation), on_screen(face.up, rotation);
        const Eigen::Vector2f in = (edges.inverse() * (point - on_screen(face.normal, rotation))).cwiseAbs();
        if (in.maxCoeff() <= 1.0f && in.sum() <= 2.0f - corner_cut)
            return CubePart{face.normal, face.view};
    }
    return std::nullopt;
}

float nice_length(float longest)
{
    const float power = std::pow(10.0f, std::floor(std::log10(longest)));
    const float times = longest / power * 1.0001f; // 2 in floating point may be a little less
    return power * (times < 2.0f ? 1.0f : times < 5.0f ? 2.0f : 5.0f);
}
