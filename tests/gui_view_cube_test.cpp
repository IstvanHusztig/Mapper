#include <doctest/doctest.h>

#include "view_cube.h"

#include <Eigen/Geometry>

#include <string>

// The view cube: each face is the fixed view of its name, and stays in its corner.

namespace
{
    Eigen::Matrix3f rotation_of(CameraView view)
    {
        Camera camera;
        camera.look(view);
        for (int frame = 0; frame < 1000 && camera.in_transition(); frame++)
            camera.update(0.016f);
        REQUIRE_FALSE(camera.in_transition());
        return camera.rotation();
    }
}

TEST_CASE("gui view cube: a face's view shows that face alone, upright")
{
    for (const CubeFace &face : cube_faces())
    {
        CAPTURE(std::string(face.name));
        const Eigen::Matrix3f rotation = rotation_of(face.view);
        CHECK((rotation * face.normal - Eigen::Vector3f::UnitZ()).norm() < 1e-4f);
        CHECK((rotation * face.up - Eigen::Vector3f::UnitY()).norm() < 1e-4f);
        CHECK((rotation * face.right() - Eigen::Vector3f::UnitX()).norm() < 1e-4f);
        int visible = 0;
        for (const CubeFace &other : cube_faces())
            visible += face_visible(other, rotation);
        CHECK(visible == 1);
        CHECK(face_at({0.0f, 0.0f}, rotation) == face.view);
        CHECK(face_at({0.9f, -0.9f}, rotation) == face.view);
        CHECK_FALSE(face_at({1.1f, 0.0f}, rotation).has_value());
        const std::array<Eigen::Vector2f, 4> corners = face_corners(face, rotation);
        CHECK((corners[0] - Eigen::Vector2f(-1.0f, -1.0f)).norm() < 1e-4f);
        CHECK((corners[2] - Eigen::Vector2f(1.0f, 1.0f)).norm() < 1e-4f);
    }
}

TEST_CASE("gui view cube: from a corner three faces, each found at its middle; nothing reaches beyond the radius")
{
    for (int turn = 0; turn < 72; turn++)
        for (int tilt = -170; tilt <= 170; tilt += 20)
        {
            CAPTURE(turn);
            CAPTURE(tilt);
            const float deg = 3.14159265f / 180.0f;
            const Eigen::Matrix3f rotation = (Eigen::AngleAxisf(tilt * deg, Eigen::Vector3f::UnitX()) * Eigen::AngleAxisf((turn * 5 + 2) * deg, Eigen::Vector3f::UnitZ())).toRotationMatrix();
            for (const CubeFace &face : cube_faces())
            {
                for (const Eigen::Vector2f &corner : face_corners(face, rotation))
                    REQUIRE(corner.norm() <= cube_radius * 1.0001f);
                if (face_visible(face, rotation))
                    REQUIRE(face_at(on_screen(face.normal, rotation), rotation) == face.view);
            }
        }
    const Eigen::Matrix3f isometric = rotation_of(CameraView::Isometric);
    int visible = 0;
    for (const CubeFace &face : cube_faces())
        visible += face_visible(face, isometric);
    CHECK(visible == 3);
}

TEST_CASE("gui scale bar: 1, 2 or 5 times a power of ten")
{
    CHECK(nice_length(0.7f) == doctest::Approx(0.5f));
    CHECK(nice_length(1.0f) == doctest::Approx(1.0f));
    CHECK(nice_length(1.99f) == doctest::Approx(1.0f));
    CHECK(nice_length(2.0f) == doctest::Approx(2.0f));
    CHECK(nice_length(49.0f) == doctest::Approx(20.0f));
    CHECK(nice_length(50.0f) == doctest::Approx(50.0f));
    CHECK(nice_length(730.0f) == doctest::Approx(500.0f));
}

TEST_CASE("gui camera: metres per pixel in orthographic projection")
{
    Camera camera;
    camera.toggle_orthographic();
    const float metres = camera.metres_per_pixel(800.0f);
    // two points that far apart are one pixel apart in a view of 800 pixels
    const Eigen::Matrix4f to_clip = camera.projection(800.0f, 600.0f);
    CHECK(to_clip(0, 0) * metres * 400.0f == doctest::Approx(1.0f));
    camera.zoom(1.0f, false);
    CHECK(camera.metres_per_pixel(800.0f) < metres);
}
