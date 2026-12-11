#include <doctest/doctest.h>

#include "view_cube.h"

#include <Eigen/Geometry>

#include <cmath>
#include <optional>
#include <string>

// The view cube: each face is the fixed view of its name, each corner the view from there, and it stays in its corner of
// the view.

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
        for (const Eigen::Vector2f &at : {Eigen::Vector2f(0.0f, 0.0f), Eigen::Vector2f(0.95f, -0.5f)})
        {
            const std::optional<CubePart> part = part_at(at, rotation);
            REQUIRE(part.has_value());
            CHECK(part->view == face.view);
        }
        CHECK_FALSE(part_at({1.1f, 0.0f}, rotation).has_value());
        // the cut corner: on the screen at its place, and not the face's
        const std::optional<CubePart> corner = part_at({0.85f, -0.85f}, rotation);
        REQUIRE(corner.has_value());
        CHECK_FALSE(corner->view.has_value());
        CHECK((corner->direction - (face.normal + face.right() - face.up)).norm() < 1e-4f);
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
                for (const Eigen::Vector2f &end : face_outline(face, rotation))
                    REQUIRE(end.norm() <= cube_radius * 1.0001f);
                if (!face_visible(face, rotation))
                    continue;
                const std::optional<CubePart> part = part_at(on_screen(face.normal, rotation), rotation);
                REQUIRE(part.has_value());
                REQUIRE(part->view == face.view);
            }
            for (const Eigen::Vector3f &corner : cube_corners())
            {
                if (!corner_visible(corner, rotation))
                    continue;
                // clockwise, as it is filled, and found at its middle
                const std::array<Eigen::Vector2f, 3> p = corner_outline(corner, rotation);
                const Eigen::Vector2f a = p[1] - p[0], b = p[2] - p[0];
                REQUIRE(a.x() * b.y() - a.y() * b.x() < 0.0f);
                const std::optional<CubePart> part = part_at((p[0] + p[1] + p[2]) / 3.0f, rotation);
                REQUIRE(part.has_value());
                REQUIRE((part->direction - corner).norm() < 1e-4f);
            }
        }
    const Eigen::Matrix3f isometric = rotation_of(CameraView::Isometric);
    int visible = 0;
    for (const CubeFace &face : cube_faces())
        visible += face_visible(face, isometric);
    CHECK(visible == 3);
}

TEST_CASE("gui view cube: a corner's view is from that corner, upright, with its three faces turned alike")
{
    for (const CameraView start : {CameraView::Reset, CameraView::Left, CameraView::Bottom, CameraView::Isometric})
        for (const Eigen::Vector3f &corner : cube_corners())
        {
            CAPTURE(corner.x());
            CAPTURE(corner.y());
            CAPTURE(corner.z());
            Camera camera;
            for (const bool turned : {false, true})
            {
                if (turned)
                    camera.look_from(corner);
                else
                    camera.look(start);
                for (int frame = 0; frame < 1000 && camera.in_transition(); frame++)
                    camera.update(0.016f);
                REQUIRE_FALSE(camera.in_transition());
            }
            const Eigen::Matrix3f rotation = camera.rotation();
            CHECK((rotation * corner.normalized() - Eigen::Vector3f::UnitZ()).norm() < 1e-3f);
            const Eigen::Vector3f up = rotation * Eigen::Vector3f::UnitZ();
            CHECK(std::abs(up.x()) < 1e-3f);
            CHECK(up.y() > 0.5f);
            int visible = 0;
            for (const CubeFace &face : cube_faces())
            {
                if (!face_visible(face, rotation))
                    continue;
                visible++;
                CHECK((rotation * face.normal).z() == doctest::Approx(1.0 / std::sqrt(3.0)).epsilon(0.001));
            }
            CHECK(visible == 3);
            const std::optional<CubePart> middle = part_at({0.0f, 0.0f}, rotation);
            REQUIRE(middle.has_value());
            CHECK((middle->direction - corner).norm() < 1e-4f);
        }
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
