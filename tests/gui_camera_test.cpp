#include <doctest/doctest.h>

#include "camera.h"

#include <Eigen/Geometry>

#include <cmath>

// The GUI's camera without a display: the fixed views, the projections, the transitions, the point under a pixel.

namespace
{
    // runs a transition to its end, as the frame loop does
    void finish(Camera &camera)
    {
        for (int frame = 0; frame < 1000 && camera.in_transition(); frame++)
            camera.update(0.016f);
        REQUIRE_FALSE(camera.in_transition());
    }

    Camera looking(CameraView view)
    {
        Camera camera;
        camera.look(view);
        finish(camera);
        return camera;
    }

    // where a point of the map is on a screen of 800 x 600 pixels, the origin top left
    Eigen::Vector2f pixel(const Camera &camera, const Eigen::Vector3f &point)
    {
        const Eigen::Vector4f clip = camera.projection(800.0f, 600.0f) * camera.view() * point.homogeneous();
        return {400.0f + 400.0f * clip.x() / clip.w(), 300.0f - 300.0f * clip.y() / clip.w()};
    }
}

TEST_CASE("gui camera: each fixed view looks along its axis")
{
    struct Expected
    {
        CameraView view;
        Eigen::Vector3f forward; // in the map
        Eigen::Vector3f up;
    };
    const float s = std::sqrt(0.5f), t = 35.264f * 3.14159265f / 180.0f;
    const Expected expected[] = {
        {CameraView::Front, {1, 0, 0}, {0, 0, 1}},
        {CameraView::Back, {-1, 0, 0}, {0, 0, 1}},
        {CameraView::Left, {0, -1, 0}, {0, 0, 1}},
        {CameraView::Right, {0, 1, 0}, {0, 0, 1}},
        {CameraView::Top, {0, 0, -1}, {1, 0, 0}},
        {CameraView::Bottom, {0, 0, 1}, {1, 0, 0}},
        {CameraView::Reset, {0, 0, -1}, {0, 1, 0}},
        {CameraView::Isometric, {std::sin(t) * s, -std::sin(t) * s, -std::cos(t)}, {std::cos(t) * s, -std::cos(t) * s, std::sin(t)}},
    };
    for (const Expected &e : expected)
    {
        CAPTURE(static_cast<int>(e.view));
        const Eigen::Matrix3f to_map = looking(e.view).rotation().transpose();
        CHECK((to_map * -Eigen::Vector3f::UnitZ() - e.forward).norm() < 1e-5f);
        CHECK((to_map * Eigen::Vector3f::UnitY() - e.up).norm() < 1e-5f);
    }
}

TEST_CASE("gui camera: the projections map a known point to the known pixel")
{
    // from above, 50 m over the origin, x to the right and y up
    Camera camera = looking(CameraView::Reset);
    const Eigen::Vector3f point(10.0f, 5.0f, 0.0f);

    SUBCASE("perspective")
    {
        // 60 degrees of height: 300 pixels are 50 m * tan(30 deg) = 28.8675 m, in both directions
        const Eigen::Vector2f p = pixel(camera, point);
        CHECK(p.x() == doctest::Approx(400.0 + 10.0 * 300.0 / 28.8675).epsilon(1e-5));
        CHECK(p.y() == doctest::Approx(300.0 - 5.0 * 300.0 / 28.8675).epsilon(1e-5));
        // nearer to the camera it is further from the centre
        CHECK(pixel(camera, point + Eigen::Vector3f(0, 0, 25)).x() == doctest::Approx(400.0 + 10.0 * 600.0 / 28.8675).epsilon(1e-5));
    }
    SUBCASE("orthographic")
    {
        // 10 m to either side of the centre: 40 pixels per metre, at any height of the point
        camera.toggle_orthographic();
        for (const float z : {0.0f, 25.0f})
        {
            const Eigen::Vector2f p = pixel(camera, point + Eigen::Vector3f(0, 0, z));
            CHECK(p.x() == doctest::Approx(800.0).epsilon(1e-5));
            CHECK(p.y() == doctest::Approx(100.0).epsilon(1e-5));
        }
        // one step of the wheel towards the map: a tenth less to either side
        camera.zoom(1.0f, false);
        CHECK(pixel(camera, point).x() == doctest::Approx(400.0 + 400.0 / 0.9).epsilon(1e-5));
    }
}

TEST_CASE("gui camera: a transition ends exactly at its target, and the user's move ends it at once")
{
    Camera camera;
    camera.set_rotation_center({3.0f, -4.0f, 1.0f});
    REQUIRE(camera.in_transition());
    camera.update(0.016f);
    CHECK(camera.in_transition());
    CHECK(camera.pose().rotation_center.x() > 0.0f);
    CHECK(camera.pose().rotation_center.x() < 3.0f);

    SUBCASE("left alone")
    {
        finish(camera);
        CHECK(camera.pose().rotation_center == Eigen::Vector3f(3.0f, -4.0f, 1.0f));
        CHECK(camera.pose().translation == Eigen::Vector3f(-3.0f, 4.0f, -50.0f));
        camera.look(CameraView::Top);
        finish(camera);
        CHECK(camera.pose().rotate_x_deg == 0.0f);
        CHECK(camera.pose().rotate_y_deg == 90.0f);
        // a fixed view keeps the place; only the reset goes back to the origin
        CHECK(camera.pose().rotation_center == Eigen::Vector3f(3.0f, -4.0f, 1.0f));
        camera.look(CameraView::Reset);
        finish(camera);
        CHECK(camera.pose().rotation_center == Eigen::Vector3f(0.0f, 0.0f, 0.0f));
        CHECK(camera.pose().translation == Eigen::Vector3f(0.0f, 0.0f, -50.0f));
    }
    SUBCASE("the user turns the view")
    {
        camera.drag_rotate(10.0f, 0.0f);
        CHECK_FALSE(camera.in_transition());
        CHECK(camera.pose().rotation_center == Eigen::Vector3f(3.0f, -4.0f, 1.0f));
        CHECK(camera.pose().rotate_y_deg == doctest::Approx(137.0f));
    }
}

TEST_CASE("gui camera: Lock Z keeps the map's z axis vertical on the screen")
{
    Camera camera;
    camera.set_lock_z(true);
    CHECK((camera.rotation() * Eigen::Vector3f::UnitZ() - Eigen::Vector3f::UnitY()).norm() < 1e-5f);
    camera.drag_rotate(35.0f, 80.0f);
    CHECK((camera.rotation() * Eigen::Vector3f::UnitZ() - Eigen::Vector3f::UnitY()).norm() < 1e-5f);
}

TEST_CASE("gui camera: the point on the ground under a pixel")
{
    Camera camera;
    for (const bool orthographic : {false, true})
    {
        CAPTURE(orthographic);
        if (orthographic)
            camera.toggle_orthographic();
        const Eigen::Vector3f point(2.0f, 1.0f, 0.0f);
        const Eigen::Vector2f p = pixel(camera, point);
        CHECK((camera.ground_point(p.x(), p.y(), 800.0f, 600.0f) - point).norm() < (orthographic ? 0.05f : 0.01f));
    }
    // a level line of sight never meets the ground: some finite point all the same
    const Camera level = looking(CameraView::Front);
    CHECK(level.ground_point(400.0f, 300.0f, 800.0f, 600.0f).allFinite());
}

TEST_CASE("gui camera: a place to check clicked in the list moves the view to it, from the distance asked")
{
    // per-term-probes 10.3: the view goes to the place, its direction kept
    Camera camera = looking(CameraView::Top);
    const float rotate_x = camera.pose().rotate_x_deg, rotate_y = camera.pose().rotate_y_deg;
    const Eigen::Vector3f place(120.0f, -40.0f, 3.0f);
    camera.focus(place, 35.0f);
    finish(camera);
    CHECK((camera.pose().rotation_center - place).norm() < 0.02f);
    CHECK(camera.pose().translation.z() == doctest::Approx(-35.0f).epsilon(0.001));
    CHECK(camera.pose().rotate_x_deg == doctest::Approx(rotate_x));
    CHECK(camera.pose().rotate_y_deg == doctest::Approx(rotate_y));
    // the place's centre is in the middle of the view
    const Eigen::Vector4f clip = camera.projection(800.0f, 600.0f) * camera.view() * place.homogeneous();
    CHECK(std::abs(clip.x() / clip.w()) < 0.01f);
    CHECK(std::abs(clip.y() / clip.w()) < 0.01f);
}
