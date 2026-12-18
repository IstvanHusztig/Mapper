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

TEST_CASE("gui camera: a place gone to becomes the rotation centre at the distance kept, the view moved as little as possible")
{
    // the user, 2026-12-17: going to a place jumped the view; keep the distance, move only as far as needed
    for (const bool orthographic : {false, true})
    {
        CAPTURE(orthographic);
        Camera camera = looking(CameraView::Top);
        if (orthographic)
            camera.toggle_orthographic();
        const float rotate_x = camera.pose().rotate_x_deg, rotate_y = camera.pose().rotate_y_deg;
        const auto distance_to_centre = [&] { return -(camera.view() * camera.pose().rotation_center.homogeneous()).z(); };
        const auto on_screen = [&](const Eigen::Vector3f &p) {
            const Eigen::Vector4f clip = camera.projection(800.0f, 600.0f) * camera.view() * p.homogeneous();
            return Eigen::Vector2f(clip.x(), clip.y()) / clip.w();
        };
        const float distance = distance_to_centre();

        // in view: it keeps its spot on the screen
        const Eigen::Vector3f near_place(5.0f, 3.0f, 0.0f);
        const Eigen::Vector2f before = on_screen(near_place);
        REQUIRE(before.cwiseAbs().maxCoeff() < 0.8f);
        camera.go_to(near_place, 800.0f, 600.0f);
        finish(camera);
        CHECK((camera.pose().rotation_center - near_place).norm() < 0.02f);
        CHECK(distance_to_centre() == doctest::Approx(distance).epsilon(0.001));
        CHECK((on_screen(near_place) - before).norm() < 0.01f);
        CHECK(camera.pose().rotate_x_deg == doctest::Approx(rotate_x));
        CHECK(camera.pose().rotate_y_deg == doctest::Approx(rotate_y));

        // far out of view: to the nearest spot just inside the margin, on its side, the distance kept
        const Eigen::Vector3f far_place(500.0f, 3.0f, 0.0f);
        const Eigen::Vector2f outside = on_screen(far_place);
        REQUIRE(outside.cwiseAbs().maxCoeff() > 1.0f);
        camera.go_to(far_place, 800.0f, 600.0f);
        finish(camera);
        const Eigen::Vector2f now = on_screen(far_place);
        CHECK(now.cwiseAbs().maxCoeff() == doctest::Approx(0.8f).epsilon(0.01));
        CHECK(now.dot(outside) > 0.0f); // on the side it was
        CHECK(distance_to_centre() == doctest::Approx(distance).epsilon(0.001));
    }
}

TEST_CASE("gui camera: a new rotation point keeps the picture where it is, and the view then turns around it")
{
    // the user, 2026-12-17: picking a rotation point moved the map away
    Camera camera;
    camera.drag_rotate(40.0f, -15.0f);
    camera.drag_shift(30.0f, 12.0f, 1080.0f);
    const Eigen::Vector3f pivot(7.0f, -2.0f, 3.0f);
    const auto eye = [&](const Eigen::Vector3f &p) { return Eigen::Vector3f((camera.view() * p.homogeneous()).head<3>()); };
    const std::array<Eigen::Vector3f, 3> points{Eigen::Vector3f(0.0f, 0.0f, 0.0f), Eigen::Vector3f(10.0f, 5.0f, -1.0f), pivot};
    std::array<Eigen::Vector3f, 3> before;
    for (std::size_t k = 0; k < points.size(); k++)
        before[k] = eye(points[k]);
    camera.pivot_at(pivot);
    CHECK_FALSE(camera.in_transition());
    CHECK(camera.pose().rotation_center == pivot);
    for (std::size_t k = 0; k < points.size(); k++)
        CHECK((eye(points[k]) - before[k]).norm() < 1e-4f);
    camera.drag_rotate(25.0f, 10.0f);
    CHECK((eye(pivot) - before[2]).norm() < 1e-4f); // the point turned around stays put
    CHECK((eye(points[1]) - before[1]).norm() > 0.1f);
}

TEST_CASE("gui camera: what the right button grabs stays under the mouse, however near the rotation point is")
{
    // the user, 2026-12-18: "the view moves slower than I drag the mouse"
    constexpr float width = 1920.0f, height = 1080.0f;
    Camera camera;
    camera.zoom(-camera.pose().translation.z() - 1.0f, false); // 1 m from the rotation point
    REQUIRE(camera.pose().translation.z() == doctest::Approx(-1.0f));
    const auto seen = [&](const Eigen::Vector3f &p) {
        const Eigen::Vector4f clip = camera.projection(width, height) * camera.view() * p.homogeneous();
        return Eigen::Vector3f(0.5f * width * (1.0f + clip.x() / clip.w()), 0.5f * height * (1.0f - clip.y() / clip.w()), 0.5f * (1.0f + clip.z() / clip.w()));
    };
    for (const float away_m : {0.5f, 20.0f, 150.0f})
    {
        CAPTURE(away_m);
        const Eigen::Vector3f place = (camera.view().inverse() * Eigen::Vector4f(0.1f * away_m, -0.2f * away_m, -away_m, 1.0f)).head<3>();
        const Eigen::Vector3f before = seen(place);
        CHECK(Camera::distance_of_depth(before.z()) == doctest::Approx(away_m).epsilon(0.02)); // as the drawn depth gives it
        camera.grab(away_m);
        camera.drag_shift(40.0f, -25.0f, height);
        CHECK(seen(place).x() - before.x() == doctest::Approx(40.0f).epsilon(0.01));
        CHECK(seen(place).y() - before.y() == doctest::Approx(-25.0f).epsilon(0.01));
    }
    // the wheel turned within the drag: 3 m nearer, it still stays under the mouse
    {
        const Eigen::Vector3f place = (camera.view().inverse() * Eigen::Vector4f(1.0f, 1.0f, -20.0f, 1.0f)).head<3>();
        camera.grab(20.0f);
        camera.zoom(3.0f, false);
        const float before = seen(place).x();
        camera.drag_shift(40.0f, 0.0f, height);
        CHECK(seen(place).x() - before == doctest::Approx(40.0f).epsilon(0.01));
        camera.zoom(-3.0f, false); // back to 1 m from the rotation point
    }
    // nothing under the mouse: never slower than 5 m away from the rotation point
    camera.grab(std::nullopt);
    const float x = camera.pose().translation.x();
    camera.drag_shift(height, 0.0f, height);
    CHECK(camera.pose().translation.x() - x == doctest::Approx(2.0f * std::tan(0.5235988f) * Camera::least_grab_m).epsilon(0.01));
}
