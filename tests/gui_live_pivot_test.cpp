#include <doctest/doctest.h>

#include "camera.h"
#include "live_pivot.h"

#include <Eigen/Geometry>

// The rotation point in the live preview (per-term-probes 10.6r), without a display: it moves with the red cross, the
// run's last finished pose, stays while held, and the picture does not jump when it moves.

namespace
{
    LivePivotFrame live_at(const Eigen::Vector3f &red_cross, const Eigen::Vector3f &rotation_center)
    {
        LivePivotFrame frame;
        frame.live = true;
        frame.red_cross = red_cross;
        frame.rotation_center = rotation_center;
        return frame;
    }

    // where a point of the map is on a screen of 800 x 600 pixels, the origin top left
    Eigen::Vector2f pixel(const Camera &camera, const Eigen::Vector3f &point)
    {
        const Eigen::Vector4f clip = camera.projection(800.0f, 600.0f) * camera.view() * point.homogeneous();
        return {400.0f + 400.0f * clip.x() / clip.w(), 300.0f - 300.0f * clip.y() / clip.w()};
    }
}

TEST_CASE("gui live pivot: the rotation point moves with the red cross")
{
    const Eigen::Vector3f cross(3.0f, -2.0f, 1.0f);
    const auto point = live_pivot(live_at(cross, Eigen::Vector3f::Zero()));
    REQUIRE(point);
    CHECK(*point == cross);
    CHECK_FALSE(live_pivot(live_at(cross, cross))); // already there
}

TEST_CASE("gui live pivot: the point stays during a turn, outside the live preview and before the first window")
{
    LivePivotFrame frame = live_at({1.0f, 2.0f, 3.0f}, Eigen::Vector3f::Zero());
    frame.held = true;
    CHECK_FALSE(live_pivot(frame));
    frame = live_at({1.0f, 2.0f, 3.0f}, Eigen::Vector3f::Zero());
    frame.live = false;
    CHECK_FALSE(live_pivot(frame));
    frame = live_at({1.0f, 2.0f, 3.0f}, Eigen::Vector3f::Zero());
    frame.red_cross.reset();
    CHECK_FALSE(live_pivot(frame));
}

TEST_CASE("gui live pivot: the picture does not jump when the point moves, and a turn goes about the red cross")
{
    Camera camera;
    const Eigen::Vector3f cross(2.0f, -1.0f, 0.5f), elsewhere(-4.0f, 3.0f, 2.0f);
    const Eigen::Vector2f cross_before = pixel(camera, cross), elsewhere_before = pixel(camera, elsewhere);
    const auto point = live_pivot(live_at(cross, camera.pose().rotation_center));
    REQUIRE(point);
    camera.pivot_at(*point);
    CHECK((pixel(camera, elsewhere) - elsewhere_before).norm() < 0.01f);
    camera.drag_rotate(40.0f, 15.0f);
    CHECK((pixel(camera, cross) - cross_before).norm() < 0.05f);
}
