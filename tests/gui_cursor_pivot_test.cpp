#include <doctest/doctest.h>

#include "camera.h"
#include "cursor_pivot.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <vector>

// The rotation point under the cursor in the live preview (per-term-probes 10.6r), without a display: which depth it
// takes, where it lies, when it stays, and that the picture does not jump when it changes.

namespace
{
    constexpr float width = 800.0f, height = 600.0f;

    // a block of the whole view with nothing drawn
    DepthBlock empty_view()
    {
        DepthBlock block;
        block.width = static_cast<int>(width);
        block.height = static_cast<int>(height);
        block.depths.assign(static_cast<std::size_t>(block.width) * static_cast<std::size_t>(block.height), 1.0f);
        return block;
    }

    void draw(DepthBlock &block, int x, int y, float depth)
    {
        block.depths[static_cast<std::size_t>(y - block.top) * static_cast<std::size_t>(block.width) + static_cast<std::size_t>(x - block.left)] = depth;
    }

    // the part of the view within reach of the cursor, as Renderer::depths_around cuts it
    DepthBlock around(const DepthBlock &view, const Eigen::Vector2f &cursor, int reach)
    {
        const int x = static_cast<int>(cursor.x()), y = static_cast<int>(cursor.y());
        DepthBlock block;
        block.left = std::max(x - reach, 0);
        block.top = std::max(y - reach, 0);
        block.width = std::min(x + reach, view.width - 1) - block.left + 1;
        block.height = std::min(y + reach, view.height - 1) - block.top + 1;
        for (int r = 0; r < block.height; r++)
            for (int c = 0; c < block.width; c++)
                block.depths.push_back(view.at(block.left + c, block.top + r));
        return block;
    }

    Eigen::Vector2f pixel(const Eigen::Matrix4f &map_to_clip, const Eigen::Vector3f &point)
    {
        const Eigen::Vector4f clip = map_to_clip * point.homogeneous();
        return {width / 2.0f * (1.0f + clip.x() / clip.w()), height / 2.0f * (1.0f - clip.y() / clip.w())};
    }

    float depth_of(const Eigen::Matrix4f &map_to_clip, const Eigen::Vector3f &point)
    {
        const Eigen::Vector4f clip = map_to_clip * point.homogeneous();
        return 0.5f * clip.z() / clip.w() + 0.5f;
    }

    CursorPivotFrame live_frame(const Camera &camera, const Eigen::Vector2f &cursor)
    {
        CursorPivotFrame frame;
        frame.cursor = cursor;
        frame.live = true;
        frame.map_to_clip = camera.projection(width, height) * camera.view();
        frame.width = width;
        frame.height = height;
        return frame;
    }
}

TEST_CASE("gui cursor pivot: a surface under the cursor gives its depth, the nearest of it within reach")
{
    DepthBlock view = empty_view();
    const Eigen::Vector2f cursor(400.5f, 300.5f);
    draw(view, 403, 302, 0.7f);
    draw(view, 398, 299, 0.6f); // nearer to the eye, also under the cursor
    draw(view, 420, 300, 0.1f); // nearer still, but 20 px away
    CHECK(cursor_depth(view, cursor, 6) == doctest::Approx(0.6f));
}

TEST_CASE("gui cursor pivot: with nothing under the cursor, the drawn pixel nearest to it on the screen")
{
    DepthBlock view = empty_view();
    const Eigen::Vector2f cursor(400.5f, 300.5f);
    draw(view, 430, 300, 0.9f); // 30 px away
    draw(view, 400, 350, 0.1f); // 50 px away, nearer to the eye
    CHECK(cursor_depth(view, cursor, 6) == doctest::Approx(0.9f));
    CHECK_FALSE(cursor_depth(empty_view(), cursor, 6));
}

TEST_CASE("gui cursor pivot: the point lies under the cursor at the depth found")
{
    Camera camera;
    const Eigen::Matrix4f map_to_clip = camera.projection(width, height) * camera.view();
    const Eigen::Vector3f surface(3.0f, -2.0f, 1.5f);
    const Eigen::Vector2f at = pixel(map_to_clip, surface);
    const Eigen::Vector3f found = unproject(map_to_clip, at, depth_of(map_to_clip, surface), width, height);
    CHECK((found - surface).norm() < 0.02f); // 50 m away a float depth near 1 is good to millimetres
}

TEST_CASE("gui cursor pivot: the blocks are read wider until one holds something drawn; the point is that surface's place")
{
    Camera camera;
    const Eigen::Matrix4f map_to_clip = camera.projection(width, height) * camera.view();
    const Eigen::Vector3f surface(1.0f, 1.0f, 0.0f);
    const Eigen::Vector2f on_surface = pixel(map_to_clip, surface);
    DepthBlock view = empty_view();
    draw(view, static_cast<int>(on_surface.x()), static_cast<int>(on_surface.y()), depth_of(map_to_clip, surface));

    SUBCASE("on the surface: the first block, the surface's place")
    {
        std::vector<int> read;
        const auto point = cursor_pivot(live_frame(camera, on_surface), [&](int reach) {
            read.push_back(reach);
            return around(view, on_surface, reach);
        });
        REQUIRE(point);
        CHECK((*point - surface).norm() < 0.05f);
        CHECK(read == std::vector<int>{6});
    }
    SUBCASE("100 px beside it: the whole view is read, the point under the cursor at the surface's depth")
    {
        const Eigen::Vector2f beside = on_surface + Eigen::Vector2f(100.0f, 0.0f);
        std::vector<int> read;
        const auto point = cursor_pivot(live_frame(camera, beside), [&](int reach) {
            read.push_back(reach);
            return around(view, beside, reach);
        });
        REQUIRE(point);
        CHECK(read == std::vector<int>{6, 64, 800});
        CHECK((pixel(map_to_clip, *point) - beside).norm() < 0.05f);
        CHECK(depth_of(map_to_clip, *point) == doctest::Approx(depth_of(map_to_clip, surface)).epsilon(1e-5));
    }
    SUBCASE("nothing drawn in the view: the point stays")
    {
        CHECK_FALSE(cursor_pivot(live_frame(camera, on_surface), [&](int reach) { return around(empty_view(), on_surface, reach); }));
    }
}

TEST_CASE("gui cursor pivot: the point stays during a turn, outside the live preview, in orthographic projection and without a cursor")
{
    Camera camera;
    int reads = 0;
    const auto read = [&](int) {
        reads++;
        return empty_view();
    };
    CursorPivotFrame frame = live_frame(camera, {400.0f, 300.0f});
    frame.held = true;
    CHECK_FALSE(cursor_pivot(frame, read));
    frame = live_frame(camera, {400.0f, 300.0f});
    frame.live = false;
    CHECK_FALSE(cursor_pivot(frame, read));
    frame = live_frame(camera, {400.0f, 300.0f});
    frame.orthographic = true;
    CHECK_FALSE(cursor_pivot(frame, read));
    frame = live_frame(camera, {400.0f, 300.0f});
    frame.cursor.reset();
    CHECK_FALSE(cursor_pivot(frame, read));
    CHECK(reads == 0); // the card is not waited for
}

TEST_CASE("gui cursor pivot: the picture does not jump when the point changes")
{
    Camera camera;
    const Eigen::Matrix4f before = camera.projection(width, height) * camera.view();
    const Eigen::Vector3f surface(2.0f, -1.0f, 0.5f), elsewhere(-4.0f, 3.0f, 2.0f);
    const Eigen::Vector2f on_surface = pixel(before, surface);
    DepthBlock view = empty_view();
    draw(view, static_cast<int>(on_surface.x()), static_cast<int>(on_surface.y()), depth_of(before, surface));
    const auto point = cursor_pivot(live_frame(camera, on_surface), [&](int reach) { return around(view, on_surface, reach); });
    REQUIRE(point);
    camera.pivot_at(*point);
    const Eigen::Matrix4f after = camera.projection(width, height) * camera.view();
    CHECK((camera.pose().rotation_center - *point).norm() < 1e-6f);
    CHECK((pixel(after, elsewhere) - pixel(before, elsewhere)).norm() < 0.01f);
    CHECK((pixel(after, *point) - on_surface).norm() < 0.05f);
    // and a turn now goes about it: the point keeps its place on the screen
    camera.drag_rotate(40.0f, 15.0f);
    const Eigen::Matrix4f turned = camera.projection(width, height) * camera.view();
    CHECK((pixel(turned, *point) - on_surface).norm() < 0.05f);
}
