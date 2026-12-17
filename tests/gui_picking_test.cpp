#include <doctest/doctest.h>

#include "camera.h"
#include "picking.h"

#include <initializer_list>

// Picking a node of a trajectory with the mouse.

namespace
{
    constexpr float width = 800.0f, height = 600.0f;

    // from 50 m above the map's origin, which is in the view's middle
    Eigen::Matrix4f from_above()
    {
        Camera camera;
        camera.look(CameraView::Reset);
        for (int k = 0; k < 2000 && camera.in_transition(); k++)
            camera.update(0.1f);
        REQUIRE(!camera.in_transition());
        return camera.projection(width, height) * camera.view();
    }

    Scene scene_of(std::initializer_list<Eigen::Vector3f> nodes)
    {
        Scene scene;
        scene.sessions.resize(1);
        for (const Eigen::Vector3f &p : nodes)
            scene.sessions[0].add_node({p, 0});
        return scene;
    }
}

TEST_CASE("gui picking: the nearer of two near nodes, and none beyond the radius")
{
    const Eigen::Matrix4f m = from_above();
    const Scene scene = scene_of({{0.0f, 0.0f, 0.0f}, {0.8f, 0.0f, 0.0f}});
    const auto a = pixel_of({0.0f, 0.0f, 0.0f}, m, width, height), b = pixel_of({0.8f, 0.0f, 0.0f}, m, width, height);
    REQUIRE(a);
    REQUIRE(b);
    CHECK((*a - Eigen::Vector2f(width / 2, height / 2)).norm() < 0.1f);
    const float gap = (*b - *a).norm();
    REQUIRE(gap > 5.0f);
    REQUIRE(gap < 10.0f); // between the two, both are within the radius

    const auto at = [&](float share) { return pick_node(scene, m, width, height, *a + share * (*b - *a), 10.0f); };
    REQUIRE(at(0.2f));
    CHECK(at(0.2f)->node == 0);
    REQUIRE(at(0.8f));
    CHECK(at(0.8f)->node == 1);
    const Eigen::Vector2f away = (*a - *b).normalized();
    CHECK(pick_node(scene, m, width, height, *a + 9.5f * away, 10.0f));
    CHECK(!pick_node(scene, m, width, height, *a + 10.5f * away, 10.0f));
}

TEST_CASE("gui picking: a node behind the camera is never picked; of two at one pixel the nearer to the camera is")
{
    const Eigen::Matrix4f m = from_above();
    const Eigen::Vector2f middle(width / 2, height / 2);
    CHECK(!pixel_of({0.0f, 0.0f, 60.0f}, m, width, height));
    CHECK(!pick_node(scene_of({{0.0f, 0.0f, 60.0f}}), m, width, height, middle, 10.0f));
    const auto pick = pick_node(scene_of({{0.0f, 0.0f, 60.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 20.0f}}), m, width, height, middle, 10.0f);
    REQUIRE(pick);
    CHECK(pick->node == 2);
}

TEST_CASE("gui picking: where a session is placed, and not in a hidden one")
{
    const Eigen::Matrix4f m = from_above();
    Scene scene = scene_of({{0.0f, 0.0f, 0.0f}});
    scene.sessions.push_back(scene.sessions[0]);
    scene.sessions[1].placement.translate(Eigen::Vector3f(5.0f, 0.0f, 0.0f));
    const auto aside = pixel_of({5.0f, 0.0f, 0.0f}, m, width, height);
    REQUIRE(aside);
    scene.pick = pick_node(scene, m, width, height, *aside, 10.0f);
    REQUIRE(scene.pick);
    CHECK(scene.pick->session == 1);
    CHECK(scene.picked_session() == &scene.sessions[1]);
    scene.sessions[1].shown = false;
    CHECK(!pick_node(scene, m, width, height, *aside, 10.0f));
    CHECK(scene.picked_session() == nullptr);
}

namespace
{
    CloudPoint cloud_point(const Eigen::Vector3f &p, float time_s, std::uint8_t coarser = 255)
    {
        CloudPoint point{};
        point.position = p;
        point.time_s = time_s;
        point.coarser = coarser;
        return point;
    }
}

TEST_CASE("gui picking: a cloud point, the nearer of two at one pixel; nothing on an empty pixel or a hidden cloud")
{
    const Eigen::Matrix4f m = from_above(); // looking down: a higher point is nearer to the camera
    Scene scene;
    scene.sessions.resize(1);
    Session &session = scene.sessions[0];
    session.add_point(cloud_point({0.0f, 0.0f, 0.0f}, 1.0f));
    session.add_point(cloud_point({0.0f, 0.0f, 2.0f}, 2.0f)); // above the first: the same pixel, nearer
    session.add_point(cloud_point({0.0f, 0.0f, -3.0f}, 3.0f));
    const auto at = pixel_of({0.0f, 0.0f, 0.0f}, m, width, height);
    REQUIRE(at);
    const DrawnCloud drawn;
    const auto hit = pick_point(scene, drawn, m, width, height, *at, 4.0f);
    REQUIRE(hit);
    CHECK(hit->time_s == 2.0f);
    CHECK(hit->position.z() == doctest::Approx(2.0f));
    CHECK(hit->session == 0);

    // an empty pixel
    CHECK_FALSE(pick_point(scene, drawn, m, width, height, *at + Eigen::Vector2f(40.0f, 0.0f), 4.0f));
    // the toolbar's Cloud off, or the session hidden
    CHECK_FALSE(pick_point(scene, DrawnCloud{0, false}, m, width, height, *at, 4.0f));
    session.shown = false;
    CHECK_FALSE(pick_point(scene, drawn, m, width, height, *at, 4.0f));
    session.shown = true;

    // the session's placement applies: moved 5 m east, the hit is there, and its position is the drawn one
    session.placement = Eigen::Translation3f(5.0f, 0.0f, 0.0f) * Eigen::Affine3f::Identity();
    const auto moved = pixel_of({5.0f, 0.0f, 0.0f}, m, width, height);
    REQUIRE(moved);
    const auto there = pick_point(scene, drawn, m, width, height, *moved, 4.0f);
    REQUIRE(there);
    CHECK(there->position.x() == doctest::Approx(5.0f));
    CHECK_FALSE(pick_point(scene, drawn, m, width, height, *at, 4.0f));
}

TEST_CASE("gui picking: only the points drawn: the overview's level, a loaded section and the overview's points it replaces")
{
    const Eigen::Matrix4f m = from_above();
    Scene scene;
    scene.sessions.resize(1);
    Session &session = scene.sessions[0];
    session.add_point(cloud_point({0.0f, 0.0f, 1.0f}, 1.0f, 0)); // on the finest level only
    session.add_point(cloud_point({0.0f, 0.0f, 0.0f}, 5.0f, 2));
    const auto at = pixel_of({0.0f, 0.0f, 0.0f}, m, width, height);
    REQUIRE(at);
    CHECK(pick_point(scene, DrawnCloud{0, true}, m, width, height, *at, 4.0f)->time_s == 1.0f);
    CHECK(pick_point(scene, DrawnCloud{1, true}, m, width, height, *at, 4.0f)->time_s == 5.0f); // the finer one not drawn
    CHECK_FALSE(pick_point(scene, DrawnCloud{3, true}, m, width, height, *at, 4.0f));

    // a section loaded over 0.5-1.5 s: the overview's point at 1 s gives way to it, the section's point is hit
    SectionCloud section;
    section.id = 1;
    section.from_s = 0.5f;
    section.to_s = 1.5f;
    section.points.push_back(cloud_point({0.0f, 0.0f, 0.5f}, 1.2f, 0));
    session.add_section(std::move(section));
    CHECK(pick_point(scene, DrawnCloud{0, true}, m, width, height, *at, 4.0f)->time_s == 1.2f);
    CHECK(pick_point(scene, DrawnCloud{3, true}, m, width, height, *at, 4.0f)->time_s == 1.2f); // a section is drawn whole
}
