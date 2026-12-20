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

TEST_CASE("gui picking: the nodes near the cursor come nearest first, one per pixel, the first being the picked one")
{
    const Eigen::Matrix4f m = from_above();
    // two nodes at one pixel (the higher one nearer to the camera), one beside them, one out of reach
    const Scene scene = scene_of({{0.8f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 20.0f}, {30.0f, 0.0f, 0.0f}});
    const Eigen::Vector2f middle(width / 2, height / 2);
    const std::vector<NodePick> nodes = nodes_near(scene, m, width, height, middle, 10.0f);
    REQUIRE(nodes.size() == 2);
    CHECK(nodes[0].node == 2);
    CHECK(nodes[1].node == 0);
    const auto pick = pick_node(scene, m, width, height, middle, 10.0f);
    REQUIRE(pick);
    CHECK(pick->node == nodes[0].node);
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
