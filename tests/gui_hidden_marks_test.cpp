// The marks of sections and spots while points behind surfaces are hidden (per-term-probes 10.6p).

#include <doctest/doctest.h>

#include "camera.h"
#include "hidden_marks.h"
#include "picking.h"

#include <algorithm>

namespace
{
    constexpr float width = 800.0f, height = 600.0f;

    Camera from_above()
    {
        Camera camera;
        camera.look(CameraView::Reset);
        for (int k = 0; k < 2000 && camera.in_transition(); k++)
            camera.update(0.1f);
        REQUIRE(!camera.in_transition());
        return camera;
    }

    ScenePlace place_at(const Eigen::Vector3f &centre, bool located)
    {
        ScenePlace place;
        place.centre = centre;
        place.located = located;
        return place;
    }
}

TEST_CASE("hidden marks: a place moves towards the eye, in both projections")
{
    Camera camera = from_above(); // 50 m above the origin
    const Eigen::Vector3f raised = towards_eye(Eigen::Vector3f::Zero(), camera.view(), false, 0.15f);
    CHECK((raised - Eigen::Vector3f(0.0f, 0.0f, 0.15f)).norm() < 1e-3f);
    const Eigen::Vector3f aside(10.0f, 5.0f, 0.0f);
    CHECK((towards_eye(aside, camera.view(), true, 0.15f) - aside - Eigen::Vector3f(0.0f, 0.0f, 0.15f)).norm() < 1e-3f);
    // on its line of sight: the same pixel
    const Eigen::Matrix4f m = camera.projection(width, height) * camera.view();
    const auto before = pixel_of(aside, m, width, height), after = pixel_of(towards_eye(aside, camera.view(), false, 0.15f), m, width, height);
    REQUIRE(before);
    REQUIRE(after);
    CHECK((*before - *after).norm() < 0.05f);
}

TEST_CASE("hidden marks: a section's line has its own nodes only, and no gap on the screen")
{
    const Camera camera = from_above();
    const Eigen::Matrix4f m = camera.projection(width, height) * camera.view();
    Session session;
    for (const float x : {-5.0f, 0.0f, 4.0f, 4.1f, 9.0f})
        session.add_node({Eigen::Vector3f(x, 0.0f, 0.0f), 0});
    ScenePlace section;
    section.first_node = 1;
    section.last_node = 3;
    const std::vector<Eigen::Vector3f> line = section_line(session, section, m, width, height, 2.0f);
    REQUIRE(line.size() > 3);
    CHECK(line.front().x() == 0.0f);
    CHECK(line.back().x() == 4.1f);
    for (std::size_t k = 1; k < line.size(); k++)
        CHECK((*pixel_of(line[k], m, width, height) - *pixel_of(line[k - 1], m, width, height)).norm() < 2.1f);

    // a node behind the eye breaks the line, and is not in it
    Session behind;
    for (const float z : {0.0f, 60.0f, 1.0f})
        behind.add_node({Eigen::Vector3f(0.0f, 0.0f, z), 0});
    section.first_node = 0;
    section.last_node = 2;
    const std::vector<Eigen::Vector3f> broken = section_line(behind, section, m, width, height, 2.0f);
    REQUIRE(broken.size() == 2);
    CHECK(broken[1].z() == 1.0f);
}

TEST_CASE("hidden marks: the places a surface covers are hidden, one without a place in the map is not")
{
    Session session;
    session.placement.translation() = Eigen::Vector3f(1.0f, 0.0f, 0.0f);
    session.places = {place_at({0.0f, 0.0f, 0.0f}, true), place_at({5.0f, 0.0f, 0.0f}, true), place_at({5.0f, 0.0f, 0.0f}, false)};
    const std::vector<bool> hidden = hidden_places(session, [](const Eigen::Vector3f &at) { return at.x() > 5.5f; });
    CHECK(hidden == std::vector<bool>{false, true, false});
}
