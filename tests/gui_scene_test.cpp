#include <doctest/doctest.h>

#include "scene.h"

#include <limits>

// What the view draws: sessions with their placement, shown or hidden, and the ends of the colour ramps.

namespace
{
    Session session_of(float z)
    {
        Session session;
        session.add_point({{1.0f, 2.0f, z}, 10.0f, 0.0f});
        session.add_point({{3.0f, 4.0f, z + 2.0f}, 20.0f, 5.0f});
        session.add_node({{0.0f, 0.0f, z}, 0});
        return session;
    }
}

TEST_CASE("gui scene: a session placed aside is drawn aside, a hidden one not at all")
{
    Scene scene;
    scene.sessions = {session_of(0.0f), session_of(0.0f)};
    scene.sessions[1].placement.translate(Eigen::Vector3f(1.0f, 0.0f, 0.0f));
    CHECK(scene.points() == 4);
    REQUIRE(scene.shown_points().size() == 4);
    CHECK((scene.shown_points()[0] - Eigen::Vector3f(1.0f, 2.0f, 0.0f)).norm() < 1e-6f);
    CHECK((scene.shown_points()[2] - Eigen::Vector3f(2.0f, 2.0f, 0.0f)).norm() < 1e-6f);
    REQUIRE(scene.shown_nodes().size() == 2);
    CHECK((scene.shown_nodes()[1] - Eigen::Vector3f(1.0f, 0.0f, 0.0f)).norm() < 1e-6f);

    scene.sessions[1].shown = false;
    CHECK(scene.points() == 2);
    CHECK(scene.shown_points().size() == 2);
    CHECK(scene.shown_nodes().size() == 1);
}

TEST_CASE("gui scene: a point without a place is left out")
{
    Session session = session_of(0.0f);
    const float nan = std::numeric_limits<float>::quiet_NaN();
    session.add_point({{nan, 0.0f, 0.0f}, 10.0f, 0.0f});
    session.add_point({{0.0f, 0.0f, 0.0f}, 10.0f, 0.0f, nan});
    session.add_point({{0.0f, std::numeric_limits<float>::infinity(), 0.0f}, 10.0f, 0.0f});
    CHECK(session.points() == 2);
}

TEST_CASE("gui scene: the normalized reflectivity is a colour of its own, and a cloud without it is drawn as recorded")
{
    Scene scene;
    scene.sessions.resize(1);
    Session &session = scene.sessions.front();
    for (int k = 0; k < 10; k++)
        session.add_point({{0.0f, 0.0f, 0.0f}, 10.0f + k, 0.0f, 0.0f, 255, static_cast<std::uint16_t>(100 + k)});
    CHECK(scene.shown_mode(ColourMode::NormalizedReflectivity) == ColourMode::Reflectivity);
    session.normalized_reflectivity = true;
    CHECK(scene.shown_mode(ColourMode::NormalizedReflectivity) == ColourMode::NormalizedReflectivity);
    CHECK(scene.shown_mode(ColourMode::Height) == ColourMode::Height);
    CHECK(scene.range(ColourMode::Reflectivity).high == doctest::Approx(19.0f));
    CHECK(scene.range(ColourMode::NormalizedReflectivity).low == doctest::Approx(100.0f));
    CHECK(scene.range(ColourMode::NormalizedReflectivity).high == doctest::Approx(109.0f));
    session.clear_cloud();
    CHECK_FALSE(session.normalized_reflectivity);
}

TEST_CASE("gui scene: the ends of the colour ramps, over the shown sessions")
{
    Scene scene;
    CHECK(scene.range(ColourMode::Height).high > scene.range(ColourMode::Height).low); // empty
    scene.sessions = {session_of(0.0f), session_of(10.0f)};
    scene.sessions[1].placement.translate(Eigen::Vector3f(0.0f, 0.0f, 100.0f));
    CHECK(scene.range(ColourMode::Height).low == doctest::Approx(0.0f));
    CHECK(scene.range(ColourMode::Height).high == doctest::Approx(112.0f));
    CHECK(scene.range(ColourMode::Reflectivity).low == doctest::Approx(10.0f));
    CHECK(scene.range(ColourMode::Reflectivity).high == doctest::Approx(20.0f));
    CHECK(scene.range(ColourMode::Time).high == doctest::Approx(5.0f));
    scene.sessions[1].shown = false;
    CHECK(scene.range(ColourMode::Height).high == doctest::Approx(2.0f));

    scene.sessions[1].shown = true;
    scene.sessions[1].placement.translate(Eigen::Vector3f(5.0f, 0.0f, 0.0f));
    CHECK(scene.range(ColourMode::X).low == doctest::Approx(1.0f));
    CHECK(scene.range(ColourMode::X).high == doctest::Approx(8.0f));
    CHECK(scene.range(ColourMode::Y).high == doctest::Approx(4.0f));
    Session near_and_far;
    near_and_far.add_point({Eigen::Vector3f::Zero(), 0.0f, 0.0f, 1.5f});
    near_and_far.add_point({Eigen::Vector3f::Zero(), 0.0f, 0.0f, 20.0f});
    CHECK(near_and_far.range(ColourMode::Distance).low == doctest::Approx(1.5f));
    CHECK(near_and_far.range(ColourMode::Distance).high == doctest::Approx(20.0f));

    // nor does a stray point set the height's
    Session with_stray;
    for (int k = 0; k < 100; k++)
        with_stray.add_point({Eigen::Vector3f(0.0f, 0.0f, k == 0 ? -50.0f : 1.0f + 0.02f * static_cast<float>(k)), 0.0f, 0.0f});
    CHECK(with_stray.range(ColourMode::Height).low >= 1.0f);
    CHECK(with_stray.range(ColourMode::Height).high == doctest::Approx(2.9f).epsilon(0.1));

    // one outlier in a hundred points doesn't set the reflectivity's end
    Session session;
    for (int k = 0; k < 99; k++)
        session.add_point({Eigen::Vector3f::Zero(), static_cast<float>(50 + k % 10), 0.0f});
    session.add_point({Eigen::Vector3f::Zero(), 255.0f, 0.0f});
    CHECK(session.range(ColourMode::Reflectivity).low == doctest::Approx(50.0f));
    CHECK(session.range(ColourMode::Reflectivity).high == doctest::Approx(59.0f));
    // all at one height: still a range
    CHECK(session.range(ColourMode::Height).high > session.range(ColourMode::Height).low);
}

TEST_CASE("gui scene: a full chunk is never touched again; a cleared cloud's chunks are new ones")
{
    Session session;
    for (std::size_t k = 0; k < Session::chunk_points; k++)
        session.add_point({Eigen::Vector3f::Zero(), 1.0f, 0.0f});
    REQUIRE(session.cloud().size() == 1);
    const std::uint64_t full = session.cloud()[0].revision;
    session.add_point({Eigen::Vector3f::Zero(), 1.0f, 0.0f});
    REQUIRE(session.cloud().size() == 2);
    CHECK(session.cloud()[0].revision == full);
    CHECK(session.cloud()[1].revision != full);
    CHECK(session.points() == Session::chunk_points + 1);

    session.clear_cloud();
    CHECK(session.points() == 0);
    session.add_point({Eigen::Vector3f::Zero(), 1.0f, 0.0f});
    REQUIRE(session.cloud().size() == 1);
    CHECK(session.cloud()[0].revision > full);
}

TEST_CASE("gui scene: a cloud thinned onto a coarser grid keeps the first point of each voxel, in order")
{
    // the live preview at its limit (the user, 2026-12-15): a coarser grid instead of stopping
    Session session;
    for (int i = 0; i < 40; i++)
        session.add_point({Eigen::Vector3f(0.05f * static_cast<float>(i) + 0.001f, 0.0f, 0.0f), static_cast<float>(i), static_cast<float>(i)});
    REQUIRE(session.points() == 40);
    session.thin_cloud(0.15f);
    // 2 m of points every 5 cm on a 15 cm grid: one in three, the first of each voxel
    CHECK(session.points() == 14);
    std::vector<float> times;
    for (const CloudChunk &chunk : session.cloud())
        for (const CloudPoint &p : chunk.points)
            times.push_back(p.time_s);
    REQUIRE(times.size() == 14);
    for (std::size_t k = 0; k < times.size(); k++)
        CHECK(times[k] == static_cast<float>(3 * k));
    CHECK(session.range(ColourMode::Time).high == 39.0f);
}
