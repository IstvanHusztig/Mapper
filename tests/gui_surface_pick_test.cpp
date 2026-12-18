// The surfaces under the mouse (per-term-probes 10.4b, design D36) on clouds whose surfaces are known: every wall is
// thinned as the overview is, one point per 10 cm voxel at a random place in it.

#include <doctest/doctest.h>

#include "camera.h"
#include "serial_executor.h"
#include "surface_pick.h"
#include "surface_placing.h"

#include <cmath>
#include <functional>
#include <random>

namespace
{
    constexpr float width = 1920.0f, height = 1080.0f;

    struct Dice
    {
        std::mt19937 engine{7};
        float operator()() { return static_cast<float>(engine()) / 4294967296.0f; } // [0, 1), the same everywhere
    };

    // a view from the eye towards a place, z up
    Eigen::Matrix4f view_from(const Eigen::Vector3f &eye, const Eigen::Vector3f &target, bool orthographic = false)
    {
        const Eigen::Vector3f forward = (target - eye).normalized(), right = forward.cross(Eigen::Vector3f::UnitZ()).normalized();
        Eigen::Matrix4f view = Eigen::Matrix4f::Identity();
        view.row(0).head<3>() = right;
        view.row(1).head<3>() = right.cross(forward);
        view.row(2).head<3>() = -forward;
        view.topRightCorner<3, 1>() = -view.topLeftCorner<3, 3>() * eye;
        Camera camera;
        if (orthographic)
            camera.toggle_orthographic();
        return camera.projection(width, height) * view;
    }

    // one point per square of the spacing over [0, a) x [0, b), where `at` puts it
    void add_sheet(Session &session, float a, float b, float spacing, Dice &dice, const std::function<Eigen::Vector3f(float, float)> &at)
    {
        const auto squares = [&](float length) { return static_cast<int>(std::lround(length / spacing)); };
        for (int u = 0; u < squares(a); u++)
            for (int v = 0; v < squares(b); v++)
            {
                const float du = dice(), dv = dice();
                session.add_point({at(spacing * (static_cast<float>(u) + du), spacing * (static_cast<float>(v) + dv)), 1.0f, 1.0f, 0.0f});
            }
    }
    // a wall across x, 8 m wide and 5 m high around y = 0, z = 0
    void add_wall(Session &session, float x, Dice &dice, float spacing = 0.10f)
    {
        add_sheet(session, 8.0f, 5.0f, spacing, dice, [&](float u, float v) { return Eigen::Vector3f(x, u - 4.0f, v - 2.5f); });
    }

    Scene empty_scene()
    {
        Scene scene;
        scene.sessions.resize(1);
        return scene;
    }

    struct View
    {
        Eigen::Matrix4f m;
        SurfacePicker picker;
        View(const Scene &scene, const Eigen::Matrix4f &map_to_clip) : m(map_to_clip)
        {
            SerialExecutor serial;
            picker.build(scene, DrawnCloud{}, m, width, height, serial);
        }
        std::vector<SurfaceHit> through(const Eigen::Vector3f &place, std::size_t most = 8, const SurfaceRule &rule = {}) const
        {
            const auto pixel = pixel_of(place, m, width, height);
            REQUIRE(pixel);
            return picker.surfaces_at(*pixel, rule, most);
        }
    };
}

TEST_CASE("surface pick: a near wall with wide gaps between its points is the surface everywhere, not the denser wall behind it")
{
    // the user, 2026-12-17: a click close to a wall takes something behind it
    Dice dice;
    Scene scene = empty_scene();
    add_wall(scene.sessions[0], 3.0f, dice);
    add_wall(scene.sessions[0], 6.0f, dice, 0.03f);
    const View view(scene, view_from(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitX()));
    int near_wall = 0, behind = 0, point_on_near = 0, lines = 0;
    for (float y = -1.5f; y <= 1.5f; y += 0.13f)
        for (float z = -1.0f; z <= 1.0f; z += 0.11f)
        {
            const Eigen::Vector3f place(3.0f, y, z);
            const std::vector<SurfaceHit> hits = view.through(place);
            lines++;
            if (hits.empty())
                continue;
            near_wall += (hits[0].position - place).norm() < 0.01f && hits[0].flat && hits[0].normal.x() < -0.99f;
            behind += hits.size() == 2 && std::abs(hits[1].position.x() - 6.0f) < 0.01f;
            const auto point = pick_point(scene, DrawnCloud{}, view.m, width, height, *pixel_of(place, view.m, width, height), 3.0f);
            point_on_near += point && std::abs(point->position.x() - 3.0f) < 0.01f;
        }
    CHECK(near_wall == lines);
    CHECK(behind == lines); // the next surface, for Tab
    CHECK(point_on_near < lines / 10); // what the click took until now
}

TEST_CASE("surface pick: a floor seen at a low angle is one surface, met where the line of sight meets it")
{
    Dice dice;
    Scene scene = empty_scene();
    add_sheet(scene.sessions[0], 40.0f, 10.0f, 0.10f, dice, [](float u, float v) { return Eigen::Vector3f(u, v - 5.0f, -1.6f); });
    const View view(scene, view_from(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitX()));
    for (float x = 3.0f; x <= 25.0f; x += 1.1f) // 28 down to 4 degrees
    {
        const Eigen::Vector3f place(x, 0.3f, -1.6f);
        const std::vector<SurfaceHit> hits = view.through(place);
        CAPTURE(x);
        REQUIRE(hits.size() == 1);
        CHECK((hits[0].position - place).norm() < 0.03f);
        CHECK(hits[0].normal.z() > 0.99f);
    }
}

TEST_CASE("surface pick: rough rock is a surface too; only its tilt is left out where it is not flat")
{
    Dice dice;
    Scene scene = empty_scene();
    // bumps of 25 cm every 70 cm and 10 cm of roughness
    const auto rock = [](float y, float z) { return 5.0f + 0.25f * std::sin(9.0f * y) * std::cos(9.0f * z); };
    add_sheet(scene.sessions[0], 8.0f, 5.0f, 0.10f, dice, [&](float u, float v) { return Eigen::Vector3f(rock(u - 4.0f, v - 2.5f) + 0.1f * (dice() - 0.5f), u - 4.0f, v - 2.5f); });
    const View view(scene, view_from(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitX()));
    int found = 0, lines = 0;
    for (float y = -1.5f; y <= 1.5f; y += 0.17f)
        for (float z = -1.0f; z <= 1.0f; z += 0.19f)
        {
            const std::vector<SurfaceHit> hits = view.through(Eigen::Vector3f(5.0f, y, z), 1);
            lines++;
            found += !hits.empty() && std::abs(hits[0].position.x() - rock(hits[0].position.y(), hits[0].position.z())) < 0.2f;
        }
    CHECK(found >= lines * 95 / 100);
}

TEST_CASE("surface pick: a railing's bar, then the wall behind it; between the bars the wall; stray points never")
{
    Dice dice;
    Scene scene = empty_scene();
    Session &session = scene.sessions[0];
    add_wall(session, 8.0f, dice);
    for (int bar = -4; bar <= 4; bar++) // upright bars 60 cm apart, a point every 2.5 cm, 2 cm thick
        for (float z = -1.0f; z < 1.0f; z += 0.025f)
            session.add_point({Eigen::Vector3f(4.0f + 0.02f * dice(), 0.6f * static_cast<float>(bar) + 0.02f * dice(), z), 1.0f, 2.0f, 0.0f});
    for (int k = 0; k < 10; k++) // a trail of stray points towards the viewer
        session.add_point({Eigen::Vector3f(1.0f + 0.25f * static_cast<float>(k), 0.0f, 0.0f), 1.0f, 3.0f, 0.0f});
    const View view(scene, view_from(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitX()));
    const std::vector<SurfaceHit> on_bar = view.through(Eigen::Vector3f(4.01f, 0.61f, 0.2f));
    REQUIRE(on_bar.size() == 2);
    CHECK(std::abs(on_bar[0].position.x() - 4.0f) < 0.05f);
    CHECK(on_bar[0].time_s == 2.0f); // the time of the point that was hit: which pass measured it
    CHECK(std::abs(on_bar[1].position.x() - 8.0f) < 0.02f);
    CHECK(on_bar[1].time_s == 1.0f);
    for (const float y : {-0.9f, 0.3f, 0.9f})
    {
        const std::vector<SurfaceHit> between = view.through(Eigen::Vector3f(4.0f, y, 0.2f));
        REQUIRE(between.size() == 1);
        CHECK(std::abs(between[0].position.x() - 8.0f) < 0.02f);
    }
    // along the stray points: the bar behind them
    const std::vector<SurfaceHit> stray = view.through(Eigen::Vector3f(4.0f, 0.0f, 0.0f), 1);
    REQUIRE(stray.size() == 1);
    CHECK(std::abs(stray[0].position.x() - 4.0f) < 0.1f);
    // asked for fewer, the search ends earlier with the same answer
    for (float y = -1.0f; y <= 1.0f; y += 0.05f)
    {
        const Eigen::Vector3f place(4.0f, y, 0.3f);
        const std::vector<SurfaceHit> all = view.through(place), one = view.through(place, 1);
        REQUIRE(!all.empty());
        REQUIRE(one.size() == 1);
        CHECK(one[0].position == all[0].position);
        CHECK(one[0].normal == all[0].normal);
    }
}

TEST_CASE("surface pick: beside a wall's edge the line of sight goes on to what is behind")
{
    Dice dice;
    Scene scene = empty_scene();
    add_sheet(scene.sessions[0], 4.0f, 5.0f, 0.10f, dice, [](float u, float v) { return Eigen::Vector3f(4.0f, u - 4.0f, v - 2.5f); }); // y < 0 only
    add_wall(scene.sessions[0], 8.0f, dice);
    const View view(scene, view_from(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitX()));
    int inside = 0, outside = 0, lines = 0;
    for (float z = -1.1f; z <= 1.1f; z += 0.1f) // twice that on the wall behind, 5 m high
    {
        lines++;
        const std::vector<SurfaceHit> in = view.through(Eigen::Vector3f(4.0f, -0.1f, z), 1), out = view.through(Eigen::Vector3f(4.0f, 0.1f, z), 1);
        inside += !in.empty() && std::abs(in[0].position.x() - 4.0f) < 0.05f;
        outside += !out.empty() && std::abs(out[0].position.x() - 8.0f) < 0.05f;
    }
    CHECK(inside == lines);
    CHECK(outside == lines);
}

TEST_CASE("surface pick: a wall measured twice is two surfaces when its copies stand apart")
{
    Dice dice;
    Scene scene = empty_scene();
    add_wall(scene.sessions[0], 5.0f, dice);
    add_wall(scene.sessions[0], 5.3f, dice);
    const View view(scene, view_from(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitX()));
    int both = 0, lines = 0;
    for (float y = -1.5f; y <= 1.5f; y += 0.13f)
    {
        const std::vector<SurfaceHit> hits = view.through(Eigen::Vector3f(5.0f, y, 0.1f));
        lines++;
        both += hits.size() == 2 && std::abs(hits[0].position.x() - 5.0f) < 0.05f && std::abs(hits[1].position.x() - 5.3f) < 0.05f;
    }
    CHECK(both == lines);
}

TEST_CASE("surface pick: only what is drawn counts: a hidden cloud, a hidden section, where a session is placed; orthographic too")
{
    Dice dice;
    Scene scene = empty_scene();
    const auto wall = [](float x) { return [x](float u, float v) { return Eigen::Vector3f(x, u - 4.0f, v - 2.5f); }; };
    add_sheet(scene.sessions[0], 8.0f, 5.0f, 0.10f, dice, wall(3.0f));
    add_sheet(scene.sessions[0], 8.0f, 5.0f, 0.10f, dice, wall(6.0f));
    const Eigen::Matrix4f m = view_from(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitX());
    const Eigen::Vector3f place(3.0f, 0.2f, 0.1f);
    CHECK(View(scene, m).through(place).size() == 2);
    // a section at full density nearer than both: the first surface, until it is hidden
    Scene marked = scene;
    Session nearer;
    add_sheet(nearer, 8.0f, 5.0f, 0.05f, dice, wall(2.0f));
    SectionCloud section;
    section.id = 1;
    section.from_s = section.to_s = -1.0f; // none of the cloud's own points
    section.points = nearer.cloud()[0].points;
    marked.sessions[0].add_section(section);
    const std::vector<SurfaceHit> with_section = View(marked, m).through(place);
    REQUIRE(with_section.size() == 3);
    CHECK(with_section[0].position.x() == doctest::Approx(2.0f).epsilon(0.01));
    marked.sessions[0].set_section_shown(1, false);
    CHECK(View(marked, m).through(place).size() == 2);

    const View orthographic(scene, view_from(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitX(), true));
    const std::vector<SurfaceHit> flat_view = orthographic.through(place);
    REQUIRE(flat_view.size() == 2);
    CHECK((flat_view[0].position - place).norm() < 0.02f);

    scene.sessions[0].placement.translate(Eigen::Vector3f(1.0f, 0.0f, 0.0f));
    const std::vector<SurfaceHit> placed = View(scene, m).through(place);
    REQUIRE(placed.size() == 2);
    CHECK(placed[0].position.x() == doctest::Approx(4.0f).epsilon(0.01));
    scene.sessions[0].shown = false;
    CHECK(View(scene, m).through(place).empty());
    SurfacePicker none;
    CHECK(none.surfaces_at(Eigen::Vector2f(10.0f, 10.0f), SurfaceRule{}, 1).empty());
}

TEST_CASE("surface pick: a wall far away, thinned by its distance, is still found where it is, and a nearer one before it")
{
    Dice dice;
    Scene scene = empty_scene();
    for (const float x : {150.0f, 250.0f}) // 24 m wide and 16 m high: at 250 m a pixel is 0.32 m
        add_sheet(scene.sessions[0], 24.0f, 16.0f, 0.05f, dice, [&](float u, float v) { return Eigen::Vector3f(x, u - 12.0f, v - 8.0f); });
    scene.sessions[0].set_even_grid(0.05);
    SerialExecutor serial;
    scene.sessions[0].cut_cloud(serial);
    for (const bool orthographic : {false, true})
    {
        CAPTURE(orthographic);
        const Eigen::Matrix4f m = view_from(Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitX(), orthographic);
        SurfacePicker all, thinned;
        all.build(scene, DrawnCloud{}, m, width, height, serial);
        thinned.build(scene, DrawnCloud{0, true, cloud_spacing_px}, m, width, height, serial);
        if (!orthographic)
            CHECK(thinned.points() < all.points() / 4);
        const SurfaceRule rule = surface_rule_for({0.05, 0.05, 0.05}, CubeView(m, height, cloud_spacing_px));
        for (float y = -2.0f; y <= 2.0f; y += 0.37f)
            for (float z = -1.2f; z <= 1.2f; z += 0.31f)
            {
                const Eigen::Vector3f place(150.0f, y, z);
                const std::vector<SurfaceHit> hits = thinned.surfaces_at(*pixel_of(place, m, width, height), rule, 2);
                REQUIRE(hits.size() == 2);
                CHECK((hits[0].position - place).norm() < 0.05f);
                CHECK(std::abs(hits[1].position.x() - 250.0f) < 0.05f);
            }
    }
}
