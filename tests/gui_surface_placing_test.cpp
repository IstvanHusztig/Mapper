// The crosshair's mode (per-term-probes 10.4b, design D36): the surface under the cursor, Tab to the next one and back,
// the view standing still before the points are sorted, and what a click places.

#include <doctest/doctest.h>

#include "camera.h"
#include "serial_executor.h"
#include "surface_placing.h"

#include <Eigen/Geometry>

#include <array>
#include <cmath>
#include <random>

namespace
{
    constexpr float width = 1280.0f, height = 720.0f;

    Eigen::Matrix4f looking_along_x(float from_x = 0.0f)
    {
        const Eigen::Vector3f eye(from_x, 0.0f, 0.0f);
        Eigen::Matrix4f view = Eigen::Matrix4f::Identity();
        view.row(0).head<3>() = Eigen::Vector3f(0.0f, -1.0f, 0.0f); // right
        view.row(1).head<3>() = Eigen::Vector3f::UnitZ();           // up
        view.row(2).head<3>() = -Eigen::Vector3f::UnitX();          // backwards
        view.topRightCorner<3, 1>() = -view.topLeftCorner<3, 3>() * eye;
        return Camera().projection(width, height) * view;
    }

    // walls across x, one point per 10 cm square, each wall's points with its own time
    Scene walls(std::initializer_list<float> xs)
    {
        Scene scene;
        scene.sessions.resize(1);
        std::mt19937 engine(3);
        const auto dice = [&] { return static_cast<float>(engine()) / 4294967296.0f; };
        for (const float x : xs)
            for (int u = 0; u < 80; u++)
                for (int v = 0; v < 50; v++)
                {
                    const float du = dice(), dv = dice();
                    scene.sessions[0].add_point({Eigen::Vector3f(x, 0.1f * (static_cast<float>(u) + du) - 4.0f, 0.1f * (static_cast<float>(v) + dv) - 2.5f), 1.0f, x, 0.0f});
                }
        return scene;
    }

    PlacingFrame frame_of(const Scene &scene, const Eigen::Matrix4f &m, std::optional<Eigen::Vector2f> cursor, bool still = true)
    {
        PlacingFrame f;
        f.scene = &scene;
        f.map_to_clip = m;
        f.width = width;
        f.height = height;
        f.cursor = cursor;
        f.still = still;
        return f;
    }

    const Eigen::Vector2f middle(width / 2.0f, height / 2.0f);
}

TEST_CASE("surface placing: nothing until the view stands still, then the first surface; a click places it and the mode ends")
{
    SerialExecutor serial;
    const Scene scene = walls({3.0f, 6.0f});
    const Eigen::Matrix4f m = looking_along_x();
    SurfacePlacing placing;
    CHECK_FALSE(placing.update(frame_of(scene, m, middle), serial)); // not active: nothing owed
    placing.start(PlacingFor::Spot);
    REQUIRE(placing.active());
    CHECK(placing.update(frame_of(scene, m, middle, false), serial)); // moving: a frame owed, nothing shown
    CHECK(placing.waiting());
    CHECK_FALSE(placing.shown());
    CHECK_FALSE(placing.place()); // nothing under the cursor yet: the mode goes on
    CHECK(placing.active());
    CHECK_FALSE(placing.update(frame_of(scene, m, middle), serial));
    REQUIRE(placing.shown());
    CHECK(placing.shown()->position.x() == doctest::Approx(3.0f).epsilon(0.005));
    CHECK(placing.shown()->time_s == 3.0f);
    CHECK(placing.layer() == 0);
    const std::optional<Placed> placed = placing.place();
    REQUIRE(placed);
    CHECK(placed->purpose == PlacingFor::Spot);
    CHECK(placed->hit.position.x() == doctest::Approx(3.0f).epsilon(0.005));
    CHECK_FALSE(placing.active());
    CHECK_FALSE(placing.shown());
}

TEST_CASE("surface placing: Tab goes to the surface behind and stays on it while the mouse moves; Shift+Tab comes back")
{
    SerialExecutor serial;
    const Scene scene = walls({3.0f, 6.0f, 9.0f});
    const Eigen::Matrix4f m = looking_along_x();
    SurfacePlacing placing;
    placing.start(PlacingFor::RotationPoint);
    placing.update(frame_of(scene, m, middle), serial);
    placing.next_surface();
    placing.update(frame_of(scene, m, middle), serial);
    REQUIRE(placing.shown());
    CHECK(placing.layer() == 1);
    CHECK(placing.shown()->position.x() == doctest::Approx(6.0f).epsilon(0.005));
    CHECK(placing.behind_first_m() == doctest::Approx(3.0f).epsilon(0.01));
    for (int k = 1; k <= 10; k++) // the mouse moves: still the middle wall
    {
        placing.update(frame_of(scene, m, middle + Eigen::Vector2f(12.0f * static_cast<float>(k), -7.0f * static_cast<float>(k))), serial);
        REQUIRE(placing.shown());
        CHECK(placing.shown()->time_s == 6.0f);
    }
    placing.next_surface();
    placing.next_surface(); // past the last: stays on the last
    placing.update(frame_of(scene, m, middle), serial);
    CHECK(placing.shown()->time_s == 9.0f);
    placing.previous_surface();
    placing.update(frame_of(scene, m, middle), serial);
    CHECK(placing.shown()->time_s == 6.0f);
    placing.previous_surface();
    placing.previous_surface(); // before the first: stays on the first
    placing.update(frame_of(scene, m, middle), serial);
    CHECK(placing.shown()->time_s == 3.0f);
    CHECK(placing.layer() == 0);
    const std::optional<Placed> placed = placing.place();
    REQUIRE(placed);
    CHECK(placed->purpose == PlacingFor::RotationPoint);
}

TEST_CASE("surface placing: a moved camera or changed points hide the crosshair until sorted again; no cursor, no surface; cancel")
{
    SerialExecutor serial;
    Scene scene = walls({3.0f});
    SurfacePlacing placing;
    placing.start(PlacingFor::Spot);
    placing.update(frame_of(scene, looking_along_x(), middle), serial);
    REQUIRE(placing.shown());
    // the camera stepped forward by a metre and is still moving
    CHECK(placing.update(frame_of(scene, looking_along_x(1.0f), middle, false), serial));
    CHECK_FALSE(placing.shown());
    CHECK_FALSE(placing.update(frame_of(scene, looking_along_x(1.0f), middle), serial));
    REQUIRE(placing.shown());
    CHECK(placing.shown()->distance_m == doctest::Approx(2.0f).epsilon(0.01));
    // points added (a section loaded, the preview grown): sorted again, the new wall in front found
    for (int u = 0; u < 80; u++)
        for (int v = 0; v < 50; v++)
            scene.sessions[0].add_point({Eigen::Vector3f(2.0f, 0.1f * static_cast<float>(u) - 4.0f + 0.05f, 0.1f * static_cast<float>(v) - 2.5f + 0.05f), 1.0f, 2.0f, 0.0f});
    CHECK(placing.update(frame_of(scene, looking_along_x(1.0f), middle, false), serial));
    placing.update(frame_of(scene, looking_along_x(1.0f), middle), serial);
    REQUIRE(placing.shown());
    CHECK(placing.shown()->time_s == 2.0f);
    // the mouse over a panel
    placing.update(frame_of(scene, looking_along_x(1.0f), std::nullopt), serial);
    CHECK_FALSE(placing.shown());
    // beside the walls: nothing to place
    placing.update(frame_of(scene, looking_along_x(1.0f), Eigen::Vector2f(5.0f, 5.0f)), serial);
    CHECK_FALSE(placing.shown());
    placing.cancel();
    CHECK_FALSE(placing.active());
    CHECK_FALSE(placing.place());
}

TEST_CASE("surface placing: the rule's spacing from the overview's flat grid, growing with the view's; the default without grids")
{
    const CubeView view(looking_along_x(), 1080.0f, cloud_spacing_px);
    REQUIRE(view.spacing_per_m() > 0.0);
    const SurfaceRule rule = surface_rule_for({0.10, 0.05, 0.025}, view); // flat, rough, detail
    CHECK(rule.spacing_m == 0.10);
    CHECK(rule.spacing_per_m == doctest::Approx(view.spacing_per_m()));
    CHECK(surface_rule_for({0.001, 0.001, 0.001}, view).spacing_m == SurfaceRule{}.spacing_m); // full density: not the noise's scale
    CHECK(surface_rule_for({0.0, 0.0, 0.0}, view).spacing_m == SurfaceRule{}.spacing_m);
    CHECK(surface_rule_for({0.10, 0.05, -1.0}, view).spacing_m == SurfaceRule{}.spacing_m);
}

TEST_CASE("surface placing: a placed hit is a spot in the shown session's coordinates and on the recording's clock")
{
    Scene scene;
    scene.sessions.resize(2);
    Session &shown = scene.sessions[0];
    shown.start_s = 1000.0;
    shown.placement = Eigen::Translation3f(10.0f, 0.0f, 0.0f) * Eigen::AngleAxisf(0.5f * 3.14159265f, Eigen::Vector3f::UnitZ());
    SurfaceHit hit;
    hit.session = 0;
    hit.position = shown.placement * Eigen::Vector3f(1.0f, 2.0f, 3.0f);
    hit.time_s = 12.5f;
    const std::optional<SpotAt> spot = spot_at(hit, scene, shown);
    REQUIRE(spot);
    CHECK(spot->position.isApprox(Eigen::Vector3f(1.0f, 2.0f, 3.0f), 1e-5f));
    CHECK(spot->time_s == 1012.5);
    hit.session = 1;
    CHECK_FALSE(spot_at(hit, scene, shown));
    hit.session = 7;
    CHECK_FALSE(spot_at(hit, scene, shown));
}

