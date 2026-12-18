// The webs of a saved result's clouds (per-term-probes 10.6l): what is drawn of them follows the points, with sections
// at full density, without them, and with the main cloud switched off (the user's three findings, 2026-12-18).

#include "serial_executor.h"
#include "web_finder.h"

#include <doctest/doctest.h>

#include <atomic>
#include <string>
#include <string_view>
#include <vector>

namespace
{
    struct Quiet : Logger
    {
        std::vector<std::string> errors;
        void write(LogLevel level, std::string_view message) override
        {
            if (level == LogLevel::Error)
                errors.emplace_back(message);
        }
    };

    constexpr double grid_m = 0.025;

    CloudPoint at(float x, float z) { return {Eigen::Vector3f(x, 2.0f, z), 10.0f, x, 1.0f}; } // its time: x

    // a wall of a square metre, a point every 2.5 cm
    Scene result_scene()
    {
        Scene scene;
        scene.sessions.emplace_back();
        scene.sessions[0].result_number = 1;
        for (int i = 0; i < 40; i++)
            for (int k = 0; k < 40; k++)
                scene.sessions[0].add_point(at(0.0125f + 0.025f * static_cast<float>(i), 0.0125f + 0.025f * static_cast<float>(k)));
        return scene;
    }

    // the wall's part from 0.4 to 0.6 s, a point every 5 mm
    SectionCloud dense_section(std::uint64_t id)
    {
        SectionCloud section;
        section.id = id;
        section.from_s = 0.4f;
        section.to_s = 0.6f;
        for (int i = 0; i < 40; i++)
            for (int k = 0; k < 200; k++)
                section.points.push_back(at(0.4025f + 0.005f * static_cast<float>(i), 0.0025f + 0.005f * static_cast<float>(k)));
        return section;
    }

    void settle(WebFinder &finder, const Scene &scene)
    {
        for (int k = 0; k < 4; k++) // a cloud stands for a frame, then one web after the other
        {
            finder.update(scene, true, grid_m);
            finder.wait();
        }
        finder.update(scene, true, grid_m);
    }

    std::vector<std::uint32_t> shown(const WebFinder &finder, const Scene &scene)
    {
        const auto web = finder.of({0, 0});
        REQUIRE(web);
        return web_lines_shown(*web, scene.sessions[0], web_choice(scene.sessions[0], {0, 0}, 2.0f));
    }
}

TEST_CASE("web finder: a section gets its own web and takes the cloud's lines' place; gone or hidden, the cloud's web is whole")
{
    SerialExecutor serial;
    Quiet log;
    WebFinder finder(serial, log, [] {});
    Scene scene = result_scene();
    Session &session = scene.sessions[0];
    bool loaded_first = false;
    SUBCASE("the section comes after the cloud's web") { loaded_first = false; }
    SUBCASE("the section is there before it") { loaded_first = true; }
    if (loaded_first)
        session.add_section(dense_section(7)); // the web is found while the section is there
    settle(finder, scene);
    if (!loaded_first)
        session.add_section(dense_section(7));
    settle(finder, scene);

    const auto own = finder.of({0, 7});
    REQUIRE(own);
    CHECK_FALSE(own->lines.empty());
    CHECK(own->points.size() > 1500); // one per centimetre of 0.2 x 1 m, not one per 2.5 cm (320)
    const auto web = finder.of({0, 0});
    REQUIRE(web);
    CHECK(web->points.size() == 1600); // the points the section hides are in it
    const std::vector<std::uint32_t> beside = shown(finder, scene);
    CHECK(beside.size() < web->lines.size());
    bool clear = true;
    for (const std::uint32_t k : beside)
        clear = clear && !session.sections()[0].covers(web->points[k]);
    CHECK(clear);

    session.set_section_shown(7, false);
    CHECK(shown(finder, scene).size() == web->lines.size());
    session.set_section_shown(7, true);
    CHECK(shown(finder, scene) == beside);
    session.drop_section(7);
    settle(finder, scene);
    CHECK_FALSE(finder.of({0, 7}));
    CHECK(shown(finder, scene).size() == web->lines.size()); // no bite left
    CHECK(finder.of({0, 0}) == web);                         // and not found again for it
    CHECK(log.errors.empty());
}

TEST_CASE("web finder: a web is drawn when its points are")
{
    Scene scene = result_scene();
    scene.sessions[0].add_section(dense_section(7));
    CHECK(web_drawn(scene, {0, 0}, true));
    CHECK_FALSE(web_drawn(scene, {0, 0}, false)); // the main cloud off
    CHECK(web_drawn(scene, {0, 7}, false));       // its sections stay
    scene.sessions[0].set_section_shown(7, false);
    CHECK_FALSE(web_drawn(scene, {0, 7}, true));
    CHECK_FALSE(web_drawn(scene, {0, 8}, true));
    scene.sessions[0].shown = false;
    CHECK_FALSE(web_drawn(scene, {0, 0}, true));
    CHECK_FALSE(web_drawn(scene, {1, 0}, true));
}

TEST_CASE("web finder: not wanted, nothing is kept")
{
    SerialExecutor serial;
    Quiet log;
    WebFinder finder(serial, log, [] {});
    const Scene scene = result_scene();
    settle(finder, scene);
    CHECK(finder.found().size() == 1);
    finder.update(scene, false, grid_m);
    CHECK(finder.found().empty());
}

TEST_CASE("web finder: a cloud at full density gets the web of one point per 2.5 cm")
{
    SerialExecutor serial;
    Quiet log;
    WebFinder finder(serial, log, [] {});
    Scene scene;
    scene.sessions.emplace_back();
    scene.sessions[0].result_number = 1;
    const SectionCloud dense = dense_section(1); // 0.2 x 1 m, a point every 5 mm
    for (const CloudPoint &p : dense.points)
        scene.sessions[0].add_point(p);
    for (int k = 0; k < 3; k++)
    {
        finder.update(scene, true, 0.001);
        finder.wait();
    }
    const auto web = finder.of({0, 0});
    REQUIRE(web);
    CHECK(web->points.size() == 8 * 40);
    CHECK_FALSE(web->lines.empty());
}

TEST_CASE("web finder: a cloud of too many points gets a wider web, not none")
{
    SerialExecutor serial;
    const std::atomic<bool> stop{false};
    const std::vector<CloudPoint> points = result_scene().sessions[0].cloud_points(); // 1600
    const auto whole = make_web(points, grid_m, 0.0, 1600, serial, stop);
    CHECK(whole->points.size() == 1600);
    CHECK(whole->grid_m == grid_m);
    const auto wider = make_web(points, grid_m, 0.0, 500, serial, stop);
    CHECK(wider->points.size() <= 500);
    CHECK(wider->points.size() > 100);
    CHECK(wider->grid_m > grid_m);
    CHECK(wider->lines.size() > wider->points.size()); // over a line for two points: joined, not scattered
}

TEST_CASE("web finder: the lines drawn are those in view and near enough to see")
{
    SerialExecutor serial;
    const std::atomic<bool> stop{false};
    std::vector<CloudPoint> points;
    for (int i = 0; i < 400; i++) // a wall 10 m long and 2.5 m high at y = 2
        for (int k = 0; k < 100; k++)
            points.push_back(at(0.0125f + 0.025f * static_cast<float>(i), 0.0125f + 0.025f * static_cast<float>(k)));
    const auto web = make_web(points, grid_m, 0.0, points.size(), serial, stop);
    const std::vector<WebBlock> blocks = web_blocks(*web, web->lines);
    REQUIRE(blocks.size() > 4);
    std::size_t lines = 0;
    for (const WebBlock &b : blocks)
    {
        CHECK(b.first == lines);
        lines += b.lines;
    }
    CHECK(lines == web->lines.size() / 2);
    // looking straight down z on the picture's plane x-y, orthographic: the picture spans `wide` metres around x
    const auto drawn = [&](float x, float wide) {
        Eigen::Matrix4f to_clip = Eigen::Matrix4f::Identity();
        to_clip(0, 0) = to_clip(1, 1) = 2.0f / wide;
        to_clip(0, 3) = -2.0f * x / wide;
        to_clip(1, 3) = -2.0f * 2.0f / wide;
        to_clip(2, 2) = 0.01f;
        std::size_t n = 0;
        for (const auto &[first, count] : web_runs(blocks, CubeView(to_clip, 1000.0f, 1.0f), web->grid_m))
            n += count;
        return n;
    };
    CHECK(drawn(5.0f, 20.0f) == lines);  // 2 cm a pixel: all of it
    CHECK(drawn(0.0f, 1.0f) > 0);        // near its start: a part
    CHECK(drawn(0.0f, 1.0f) < lines);
    CHECK(drawn(100.0f, 1.0f) == 0);     // beside it
    CHECK(drawn(5.0f, 100.0f) == 0);     // 10 cm a pixel: the points alone
}
