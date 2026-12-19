// The surfaces for the discs (per-term-probes 10.6l) found for the clouds a view shows: only while they are wanted,
// only for a saved result, again when a cloud's points are others, and a cloud's points looked up a part at a time.

#include "serial_executor.h"
#include "surface_finder.h"

#include <doctest/doctest.h>

#include <atomic>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace
{
    struct Lines : Logger
    {
        std::vector<std::string> info, errors;
        void write(LogLevel level, std::string_view message) override { (level == LogLevel::Error ? errors : info).emplace_back(message); }
    };

    CloudPoint at(float x, float y, float z, float time_s = 0.0f) { return {Eigen::Vector3f(x, y, z), 10.0f, time_s, 1.0f, 0, 0}; }

    // a wall of a square metre at y = 2, a point every 2.5 cm, at these times
    void add_wall(Session &session, float from_s, float to_s)
    {
        for (int i = 0; i < 40; i++)
            for (int k = 0; k < 40; k++)
                session.add_point(at(0.0125f + 0.025f * static_cast<float>(i), 2.0f, 0.0125f + 0.025f * static_cast<float>(k), from_s + (to_s - from_s) * static_cast<float>(i) / 40.0f));
    }

    Scene result_scene()
    {
        Scene scene;
        scene.sessions.emplace_back();
        scene.sessions[0].result_number = 1;
        add_wall(scene.sessions[0], 0.0f, 10.0f);
        return scene;
    }

    const Eigen::Vector3f middle(0.5f, 2.0f, 0.5f);

    // two frames (a cloud must stand for one), the finding, and the frame that takes it
    void frames_until_found(SurfaceFinder &finder, const Scene &scene)
    {
        finder.update(scene, true);
        finder.update(scene, true);
        finder.wait();
        finder.update(scene, true);
    }
}

TEST_CASE("surface finder: a saved result's cloud gets its surfaces while they are wanted, and gives them up when not")
{
    SerialExecutor serial;
    Lines log;
    std::atomic<int> found{0};
    SurfaceFinder finder(serial, log, [&] { found++; });
    const Scene scene = result_scene();

    finder.update(scene, false);
    CHECK_FALSE(finder.finding());
    CHECK(finder.of({0, 0}).number == 0);

    finder.update(scene, true); // seen for the first time: it may still be filled
    CHECK_FALSE(finder.finding());
    CHECK(finder.wants_frame()); // the frame that starts on it
    finder.update(scene, true);
    CHECK(finder.finding());
    CHECK_FALSE(finder.wants_frame()); // the finder calls when it is done
    CHECK(finder.of({0, 0}).number == 0);
    finder.wait();
    CHECK(found == 1);
    finder.update(scene, true);
    CHECK_FALSE(finder.finding());
    const FoundSurfaces surfaces = finder.of({0, 0});
    REQUIRE(surfaces.number != 0);
    REQUIRE(surfaces.surfaces);
    CHECK(has_disc(surfaces.surfaces->of(middle), 0.71f));
    CHECK(log.info.size() == 1);
    CHECK(log.errors.empty());

    finder.update(scene, true); // nothing changed: nothing found again
    CHECK_FALSE(finder.finding());
    CHECK(finder.of({0, 0}).number == surfaces.number);

    finder.update(scene, false);
    CHECK(finder.of({0, 0}).number == 0);
    CHECK_FALSE(finder.finding());
    frames_until_found(finder, scene); // wanted again: found again, as another finding
    CHECK(finder.of({0, 0}).number > surfaces.number);
}

TEST_CASE("surface finder: a run's preview and a hidden session get none")
{
    SerialExecutor serial;
    Lines log;
    SurfaceFinder finder(serial, log, [] {});
    Scene scene = result_scene();
    scene.sessions[0].result_number = 0; // a run's preview: it still grows
    frames_until_found(finder, scene);
    CHECK(finder.of({0, 0}).number == 0);
    scene.sessions[0].result_number = 1;
    scene.sessions[0].shown = false;
    frames_until_found(finder, scene);
    CHECK(finder.of({0, 0}).number == 0);
    CHECK(log.info.empty());
}

TEST_CASE("surface finder: a cloud with other points is found again, one that only gives points to a section is not")
{
    SerialExecutor serial;
    Lines log;
    SurfaceFinder finder(serial, log, [] {});
    Scene scene = result_scene();
    Session &session = scene.sessions[0];
    frames_until_found(finder, scene);
    const std::uint64_t first = finder.of({0, 0}).number;
    REQUIRE(first != 0);

    // a section at full density takes the cloud's points of its time: the cloud's points are the same ones
    const std::uint64_t content = session.cloud_content();
    SectionCloud section;
    section.id = 5;
    section.from_s = 2.0f;
    section.to_s = 4.0f;
    for (int i = 0; i < 80; i++)
        for (int k = 0; k < 80; k++)
            section.points.push_back(at(0.2f + 0.00625f + 0.0125f * static_cast<float>(i), 2.0f, 0.00625f + 0.0125f * static_cast<float>(k), 3.0f));
    session.add_section(section);
    CHECK(session.cloud_content() == content);
    CHECK(session.shown_cloud_points() < session.points());
    CHECK(session.cloud_positions().size() == session.points()); // those the section hides too
    CHECK(session.cloud_positions(4).size() >= session.points() / 4);
    CHECK(session.cloud_positions(4).size() <= session.points() / 4 + session.cloud().size() + 1);
    frames_until_found(finder, scene);
    CHECK(finder.of({0, 0}).number == first);
    // the section's own surfaces, from its own points: they stand closer
    const FoundSurfaces of_section = finder.of({0, 5});
    REQUIRE(of_section.surfaces);
    const SurfacePoint in_section = of_section.surfaces->of(Eigen::Vector3f(0.7f, 2.0f, 0.5f)), in_cloud = finder.of({0, 0}).surfaces->of(middle);
    REQUIRE(in_section.spacing != 0);
    CHECK(surface_spacing_m(in_section.spacing) < 0.6f * surface_spacing_m(in_cloud.spacing));

    session.drop_section(5);
    finder.update(scene, true);
    CHECK(finder.of({0, 5}).number == 0);
    CHECK(finder.of({0, 0}).number == first);

    session.add_point(at(5.0f, 5.0f, 5.0f)); // another cloud
    CHECK(session.cloud_content() != content);
    finder.update(scene, true);
    CHECK(finder.of({0, 0}).number == 0); // the old surfaces are not this cloud's
    frames_until_found(finder, scene);
    CHECK(finder.of({0, 0}).number > first);

    session.clear_cloud();
    finder.update(scene, true);
    CHECK(finder.of({0, 0}).number == 0);
}

TEST_CASE("surface finder: what a part of the cloud sends to the graphics card, frame by frame")
{
    SerialExecutor serial;
    Scene scene = result_scene();
    auto surfaces = std::make_shared<CloudSurfaces>();
    for (const Eigen::Vector3f &p : scene.sessions[0].cloud_positions())
        surfaces->add(p);
    surfaces->judge(serial);
    const std::vector<CloudPoint> &points = scene.sessions[0].cloud()[0].points;
    const FoundSurfaces none, first{surfaces, 1}, second{surfaces, 2}, third{surfaces, 3};
    using Step = DiscUpload::Step;

    DiscUpload upload;
    std::size_t budget = 1000;
    CHECK(upload.advance(none, points, budget, serial) == Step::Nothing); // none found, none on the card
    CHECK(budget == 1000);
    CHECK(upload.advance(first, points, budget, serial) == Step::Later); // 1000 of 1600 points looked up
    CHECK(budget == 0);
    CHECK(upload.advance(first, points, budget, serial) == Step::Later); // the frame's budget is used up
    budget = 1000;
    CHECK(upload.advance(first, points, budget, serial) == Step::Upload);
    CHECK(budget == 400);
    REQUIRE(upload.surfaces().size() == points.size());
    CHECK(upload.surfaces()[800] == surfaces->of(points[800].position));
    upload.sent();
    CHECK(upload.surfaces().empty());
    CHECK(upload.advance(first, points, budget, serial) == Step::Nothing); // the card has them
    CHECK(budget == 400);

    // another finding while one is looked up: from the start again
    budget = 1000;
    CHECK(upload.advance(second, points, budget, serial) == Step::Later);
    budget = 5000;
    CHECK(upload.advance(first, points, budget, serial) == Step::Nothing); // back to what the card has
    CHECK(budget == 5000);
    budget = 300;
    CHECK(upload.advance(second, points, budget, serial) == Step::Later); // 1300 looked up
    budget = 5000;
    CHECK(upload.advance(third, points, budget, serial) == Step::Upload);
    CHECK(budget == 3400); // all 1600 again, not the 600 left of the other finding
    upload.sent();

    // not wanted any more: cleared once
    CHECK(upload.advance(third, points, budget, serial) == Step::Nothing);
    CHECK(upload.advance(none, points, budget, serial) == Step::Clear);
    CHECK(upload.advance(none, points, budget, serial) == Step::Nothing);

    // other points on the card: its surfaces are gone with them, and looked up again
    budget = 5000;
    CHECK(upload.advance(first, points, budget, serial) == Step::Upload);
    upload.sent();
    upload.points_changed();
    CHECK(upload.advance(first, points, budget, serial) == Step::Upload);
    upload.sent();

    // a part without points has nothing to send
    DiscUpload empty;
    CHECK(empty.advance(first, {}, budget, serial) == Step::Clear);
    CHECK(empty.advance(first, {}, budget, serial) == Step::Nothing);
}

TEST_CASE("surface finder: a finding not wanted any more is stopped and its answer thrown away")
{
    SerialExecutor serial;
    Lines log;
    SurfaceFinder finder(serial, log, [] {});
    const Scene scene = result_scene();
    finder.update(scene, true);
    finder.update(scene, true);
    CHECK(finder.finding());
    finder.update(scene, false); // while it runs
    finder.wait();
    finder.update(scene, false);
    CHECK_FALSE(finder.finding());
    CHECK(finder.of({0, 0}).number == 0);
    CHECK(log.errors.empty()); // stopped is no failure
}

TEST_CASE("surface finder: a cloud's points are looked up a part at a time")
{
    SerialExecutor serial;
    Scene scene = result_scene();
    CloudSurfaces surfaces;
    for (const Eigen::Vector3f &p : scene.sessions[0].cloud_positions())
        surfaces.add(p);
    surfaces.judge(serial);
    const std::vector<CloudPoint> &points = scene.sessions[0].cloud()[0].points;
    REQUIRE(points.size() == 1600);

    SurfaceLookup lookup;
    std::size_t budget = 1000;
    look_up(surfaces, points, lookup, budget, serial);
    CHECK(budget == 0);
    CHECK(lookup.done == 1000);
    CHECK_FALSE(lookup.complete(points));
    look_up(surfaces, points, lookup, budget, serial); // nothing left of this frame's
    CHECK(lookup.done == 1000);
    budget = 5000;
    look_up(surfaces, points, lookup, budget, serial);
    CHECK(budget == 4400);
    CHECK(lookup.complete(points));
    REQUIRE(lookup.found.size() == points.size());
    int different = 0, discs = 0;
    for (std::size_t k = 0; k < points.size(); k++)
    {
        different += lookup.found[k] == surfaces.of(points[k].position) ? 0 : 1;
        discs += has_disc(lookup.found[k], 0.71f) ? 1 : 0;
    }
    CHECK(different == 0);
    CHECK(discs > 1000); // the wall's inside
    CHECK(discs < 1600); // its rim stays points
}
