// The result view's full density for marked sections, without a file or the graphics card (per-term-probes 10.2b,
// design D28): the chunks of a section, its points within the limit, the loaded limit's order, and the scene's sections
// in place of the overview's own points.

#include <doctest/doctest.h>

#include "full_density.h"
#include "scene.h"

#include <algorithm>
#include <array>
#include <cmath>

namespace
{
    std::vector<SavedPoint> timed_points(std::size_t n, double t0 = 0.0, double step = 0.001)
    {
        std::vector<SavedPoint> points(n);
        for (std::size_t i = 0; i < n; i++)
        {
            points[i].position = Eigen::Vector3f(static_cast<float>(i), 0.0f, 0.0f);
            points[i].time_s = t0 + step * static_cast<double>(i);
        }
        return points;
    }
}

TEST_CASE("full density: a section of the walk needs only the chunks covering its time range")
{
    const std::vector<ChunkTimes> chunks{{0.0, 10.0}, {10.1, 20.0}, {20.1, 30.0}, {30.1, 40.0}};
    CHECK(chunks_covering(chunks, 12.0, 15.0) == std::vector<std::size_t>{1});
    CHECK(chunks_covering(chunks, 9.0, 21.0) == std::vector<std::size_t>{0, 1, 2});
    CHECK(chunks_covering(chunks, 10.05, 10.06).empty()); // between two chunks
    CHECK(chunks_covering(chunks, 40.0, 40.0) == std::vector<std::size_t>{3});
    CHECK(chunks_covering(chunks, -5.0, 100.0).size() == 4);
    CHECK(chunks_covering(chunks, 50.0, 60.0).empty());
}

TEST_CASE("full density: a section keeps its points in time order, within the limit thinned evenly")
{
    std::vector<SavedPoint> points = timed_points(1000, 0.0, 0.01); // 0 to 9.99 s
    std::reverse(points.begin(), points.end());                     // the order read does not matter
    const std::vector<SavedPoint> inside = section_points(points, 2.0, 3.0, 1000000);
    REQUIRE(inside.size() == 101); // 2.00 to 3.00 s, both ends
    for (std::size_t i = 1; i < inside.size(); i++)
        CHECK(inside[i].time_s > inside[i - 1].time_s);
    CHECK(inside.front().time_s == doctest::Approx(2.0));
    CHECK(inside.back().time_s == doctest::Approx(3.0));
    for (const std::size_t limit : {std::size_t(1), std::size_t(10), std::size_t(50), std::size_t(100), std::size_t(101)})
    {
        CAPTURE(limit);
        const std::vector<SavedPoint> thinned = section_points(points, 2.0, 3.0, limit);
        CHECK(thinned.size() <= limit);
        CHECK(thinned.size() >= std::min<std::size_t>(limit, 101) / 2); // evenly: never much less than the limit
        CHECK(thinned.front().time_s == doctest::Approx(2.0));
        // evenly spread over the whole section, not its start only
        if (thinned.size() > 1)
            CHECK(thinned.back().time_s > 2.9 - 1.0 / static_cast<double>(limit));
    }
    CHECK(section_points(points, 2.0, 3.0, 0).empty());
    CHECK(section_points(points, 20.0, 30.0, 100).empty());
}

TEST_CASE("full density: within the limit a section joins; over it only with the user's consent and within the room; nothing goes on its own")
{
    // the user, 2026-12-17: sections were swapped out silently at the limit
    CHECK(section_fit(60, 40, 100, 0, false) == SectionFit::Fits);           // at the limit
    CHECK(section_fit(61, 40, 100, 150, false) == SectionFit::NeedsConsent); // over it: asked first
    CHECK(section_fit(61, 40, 100, 150, true) == SectionFit::Fits);          // agreed, within the room
    CHECK(section_fit(111, 40, 100, 150, true) == SectionFit::NoRoom);       // beyond the room: never
    CHECK(section_fit(111, 40, 100, 150, false) == SectionFit::NoRoom);      // not asked for what can't be done
    CHECK(section_fit(61, 40, 100, 0, true) == SectionFit::NoRoom);          // no room at all: the limit is all

    LoadedSections s;
    s.add(1, 40);
    s.add(2, 90);
    CHECK(s.points() == 130); // over any limit: the set doesn't drop, the caller decided
    s.add(1, 40);             // there already: not counted twice
    CHECK(s.points() == 130);
    CHECK(s.holds(1));
    // the user deleted the mark: its points go at once, a second time nothing
    CHECK(s.remove(2));
    CHECK(s.points() == 40);
    CHECK_FALSE(s.holds(2));
    CHECK_FALSE(s.remove(2));

    // the room: what a frame leaves the sections with the overview at its coarsest
    std::array<std::size_t, coarser_grid_levels + 1> shown_at{};
    shown_at.fill(1000000);
    CHECK(section_room(shown_at, 4.0f) == static_cast<std::size_t>(points_within_frame(4.0f)) - 1000000);
    shown_at.back() = 50000000;
    CHECK(section_room(shown_at, 4.0f) == 0);
}

TEST_CASE("full density: a spot's pass keeps only the points within its ball, and only those of the overview give way")
{
    // the user, 2026-12-17: a pass's time holds everything the sensor saw, tens of metres around; 1.5 m around the spot
    std::vector<SavedPoint> points;
    for (int i = 0; i < 100; i++) // along x, 0.1 m apart, 0.01 s apart
        points.push_back({Eigen::Vector3f(0.1f * static_cast<float>(i), 0.0f, 0.0f), 1.0f, 0.01 * i});
    const SectionBall ball{Eigen::Vector3f(5.0f, 0.0f, 0.0f), 1.5f};
    const std::vector<SavedPoint> kept = section_points(points, 0.0, 1.0, 1000, ball);
    REQUIRE(kept.size() == 31); // x = 3.5 .. 6.5
    for (const SavedPoint &p : kept)
        CHECK(ball.holds(p.position));
    CHECK(section_points(points, 0.0, 1.0, 1000).size() == 100); // no ball: the whole time

    Session session;
    for (int i = 0; i < 100; i++)
        session.add_point({Eigen::Vector3f(0.1f * static_cast<float>(i), 0.0f, 0.0f), 1.0f, 0.01f * static_cast<float>(i), 0.0f});
    SectionCloud pass;
    pass.id = 3;
    pass.from_s = 0.0f;
    pass.to_s = 1.0f;
    pass.ball = ball;
    pass.points.assign(31, CloudPoint{Eigen::Vector3f(5.0f, 0.0f, 0.0f), 1.0f, 0.5f, 0.0f});
    session.add_section(pass);
    CHECK(session.shown_cloud_points() == 100 - 31); // the overview outside the ball stays, in the pass's time too
    session.drop_section(3);
    CHECK(session.shown_cloud_points() == 100);
}

TEST_CASE("full density: a section takes the place of the overview's own points in its range; they come back when it goes")
{
    Session session;
    for (int i = 0; i < 300000; i++) // three chunks of the cloud
        session.add_point({Eigen::Vector3f(static_cast<float>(i), 0, 0), 1.0f, 0.001f * static_cast<float>(i), 0.0f});
    REQUIRE(session.cloud().size() == 3);
    const auto cloud_points = [&] {
        std::size_t n = 0;
        for (const CloudChunk &c : session.cloud())
            n += c.points.size();
        return n;
    };
    const auto cloud_inside = [&](float from, float to) {
        std::size_t n = 0;
        for (const CloudChunk &c : session.cloud())
            for (const CloudPoint &p : c.points)
                n += p.time_s >= from && p.time_s <= to;
        return n;
    };
    const std::uint64_t revision_before = session.cloud()[0].revision;

    SectionCloud a;
    a.id = 7;
    a.from_s = 50.0f;
    a.to_s = 150.0f; // across the first two chunks
    a.points.assign(1234, CloudPoint{Eigen::Vector3f::Zero(), 1.0f, 100.0f, 0.0f});
    session.add_section(a);
    CHECK(session.points() == 300000); // the overview's count stays
    CHECK(cloud_inside(50.0f, 150.0f) == 0);
    CHECK(cloud_points() + 100001 == 300000);
    CHECK(session.shown_cloud_points() == cloud_points());
    CHECK(session.section_points() == 1234);
    CHECK(session.cloud()[0].revision != revision_before); // to the graphics card again

    // a second section overlapping the first: its points stay hidden while either covers them
    SectionCloud b = a;
    b.id = 8;
    b.from_s = 140.0f;
    b.to_s = 200.0f;
    session.add_section(b);
    CHECK(cloud_inside(50.0f, 200.0f) == 0);
    session.drop_section(7);
    CHECK(cloud_inside(50.0f, 139.99f) > 0);
    CHECK(cloud_inside(140.0f, 200.0f) == 0);
    CHECK(session.sections().size() == 1);
    session.drop_section(8);
    CHECK(cloud_points() == 300000);
    CHECK(session.sections().empty());
    session.drop_section(99); // not there: nothing happens
    CHECK(cloud_points() == 300000);

    // a point added later inside a section is kept aside too; clearing the cloud clears the sections
    session.add_section(a);
    session.add_point({Eigen::Vector3f::Zero(), 1.0f, 60.0f, 0.0f});
    CHECK(cloud_inside(50.0f, 150.0f) == 0);
    session.drop_section(7);
    CHECK(cloud_points() == 300001);
    session.add_section(a);
    session.clear_cloud();
    CHECK(session.sections().empty());
    CHECK(session.shown_cloud_points() == 0);
}

TEST_CASE("full density: the overview's coarser levels keep one point per voxel of each raised grid, nested")
{
    // a 2 m square floor at the finest grid
    const double finest = 0.025;
    std::vector<SavedPoint> points;
    for (int x = 0; x < 80; x++)
        for (int y = 0; y < 80; y++)
        {
            SavedPoint p;
            p.position = Eigen::Vector3f(static_cast<float>(x * finest + 0.001), static_cast<float>(y * finest + 0.001), 0.0f);
            points.push_back(p);
        }
    const std::vector<std::uint8_t> level = coarser_levels(points, finest);
    REQUIRE(level.size() == points.size());
    std::size_t before = points.size();
    for (int l = 1; l <= coarser_grid_levels; l++)
    {
        const double grid = coarser_grid_m(finest, l);
        CHECK(grid == doctest::Approx(finest * std::pow(1.5, l)));
        // the points of this level: one per voxel of its grid, every voxel of the level below still held
        std::vector<std::uint64_t> held, below;
        for (std::size_t i = 0; i < points.size(); i++)
        {
            if (level[i] >= l)
                held.push_back(voxel_key(points[i].position, grid));
            if (level[i] >= l - 1)
                below.push_back(voxel_key(points[i].position, grid));
        }
        std::sort(held.begin(), held.end());
        CHECK(std::adjacent_find(held.begin(), held.end()) == held.end());
        std::sort(below.begin(), below.end());
        below.erase(std::unique(below.begin(), below.end()), below.end());
        CHECK(held == below);
        CHECK(held.size() < before);
        before = held.size();
    }
    // the first point of each voxel is the one kept
    CHECK(level[0] == coarser_grid_levels);
}

TEST_CASE("full density: the points drawn within a frame at each point size, as measured")
{
    CHECK(points_within_frame(1.0f) == doctest::Approx(6.6e6));
    CHECK(points_within_frame(1.4f) == doctest::Approx(6.6e6));
    CHECK(points_within_frame(2.7f) == doctest::Approx(6.25e6));
    CHECK(points_within_frame(4.0f) == doctest::Approx(5.9e6));
    CHECK(points_within_frame(6.0f) == doctest::Approx(5.9e6));
    CHECK(points_within_frame(9.0f) == doctest::Approx(5.9e6));
}

TEST_CASE("full density: with sections loaded the overview is drawn coarser to stay within a frame, whole without them")
{
    // the overview's points at each level, 5 M at level 0
    const std::array<std::size_t, coarser_grid_levels + 1> shown_at{5000000, 4600000, 4000000, 3200000, 2400000, 1700000, 1100000, 700000};
    // no sections: the overview whole at any size
    CHECK(overview_level(shown_at, 0, 6.0f) == 0);
    // a small section beside the whole overview fits at 1.4 px (6.6 M)
    CHECK(overview_level(shown_at, 1000000, 1.4f) == 0);
    // 4.5 M of a section at 1.4 px leave 2.1 M: level 5
    CHECK(overview_level(shown_at, 4500000, 1.4f) == 5);
    // 5 M at 4 px leave 0.9 M: level 7
    CHECK(overview_level(shown_at, 5000000, 4.0f) == 7);
    // more than fits beside any level: the coarsest
    CHECK(overview_level(shown_at, 6000000, 6.0f) == coarser_grid_levels);
}
