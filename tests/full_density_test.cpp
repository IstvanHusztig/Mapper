// The result view's full density for marked sections, without a file or the graphics card (per-term-probes 10.2b,
// design D28): the chunks of a section, its points within the limit, the loaded limit's order, and the scene's sections
// in place of the overview's own points.

#include <doctest/doctest.h>

#include "full_density.h"
#include "scene.h"

#include <algorithm>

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

TEST_CASE("full density: over the marked limit the least recently used section goes, never the one just added")
{
    LoadedSections s(100);
    CHECK(s.add(1, 40).empty());
    CHECK(s.add(2, 40).empty());
    s.use(1); // 2 is now the oldest use
    CHECK(s.add(3, 40) == std::vector<std::uint64_t>{2});
    CHECK(s.holds(1));
    CHECK_FALSE(s.holds(2));
    CHECK(s.holds(3));
    CHECK(s.points() == 80);
    CHECK(s.add(1, 40).empty()); // there already: used again, not counted twice
    CHECK(s.points() == 80);
    CHECK(s.add(4, 90) == std::vector<std::uint64_t>{3, 1}); // oldest first, until within the limit
    CHECK(s.add(5, 100) == std::vector<std::uint64_t>{4});
    CHECK(s.points() == 100);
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
