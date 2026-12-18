// The result view's full density for marked sections, without a file or the graphics card (per-term-probes 10.2b,
// design D28): the chunks of a section, its points within the limit, the loaded limit's order, and the scene's sections
// in place of the overview's own points.

#include <doctest/doctest.h>

#include "full_density.h"
#include "memory_budget.h"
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

TEST_CASE("full density: a section keeps every one of its points, in time order")
{
    std::vector<SavedPoint> points = timed_points(1000, 0.0, 0.01); // 0 to 9.99 s
    std::reverse(points.begin(), points.end());                     // the order read does not matter
    const std::vector<SavedPoint> inside = section_points(points, 2.0, 3.0);
    REQUIRE(inside.size() == 101); // 2.00 to 3.00 s, both ends
    for (std::size_t i = 1; i < inside.size(); i++)
        CHECK(inside[i].time_s > inside[i - 1].time_s);
    CHECK(inside.front().time_s == doctest::Approx(2.0));
    CHECK(inside.back().time_s == doctest::Approx(3.0));
    CHECK(section_points(points, 20.0, 30.0).empty());
}

TEST_CASE("full density: the loaded sections count what is shown, each once")
{
    LoadedSections s;
    s.add(1, 40);
    s.add(2, 90);
    CHECK(s.points() == 130);
    s.add(1, 40); // there already: not counted twice
    CHECK(s.points() == 130);
    CHECK(s.holds(1));
    // the user deleted the mark: its points go at once, a second time nothing
    CHECK(s.remove(2));
    CHECK(s.points() == 40);
    CHECK_FALSE(s.holds(2));
    CHECK_FALSE(s.remove(2));
}

namespace
{
    constexpr std::size_t plenty = 1000000000; // of memory, in points

    // the book's next section read and filed with this many points
    SectionFiled read_and_file(SectionBook &book, std::size_t points, const std::string &error = "", std::size_t memory = plenty)
    {
        const std::optional<SectionRead> read = book.next(memory);
        REQUIRE(read);
        return book.file(*read, points, error);
    }
}

TEST_CASE("section book: a section is loaded with every point while the memory holds it, however many there are")
{
    // the user, 2026-12-18: "no room" for sections that had room; only the memory bounds them (design D37)
    SectionBook book;
    CHECK(book.ask(1, 0.0, 1.0, std::nullopt) == 0); // not the shown result's
    book.belong_to(1);
    CHECK_FALSE(book.has_requests());
    const std::uint64_t a = book.ask(1, 0.0, 1.0, std::nullopt), b = book.ask(1, 3.0, 2.0, std::nullopt);
    REQUIRE(a != 0);
    REQUIRE(b != a);
    CHECK(book.status(a) == SectionStatus::Asked);
    CHECK(read_and_file(book, 40000000) == SectionFiled::Loaded);
    const std::optional<SectionRead> read = book.next(30000000);
    REQUIRE(read);
    CHECK(read->from_s == 2.0); // in their order, the earlier time first
    CHECK(read->most_points == 30000000);
    CHECK(book.status(b) == SectionStatus::Reading);
    CHECK(book.file(*read, 30000000, "") == SectionFiled::Loaded); // as many as the memory holds
    CHECK(book.status(a) == SectionStatus::Shown);
    CHECK(book.status(b) == SectionStatus::Shown);
    CHECK(book.state().loaded_points == 70000000);
    CHECK_FALSE(book.next(plenty).has_value());
    CHECK(book.drop(a));
    CHECK_FALSE(book.drop(a)); // not there any more
    CHECK(book.state().loaded_points == 30000000);
}

TEST_CASE("section book: one the memory does not hold is not loaded, says so, and is asked again only by the user")
{
    SectionBook book;
    book.belong_to(1);
    const std::uint64_t a = book.ask(1, 0.0, 1.0, std::nullopt), b = book.ask(1, 1.0, 2.0, std::nullopt);
    CHECK(read_and_file(book, 60, "", 100) == SectionFiled::Loaded);
    CHECK(read_and_file(book, 41, "", 40) == SectionFiled::NoMemory);
    CHECK(book.status(b) == SectionStatus::NoMemory);
    CHECK(book.wanted(b)); // the next frame does not ask it again
    CHECK(book.state().loaded_points == 60);
    // a deleted: memory is free, but nothing is read on its own
    CHECK(book.drop(a));
    CHECK_FALSE(book.has_requests());
    // "Try again" drops it and asks anew
    CHECK_FALSE(book.drop(b)); // nothing of it was loaded
    CHECK(book.status(b) == SectionStatus::None);
    CHECK_FALSE(book.wanted(b));
    const std::uint64_t again = book.ask(1, 1.0, 2.0, std::nullopt);
    CHECK(read_and_file(book, 41, "", 100) == SectionFiled::Loaded);
    CHECK(book.status(again) == SectionStatus::Shown);
}

TEST_CASE("section book: a spot's pass is read with the detail around a spot as it is then")
{
    SectionBook book;
    book.belong_to(4);
    book.set_spot_radius(1.5f);
    book.ask(4, 0.0, 1.0, Eigen::Vector3f(1.0f, 2.0f, 3.0f));
    book.set_spot_radius(0.5f);
    const std::optional<SectionRead> read = book.next(plenty);
    REQUIRE(read);
    REQUIRE(read->ball);
    CHECK(read->ball->radius_m == 0.5f);
    CHECK(read->ball->centre == Eigen::Vector3f(1.0f, 2.0f, 3.0f));
}

TEST_CASE("section book: a read ends given up, for a result no longer shown, or failed, and says which")
{
    SectionBook book;
    book.belong_to(1);
    // its mark deleted while it was read (the threading check of 2026-12-17: it was logged as loaded)
    const std::uint64_t a = book.ask(1, 0.0, 1.0, std::nullopt);
    std::optional<SectionRead> read = book.next(plenty);
    REQUIRE(read);
    CHECK(book.reading());
    CHECK(book.wanted(a));
    CHECK_FALSE(book.drop(a));
    CHECK_FALSE(book.wanted(a));
    CHECK(book.file(*read, 5, "") == SectionFiled::GivenUp);
    CHECK_FALSE(book.reading());
    CHECK(book.loaded_points() == 0);

    // read for result 1 while result 2 is shown and has its own: never touches 2's (the threading check: a late read
    // reset the newer result's sections)
    book.ask(1, 0.0, 1.0, std::nullopt);
    const std::optional<SectionRead> old = book.next(plenty);
    REQUIRE(old);
    book.belong_to(2);
    CHECK_FALSE(book.wanted(old->id));
    const std::uint64_t b = book.ask(2, 0.0, 1.0, std::nullopt);
    REQUIRE(b != 0);
    CHECK(book.file(*old, 5, "") == SectionFiled::OtherResult);
    CHECK(read_and_file(book, 7) == SectionFiled::Loaded);
    CHECK(book.loaded_points() == 7);
    CHECK(book.wanted(b));

    // a read that failed is said in its box (the threading check: only in the log), and not asked again every frame
    const std::uint64_t failed = book.ask(2, 0.0, 1.0, std::nullopt);
    CHECK(read_and_file(book, 0, "scan_lio_3.laz is damaged") == SectionFiled::Failed);
    CHECK(book.status(failed) == SectionStatus::Failed);
    CHECK(book.wanted(failed));
    // another result: forgotten
    book.belong_to(3);
    CHECK(book.status(failed) == SectionStatus::None);
}

TEST_CASE("full density: a spot's pass keeps only the points within its ball, and only those of the overview give way")
{
    // the user, 2026-12-17: a pass's time holds everything the sensor saw, tens of metres around; 1.5 m around the spot
    std::vector<SavedPoint> points;
    for (int i = 0; i < 100; i++) // along x, 0.1 m apart, 0.01 s apart
        points.push_back({Eigen::Vector3f(0.1f * static_cast<float>(i), 0.0f, 0.0f), 1, 1, 0.01 * i});
    const SectionBall ball{Eigen::Vector3f(5.0f, 0.0f, 0.0f), 1.5f};
    const std::vector<SavedPoint> kept = section_points(points, 0.0, 1.0, ball);
    REQUIRE(kept.size() == 31); // x = 3.5 .. 6.5
    for (const SavedPoint &p : kept)
        CHECK(ball.holds(p.position));
    CHECK(section_points(points, 0.0, 1.0).size() == 100); // no ball: the whole time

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
    // a point added later in the pass's time: kept aside only inside the ball (master review of eee39258: by time alone,
    // tens of metres of the overview went)
    session.add_point({Eigen::Vector3f(9.0f, 0.0f, 0.0f), 1.0f, 0.5f, 0.0f}); // outside the ball
    CHECK(session.shown_cloud_points() == 100 - 31 + 1);
    session.add_point({Eigen::Vector3f(5.0f, 0.0f, 0.0f), 1.0f, 0.5f, 0.0f}); // inside it
    CHECK(session.shown_cloud_points() == 100 - 31 + 1);
    session.drop_section(3);
    CHECK(session.shown_cloud_points() == 102);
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
    // hidden (10.4d): not counted, the overview's points come back where only it lies; shown: aside again
    session.set_section_shown(8, false);
    CHECK(session.section_points() == 0);
    CHECK(cloud_inside(140.0f, 200.0f) > 0);
    CHECK(session.sections().size() == 1); // in memory still
    session.set_section_shown(8, true);
    CHECK(session.section_points() == 1234);
    CHECK(cloud_inside(140.0f, 200.0f) == 0);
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

TEST_CASE("full density: the overview is drawn at the finest level the measured frame allows, with the sections")
{
    // the overview's points at each level, 5 M at level 0
    const std::array<std::size_t, coarser_grid_levels + 1> shown_at{5000000, 4600000, 4000000, 3200000, 2400000, 1700000, 1100000, 700000};
    // nothing measured yet: whole
    CHECK(overview_level(shown_at, 4500000, std::nullopt) == 0);
    // no sections, a card that draws 6.6 M: whole; one that draws 3 M: level 4, without any section
    CHECK(overview_level(shown_at, 0, 6600000) == 0);
    CHECK(overview_level(shown_at, 0, 3000000) == 4);
    // a small section beside the whole overview fits within 6.6 M
    CHECK(overview_level(shown_at, 1000000, 6600000) == 0);
    // 4.5 M of a section leave 2.1 M: level 5
    CHECK(overview_level(shown_at, 4500000, 6600000) == 5);
    // 5 M within 5.9 M leave 0.9 M: level 7
    CHECK(overview_level(shown_at, 5000000, 5900000) == 7);
    // more than fits beside any level: the coarsest
    CHECK(overview_level(shown_at, 6000000, 5900000) == coarser_grid_levels);
    // a card 10 times stronger: the whole overview beside 45 M of sections
    CHECK(overview_level(shown_at, 45000000, 66000000) == 0);
}

TEST_CASE("full density: the overview's most points from the free memory, in steps that keep the saved overview's key")
{
    // a quarter at 64 bytes a point, a power of two of millions
    CHECK(overview_points_for_memory(std::uint64_t{16} << 30) == 64000000);
    CHECK(overview_points_for_memory(std::uint64_t{15} << 30) == 32000000);
    CHECK(overview_points_for_memory(0) == 1000000);
}

TEST_CASE("full density: the most points of a section from the free memory")
{
    // half of it at 96 bytes a point
    CHECK(section_points_for_memory(std::uint64_t{16} << 30) == 89478485);
    CHECK(section_points_for_memory(0) == 0); // nothing free: nothing loaded
}

TEST_CASE("full density: a saved overview serves another most points when it holds them and was not cut by a lower cap")
{
    // master review of 12e81a05: the cap follows the free memory; every move rebuilt every saved overview
    OverviewKey asked;
    asked.finest_m = 0.025;
    asked.coarsest_m = 0.10;
    asked.max_points = 64000000;
    OverviewKey saved = asked;
    saved.max_points = 5000000;
    CHECK(overview_serves(saved, 2740000, false, asked));      // never cut: the same at any cap that holds it
    CHECK_FALSE(overview_serves(saved, 5000000, true, asked)); // cut at 5 M: 64 M would keep more
    saved.max_points = 64000000;
    asked.max_points = 32000000;
    CHECK(overview_serves(saved, 30000000, true, asked));       // cut at 64 M to 30 M: 32 M stops at the same step
    CHECK_FALSE(overview_serves(saved, 40000000, true, asked)); // more than 32 M
    saved.coarsest_m = 0.05;
    CHECK_FALSE(overview_serves(saved, 1000, false, asked)); // other grids
}

TEST_CASE("full density: a hidden section stays in memory, is not counted as drawn, and shows again at once")
{
    // the user, 2026-12-18: "not each of them should be visible so they are not redrawn and making view slower"
    SectionBook book;
    book.belong_to(1);
    const std::uint64_t a = book.ask(1, 0.0, 1.0, std::nullopt), b = book.ask(1, 1.0, 2.0, std::nullopt);
    CHECK(read_and_file(book, 80) == SectionFiled::Loaded);
    CHECK(read_and_file(book, 60) == SectionFiled::Loaded);
    book.set_shown(a, false);
    CHECK(book.status(a) == SectionStatus::Hidden);
    CHECK(book.loaded_points() == 60);
    CHECK(book.state().hidden == 1);
    CHECK(book.state().hidden_points == 80);
    book.set_shown(a, true);
    CHECK(book.status(a) == SectionStatus::Shown);
    CHECK(book.loaded_points() == 140);
    // dropped while hidden: gone from the count of the hidden too
    book.set_shown(b, false);
    CHECK(book.drop(b));
    CHECK(book.state().hidden == 0);
    CHECK(book.status(b) == SectionStatus::None);
}

TEST_CASE("full density: a section hidden before it is loaded joins hidden; shown again before, it joins shown")
{
    // clean-code review of 10.4d: a range of a hidden place was first shown, then hidden after the fact
    SectionBook book;
    book.belong_to(1);
    const std::uint64_t a = book.ask(1, 0.0, 1.0, std::nullopt), b = book.ask(1, 1.0, 2.0, std::nullopt);
    book.set_shown(a, false);
    book.set_shown(a, false); // every frame
    book.set_shown(b, false);
    book.set_shown(b, true);
    CHECK(read_and_file(book, 500) == SectionFiled::Loaded);
    CHECK(read_and_file(book, 60) == SectionFiled::Loaded);
    CHECK(book.status(a) == SectionStatus::Hidden);
    CHECK(book.status(b) == SectionStatus::Shown);
    CHECK(book.loaded_points() == 60);
    book.set_shown(99, false); // never asked: nothing
    CHECK(book.status(99) == SectionStatus::None);
}
