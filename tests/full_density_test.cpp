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
    CHECK(section_room(shown_at, 6000000) == 5000000);
    shown_at.back() = 50000000;
    CHECK(section_room(shown_at, 6000000) == 0);
    // the limit: what a frame leaves them with the overview whole
    shown_at.fill(1000000);
    shown_at.front() = 4000000;
    CHECK(section_limit(shown_at, 6000000) == 2000000);
    // master review of 12e81a05: against the overview as drawn without them; here at level 1 (1 M), not the whole 4 M
    CHECK(section_limit(shown_at, 3000000) == 2000000);
    // not even its coarsest fits: nothing
    shown_at.fill(5000000);
    CHECK(section_limit(shown_at, 3000000) == 0);
}

namespace
{
    // the book's next section read and filed with this many points
    SectionFiled read_and_file(SectionBook &book, std::size_t points, const std::string &error = "")
    {
        const std::optional<SectionRead> read = book.next();
        REQUIRE(read);
        return book.file(*read, points, error);
    }
}

TEST_CASE("section book: a section over the limit waits for consent, one beyond the room until room is made; nothing goes on its own")
{
    SectionBook book;
    book.set_budget(10, 1.5f);
    CHECK(book.ask(1, 0.0, 1.0, std::nullopt) == 0); // not the shown result's
    book.belong_to(1);
    const std::uint64_t a = book.ask(1, 0.0, 1.0, std::nullopt);
    const std::uint64_t b = book.ask(1, 2.0, 3.0, std::nullopt);
    REQUIRE(a != 0);
    REQUIRE(b != a);
    // the room is not known yet (the cloud not drawn): over the limit a section waits for the user, never "no room"
    // (the threading check of 2026-12-17: a room of 0 judged it "no room" for good)
    CHECK(read_and_file(book, 7) == SectionFiled::Loaded);
    CHECK(read_and_file(book, 6) == SectionFiled::Waits);
    FullDensityState state = book.state();
    CHECK(state.loaded_points == 7);
    CHECK(state.waiting == 1);
    CHECK(state.waiting_points == 6);
    CHECK(state.no_room == 0);
    CHECK(book.wanted(a));
    CHECK(book.wanted(b));
    CHECK_FALSE(book.has_requests());

    // the room known, small: b no longer fits even with consent
    CHECK_FALSE(book.set_room(12));
    CHECK(book.state().no_room == 1);
    CHECK_FALSE(book.consent()); // nothing to read: it stays
    // the room grows (a smaller point size): judged again, read again with the consent given
    CHECK(book.set_room(20));
    CHECK(read_and_file(book, 6) == SectionFiled::Loaded);
    CHECK(book.state().loaded_points == 13);
    CHECK(book.state().over_limit);

    // a section beyond the room waits; a's mark deleted frees room and takes the loaded ones back within the limit:
    // the consent goes, so c (over the limit again) waits for the user, not read until then
    const std::uint64_t c = book.ask(1, 4.0, 5.0, std::nullopt);
    CHECK(read_and_file(book, 10) == SectionFiled::NoRoom);
    CHECK(book.drop(a));
    CHECK_FALSE(book.state().over_limit);
    CHECK_FALSE(book.has_requests());
    CHECK(book.state().waiting == 1);
    CHECK(book.state().no_room == 0);
    CHECK(book.consent());
    CHECK(read_and_file(book, 10) == SectionFiled::Loaded);
    CHECK(book.state().loaded_points == 16);
    // a loaded one deleted while still over the limit keeps the consent; back within it the consent goes
    const std::uint64_t d = book.ask(1, 6.0, 7.0, std::nullopt);
    CHECK(read_and_file(book, 2) == SectionFiled::Loaded);
    CHECK(book.drop(d));
    CHECK(book.state().over_limit);
    CHECK(book.drop(c));
    CHECK_FALSE(book.state().over_limit);
    CHECK_FALSE(book.drop(c)); // not there any more
}

TEST_CASE("section book: a new limit or detail around a spot reads the waiting sections again, with the values of now")
{
    // master review of eee39258: a waiting section was read again with the ball and limit it was asked with
    SectionBook book;
    book.set_budget(10, 1.5f);
    book.set_room(1000);
    book.belong_to(4);
    book.ask(4, 0.0, 1.0, std::nullopt);
    const std::uint64_t spot = book.ask(4, 0.0, 1.0, Eigen::Vector3f(1.0f, 2.0f, 3.0f));
    CHECK(read_and_file(book, 9) == SectionFiled::Loaded);
    std::optional<SectionRead> read = book.next();
    REQUIRE(read);
    REQUIRE(read->ball);
    CHECK(read->ball->radius_m == 1.5f);
    CHECK(read->limit == 10);
    CHECK(book.file(*read, 8, "") == SectionFiled::Waits);
    CHECK_FALSE(book.set_budget(10, 1.5f)); // the same: nothing
    CHECK(book.set_budget(10, 0.5f));       // the detail lowered: the waiting spot read again, its ball of now
    read = book.next();
    REQUIRE(read);
    CHECK(read->id == spot);
    REQUIRE(read->ball);
    CHECK(read->ball->radius_m == 0.5f);
    CHECK(read->ball->centre == Eigen::Vector3f(1.0f, 2.0f, 3.0f));
    CHECK(book.file(*read, 1, "") == SectionFiled::Loaded);
    CHECK(book.state().waiting == 0);
}

TEST_CASE("section book: a read ends given up, for a result no longer shown, or failed, and says which")
{
    SectionBook book;
    book.set_budget(100, 1.5f);
    book.belong_to(1);
    // its mark deleted while it was read (the threading check of 2026-12-17: it was logged as loaded)
    const std::uint64_t a = book.ask(1, 0.0, 1.0, std::nullopt);
    std::optional<SectionRead> read = book.next();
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
    const std::optional<SectionRead> old = book.next();
    REQUIRE(old);
    book.belong_to(2);
    CHECK_FALSE(book.wanted(old->id));
    const std::uint64_t b = book.ask(2, 0.0, 1.0, std::nullopt);
    REQUIRE(b != 0);
    CHECK(book.file(*old, 5, "") == SectionFiled::OtherResult);
    CHECK(read_and_file(book, 7) == SectionFiled::Loaded);
    CHECK(book.loaded_points() == 7);
    CHECK(book.wanted(b));

    // a read that failed is said where the list shows it, until a section loads (the threading check: only in the log)
    book.ask(2, 0.0, 1.0, std::nullopt);
    CHECK(read_and_file(book, 0, "scan_lio_3.laz is damaged") == SectionFiled::Failed);
    CHECK(book.state().read_error == "scan_lio_3.laz is damaged");
    book.ask(2, 0.0, 1.0, std::nullopt);
    CHECK(read_and_file(book, 3) == SectionFiled::Loaded);
    CHECK(book.state().read_error.empty());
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

TEST_CASE("full density: the points drawn within a frame, measured from the card's time of recent frames")
{
    FrameCapacity c;
    // nothing known before five frames
    for (int k = 0; k < 4; k++)
        CHECK_FALSE(c.measured(3000000, 15.0));
    CHECK_FALSE(c.points().has_value());
    // 3 M in 15 ms: 6.6 M in 33 ms
    CHECK(c.measured(3000000, 15.0));
    REQUIRE(c.points().has_value());
    CHECK(static_cast<double>(*c.points()) == doctest::Approx(6600000.0));
    // a card 10 times faster gives 10 times as many, once its frames are the slower ones' 90 %
    FrameCapacity fast;
    for (int k = 0; k < 5; k++)
        fast.measured(3000000, 1.5);
    CHECK(static_cast<double>(*fast.points()) == doctest::Approx(66000000.0));
    // a change within a quarter does not move it (the level drawn would follow every frame)
    for (int k = 0; k < FrameCapacity::frames; k++)
        c.measured(3000000, 17.0);
    CHECK(static_cast<double>(*c.points()) == doctest::Approx(6600000.0));
    // a slower card or larger points: it follows
    for (int k = 0; k < FrameCapacity::frames; k++)
        c.measured(3000000, 30.0);
    CHECK(static_cast<double>(*c.points()) == doctest::Approx(3300000.0));
    // an empty frame says nothing; a small one is counted as least_points, its time being mostly the frame's own
    FrameCapacity small;
    for (int k = 0; k < 5; k++)
    {
        CHECK_FALSE(small.measured(0, 1.0));
        small.measured(1000, 0.5);
    }
    CHECK(static_cast<double>(*small.points()) == doctest::Approx(FrameCapacity::frame_ms / (0.5 / FrameCapacity::least_points)));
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

TEST_CASE("full density: no section is read before the window has measured its frame")
{
    SectionBook book;
    book.belong_to(1);
    REQUIRE(book.ask(1, 0.0, 1.0, std::nullopt) != 0);
    CHECK_FALSE(book.has_requests());
    CHECK_FALSE(book.next().has_value());
    CHECK_FALSE(book.state().measured);
    CHECK(book.set_budget(1000, 1.5f));
    CHECK(book.state().measured);
    CHECK(book.next().has_value());
}

TEST_CASE("full density: read with nothing to keep, a section waits for room and is never loaded empty")
{
    // master review of 12e81a05: the overview at its coarsest fills the frame; an empty section would hide it
    SectionBook book;
    book.belong_to(1);
    book.set_budget(0, 1.5f);
    book.set_room(0);
    book.ask(1, 0.0, 1.0, std::nullopt);
    std::optional<SectionRead> read = book.next();
    REQUIRE(read.has_value());
    CHECK(read->limit == 0);
    CHECK(book.file(*read, 0, "") == SectionFiled::NoRoom);
    CHECK(book.loaded_points() == 0);
    CHECK(book.state().waiting == 0);
    CHECK(book.state().no_room == 1);
    // room made: beyond the limit 0 it waits for the user's consent; given, read again with the room as its limit
    CHECK_FALSE(book.set_room(500));
    CHECK(book.state().waiting == 1);
    CHECK(book.consent());
    read = book.next();
    REQUIRE(read.has_value());
    CHECK(read->limit == 500);
    CHECK(book.file(*read, 300, "") == SectionFiled::Loaded);
}

TEST_CASE("full density: a new limit reads again only the waiting sections it can change")
{
    // master review of 12e81a05: the limit moves with every section loaded; each change read every waiting one again
    SectionBook book;
    book.belong_to(1);
    book.set_budget(100, 1.5f);
    book.set_room(1000);
    const std::uint64_t a = book.ask(1, 0.0, 1.0, std::nullopt);
    std::optional<SectionRead> read = book.next();
    CHECK(book.file(*read, 80, "") == SectionFiled::Loaded);
    book.ask(1, 1.0, 2.0, std::nullopt); // 60 points: over the 100 with a
    read = book.next();
    CHECK(book.file(*read, 60, "") == SectionFiled::Waits);
    book.ask(1, 2.0, 3.0, std::nullopt); // thinned to the 100 it was read with
    read = book.next();
    CHECK(book.file(*read, 100, "") == SectionFiled::Waits);
    // the limit moves by a point: neither can join; nothing is read
    CHECK_FALSE(book.set_budget(101, 1.5f));
    CHECK(book.state().waiting == 2);
    // 150: the 60 fit beside a and are read again; the thinned one has at least 100: it waits, not read
    CHECK(book.set_budget(150, 1.5f));
    read = book.next();
    REQUIRE(read.has_value());
    CHECK(read->from_s == 1.0);
    CHECK_FALSE(book.next().has_value());
    CHECK(book.file(*read, 60, "") == SectionFiled::Loaded);
    // 250: its 100 fit beside the 140 loaded: read again, with the limit of now
    CHECK(book.set_budget(250, 1.5f));
    read = book.next();
    REQUIRE(read.has_value());
    CHECK(read->from_s == 2.0);
    CHECK(read->limit == 250);
    CHECK(book.drop(a));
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

TEST_CASE("full density: a hidden section is not counted, frees its room, and shows again within the limit or with consent")
{
    // the user, 2026-12-18: "not each of them should be visible so they are not redrawn and making view slower"
    SectionBook book;
    book.belong_to(1);
    book.set_budget(100, 1.5f);
    book.set_room(1000);
    const std::uint64_t a = book.ask(1, 0.0, 1.0, std::nullopt);
    std::optional<SectionRead> read = book.next();
    CHECK(book.status(a) == SectionStatus::Reading);
    CHECK(book.file(*read, 80, "") == SectionFiled::Loaded);
    CHECK(book.status(a) == SectionStatus::Shown);
    const std::uint64_t b = book.ask(1, 1.0, 2.0, std::nullopt);
    CHECK(book.status(b) == SectionStatus::Asked);
    read = book.next();
    CHECK(book.file(*read, 60, "") == SectionFiled::Waits); // 140 over the 100
    CHECK(book.status(b) == SectionStatus::Waiting);
    // a hidden: its 80 leave the count, b fits and is read again
    CHECK(book.hide(a));
    CHECK(book.status(a) == SectionStatus::Hidden);
    CHECK(book.loaded_points() == 0);
    CHECK(book.state().hidden == 1);
    CHECK(book.state().hidden_points == 80);
    read = book.next();
    REQUIRE(read.has_value());
    CHECK(book.file(*read, 60, "") == SectionFiled::Loaded);
    // a shown again: 140 over the limit, the user's consent first; given, shown
    CHECK(book.show(a) == SectionFit::NeedsConsent);
    CHECK(book.status(a) == SectionStatus::Hidden);
    book.consent();
    CHECK(book.show(a) == SectionFit::Fits);
    CHECK(book.loaded_points() == 140);
    // beyond the room even with consent: refused, stays hidden
    book.hide(a); // nothing waits: nothing to read
    CHECK(book.status(a) == SectionStatus::Hidden);
    book.set_room(100);
    CHECK(book.show(a) == SectionFit::NoRoom);
    CHECK(book.status(a) == SectionStatus::Hidden);
    // dropped while hidden: gone from the count of the hidden too
    CHECK(book.drop(a));
    CHECK(book.state().hidden == 0);
    CHECK(book.status(a) == SectionStatus::None);
}

TEST_CASE("full density: a section hidden before it is loaded joins hidden, never judged; one waiting stops waiting")
{
    // clean-code review of 10.4d: a range of a hidden place was first shown, then hidden after the fact
    SectionBook book;
    book.belong_to(1);
    book.set_budget(100, 1.5f);
    book.set_room(1000);
    const std::uint64_t a = book.ask(1, 0.0, 1.0, std::nullopt);
    CHECK_FALSE(book.hide(a)); // asked, not loaded: remembered
    std::optional<SectionRead> read = book.next();
    CHECK(book.file(*read, 500, "") == SectionFiled::Loaded); // over the limit, but hidden: not judged
    CHECK(book.status(a) == SectionStatus::Hidden);
    CHECK(book.loaded_points() == 0);
    // one waiting for the consent, hidden: read again and joins hidden
    const std::uint64_t b = book.ask(1, 1.0, 2.0, std::nullopt);
    const std::uint64_t c = book.ask(1, 2.0, 3.0, std::nullopt);
    read = book.next();
    CHECK(book.file(*read, 80, "") == SectionFiled::Loaded);
    read = book.next();
    CHECK(book.file(*read, 60, "") == SectionFiled::Waits);
    CHECK(book.hide(c));
    CHECK(book.state().waiting == 0);
    read = book.next();
    REQUIRE(read.has_value());
    CHECK(book.file(*read, 60, "") == SectionFiled::Loaded);
    CHECK(book.status(c) == SectionStatus::Hidden);
    CHECK(book.loaded_points() == 80);
    CHECK(book.status(b) == SectionStatus::Shown);
}
