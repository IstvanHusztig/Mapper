// per-term-probes 10.5 (design D39): the passes over a marked spot from its points loaded in the session, and the list's
// marks that keep them and colour the spot by them.

#include <doctest/doctest.h>

#include "gui_view_model.h"
#include "place_marks.h"
#include "spot_seen.h"

#include <chrono>
#include <cmath>

namespace
{
    constexpr double start_s = 1000.0;

    // points every 0.1 s around a place, from a time since the walk's start
    void add_points(SectionCloud &section, const Eigen::Vector3f &at, float from_s, int count)
    {
        for (int k = 0; k < count; k++)
        {
            CloudPoint p{};
            p.position = at + Eigen::Vector3f(0.0f, 0.0f, 0.001f * static_cast<float>(k));
            p.time_s = from_s + 0.1f * static_cast<float>(k);
            section.points.push_back(p);
        }
    }

    SectionCloud range(std::uint64_t id, float from_s, float to_s)
    {
        SectionCloud section;
        section.id = id;
        section.from_s = from_s;
        section.to_s = to_s;
        return section;
    }

    // a spot on a wall at x = 0 with three times the walk was near: 10-20 s, 100-110 s, 200-210 s
    ScenePlace spot_on_wall()
    {
        ScenePlace spot;
        spot.id = "A1";
        spot.added = true;
        spot.spot = spot.centre = Eigen::Vector3f::Zero();
        spot.time_s = start_s + 12.0;
        spot.analysis.emplace().passes = {{start_s + 10.0, start_s + 20.0}, {start_s + 100.0, start_s + 110.0}, {start_s + 200.0, start_s + 210.0}};
        spot.full_density = {1, 2, 3};
        return spot;
    }

    // seen at 12 s; the second time the wall stands 0.7 m beside (doubled); the third from behind it: only another floor
    Session doubled_wall()
    {
        Session session;
        session.start_s = start_s;
        SectionCloud first = range(1, 10.0f, 20.0f), second = range(2, 100.0f, 110.0f), third = range(3, 200.0f, 210.0f);
        add_points(first, Eigen::Vector3f::Zero(), 12.0f, 20);
        add_points(second, Eigen::Vector3f(0.7f, 0.0f, 0.0f), 103.0f, 30);
        add_points(third, Eigen::Vector3f(0.0f, 0.0f, -1.2f), 204.0f, 30);
        session.add_section(first);
        session.add_section(second);
        session.add_section(third);
        session.places = {spot_on_wall()};
        return session;
    }
}

TEST_CASE("spot seen: the passes that measured the spot; a wider region takes in the doubled wall; the other floor stays out")
{
    Session session = doubled_wall();
    ScenePlace &spot = session.places[0];
    SpotSeen seen = spot_seen(session, spot);
    CHECK(seen.complete);
    REQUIRE(seen.passes.seen.size() == 1);
    CHECK(seen.passes.seen[0].from_s == doctest::Approx(start_s + 12.0));
    CHECK(seen.passes.seen[0].points == 20);
    REQUIRE(seen.near_only.size() == 2);
    CHECK(seen.near_only[0] == spot.analysis->passes[1]);
    CHECK(seen.near_only[1] == spot.analysis->passes[2]);

    spot.analysis->radius_m = 1.0f;
    seen = spot_seen(session, spot);
    REQUIRE(seen.passes.seen.size() == 2);
    CHECK(seen.passes.seen[1].from_s == doctest::Approx(start_s + 103.0));
    REQUIRE(seen.near_only.size() == 1);
    CHECK(seen.near_only[0] == spot.analysis->passes[2]);
}

TEST_CASE("spot seen: no farther than its points are loaded, and that is said")
{
    // the wall's second image at 0.7 m; the third time's points at 1.2 m stand for what a ball of 1 m would not hold
    Session session;
    session.start_s = start_s;
    session.places = {spot_on_wall()};
    ScenePlace &spot = session.places[0];
    const Session wall = doubled_wall(); // named: it has to live as long as the loop reads its sections
    for (SectionCloud section : wall.sections())
    {
        section.ball = SectionBall{Eigen::Vector3f::Zero(), section.id == 2 ? 1.0f : 1.5f}; // read under two settings
        session.add_section(section);
    }
    spot.analysis->radius_m = 2.0f; // saved when the setting was larger
    SpotSeen seen = spot_seen(session, spot);
    CHECK(seen.radius_m == 1.0f);
    CHECK(seen.passes.seen.size() == 2);
    CHECK(seen.near_only.size() == 1);
    spot.analysis->radius_m = 0.5f;
    CHECK(spot_seen(session, spot).radius_m == 0.5f);
}

TEST_CASE("spot seen: nothing is said before every range is loaded; a time without a cloud is named, not taken for unseen")
{
    Session session = doubled_wall();
    session.drop_section(2);
    CHECK_FALSE(spot_seen(session, session.places[0]).complete); // still being read, unloaded or failed
    ScenePlace unasked = session.places[0];
    unasked.full_density.clear();
    CHECK_FALSE(spot_seen(session, unasked).complete);

    SectionCloud missing = range(2, 100.0f, 110.0f);
    missing.no_cloud = {{start_s + 100.0, start_s + 110.0}};
    session.add_section(missing);
    const SpotSeen seen = spot_seen(session, session.places[0]);
    CHECK(seen.complete);
    REQUIRE(seen.no_cloud.size() == 1);
    CHECK(seen.no_cloud[0][0] == start_s + 100.0);
    REQUIRE(seen.near_only.size() == 1); // the third, not the one without a cloud
    CHECK(seen.near_only[0] == session.places[0].analysis->passes[2]);
}

TEST_CASE("spot seen: kept until the loaded ranges or the radius change, and computed fast enough for a frame that changes them")
{
    Session session = doubled_wall();
    SpotSeenBook book;
    CHECK(book.of(session, session.places[0]).passes.seen.size() == 1);
    session.places[0].analysis->radius_m = 1.0f;
    CHECK(book.of(session, session.places[0]).passes.seen.size() == 2);
    session.drop_section(1);
    CHECK_FALSE(book.of(session, session.places[0]).complete);

    // two million points at the spot, more than any spot loaded so far: printed with -s
    SectionCloud large = range(1, 10.0f, 20.0f);
    for (int k = 0; k < 2000000; k++)
    {
        CloudPoint p{};
        p.time_s = 10.0f + 5e-6f * static_cast<float>((k * 7919ll) % 2000000);
        large.points.push_back(p);
    }
    session.add_section(large);
    const auto begin = std::chrono::steady_clock::now();
    const std::size_t passes = book.of(session, session.places[0]).passes.seen.size();
    const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
    MESSAGE("2 million points at one spot: " << ms << " ms");
    CHECK(passes == 2);
    CHECK(ms < 2000.0); // a loaded computer; measured far below
}

TEST_CASE("spot seen: the list colours one spot by its passes, and no longer on the second click")
{
    // no result is opened: the marks must not need one for it
    Session session = doubled_wall();
    session.places[0].analysis->radius_m = 1.0f;
    PlaceMarks marks;
    PlacesView view = marks.view(session, true);
    REQUIRE(view.seen.size() == 1);
    CHECK(view.seen[0].passes.seen.size() == 2);
    CHECK_FALSE(view.by_pass);
    CHECK_FALSE(marks.coloured_spot(session, theme(true)));

    GuiViewModel model;
    PlaceRequest request;
    request.colour_by_pass = 0;
    CHECK(marks.apply(request, session, std::nullopt, model.result()));
    CHECK(marks.view(session, true).by_pass == std::size_t{0});
    const std::optional<ColouredSpot> coloured = marks.coloured_spot(session, theme(true));
    REQUIRE(coloured);
    CHECK(coloured->colours(1));
    CHECK(coloured->colours(3));
    CHECK_FALSE(coloured->colours(4)); // another place's
    REQUIRE(coloured->borders.size() == 1);
    CHECK(coloured->borders[0] > 13.9f);
    CHECK(coloured->borders[0] < 103.0f);
    // the walk during a pass has its colour, the rest has none
    REQUIRE(coloured->walked.size() == 2);
    REQUIRE(coloured->pass_colours.size() == 2);
    for (std::size_t k = 0; k < 2; k++)
    {
        CHECK(coloured->of_walk(coloured->walked[k][0]) == &coloured->pass_colours[k]);
        CHECK(coloured->of_walk(coloured->walked[k][1]) == &coloured->pass_colours[k]);
    }
    CHECK(coloured->of_walk(coloured->borders[0]) == nullptr);
    CHECK(coloured->of_walk(coloured->walked[1][1] + 1.0f) == nullptr);

    // not while the spot is hidden: its points are not drawn, and the trajectory looks as always
    session.places[0].hidden = true;
    CHECK_FALSE(marks.coloured_spot(session, theme(true)));
    session.places[0].hidden = false;

    marks.apply(request, session, std::nullopt, model.result());
    CHECK_FALSE(marks.coloured_spot(session, theme(true)));

    // deleted while coloured: the next spot gets its number (A1), not its colours
    marks.apply(request, session, std::nullopt, model.result());
    REQUIRE(marks.coloured_spot(session, theme(true)));
    PlaceRequest remove;
    remove.delete_place = 0;
    marks.apply(remove, session, std::nullopt, model.result());
    REQUIRE(session.places.empty());
    session.places = {spot_on_wall()};
    CHECK_FALSE(marks.coloured_spot(session, theme(true)));
}

TEST_CASE("spot seen: the first colours of the passes are none the trajectory uses, and differ")
{
    for (const bool dark : {true, false})
    {
        CAPTURE(dark);
        const Theme &t = theme(dark);
        const std::array<Colour, pass_colour_count> colours = pass_colours(t);
        for (std::size_t a = 0; a < colours.size(); a++)
        {
            CAPTURE(a);
            for (const Colour &used : {t.trajectory, t.window_good, t.window_warning, t.window_bad, t.view})
                CHECK(difference(colours[a], used) > 0.15f);
            for (std::size_t b = 0; b < a; b++)
                CHECK(difference(colours[a], colours[b]) > 0.12f);
        }
    }
    CHECK(difference(theme(true).trajectory, theme(true).window_warning) < 0.1f); // two that look alike, for the scale
    // another trajectory: the passes keep away from it by themselves
    Theme other = theme(true);
    other.trajectory = other.window_good = pass_colours(theme(true))[0];
    for (const Colour &c : pass_colours(other))
        CHECK(difference(c, other.trajectory) > 0.12f);
}

TEST_CASE("spot seen: a colour picked for a pass stays with it, also when another pass comes before it")
{
    ScenePlace spot = spot_on_wall();
    const SpotPass early{1000.0, 1002.0, 9}, late{1100.0, 1101.0, 9};
    const Theme &t = theme(true);
    pick_pass_colour(spot, late, {1.0f, 0.0f, 0.5f});
    pick_pass_colour(spot, late, {0.2f, 0.4f, 0.6f}); // the last one counts
    CHECK(spot.analysis->pass_colours.size() == 1);
    std::vector<Colour> colours = colours_of_passes(spot, {late}, t);
    REQUIRE(colours.size() == 1);
    CHECK(difference(colours[0], {0.2f, 0.4f, 0.6f}) < 0.01f);
    colours = colours_of_passes(spot, {early, {1100.2, 1100.8, 5}}, t); // a smaller radius: fewer points of it
    REQUIRE(colours.size() == 2);
    CHECK(difference(colours[0], pass_colours(t)[0]) == 0.0f);
    CHECK(difference(colours[1], {0.2f, 0.4f, 0.6f}) < 0.01f);
    CHECK(colours_of_passes(spot, std::vector<SpotPass>(20, early), t).size() == 20);

    // a wider radius makes one pass of the two: the colour picked then counts, not one of theirs
    pick_pass_colour(spot, early, {1.0f, 1.0f, 0.0f});
    CHECK(spot.analysis->pass_colours.size() == 2);
    const SpotPass both{1000.0, 1101.0, 18};
    pick_pass_colour(spot, both, {0.0f, 0.0f, 1.0f});
    CHECK(spot.analysis->pass_colours.size() == 1);
    CHECK(difference(colours_of_passes(spot, {both}, t)[0], {0.0f, 0.0f, 1.0f}) < 0.01f);
}
