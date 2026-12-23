// per-term-probes 10.5 (design D39): the passes that measured a spot, from the times of the points around it.

#include <doctest/doctest.h>

#include "spot_passes.h"

namespace
{
    // points every 0.1 s from one time to another
    void add_points(std::vector<double> &times, double from_s, int count)
    {
        for (int k = 0; k < count; k++)
            times.push_back(from_s + 0.1 * k);
    }
}

TEST_CASE("spot passes: a wall seen twice and one seen three times, whatever the points' order")
{
    std::vector<double> times;
    add_points(times, 300.0, 40);
    add_points(times, 10.0, 21); // the later pass stands first: chunks and cubes keep no time order
    SpotPasses passes = spot_passes_seen(times);
    REQUIRE(passes.seen.size() == 2);
    CHECK(passes.seen[0].from_s == doctest::Approx(10.0));
    CHECK(passes.seen[0].to_s == doctest::Approx(12.0));
    CHECK(passes.seen[0].points == 21);
    CHECK(passes.seen[1].from_s == doctest::Approx(300.0));
    CHECK(passes.seen[1].points == 40);
    CHECK(passes.stray_points == 0);

    add_points(times, 150.0, 5);
    passes = spot_passes_seen(times);
    REQUIRE(passes.seen.size() == 3);
    CHECK(passes.seen[1].from_s == doctest::Approx(150.0));
    CHECK(spot_passes_seen({}).seen.empty());
}

TEST_CASE("spot passes: one walk past the spot is one pass over many windows; a gap of two seconds parts two")
{
    std::vector<double> times;
    add_points(times, 0.0, 200); // 20 s without a gap: some twenty windows
    CHECK(spot_passes_seen(times).seen.size() == 1);

    // turned away for just under two seconds, and for two (exact in binary: the limit itself parts)
    std::vector<double> near_gap{0.0, 0.25, 0.5, 0.75, 1.0, 2.75, 3.0, 3.25, 3.5, 3.75};
    CHECK(spot_passes_seen(near_gap).seen.size() == 1);
    std::vector<double> gap{0.0, 0.25, 0.5, 0.75, 1.0, 3.0, 3.25, 3.5, 3.75, 4.0};
    CHECK(spot_passes_seen(gap).seen.size() == 2);
}

TEST_CASE("spot passes: a few stray points are no pass, and are counted")
{
    std::vector<double> times{50.0, 50.1, 50.2, 50.3};
    add_points(times, 10.0, 5);
    const SpotPasses passes = spot_passes_seen(times);
    REQUIRE(passes.seen.size() == 1);
    CHECK(passes.seen[0].points == 5);
    CHECK(passes.stray_points == 4);
}

TEST_CASE("spot passes: a time the walk was near and saw nothing there is named, not dropped")
{
    std::vector<double> times;
    add_points(times, 12.0, 10);
    add_points(times, 18.0, 10); // both within the first range: near once, seen twice
    const std::vector<SpotPass> seen = spot_passes_seen(times).seen;
    REQUIRE(seen.size() == 2);
    const auto none = near_not_seen({{10.0, 20.0}, {100.0, 110.0}}, seen);
    REQUIRE(none.size() == 1);
    CHECK(none[0][0] == 100.0);
    CHECK(near_not_seen({{10.0, 20.0}}, {}).size() == 1);
}

TEST_CASE("spot passes: every point has a pass, those between two the nearer one")
{
    const std::vector<SpotPass> seen{{10.0, 12.0, 9}, {20.0, 22.0, 9}, {40.0, 41.0, 9}};
    const std::vector<double> borders = pass_borders(seen);
    REQUIRE(borders.size() == 2);
    CHECK(borders[0] == 16.0);
    CHECK(borders[1] == 31.0);
    CHECK(pass_borders({{10.0, 12.0, 9}}).empty());
    CHECK(pass_borders({}).empty());
}
