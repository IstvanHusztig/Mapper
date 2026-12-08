#include <doctest/doctest.h>

#include "passage_stations.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <map>
#include <set>
#include <vector>

// The passage stations (passage_stations.h, task 4.1 of passage-fit-stage) on the made-up readings, views and faces of
// tests/test_passage_stations.py: each case names its Python class and test, and checks what the Python test checks.

namespace
{
    const Eigen::Vector3d D(1.0, 0.0, 0.0);
    const PassageRule RULE{};

    struct Readings
    {
        std::vector<PassageWindowReading> rd;
        std::vector<double> start, end;
    };

    Readings readings(const std::vector<double> &ratio, const std::vector<Eigen::Vector3d> &axes = {}, const std::vector<bool> &rest = {}, double dur = 0.36)
    {
        Readings r;
        for (std::size_t k = 0; k < ratio.size(); k++)
        {
            PassageWindowReading w;
            w.present = true;
            w.rest = rest.empty() ? false : rest[k];
            w.ratio = ratio[k];
            w.weak = axes.empty() ? D : axes[k];
            r.rd.push_back(w);
            r.start.push_back(static_cast<double>(k) * dur);
            r.end.push_back(static_cast<double>(k + 1) * dur);
        }
        return r;
    }

    std::vector<double> repeat(std::initializer_list<std::pair<double, int>> parts)
    {
        std::vector<double> out;
        for (const auto &[v, n] : parts)
            out.insert(out.end(), static_cast<std::size_t>(n), v);
        return out;
    }

    std::vector<std::pair<int, int>> spans(const std::vector<PassageStretch> &s)
    {
        std::vector<std::pair<int, int>> out;
        for (const PassageStretch &x : s)
            out.emplace_back(x.first, x.last);
        return out;
    }

    MapFace face(double p, double seen = 0.0, bool blocking = false)
    {
        MapFace f;
        f.p = p;
        f.seen = {seen};
        f.n = 3;
        f.blocking = blocking;
        return f;
    }

    std::vector<MapFace> view(const std::vector<double> &faces, double seen = 0.0, const std::vector<double> &blocking = {})
    {
        std::vector<MapFace> out;
        for (const double p : faces)
            out.push_back(face(p, seen, std::find(blocking.begin(), blocking.end(), p) != blocking.end()));
        return out;
    }

    PassageView group(double t, const std::vector<double> &faces, double seen = 0.0, const std::vector<double> &blocking = {})
    {
        PassageView g;
        g.t0 = t;
        g.t1 = t + 1.0;
        g.faces = view(faces, seen, blocking);
        g.epochs = {PassageEpoch{t, {}}};
        g.offsets = {0.0};
        return g;
    }

    // a view's face with what the rays down the middle said about it (the Python's wall())
    MapFace wall(double p, double seen = 0.0, int stop = 0, int beyond = 0, double cover = 0.0, bool closes = false, bool far = false)
    {
        MapFace f = face(p, seen);
        f.stop = stop;
        f.beyond = beyond;
        f.cover = cover;
        f.closes = closes;
        f.side = static_cast<int>(passage_np::sign(seen - p));
        f.far = far;
        return f;
    }

    PassageView wgroup(double t, std::vector<MapFace> faces)
    {
        PassageView g;
        g.t0 = t;
        g.t1 = t + 1.0;
        bool far = false;
        for (const MapFace &f : faces)
            far = far || f.far;
        if (far)
            passage_face_flags(faces, RULE);
        g.faces = std::move(faces);
        g.epochs = {PassageEpoch{t, {}}};
        g.offsets = {0.0};
        return g;
    }

    EpochFace epoch_face(double d, int stop, int beyond, double across = 1.0, double vertical = 1.0, int side = 0)
    {
        EpochFace f;
        f.d = d;
        f.n = 40;
        f.obs = 1;
        f.far = true;
        f.across = across;
        f.vertical = vertical;
        f.stop = stop;
        f.beyond = beyond;
        f.side = side;
        return f;
    }

    // points of an outline: (lateral, height) on a grid over the given ranges (the Python's grid2)
    PassageOutline grid2(std::pair<double, double> lat, std::pair<double, double> up, double step = 0.05)
    {
        const std::vector<double> u = passage_np::arange(lat.first, lat.second + 1e-9, step);
        const std::vector<double> v = passage_np::arange(up.first, up.second + 1e-9, step);
        PassageOutline out;
        for (const double b : v)
            for (const double a : u)
                out.emplace_back(static_cast<float>(a), static_cast<float>(b));
        return out;
    }

    const std::pair<double, double> SECTION_LAT{-0.8, 0.8}, SECTION_UP{-1.3, 1.3};

    MapFace outlined(double p, const PassageOutline &hit, const PassageOutline &through = {}, double seen = 0.0, bool blocking = false)
    {
        MapFace f = face(p, seen, blocking);
        f.has_outline = true;
        f.hit = hit;
        f.through = through;
        return f;
    }

    std::vector<PassageJoin> joins_of(const std::vector<PassageView> &views, const PassagePredict *predict = nullptr)
    {
        return passage_build_map(views, RULE, predict).joins;
    }

    PassageView with_faces(double t0, double t1, std::vector<MapFace> faces)
    {
        PassageView g;
        g.t0 = t0;
        g.t1 = t1;
        g.faces = std::move(faces);
        g.epochs = {PassageEpoch{t0, {}}};
        g.offsets = {0.0};
        return g;
    }
} // namespace

// ---- class Stretches ------------------------------------------------------------------------------------------------------

TEST_CASE("passage stations: a straight blind run (Stretches.test_a_straight_blind_run)")
{
    const Readings r = readings(repeat({{0.5, 5}, {0.01, 30}, {0.5, 5}}));
    const std::vector<PassageStretch> s = passage_blind_stretches(r.rd, r.start, r.end, RULE);
    CHECK(spans(s) == std::vector<std::pair<int, int>>{{5, 34}});
    CHECK(std::abs(std::abs(s[0].direction.dot(D)) - 1.0) < 1e-7);
}

TEST_CASE("passage stations: a look along the passage stays inside (Stretches.test_a_look_along_the_passage_stays_inside)")
{
    const Readings r = readings(repeat({{0.01, 20}, {0.5, 5}, {0.01, 20}}));
    CHECK(spans(passage_blind_stretches(r.rd, r.start, r.end, RULE)) == std::vector<std::pair<int, int>>{{0, 44}});
}

TEST_CASE("passage stations: a bend ends a stretch (Stretches.test_a_bend_ends_a_stretch)")
{
    const Eigen::Vector3d turned(std::cos(passage_np::radians(60)), std::sin(passage_np::radians(60)), 0.0);
    std::vector<Eigen::Vector3d> axes(20, D);
    axes.insert(axes.end(), 20, turned);
    const Readings r = readings(repeat({{0.01, 40}}), axes);
    CHECK(spans(passage_blind_stretches(r.rd, r.start, r.end, RULE)) == std::vector<std::pair<int, int>>{{0, 19}, {20, 39}});
}

TEST_CASE("passage stations: short or mostly seeing runs are not stretches (Stretches.test_short_or_mostly_seeing_runs_are_not_stretches)")
{
    const Readings r = readings(repeat({{0.01, 8}}));
    CHECK(passage_blind_stretches(r.rd, r.start, r.end, RULE).empty());
    std::vector<double> mostly;
    for (int k = 0; k < 5; k++)
    {
        const std::vector<double> part = repeat({{0.01, 3}, {0.5, 12}});
        mostly.insert(mostly.end(), part.begin(), part.end());
    }
    const Readings r2 = readings(mostly);
    CHECK(passage_blind_stretches(r2.rd, r2.start, r2.end, RULE).empty());
}

TEST_CASE("passage stations: rest is never weak (Stretches.test_rest_is_never_weak)")
{
    const Readings r = readings(repeat({{0.01, 30}}), {}, std::vector<bool>(30, true));
    CHECK(passage_blind_stretches(r.rd, r.start, r.end, RULE).empty());
}

// ---- class Identity -------------------------------------------------------------------------------------------------------

TEST_CASE("passage stations: a face that stops the middle is not one seen through (Identity.test_a_face_that_stops_the_middle_is_not_one_seen_through)")
{
    const PassageView a = wgroup(0.0, {wall(10.0, 0.0, 100, 400), wall(13.0), wall(25.0, 0.0, 50, 0)});
    const PassageView b = wgroup(30.0, {wall(4.0, 0.0, 900, 0, 0.3), wall(7.0)});
    CHECK_FALSE(passage_same_face_possible(a.faces[0], b.faces[0], RULE));
    CHECK(joins_of({a, b}).empty());
}

TEST_CASE("passage stations: one closing wall joins two views (Identity.test_one_closing_wall_joins_two_views)")
{
    const PassageView a = wgroup(0.0, {wall(-3.9, 0.0, 2700, 0, 0.7, true), wall(14.8, 0.0, 11, 51), wall(40.76, 0.0, 71, 0, 0.0, true)});
    const PassageView b = wgroup(40.0, {wall(1.79, 0.0, 6900, 125, 0.74, true)});
    const std::vector<PassageJoin> joins = joins_of({a, b});
    REQUIRE(joins.size() == 1);
    CHECK(joins[0].single);
    CHECK(std::abs(joins[0].shift - 38.97) < 1e-6);
}

TEST_CASE("passage stations: two possible pairings refuse a single wall join in either order "
          "(Identity.test_two_possible_pairings_refuse_a_single_wall_join_in_either_order)")
{
    const PassageView a = wgroup(0.0, {wall(20.0, 17.0, 500, 0, 0.7, true)});
    const PassageView b = wgroup(30.0, {wall(2.0, 0.0, 500, 0, 0.7, true), wall(6.0, 5.0, 500, 0, 0.7, true)});
    CHECK(passage_single_wall_shifts(a.faces, b.faces, RULE).size() == 2);
    CHECK(joins_of({a, b}).empty());
    CHECK(joins_of({b, a}).empty());
}

TEST_CASE("passage stations: a single wall join does not depend on the order of the views "
          "(Identity.test_a_single_wall_join_does_not_depend_on_the_order_of_the_views)")
{
    const PassageView entry = wgroup(0.0, {wall(-3.9, 0.0, 2700, 0, 0.7, true), wall(40.76, 0.0, 71, 0, 0.0, false, true)});
    const PassageView turn = wgroup(40.0, {wall(1.79, 0.0, 6900, 125, 0.74, true)});
    for (const bool entry_first : {true, false})
    {
        CAPTURE(entry_first);
        const std::vector<PassageView> order = entry_first ? std::vector<PassageView>{entry, turn} : std::vector<PassageView>{turn, entry};
        const PassageMaps m = passage_build_map(order, RULE);
        REQUIRE(m.joins.size() == 1);
        const int k_entry = entry_first ? 0 : 1, k_turn = entry_first ? 1 : 0;
        CHECK(std::abs(m.origin[k_turn] - m.origin[k_entry] - 38.97) < 1e-6);
    }
}

TEST_CASE("passage stations: a pairing that puts a closing wall in front of a seen wall is impossible "
          "(Identity.test_a_pairing_that_puts_a_closing_wall_in_front_of_a_seen_wall_is_impossible)")
{
    PassageView a = wgroup(0.0, {wall(20.0, 0.0, 30, 300), wall(40.76, 0.0, 71, 0, 0.0, false, true)});
    const PassageView b = wgroup(30.0, {wall(1.79, 0.0, 6900, 0, 0.74, true)});
    passage_face_flags(a.faces, RULE);
    CHECK(passage_score_shift(a.faces, b.faces, 18.21, RULE).bad > 0);
}

TEST_CASE("passage stations: a matched wall still hides what lies behind it (Identity.test_a_matched_wall_still_hides_what_lies_behind_it)")
{
    const PassageView a = wgroup(0.0, {wall(5.0, 0.0, 500, 0, 0.7, true)});
    const PassageView b = wgroup(30.0, {wall(5.0), wall(10.0)});
    const ShiftScoreResult r = passage_score_shift(a.faces, b.faces, 0.0, RULE);
    CHECK(r.matches == 1);
    CHECK(r.bad > 0);
}

TEST_CASE("passage stations: flags are recomputed after a merge (Identity.test_flags_are_recomputed_after_a_merge)")
{
    MapFace f = face(10.0);
    f.stop = 20;
    f.beyond = 15;
    f.far = true;
    f.end = true;
    f.closes = true;
    MapFace g = face(14.0);
    g.stop = 5;
    g.far = true;
    std::vector<MapFace> faces{f, g};
    passage_face_flags(faces, RULE);
    CHECK_FALSE(faces[0].end);
    CHECK_FALSE(faces[0].closes);
}

TEST_CASE("passage stations: two epochs are not one view by a face that stops in one and is seen through in the other "
          "(Identity.test_two_epochs_are_not_one_view_by_a_face_that_stops_in_one_and_is_seen_through_in_the_other)")
{
    const auto epoch = [](double t, int stop, int beyond) { return PassageEpoch{t, {epoch_face(10.0, stop, beyond, 1.0, 1.0, -1)}}; };
    const PassageSection section{2.0, 2.6};
    CHECK(passage_views({epoch(0.25, 40, 0), epoch(0.75, 0, 40)}, section, RULE).size() == 2);
    CHECK(passage_views({epoch(0.25, 40, 0), epoch(0.75, 40, 0)}, section, RULE).size() == 1);
}

TEST_CASE("passage stations: a closing wall seen from the other side is another wall (Identity.test_a_closing_wall_seen_from_the_other_side_is_another_wall)")
{
    CHECK_FALSE(passage_same_face_possible(wall(-4.0, 0.0, 0, 0, 0.0, true), wall(3.0, 0.0, 0, 0, 0.0, true), RULE));
    CHECK(passage_same_face_possible(wall(-4.0, 0.0, 0, 0, 0.0, true), wall(-3.0, 1.0, 0, 0, 0.0, true), RULE));
}

TEST_CASE("passage stations: a far face with no rays down the middle is no end (Identity.test_a_far_face_with_no_rays_down_the_middle_is_no_end)")
{
    const auto epoch = [](int stop) { return PassageEpoch{0.25, {epoch_face(-7.75, stop, 0, 2.0, 2.0)}}; };
    const PassageSection section{3.0, 2.6};
    const MapFace blind = passage_views({epoch(0)}, section, RULE)[0].faces[0];
    const MapFace seen = passage_views({epoch(40)}, section, RULE)[0].faces[0];
    CHECK_FALSE(blind.end);
    CHECK(seen.end);
}

// ---- class Joins ----------------------------------------------------------------------------------------------------------

TEST_CASE("passage stations: four faces seen from both ends (Joins.test_four_faces_seen_from_both_ends)")
{
    const PassageMaps m = passage_build_map({group(0.0, {10.0, 13.0, 17.5, 30.0}), group(40.0, {4.0, 7.0, 11.5, 24.0})}, RULE);
    REQUIRE(m.joins.size() == 1);
    CHECK(std::abs(m.joins[0].shift - 6.0) < 1e-6);
    CHECK(m.comp[0] == m.comp[1]);
}

TEST_CASE("passage stations: identical doors at even spacing are not joined (Joins.test_identical_doors_at_even_spacing_are_not_joined)")
{
    const PassageMaps m = passage_build_map({group(0.0, {3.0, 6.0, 9.0, 12.0}), group(40.0, {2.0, 5.0, 8.0, 11.0})}, RULE);
    CHECK(m.joins.empty());
    CHECK(m.refused.size() == 1);
}

TEST_CASE("passage stations: two competing shifts are not joined (Joins.test_two_competing_shifts_are_not_joined)")
{
    CHECK(joins_of({group(0.0, {5.0, 9.0, 20.0, 24.0}), group(60.0, {2.0, 6.0, 12.0, 16.0})}).empty());
}

TEST_CASE("passage stations: a shift that hides a seen wall is impossible (Joins.test_a_shift_that_hides_a_seen_wall_is_impossible)")
{
    const PassageView a = group(0.0, {12.0, 15.0, 30.0}, 0.0, {30.0});
    const PassageView b = group(60.0, {-8.0, 0.0, 10.0}, 0.0, {10.0});
    const auto [best, runner] = passage_best_shift(a.faces, b.faces, RULE);
    REQUIRE(best);
    CHECK(std::abs(best->shift - 20.0) < 1e-6);
    CHECK(passage_score_shift(a.faces, b.faces, 15.0, RULE).bad > 0);
}

TEST_CASE("passage stations: a shift where two faces agree only between pair distances is found "
          "(Joins.test_a_shift_where_two_faces_agree_only_between_pair_distances_is_found)")
{
    const std::vector<double> spans_found = passage_agreeing_spans({0.0, 2.18, 10.0, 12.0}, {0.0, 2.0}, 0.10, 2);
    CHECK(std::any_of(spans_found.begin(), spans_found.end(), [](double s) { return std::abs(s - 0.09) < 0.011; }));
    const auto [best, runner] = passage_best_shift(view({0.0, 2.18, 10.0, 12.0}), view({0.0, 2.0}), RULE);
    REQUIRE(best);
    REQUIRE(runner);
    CHECK(std::abs(best->shift - 10.0) < 1e-6);
    CHECK(runner->matches == 2);
    CHECK(std::abs(runner->shift - 0.09) <= 0.011);
    CHECK(joins_of({group(0.0, {0.0, 2.18, 10.0, 12.0}), group(40.0, {0.0, 2.0})}).empty());
}

TEST_CASE("passage stations: a stretch found between pairs is scored where its faces agree "
          "(Joins.test_a_stretch_found_between_pairs_is_scored_where_its_faces_agree)")
{
    const std::vector<double> pa{0.0, 3.0, 7.12}, pb{0.0, 3.06, 7.0};
    const std::vector<double> found = passage_agreeing_spans(pa, pb, 0.10, 2);
    CHECK(std::any_of(found.begin(), found.end(), [&](double s) { return passage_match(pa, pb, s, 0.10).size() == 3; }));
}

TEST_CASE("passage stations: doors with one distinct closing wall join on the true shift "
          "(Joins.test_doors_with_one_distinct_closing_wall_join_on_the_true_shift)")
{
    PassageView a = wgroup(0.0, {wall(3.0), wall(6.0), wall(9.0), wall(12.0), wall(14.0, 0.0, 0, 0, 0.0, true)});
    PassageView b = wgroup(40.0, {wall(0.0, -1.0), wall(3.0), wall(6.0), wall(9.0), wall(11.0, 0.0, 0, 0, 0.0, true)});
    const std::vector<PassageJoin> joins = joins_of({a, b});
    REQUIRE(joins.size() == 1);
    CHECK(std::abs(joins[0].shift - 3.0) < 1e-6);
    for (PassageView *g : {&a, &b})
        for (MapFace &f : g->faces)
            f.closes = false;
    CHECK(joins_of({a, b}).empty());
}

TEST_CASE("passage stations: three chance faces do not win over the true two (Joins.test_three_chance_faces_do_not_win_over_the_true_two)")
{
    const std::vector<PassageView> views{group(0.0, {5.0, 8.0, 11.0, 40.0, 46.0}), group(60.0, {2.0, 5.0, 8.0, 30.0, 36.0})};
    const PassageMaps m = passage_build_map(views, RULE);
    CHECK(m.joins.empty());
    const std::vector<PassageCandidate> cands = passage_candidate_report(views, m, RULE);
    REQUIRE(!cands.empty());
    std::map<double, int> shifts;
    for (const ScoredShift &q : cands[0].shifts)
        shifts[passage_np::round2(q.shift)] = q.matches;
    CHECK(shifts[3.0] == 3);
    CHECK(shifts[10.0] == 2);
}

TEST_CASE("passage stations: a chance match far from its place is vetoed (Joins.test_a_chance_match_far_from_its_place_is_vetoed)")
{
    const std::vector<PassageView> views{group(0.0, {10.0, 13.0}), group(57.0, {-8.0, -5.0})};
    const PassagePredict at_zero = [](const std::vector<int> &, const std::vector<double> &, const std::vector<PassageJoin> &, int, int)
    { return std::pair<double, double>(0.0, 1.0); };
    const PassageMaps m = passage_build_map(views, RULE, &at_zero);
    CHECK(m.joins.empty());
    REQUIRE(m.vetoed.size() == 1);
    CHECK(std::abs(m.vetoed[0].shift - 18.0) < 1e-6);
    const std::vector<PassageCandidate> cands = passage_candidate_report(views, m, RULE, &at_zero);
    REQUIRE(!cands.empty());
    CHECK(cands[0].why == "vetoed by the place");
    const PassagePredict at_17 = [](const std::vector<int> &, const std::vector<double> &, const std::vector<PassageJoin> &, int, int)
    { return std::pair<double, double>(17.0, 1.0); };
    const std::vector<PassageJoin> joins = joins_of(views, &at_17);
    REQUIRE(joins.size() == 1);
    CHECK(joins[0].predicted == doctest::Approx(17.0));
}

TEST_CASE("passage stations: a duplicated view adds no evidence (Joins.test_a_duplicated_view_adds_no_evidence)")
{
    struct Case
    {
        std::vector<double> a, b;
        bool joined;
    };
    for (const Case &c : {Case{{10.0, 13.0, 17.5, 30.0}, {4.0, 7.0, 11.5, 24.0}, true}, Case{{3.0, 6.0, 9.0, 12.0}, {2.0, 5.0, 8.0, 11.0}, false}})
    {
        CAPTURE(c.joined);
        const PassageMaps plain = passage_build_map({group(0.0, c.a), group(40.0, c.b)}, RULE);
        const PassageMaps doubled = passage_build_map({group(0.0, c.a), group(0.0, c.a), group(40.0, c.b)}, RULE);
        CHECK(doubled.comp[0] == doubled.comp[1]);
        CHECK(std::abs(doubled.origin[1] - doubled.origin[0]) < 1e-6);
        CHECK((doubled.comp[2] == doubled.comp[0]) == c.joined);
        if (c.joined)
            CHECK(std::abs((doubled.origin[2] - doubled.origin[0]) - (plain.origin[1] - plain.origin[0])) < 1e-6);
    }
}

TEST_CASE("passage stations: a missing outline is told from a seen obstruction (Joins.test_a_missing_outline_is_told_from_a_seen_obstruction)")
{
    PassageOutline square;
    for (int i = 0; i < 9; i++)
        for (int j = 0; j < 9; j++)
            square.emplace_back(static_cast<float>(-0.4 + 0.1 * i), static_cast<float>(-0.4 + 0.1 * j));
    PassageOutline twice;
    for (const Eigen::Vector2f &v : square)
        twice.emplace_back(v * 2.0f);
    const MapFace seen = outlined(10.0, twice);
    for (const bool with_outline : {true, false})
    {
        CAPTURE(with_outline);
        MapFace hider = face(5.0, 0.0, true);
        if (with_outline)
        {
            hider.has_outline = true;
            hider.hit = square;
        }
        std::vector<ShiftWhy> why;
        const ShiftScoreResult r = passage_score_shift({hider}, {seen}, 0.0, RULE, &why);
        CHECK(r.bad == 1);
        REQUIRE(why.size() == 1);
        CHECK(why[0].kind == (with_outline ? "hides" : "hides (no outline: by place)"));
        CHECK(why[0].share.has_value() == with_outline);
        if (with_outline)
            CHECK(*why[0].share == 1.0);
        CHECK(why[0].samples == (with_outline ? 81 : 0));
    }
}

TEST_CASE("passage stations: a join of two views at a stretch's end moves nothing outside them "
          "(Joins.test_a_join_of_two_views_at_a_stretchs_end_moves_nothing_outside_them)")
{
    const std::vector<double> grid = passage_np::arange(0.0, 20.05, 0.1);
    const std::vector<PassageStep> kind(grid.size() - 1, PassageStep::walk);
    std::vector<double> along(grid.size()), x(grid.size());
    for (std::size_t k = 0; k < grid.size(); k++)
    {
        along[k] = grid[k] * 1.0;
        x[k] = grid[k] < 16.0 ? grid[k] * 0.2 : 3.2 + (grid[k] - 16.0) * 0.85;
    }
    std::vector<double> y = x;
    const auto free = passage_keep_unspanned(grid, kind, y, along, {{16.0, 18.0}});
    REQUIRE(free.size() == 2);
    CHECK(passage_np::round2(free[0].first) == 0.0);
    CHECK(passage_np::round2(free[0].second) == 16.0);
    CHECK(passage_np::round2(free[1].first) == 18.0);
    CHECK(passage_np::round2(free[1].second) == 20.0);
    const std::size_t k16 = 160, k18 = 180;
    CHECK(std::abs(y[k16] - along[k16]) < 1e-9);
    CHECK(std::abs((y[k18] - y[k16]) - (x[k18] - x[k16])) < 1e-9);
    CHECK(std::abs((y.back() - y[k18]) - (along.back() - along[k18])) < 1e-9);
    std::vector<double> z = x;
    CHECK(passage_keep_unspanned(grid, kind, z, along, {{0.0, 20.0}}).empty());
    CHECK(z == x);
}

TEST_CASE("passage stations: a join beyond a walker's reach is refused (Joins.test_a_join_beyond_a_walkers_reach_is_refused)")
{
    CHECK(joins_of({group(0.0, {10.0, 13.0, 17.5, 30.0}), group(2.0, {4.0 - 34.0, 7.0 - 34.0, 11.5 - 34.0, 24.0 - 34.0})}).empty());
}

TEST_CASE("passage stations: one near face links two epochs only at its own speed (Joins.test_one_near_face_links_two_epochs_only_at_its_own_speed)")
{
    const auto f = [](double d, double v)
    {
        EpochFace x;
        x.d = d;
        x.speed = v;
        x.far = false;
        return x;
    };
    const PassageEpoch a{10.0, {f(2.0, 1.0)}}, b{10.5, {f(1.5, 1.0)}};
    CHECK(passage_continuous(a, b, passage_tie(a, b, RULE, 1), RULE));
    const PassageEpoch b2{10.5, {f(3.2, 1.0)}};
    CHECK_FALSE(passage_continuous(a, b2, passage_tie(a, b2, RULE, 1), RULE));
}

// ---- class Sightline ------------------------------------------------------------------------------------------------------

namespace
{
    std::pair<PassageView, PassageView> side_opening(bool with_outlines = true)
    {
        const PassageOutline across = grid2(SECTION_LAT, SECTION_UP, 0.1);
        std::vector<MapFace> fa, fb;
        for (const double p : {10.0, 17.0, 30.0})
            fa.push_back(outlined(p, across));
        for (const double p : {10.0, 17.0, 30.0})
            fb.push_back(outlined(p - 25.0, across));
        fb.push_back(outlined(1.27, grid2({-3.2, -1.4}, {-1.0, 0.8}), grid2({-0.6, -0.3}, {0.5, 1.2}), 0.0, true));
        if (!with_outlines)
            for (std::vector<MapFace> *fs : {&fa, &fb})
                for (MapFace &f : *fs)
                {
                    f.has_outline = false;
                    f.hit.clear();
                    f.through.clear();
                }
        return {with_faces(0.0, 1.0, fa), with_faces(40.0, 41.0, fb)};
    }

    std::pair<std::vector<MapFace>, std::vector<MapFace>> doorway(const PassageOutline &seen_face_hit)
    {
        const PassageOutline solid = grid2(SECTION_LAT, SECTION_UP);
        PassageOutline kept;
        for (const Eigen::Vector2f &v : solid)
            if (!(std::abs(v.x()) < 0.4f && v.y() < 0.7f))
                kept.push_back(v);
        const MapFace w = outlined(20.0, kept, grid2({-0.35, 0.35}, {-1.25, 0.65}), 0.0, true);
        return {{w}, {outlined(-15.0, seen_face_hit)}};
    }
} // namespace

TEST_CASE("passage stations: the wall of a side opening does not refuse the join (Sightline.test_the_wall_of_a_side_opening_does_not_refuse_the_join)")
{
    const auto [a, b] = side_opening();
    const PassageMaps m = passage_build_map({a, b}, RULE);
    REQUIRE(m.joins.size() == 1);
    CHECK(std::abs(m.joins[0].shift - 25.0) < 1e-6);
    CHECK(m.contradicted.empty());
}

TEST_CASE("passage stations: without outlines the place alone hides and the refusal is reported "
          "(Sightline.test_without_outlines_the_place_alone_hides_and_the_refusal_is_reported)")
{
    const auto [a, b] = side_opening(false);
    const PassageMaps m = passage_build_map({a, b}, RULE);
    CHECK(m.joins.empty());
    REQUIRE(m.contradicted.size() == 1);
    const PassageContradicted &c = m.contradicted[0];
    CHECK(std::abs(c.shift - 25.0) < 1e-6);
    CHECK(c.matches == 3);
    CHECK(std::any_of(c.why.begin(), c.why.end(), [](const ShiftWhy &w) { return w.kind.rfind("hides", 0) == 0 && std::abs(w.hider_at - 26.27) < 1e-6; }));
}

TEST_CASE("passage stations: a wall with a doorway hides nothing behind the doorway (Sightline.test_a_wall_with_a_doorway_hides_nothing_behind_the_doorway)")
{
    const auto [A, B] = doorway(grid2({-0.9, 0.9}, {-1.2, 0.0}));
    std::vector<ShiftWhy> why;
    CHECK(passage_score_shift(A, B, 25.0, RULE, &why).bad == 0);
    CHECK(why.empty());
}

TEST_CASE("passage stations: a wall with a doorway hides what is behind its solid part "
          "(Sightline.test_a_wall_with_a_doorway_hides_what_is_behind_its_solid_part)")
{
    const auto [A, B] = doorway(grid2({1.5, 2.4}, {-1.2, 1.2}));
    std::vector<ShiftWhy> why;
    CHECK(passage_score_shift(A, B, 25.0, RULE, &why).bad == 1);
    REQUIRE(why.size() == 1);
    CHECK(why[0].kind == "hides");
    CHECK(why[0].hider_at == doctest::Approx(20.0));
    CHECK(why[0].hidden == doctest::Approx(10.0));
}

TEST_CASE("passage stations: a merge keeps the outlines of both views (Sightline.test_a_merge_keeps_the_outlines_of_both_views)")
{
    const auto [a, b] = side_opening();
    const PassageMaps m = passage_build_map({a, b}, RULE);
    REQUIRE(m.faces.size() == 1);
    const std::vector<MapFace> &faces = m.faces.begin()->second;
    const auto f30 = std::find_if(faces.begin(), faces.end(), [](const MapFace &f) { return std::abs(f.p - 30.0) < 0.05; });
    REQUIRE(f30 != faces.end());
    CHECK(f30->has_outline);
    CHECK_FALSE(f30->filled.has_value());
}

// ---- class Bridged --------------------------------------------------------------------------------------------------------

TEST_CASE("passage stations: a span without a station is reported with its sigma and the views not joined "
          "(Bridged.test_a_span_without_a_station_is_reported_with_its_sigma_and_the_views_not_joined)")
{
    const auto g = [](double t0, double t1, std::vector<double> times)
    {
        PassageView v;
        v.t0 = t0;
        v.t1 = t1;
        for (const double t : times)
            v.epochs.push_back(PassageEpoch{t, {}});
        return v;
    };
    const std::vector<PassageView> views{g(0.0, 1.0, {0.0, 0.5, 1.0}), g(5.0, 6.0, {5.0, 5.5}), g(10.0, 10.5, {10.0, 10.5})};
    const std::vector<double> grid = passage_np::arange(0.0, 11.0, 0.1);
    std::vector<double> sigma;
    for (const double t : grid)
        sigma.push_back(std::min(std::abs(t - 1.0), std::abs(t - 10.0)) * 0.2);
    const std::vector<PassageBridged> b = passage_bridged_spans(views, {0, 1, 0}, grid, sigma, RULE);
    REQUIRE(b.size() == 1);
    CHECK(b[0].t0 == 1.0);
    CHECK(b[0].t1 == 10.0);
    CHECK(std::abs(b[0].sigma - 0.9) <= 0.02);
    CHECK(b[0].unjoined == std::vector<std::string>{"view 1 (5.00-6.00 s)"});
}

// ---- class Placement ------------------------------------------------------------------------------------------------------

TEST_CASE("passage stations: a walk between two stations is one walk (Placement.test_a_walk_between_two_stations_is_one_walk)")
{
    const std::vector<double> grid = passage_np::arange(0.0, 30.0, 0.1);
    std::vector<PassageStep> kind(20, PassageStep::held);
    kind.insert(kind.end(), 260, PassageStep::walk);
    kind.insert(kind.end(), 19, PassageStep::held);
    REQUIRE(kind.size() == grid.size() - 1);
    const PassagePlacement p = passage_place(grid, kind, std::vector<double>(grid.size() - 1, 0.0), {{1.0, 29.0, 20.0, 0.05}}, 0.0, RULE);
    CHECK(std::abs(p.x[290] - p.x[10] - 20.0) <= 0.05);
    for (std::size_t k = 0; k + 1 < p.x.size(); k++)
        CHECK(p.x[k + 1] - p.x[k] > -1e-3);
    CHECK(p.sigma[150] > 10 * p.sigma[290]);
}

TEST_CASE("passage stations: standing is held and no station means a large sigma (Placement.test_standing_is_held_and_no_station_means_a_large_sigma)")
{
    const std::vector<double> grid = passage_np::arange(0.0, 20.0, 0.1);
    std::vector<PassageStep> kind(20, PassageStep::held);
    kind.insert(kind.end(), 50, PassageStep::standing);
    kind.insert(kind.end(), 129, PassageStep::walk);
    REQUIRE(kind.size() == grid.size() - 1);
    const PassagePlacement p = passage_place(grid, kind, std::vector<double>(grid.size() - 1, 0.0), {}, 0.0, RULE);
    CHECK(std::abs(p.x[70] - p.x[20]) < 1e-6);
    CHECK(p.sigma.back() > 1.0);
}

// ---- the placements of the to-be-fitted portions' stretches only (change blind-edges-in-fitted-portions, design D4) ----

namespace
{
    // a track of 60 s, a node every 0.1 s, walking along x at 1 m/s; two placed stretches: 10-20 s moved along x by up to
    // 1 m (a ramp), 40-50 s moved along y by up to 0.5 m
    PassageTrack placed_track()
    {
        std::vector<double> t;
        std::vector<Eigen::Matrix3d> R;
        std::vector<Eigen::Vector3d> pos;
        for (int k = 0; k <= 600; k++)
        {
            t.push_back(0.1 * k);
            R.push_back(Eigen::Matrix3d::Identity());
            pos.emplace_back(0.1 * k + 0.0123, 0.37, 1.2);
        }
        return passage_track(t, R, pos, {0, t.size()}, {PassageWindowReading{}});
    }

    PassageStretchResult placed_stretch(double t0, double t1, const Eigen::Vector3d &d, double largest)
    {
        PassageStretchResult r;
        r.stretch.direction = d;
        for (double t = t0; t <= t1 + 1e-9; t += 0.1)
        {
            r.grid.push_back(t);
            r.along.push_back(t);
            r.x.push_back(t + largest * (t - t0) / (t1 - t0));
        }
        return r;
    }
} // namespace

TEST_CASE("passage stations: every stretch placed gives the stations' composition, bit for bit")
{
    const PassageTrack track = placed_track();
    const std::vector<PassageStretchResult> placed{placed_stretch(10, 20, D, 1.0), placed_stretch(40, 50, Eigen::Vector3d::UnitY(), 0.5)};
    const std::vector<Eigen::Vector3d> all = passage_placed_positions(track, placed, {true, true});
    // the composition as passage_stations made it before it was a function of its own
    std::vector<Eigen::Vector3d> expected = track.pos;
    for (const PassageStretchResult &r : placed)
    {
        std::vector<double> moved;
        for (std::size_t k = 0; k < r.grid.size(); k++)
            moved.push_back(r.x[k] - r.along[k]);
        for (std::size_t n = 0; n < track.t.size(); n++)
        {
            const double shift = passage_np::interp(track.t[n], r.grid, moved, 0.0, moved.back());
            Eigen::Vector3d &p = expected[n];
            p = Eigen::Vector3d(p.x() + shift * r.stretch.direction.x(), p.y() + shift * r.stretch.direction.y(), p.z() + shift * r.stretch.direction.z());
        }
    }
    REQUIRE(all.size() == expected.size());
    for (std::size_t n = 0; n < all.size(); n++)
        CHECK(all[n] == expected[n]);
    // none placed: the track's own positions
    CHECK(passage_placed_positions(track, placed, {false, false}) == track.pos);
    CHECK_THROWS_AS(passage_placed_positions(track, placed, {true}), std::logic_error);
}

TEST_CASE("passage stations: a walk with two stretches, only the first placed: the second's range differs from the track by the first's carry only")
{
    const PassageTrack track = placed_track();
    const std::vector<PassageStretchResult> placed{placed_stretch(10, 20, D, 1.0), placed_stretch(40, 50, Eigen::Vector3d::UnitY(), 0.5)};
    const std::vector<Eigen::Vector3d> first = passage_placed_positions(track, placed, {true, false});
    const std::vector<Eigen::Vector3d> all = passage_placed_positions(track, placed, {true, true});
    for (std::size_t n = 0; n < track.t.size(); n++)
    {
        const double t = track.t[n];
        if (t < 10.0 - 1e-9)
            CHECK(first[n] == track.pos[n]); // before the first stretch: untouched
        if (t >= 20.0 - 1e-9)
        {
            // after it, the second stretch's range included: carried rigidly by the first's last move (1 m along x)
            CHECK((first[n] - track.pos[n] - Eigen::Vector3d(1.0, 0.0, 0.0)).norm() <= 1e-12);
            if (t < 40.0 - 1e-9)
                CHECK(first[n] == all[n]); // up to the second stretch the two compositions agree, bit for bit
        }
    }
    // only the second placed: the first's range is the track's, bit for bit
    const std::vector<Eigen::Vector3d> second = passage_placed_positions(track, placed, {false, true});
    for (std::size_t n = 0; n < track.t.size(); n++)
        if (track.t[n] < 40.0 - 1e-9)
            CHECK(second[n] == track.pos[n]);
}
