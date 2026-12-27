#include <doctest/doctest.h>

#include "passage_faces.h"
#include "passage_portions.h"
#include "passage_stations.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

// The portions of a walk (passage_portions.h, task 4.3 of passage-fit-stage) on the made-up stretches and walked lines of
// class Portions in tests/test_passage_chain.py: each case names its Python test and checks what it checks.

namespace
{
    using Waypoint = std::array<double, 4>; // t, x, y, z

    // a walked line through waypoints (straight between them), a node every dt seconds (line_of)
    PortionLine line_of(const std::vector<Waypoint> &w, double dt = 0.1)
    {
        std::vector<double> wt, wx, wy, wz;
        for (const Waypoint &p : w)
        {
            wt.push_back(p[0]);
            wx.push_back(p[1]);
            wy.push_back(p[2]);
            wz.push_back(p[3]);
        }
        const std::vector<double> t = passage_np::arange(w.front()[0], w.back()[0] + dt / 2, dt);
        std::vector<Eigen::Vector3d> pos;
        for (const double x : t)
            pos.emplace_back(passage_np::interp(x, wt, wx), passage_np::interp(x, wt, wy), passage_np::interp(x, wt, wz));
        return PortionLine(t, pos);
    }

    PortionStretch stretch(int n, double t0, double t1)
    {
        return {n, t0, t1};
    }

    // a walk from x0 to x1 and back at 1 m/s starting at t0, along y (out_and_back)
    std::vector<Waypoint> out_and_back(double x0, double x1, double t0, double y = 0.0)
    {
        const double d = std::abs(x1 - x0);
        return {{t0, x0, y, 0.0}, {t0 + d, x1, y, 0.0}, {t0 + 2 * d, x0, y, 0.0}};
    }

    // P (stretch 20-60) and, gap_s of sound walk later, Q (stretch 60 + gap_s for 40 s), both out and back (two_places)
    std::pair<PortionLine, std::vector<PortionStretch>> two_places(double gap_s, double walk_end)
    {
        const double q0 = 60.0 + gap_s;
        return {line_of({{0, 0, 0, 0}, {40, 40, 0, 0}, {60, 20, 0, 0}, {q0, 0, 100, 0}, {q0 + 20, 40, 100, 0}, {q0 + 40, 0, 100, 0}, {walk_end, 0, 100, 0}}),
                {stretch(0, 20, 60), stretch(1, q0, q0 + 40)}};
    }

    std::vector<std::array<double, 2>> ranges(const std::vector<PassagePortion> &ports)
    {
        std::vector<std::array<double, 2>> out;
        for (const PassagePortion &p : ports)
            out.push_back({p.range[0], p.range[1]});
        return out;
    }

    std::vector<std::array<double, 2>> margins(const std::vector<PassagePortion> &ports)
    {
        std::vector<std::array<double, 2>> out;
        for (const PassagePortion &p : ports)
            out.push_back({p.margins[0], p.margins[1]});
        return out;
    }
} // namespace

TEST_CASE("passage portions: the constants are the design's (Portions.test_the_constants_are_the_designs)")
{
    const PortionRule r;
    CHECK(r.portion_margin_s == 20.0);
    CHECK(r.portion_margin_min_m == 5.0);
    CHECK(r.portion_margin_max_s == 60.0);
    CHECK(r.end_handle_s == 10.0);
    CHECK(r.same_place_path_m == 10.0);
    CHECK(r.same_place_m == 3.0);
    CHECK(r.same_place_height_m == 1.5);
    CHECK(r.same_place_share == 0.2);
    CHECK(r.visit_gap_s == 12.0);
}

TEST_CASE("passage portions: one stretch walked out and back is one portion widened by the margin and to be fitted "
          "(Portions.test_one_stretch_walked_out_and_back_is_one_portion_widened_by_the_margin_and_to_be_fitted)")
{
    const PortionLine line = line_of({{0, 0, 0, 0}, {70, 98, 0, 0}, {140, 0, 0, 0}});
    const std::vector<PassagePortion> ports = passage_list_portions({stretch(0, 40, 100)}, line, {14.0, 130.0});
    REQUIRE(ports.size() == 1);
    const PassagePortion &p = ports[0];
    CHECK(p.stretches == std::vector<int>{0});
    CHECK(std::abs(p.range[0] - 20.0) <= 1e-9);
    CHECK(std::abs(p.range[1] - 120.0) <= 1e-9);
    CHECK(p.margins[0] == 20.0);
    CHECK(p.margins[1] == 20.0);
    CHECK(p.to_fit);
    CHECK(p.reason == "to be fitted");
    CHECK(p.pass_share > 0.6);
    CHECK(p.memory_gb == doctest::Approx(100.0 * 0.036 * 1.3));
    const std::vector<PassagePortion> q = passage_list_portions({stretch(0, 20, 100)}, line, {14.0, 130.0});
    CHECK(q[0].range[0] == 14.0);
    CHECK(q[0].margins[0] == 6.0);
    const std::vector<PassagePortion> r = passage_list_portions({stretch(0, 40, 128)}, line, {14.0, 130.0});
    CHECK(r[0].range[1] == 130.0);
}

TEST_CASE("passage portions: a slow walker has the margin lengthened until 5 m are covered and it stops at 60 s "
          "(Portions.test_a_slow_walker_has_the_margin_lengthened_until_5_m_are_covered_and_it_stops_at_60_s)")
{
    const PortionLine line = line_of({{0, 0, 0, 0}, {400, 40, 0, 0}});
    const PassagePortion p = passage_list_portions({stretch(0, 150, 180)}, line, {0.0, 400.0})[0];
    CHECK(std::abs(p.margins[0] - 50.0) <= 0.15);
    CHECK(std::abs(p.margins[1] - 50.0) <= 0.15);
    CHECK(line.length(p.range[0], 150.0) >= 5.0 - 1e-9);
    const PortionLine slower = line_of({{0, 0, 0, 0}, {400, 20, 0, 0}});
    const PassagePortion q = passage_list_portions({stretch(0, 150, 180)}, slower, {0.0, 400.0})[0];
    CHECK(q.margins[0] == 60.0);
    CHECK(q.margins[1] == 60.0);
    PortionRule no_least;
    no_least.portion_margin_min_m = 0.0;
    const PassagePortion w = passage_list_portions({stretch(0, 150, 180)}, line, {0.0, 400.0}, no_least)[0];
    CHECK(w.margins[0] == 20.0);
    CHECK(w.margins[1] == 20.0);
}

TEST_CASE("passage portions: one stretch walked once is listed one pass, not fitted (Portions.test_one_stretch_walked_once_is_listed_one_pass_not_fitted)")
{
    const PortionLine line = line_of({{0, 0, 0, 0}, {160, 224, 0, 0}});
    const std::vector<PassagePortion> ports = passage_list_portions({stretch(0, 40, 100)}, line, {0.0, 160.0});
    REQUIRE(ports.size() == 1);
    CHECK_FALSE(ports[0].to_fit);
    CHECK(ports[0].reason == "one pass: not fitted");
    CHECK(ports[0].pass_share == 0.0);
    CHECK(ports[0].range[0] == doctest::Approx(20.0));
    CHECK(portion_text(ports)[0].find("one pass: not fitted") != std::string::npos);
}

TEST_CASE("passage portions: two stretches 80 s apart on the same line are one portion holding the 80 s between "
          "(Portions.test_two_stretches_80_s_apart_on_the_same_line_are_one_portion_holding_the_80_s_between)")
{
    const PortionLine line = line_of({{0, 0, 0, 0}, {90, 90, 0, 0}, {180, 0, 0, 0}});
    const std::vector<PassagePortion> ports = passage_list_portions({stretch(0, 30, 50), stretch(1, 130, 150)}, line, {5.0, 175.0});
    REQUIRE(ports.size() == 1);
    CHECK(ports[0].stretches == std::vector<int>{0, 1});
    CHECK(ports[0].range[0] == doctest::Approx(10.0));
    CHECK(ports[0].range[1] == doctest::Approx(170.0));
    CHECK(ports[0].to_fit);
}

TEST_CASE("passage portions: visits A B A B are one portion with one range (Portions.test_visits_a_b_a_b_are_one_portion_with_one_range)")
{
    const PortionLine line = line_of({{0, 0, 0, 0}, {50, 100, 0, 0}, {100, 0, 0, 0}, {150, 100, 0, 0}, {200, 0, 0, 0}});
    const std::vector<PassagePortion> ports =
        passage_list_portions({stretch(0, 5, 15), stretch(1, 35, 45), stretch(2, 85, 95), stretch(3, 135, 145)}, line, {0.0, 200.0});
    REQUIRE(ports.size() == 1);
    CHECK(ports[0].stretches == std::vector<int>{0, 1, 2, 3});
    CHECK(ranges(ports) == std::vector<std::array<double, 2>>{{0.0, 165.0}});
    REQUIRE(!ports[0].notes.empty());
    CHECK(ports[0].notes[0].find("share a time") != std::string::npos);
}

TEST_CASE("passage portions: two places 80 s apart, each walked out and back, are two portions with their full margins "
          "(Portions.test_two_places_80_s_apart_each_walked_out_and_back_are_two_portions_with_their_full_margins)")
{
    std::vector<Waypoint> wp = out_and_back(0, 40, 0);
    wp.push_back({120, 0, 200, 0});
    const std::vector<Waypoint> q = out_and_back(0, 40, 120, 200);
    wp.insert(wp.end(), q.begin() + 1, q.end());
    const std::vector<PassagePortion> ports = passage_list_portions({stretch(0, 20, 60), stretch(1, 140, 180)}, line_of(wp), {0.0, 200.0});
    REQUIRE(ports.size() == 2);
    CHECK(ports[0].stretches == std::vector<int>{0});
    CHECK(ports[1].stretches == std::vector<int>{1});
    CHECK(ports[0].n == 1);
    CHECK(ports[1].n == 2);
    CHECK(margins(ports) == std::vector<std::array<double, 2>>{{20.0, 20.0}, {20.0, 20.0}});
    CHECK(ranges(ports) == std::vector<std::array<double, 2>>{{0.0, 80.0}, {120.0, 200.0}});
    CHECK(ports[0].to_fit);
    CHECK(ports[1].to_fit);
}

TEST_CASE("passage portions: two places 30 s apart are two portions whose ranges meet 15 s into the sound walk "
          "(Portions.test_two_places_30_s_apart_are_two_portions_whose_ranges_meet_15_s_into_the_sound_walk)")
{
    const auto [line, s] = two_places(30.0, 150.0);
    const std::vector<PassagePortion> ports = passage_list_portions(s, line, {0.0, 150.0});
    REQUIRE(ports.size() == 2);
    CHECK(ranges(ports) == std::vector<std::array<double, 2>>{{0.0, 75.0}, {75.0, 150.0}});
    CHECK(margins(ports) == std::vector<std::array<double, 2>>{{20.0, 15.0}, {15.0, 20.0}});
    for (const PassagePortion &p : ports)
        CHECK(p.notes[0].find("cut at 75.0 s") != std::string::npos);
    CHECK(ports[0].range[1] == ports[1].range[0]);
}

TEST_CASE("passage portions: two places 12 s apart are one portion (Portions.test_two_places_12_s_apart_are_one_portion)")
{
    const auto [line, s] = two_places(12.0, 132.0);
    const std::vector<PassagePortion> ports = passage_list_portions(s, line, {0.0, 132.0});
    REQUIRE(ports.size() == 1);
    CHECK(ports[0].stretches == std::vector<int>{0, 1});
    CHECK(ranges(ports) == std::vector<std::array<double, 2>>{{0.0, 132.0}});
    CHECK(ports[0].notes[0].find("12.0 s of sound walk") != std::string::npos);
}

TEST_CASE("passage portions: 20 s of sound walk between two places is cut and just under it is joined "
          "(Portions.test_20_s_of_sound_walk_between_two_places_is_cut_and_just_under_it_is_joined)")
{
    {
        const auto [line, s] = two_places(20.0, 140.0);
        CHECK(passage_list_portions(s, line, {0.0, 140.0}).size() == 2);
    }
    const auto [line, s] = two_places(19.5, 139.5);
    CHECK(passage_list_portions(s, line, {0.0, 139.5}).size() == 1);
}

TEST_CASE("passage portions: the cut threshold is twice the handle (Portions.test_the_cut_threshold_is_twice_the_handle)")
{
    PortionRule rule;
    rule.end_handle_s = 5.0;
    {
        const auto [line, s] = two_places(10.0, 130.0);
        CHECK(passage_list_portions(s, line, {0.0, 130.0}, rule).size() == 2);
        CHECK(passage_list_portions(s, line, {0.0, 130.0}).size() == 1);
        const std::vector<PassagePortion> ab = passage_list_portions(s, line, {0.0, 130.0}, rule);
        CHECK(ab[0].range[1] == 65.0);
        CHECK(ab[0].margins[1] == 5.0);
    }
    const auto [line, s] = two_places(9.5, 129.5);
    CHECK(passage_list_portions(s, line, {0.0, 129.5}, rule).size() == 1);
}

TEST_CASE("passage portions: a pause inside a stretch walked once is not a second visit (Portions.test_a_pause_inside_a_stretch_walked_once_is_not_a_second_visit)")
{
    const PortionLine line = line_of({{0, 0, 0, 0}, {40, 10, 0, 0}, {70, 10, 0, 0}, {110, 20, 0, 0}});
    const PassagePortion p = passage_list_portions({stretch(0, 30, 90)}, line, {0.0, 110.0})[0];
    CHECK_FALSE(p.to_fit);
    CHECK(p.reason == "one pass: not fitted");
    CHECK(p.pass_share == 0.0);
    std::vector<double> ts, tr;
    std::vector<Eigen::Vector3d> ps, pr;
    line.samples(30, 90, 0.25, ts, ps);
    line.dense(10.0, 110.0, 0.25, tr, pr);
    const std::vector<bool> near = portion_near_places(ts, ps, tr, pr, PortionRule{}, 12.0);
    CHECK(static_cast<double>(std::count(near.begin(), near.end(), true)) / static_cast<double>(near.size()) > 0.2);
}

TEST_CASE("passage portions: a very slow walker through a stretch walked once is one pass (Portions.test_a_very_slow_walker_through_a_stretch_walked_once_is_one_pass)")
{
    const PortionLine line = line_of({{0, 0, 0, 0}, {400, 40, 0, 0}});
    const PassagePortion p = passage_list_portions({stretch(0, 150, 180)}, line, {0.0, 400.0})[0];
    CHECK_FALSE(p.to_fit);
    CHECK(p.reason == "one pass: not fitted");
}

TEST_CASE("passage portions: a pause beside a passage does not group it either (Portions.test_a_pause_beside_a_passage_does_not_group_it_either)")
{
    const PortionLine line = line_of({{0, 0, 0, 0}, {60, 60, 0, 0}, {120, 60, 0.5, 0}, {180, 60, 0.5, 0}});
    CHECK_FALSE(portion_same_place(line, stretch(0, 0, 60), stretch(1, 120, 180), PortionRule{}).first);
}

TEST_CASE("passage portions: no merging when the margins do not overlap (Portions.test_no_merging_when_the_margins_do_not_overlap)")
{
    const auto [line, s] = two_places(12.0, 132.0);
    PortionRule rule;
    rule.portion_margin_s = 5.0;
    rule.portion_margin_min_m = 0.0;
    CHECK(ranges(passage_list_portions(s, line, {0.0, 132.0}, rule)) == std::vector<std::array<double, 2>>{{15.0, 65.0}, {67.0, 117.0}});
}

TEST_CASE("passage portions: a walker who stands for 60 s beside another passage is not grouped "
          "(Portions.test_a_walker_who_stands_for_60_s_beside_another_passage_is_not_grouped)")
{
    const PortionLine line = line_of({{0, 0, 0, 0}, {40, 40, 0, 0}, {60, 20, 0, 0}, {100, 20, 2, 0}, {160, 20, 2, 0}, {170, 20, 16, 0}, {190, 20, 16, 0}});
    const PortionStretch s0 = stretch(0, 20, 60), s1 = stretch(1, 100, 170);
    PortionRule rule;
    rule.portion_margin_min_m = 0.0;
    const auto [together, share] = portion_same_place(line, s0, s1, rule);
    CHECK_FALSE(together);
    CHECK(share < 0.2);
    const std::vector<PassagePortion> ports = passage_list_portions({s0, s1}, line, {0.0, 190.0}, rule);
    REQUIRE(ports.size() == 2);
    CHECK(ports[0].stretches == std::vector<int>{0});
    CHECK(ports[1].stretches == std::vector<int>{1});
    // and by time it would have been: 60 s of its 70 s lie at the place
    std::vector<double> ln_t;
    std::vector<Eigen::Vector3d> ln_p;
    line.nodes(-1.0, 1000.0, ln_t, ln_p);
    ln_t.erase(ln_t.begin());
    ln_t.pop_back();
    ln_p.erase(ln_p.begin());
    ln_p.pop_back();
    const std::vector<bool> near = portion_near_places({100.0, 130.0, 160.0}, std::vector<Eigen::Vector3d>(3, Eigen::Vector3d(20, 2, 0)), ln_t, ln_p, rule);
    CHECK(std::all_of(near.begin(), near.end(), [](bool b) { return b; }));
}

TEST_CASE("passage portions: lines that only touch or lie apart are not one place and close ones are "
          "(Portions.test_lines_that_only_touch_or_lie_apart_are_not_one_place_and_close_ones_are)")
{
    const PortionRule rule;
    CHECK_FALSE(portion_same_place(line_of({{0, 0, 0, 0}, {40, 40, 0, 0}, {41, 40, 0, 0}, {81, 40, -40, 0}}), stretch(0, 0, 40), stretch(1, 41, 81), rule).first);
    CHECK_FALSE(portion_same_place(line_of({{0, 0, 0, 0}, {40, 40, 0, 0}, {41, 40, 5, 0}, {81, 0, 5, 0}}), stretch(0, 0, 40), stretch(1, 41, 81), rule).first);
    CHECK(portion_same_place(line_of({{0, 0, 0, 0}, {40, 40, 0, 0}, {41, 40, 2, 0}, {81, 0, 2, 0}}), stretch(0, 0, 40), stretch(1, 41, 81), rule).first);
    CHECK_FALSE(portion_same_place(line_of({{0, 0, 0, 0}, {40, 40, 0, 0}, {41, 40, 0, 2}, {81, 0, 0, 2}}), stretch(0, 0, 40), stretch(1, 41, 81), rule).first);
}

TEST_CASE("passage portions: no stretch is no portion and the text says nothing is fitted (Portions.test_no_stretch_is_no_portion_and_the_text_says_nothing_is_fitted)")
{
    CHECK(passage_list_portions({}, line_of({{0, 0, 0, 0}, {10, 1, 0, 0}}), {0.0, 10.0}).empty());
    CHECK(portion_text({})[0].find("nothing is fitted") != std::string::npos);
    CHECK(portion_rows({}).empty());
}

TEST_CASE("passage portions: the ranges of a walk are ordered, disjoint and inside the walk (Portions.test_the_ranges_of_a_walk_are_ordered_disjoint_and_inside_the_walk)")
{
    const auto [line, s] = two_places(30.0, 150.0);
    for (const std::pair<double, double> walk : {std::pair<double, double>{0.0, 150.0}, std::pair<double, double>{5.0, 140.0}})
    {
        const std::vector<PassagePortion> ports = passage_list_portions(s, line, walk);
        for (std::size_t k = 0; k < ports.size(); k++)
        {
            CHECK(ports[k].n == static_cast<int>(k) + 1);
            CHECK(ports[k].range[0] >= walk.first);
            CHECK(ports[k].range[1] <= walk.second);
            CHECK(ports[k].range[0] <= ports[k].span[0]);
            CHECK(ports[k].range[1] >= ports[k].span[1]);
            if (k + 1 < ports.size())
                CHECK(ports[k].range[1] <= ports[k + 1].range[0]);
        }
    }
}

TEST_CASE("passage portions: the rows and the log give range, stretches, fit and memory (Portions.test_the_rows_and_the_log_give_range_stretches_fit_and_memory)")
{
    // the C++ rows carry every digit (the Python's 3 decimals are its printing), the log the Python's text
    const PortionLine line = line_of({{0, 0, 0, 0}, {70, 98, 0, 0}, {140, 0, 0, 0}});
    const std::vector<PassagePortion> ports = passage_list_portions({stretch(0, 40, 100)}, line, {14.0, 130.0});
    const std::vector<std::vector<std::string>> rows = portion_rows(ports);
    REQUIRE(rows.size() == 1);
    const std::vector<std::string> cols = portion_columns();
    const auto col = [&](const std::string &name) { return rows[0][static_cast<std::size_t>(std::find(cols.begin(), cols.end(), name) - cols.begin())]; };
    CHECK(col("portion") == "1");
    CHECK(std::stod(col("range_t0")) == doctest::Approx(20.0));
    CHECK(std::stod(col("range_t1")) == doctest::Approx(120.0));
    CHECK(col("stretches") == "0");
    CHECK(col("to_fit") == "yes");
    CHECK(std::stod(col("memory_gb")) == doctest::Approx(4.68));
    std::string text;
    for (const std::string &x : portion_text(ports))
        text += x + "\n";
    CHECK(text.find("portion 1: range 20.0-120.0 s") != std::string::npos);
    CHECK(text.find("memory about 4.7 GB") != std::string::npos);
    CHECK(text.find("1 portion(s), 1 to be fitted, 0 not fitted") != std::string::npos);
}

TEST_CASE("passage portions: the walk between the rests (passage_chain fit_range)")
{
    const auto both = portion_walk(std::make_pair(0.0, 12.0), std::make_pair(223.0, 232.0), 231.8);
    CHECK(both.first == 14.0);
    CHECK(both.second == 221.5);
    const auto none_at_end = portion_walk(std::make_pair(0.0, 12.0), std::nullopt, 231.8);
    CHECK(none_at_end.second == 231.8 - 1.5);
    const auto none_at_start = portion_walk(std::nullopt, std::make_pair(223.0, 232.0), 231.8);
    CHECK(none_at_start.first == 2.0);
}

// ---- the protected ranges (change blind-edges-in-fitted-portions, design D1) ----

namespace
{
    // windows of 1 s along the waypoints (t, x, y, z), a node every 0.1 s, turned nowhere; readings weak along x in the
    // windows that start inside one of `weak` [s) (none at all without readings)
    std::vector<Window> windows_along(const std::vector<Waypoint> &w, const std::vector<std::pair<double, double>> &weak, bool with_readings = true)
    {
        std::vector<double> wt, wx, wy, wz;
        for (const Waypoint &p : w)
        {
            wt.push_back(p[0]);
            wx.push_back(p[1]);
            wy.push_back(p[2]);
            wz.push_back(p[3]);
        }
        std::vector<Window> out;
        for (int k = 0; k + 1 <= static_cast<int>(w.back()[0]); k++)
        {
            Window win;
            for (int j = 0; j < 10; j++)
            {
                const double t = k + 0.1 * j;
                Eigen::Affine3d pose = Eigen::Affine3d::Identity();
                pose.translation() = Eigen::Vector3d(passage_np::interp(t, wt, wx), passage_np::interp(t, wt, wy), passage_np::interp(t, wt, wz));
                win.poses.push_back(pose);
                win.timestamps.push_back({t, 1.7e9 + t});
            }
            win.motion_model_poses = win.poses;
            if (with_readings)
            {
                bool is_weak = false;
                for (const auto &[a, b] : weak)
                    is_weak = is_weak || (k >= a && k < b);
                WindowReadings r;
                r.information_ratio = is_weak ? 0.01 : 0.5;
                r.weak_axis = Eigen::Vector3d::UnitX();
                r.duration_s = 0.9;
                win.readings = r;
            }
            out.push_back(std::move(win));
        }
        return out;
    }
} // namespace

TEST_CASE("passage portions: a passage walked out and back gives one protected range over its weak windows and the margins")
{
    const std::vector<Window> windows = windows_along(out_and_back(0, 40, 0), {{25, 55}});
    const std::vector<PassageProtectedRange> r = passage_protected_ranges(windows);
    REQUIRE(r.size() == 1);
    CHECK(r[0].portion == 1);
    CHECK(r[0].t0 == doctest::Approx(5.0));
    CHECK(r[0].t1 == doctest::Approx(75.0));
    CHECK(r[0].first_window == 5); // the first window that ends after 5 s
    CHECK(r[0].last_window == 74); // the last that starts before 75 s
    CHECK(passage_stretches_protected({{25, 54}}, r));
    CHECK_FALSE(passage_stretches_protected({{25, 54}, {80, 90}}, r));
}

TEST_CASE("passage portions: the same passage walked once protects nothing")
{
    const std::vector<Window> windows = windows_along({{0, 0, 0, 0}, {80, 80, 0, 0}}, {{25, 55}});
    REQUIRE(passage_blind_stretches(windows, PassageRule{}).size() == 1);
    CHECK(passage_protected_ranges(windows).empty());
}

TEST_CASE("passage portions: a walk with a passage walked out and back and one walked once protects the first's range only")
{
    const std::vector<Window> windows =
        windows_along({{0, 0, 0, 0}, {40, 40, 0, 0}, {80, 0, 0, 0}, {100, 0, 100, 0}, {160, 60, 100, 0}}, {{25, 55}, {120, 150}});
    REQUIRE(passage_blind_stretches(windows, PassageRule{}).size() == 2);
    const std::vector<PassageProtectedRange> r = passage_protected_ranges(windows);
    REQUIRE(r.size() == 1);
    CHECK(r[0].portion == 1);
    CHECK(r[0].first_window == 5);
    CHECK(r[0].last_window == 74);
}

TEST_CASE("passage portions: windows without readings protect nothing")
{
    CHECK(passage_protected_ranges(windows_along(out_and_back(0, 40, 0), {{25, 55}}, false)).empty());
    CHECK(passage_protected_ranges({}).empty());
}

TEST_CASE("passage portions: the windows of a time range")
{
    const std::vector<double> start{0, 1, 2, 3}, end{1, 2, 3, 3.9};
    CHECK(passage_range_windows(start, end, 0.5, 2.5) == std::pair<int, int>{0, 2});
    CHECK(passage_range_windows(start, end, 1.0, 2.0) == std::pair<int, int>{1, 1}); // ends after 1.0, starts before 2.0
    CHECK(passage_range_windows(start, end, -5, 50) == std::pair<int, int>{0, 3});
}

TEST_CASE("passage portions: the margin of the settings widens the portions (passage_fit_margin_s)")
{
    CHECK(passage_portion_rule(20.0).portion_margin_s == PortionRule{}.portion_margin_s); // the default: the rule as it was
    CHECK(passage_portion_rule(12.0).end_handle_s == PortionRule{}.end_handle_s);
    const std::vector<Window> windows = windows_along(out_and_back(0, 40, 0), {{25, 55}});
    const std::vector<PassageProtectedRange> r = passage_protected_ranges(windows, passage_portion_rule(12.0));
    REQUIRE(r.size() == 1);
    CHECK(r[0].t0 == doctest::Approx(13.0));
    CHECK(r[0].t1 == doctest::Approx(67.0));
}
