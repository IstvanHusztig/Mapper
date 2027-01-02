// per-term-probes 9.4: the report's parts 4 and 5 (design D26), on made-up results and logs; the real case is skipped
// (it needs the saved Livox 4 run).

#include <doctest/doctest.h>

#include "report_command.h"
#include "report_later.h"
#include "run_result_folder.h"

#include <cmath>
#include <filesystem>
#include <sstream>

namespace
{
    ResultWindow window(int k, double t, double d)
    {
        ResultWindow w;
        w.window = k;
        w.time_s = t;
        w.duration_s = d;
        return w;
    }
    ResultNode node(double t, double x, double y, double z)
    {
        ResultNode n;
        n.time_s = t;
        n.pose.translation() = Eigen::Vector3d(x, y, z);
        return n;
    }

    ProbeRow row(int window, const std::string &source, const std::string &unknown, const std::string &quantity, double value)
    {
        ProbeRow r;
        r.producer = "odometry";
        r.run = "r";
        r.settings_hash = r.commit = kNotRecorded;
        r.stage = "odometry";
        r.window = window;
        r.state = "result";
        r.t0 = r.t1 = window;
        r.probe = "window_terms";
        r.source = source;
        r.unknown = unknown;
        r.quantity = quantity;
        r.value = value;
        r.unit = quantity == "in_total" ? "1" : quantity.rfind("weight", 0) == 0 ? "1/m2" : "m";
        return r;
    }
    void add_source(std::vector<ProbeRow> &rows, int window, const std::string &source, double weight, double pull)
    {
        rows.push_back(row(window, source, "", "in_total", 1.0));
        for (const char *u : {"along", "side", "up"})
        {
            rows.push_back(row(window, source, u, "weight_stretch", weight));
            rows.push_back(row(window, source, u, "pull_stretch", pull));
        }
    }
}

TEST_CASE("report later stages: the hand-off to final distance per window, by hand")
{
    RunResult r;
    r.windows = {window(1, 0.0, 0.4), window(2, 0.5, 0.4), window(3, 1.0, 0.4)};
    r.windows[0].columns = {{"handoff", "done"}, {"handed_last_x_m", "1"}, {"handed_last_y_m", "0"}, {"handed_last_z_m", "0"}};
    r.windows[1].columns = {{"handoff", "cancelled"}, {"handed_last_x_m", "2"}, {"handed_last_y_m", "0"}, {"handed_last_z_m", "0"}};
    r.windows[2].columns = {{"handoff", "done"}, {"handed_last_x_m", "3"}, {"handed_last_y_m", "4"}, {"handed_last_z_m", "0"}};
    r.trajectory = {node(0.0, 0, 0, 0), node(0.4, 1, 0, 0.3), node(0.5, 1, 0, 0), node(0.9, 2, 0, 0), node(1.0, 0, 0, 0), node(1.4, 0, 0, 0)};
    std::string why;
    const std::vector<WindowMoved> m = hand_off_to_final(r, why);
    REQUIRE(m.size() == 3);
    CHECK(why.empty());
    CHECK(m[0].distance_m.value() == doctest::Approx(0.3));
    CHECK_FALSE(m[1].distance_m.has_value()); // cancelled hand-off: not measured
    CHECK(m[2].distance_m.value() == doctest::Approx(5.0));

    SUBCASE("without a trajectory nothing is measured, and the reason is named")
    {
        r.trajectory.clear();
        std::string none;
        const std::vector<WindowMoved> n = hand_off_to_final(r, none);
        CHECK_FALSE(n[0].distance_m.has_value());
        CHECK(none.find("no final trajectory") != std::string::npos);
    }
}

TEST_CASE("report later stages: the applied loop edges from a log")
{
    const std::vector<std::string> log = {
        "loop closure START",
        "loop candidate segments 0 -> 9 (t 0.0 s / 90.0 s): overlap 0.40 -> 0.80, correction 0.30 m 1.0 deg ACCEPTED",
        "loop candidate segments 5 -> 9 (t 20.0 s / 90.0 s): overlap 0.40 -> 0.70, correction 0.30 m 1.0 deg ACCEPTED",
        "  loop edge 0 -> 9 kept (overlap 0.80)",
        "loop candidate segments 1 -> 10 (t 4.0 s / 94.0 s): overlap 0.40 -> 0.80, correction 0.30 m 1.0 deg ACCEPTED",
        "  loop edge 1 -> 10 kept (overlap 0.80)",
        "loop candidate segments 2 -> 11 (t 8.0 s / 98.0 s): overlap 0.40 -> 0.80, correction 0.30 m 1.0 deg rejected",
        "cross-floor loop candidate segments 6 -> 12 (t 24.0 s / 102.0 s): overlap 0.40 -> 0.80, correction 0.30 m 1.0 deg, information ratio 0.5 ACCEPTED",
        "  cross-floor edge 6 -> 12 not used: shared region outside 5",
        "cross-floor loop candidate segments 3 -> 12 (t 12.0 s / 102.0 s): overlap 0.40 -> 0.80, correction 0.30 m 1.0 deg, information ratio 0.5 ACCEPTED",
        "  cross-floor edge 3 -> 12: shared region centre 1.00 2.00 3.00, its move 0.10 0.00 0.00 m",
        "  cross-floor edge 3 -> 12: information sigmas at the shared region, move x y z [cm] 1.0 1.0 free, rotation roll pitch yaw [deg] 0.1 0.1 free",
        "loop candidate segments 4 -> 13 (t 16.0 s / 106.0 s): overlap 0.40 -> 0.80, correction 0.30 m 1.0 deg ACCEPTED",
        "  loop edge 4 -> 13 kept (overlap 0.80)",
        "cross-floor loop candidate segments 2 -> 13 (t 8.0 s / 106.0 s): overlap 0.40 -> 0.80, correction 1.90 m 1.0 deg, information ratio 0.5 rejected",
        "  height drift edge 2 -> 13 (overlap 0.40 -> 0.80), move 0.10 0.00 -1.90 m",
        "  height drift edge 3 -> 13 (overlap 0.40 -> 0.80), move 0.10 0.00 -1.90 m",
        "cross-floor loop segments 3 -> 13 dropped: residual 0.90 m 2.0 deg",
        "loop segments 1 -> 10 dropped: residual 0.90 m 2.0 deg",
        "loop closure time-support limit: loop edge 4->13 not used: residual 0.500 m along the weak run 10-20",
        "loop closure: 3 loop(s) accepted, largest segment correction 0.40 m",
        "passage fit summary: no blind stretch, 0 stretches, 0 portions",
    };
    LaterStages out;
    loop_edges_from_log(log, 10, 140, out);
    CHECK(out.loop_outcome == "applied");
    REQUIRE(out.applied.size() == 3);
    CHECK(out.applied[2].cross_floor);
    CHECK(out.applied[2].segment_i == 2);
    CHECK(out.applied[2].segment_j == 13);
    CHECK(out.applied[0].segment_i == 0);
    CHECK(out.applied[0].segment_j == 9);
    CHECK(out.applied[0].first_j == 91);
    CHECK(out.applied[0].last_j == 100);
    CHECK(out.applied[1].cross_floor); // 6 -> 12 was accepted but not used; 5 -> 9 accepted but not kept
    CHECK(out.applied[1].segment_i == 3);
    CHECK(out.applied[1].first_i == 31);
    CHECK(out.logged_count == 3);
    CHECK(out.edges_consistent);
    CHECK(out.passage_summary == "no blind stretch, 0 stretches, 0 portions");

    ReportPlace place;
    place.first_window = 95;
    place.last_window = 99;
    const std::vector<LoopEdgeFromLog> at = edges_at(out, place);
    REQUIRE(at.size() == 1);
    CHECK(at[0].segment_j == 9);

    SUBCASE("a log whose loop closure kept nothing, and one without a loop closure")
    {
        LaterStages none;
        loop_edges_from_log({"loop closure START", "loop closure: no loops accepted, trajectory unchanged"}, 10, 140, none);
        CHECK(none.loop_outcome == "not applied");
        CHECK(none.applied.empty());
        LaterStages off;
        loop_edges_from_log({"stage durations: ..."}, 10, 140, off);
        CHECK(off.loop_outcome == "not run");
    }
}

TEST_CASE("report later stages: a walk levelled by gravity without loops is said to be levelled")
{
    const std::vector<std::string> levelled = {"loop closure START", "loop closure: no loops accepted",
                                               "loop closure level: the walk's largest lean against gravity 2.10 deg before, 0.40 deg after; heights moved by up to 7.80 m"};
    LaterStages from_log;
    loop_edges_from_log(levelled, 10, 140, from_log);
    CHECK(from_log.loop_outcome == "not applied");
    CHECK(from_log.held_level);

    std::vector<std::string> put_back = levelled;
    put_back.push_back("loop closure: the fine-time step can't run: no score curves; loop closure not applied, trajectory unchanged");
    LaterStages undone;
    loop_edges_from_log(put_back, 10, 140, undone);
    CHECK_FALSE(undone.held_level);

    for (const bool held : {false, true})
    {
        LaterStages from_results;
        loop_edges_from_summary(LoopClosureSummary{"no_loops", {}, held}, 10, 140, from_results);
        CHECK(from_results.held_level == held);

        RunResult result;
        RunReport rep;
        rep.result = &result;
        rep.later = from_results;
        std::ostringstream text, csv;
        print_run_report(rep, text);
        print_run_report_csv(rep, csv);
        CHECK((text.str().find("not applied; the walk levelled by gravity") != std::string::npos) == held);
        CHECK((csv.str().find("loop_closure_held_level_from_results") != std::string::npos) == held);
    }
}

TEST_CASE("report later stages: the change across a place, and the run's largest steps")
{
    LaterStages l;
    const double d[] = {0.2, 0.2, 0.3, 0.9, 0.7, 0.7, 0.7}; // windows 1..7
    for (int k = 0; k < 7; k++)
        l.moved.push_back({k + 1, d[k]});
    l.moved[5].distance_m.reset(); // window 6 not measured
    ReportPlace p;
    p.first_window = 3;
    p.last_window = 4;
    const PlaceMoved m = place_moved(l, p);
    CHECK(m.before_m.value() == doctest::Approx(0.2));
    CHECK(m.after_m.value() == doctest::Approx(0.7));
    CHECK(m.largest_step_m.value() == doctest::Approx(0.6));
    CHECK(m.step_window == 4);
    CHECK(m.peak_m.value() == doctest::Approx(0.9));
    CHECK(m.peak_window == 4);
    const std::vector<WindowStep> s = moved_steps(l);
    REQUIRE(s.size() == 4); // 2, 3, 4, 5; the steps into and out of window 6 are not measured
    CHECK(s[0].window == 4);
    CHECK(s[1].window == 5);
    // a place whose distance was carried in: the same before and after
    ReportPlace q;
    q.first_window = 1;
    q.last_window = 1;
    CHECK_FALSE(place_moved(l, q).before_m.has_value());
}

TEST_CASE("report later stages: the loop edges come from the results file, whatever the log's sentences say")
{
    RunResult r;
    for (int w = 1; w <= 25; w++)
        r.windows.push_back(window(w, 0.4 * (w - 1), 0.4));
    r.settings.loop_closure_segment_windows = 10;
    r.log_given = true;
    r.log_lines = {"loop closure START", "loop edge 0 to 1, in other words", "loop closure: 5 loop(s) accepted, largest segment correction 0.40 m",
                   "passage fit summary: no blind stretch"};
    r.loop_closure = LoopClosureSummary{"applied", {{0, 2, false}, {1, 2, true}}};
    const LaterStages l = later_stages(r);
    CHECK(l.loop_from_results);
    CHECK(l.loop_outcome == "applied");
    CHECK(l.edges_consistent);
    REQUIRE(l.applied.size() == 2);
    CHECK(l.applied[0].segment_j == 2);
    CHECK(l.applied[0].first_i == 1);
    CHECK(l.applied[0].last_i == 10);
    CHECK(l.applied[0].first_j == 21);
    CHECK(l.applied[0].last_j == 25); // the last segment is shorter
    CHECK(l.applied[1].cross_floor);
    CHECK(l.passage_summary == "no blind stretch"); // still the log's

    // not applied, and no log at all
    r.log_given = false;
    r.log_lines.clear();
    r.loop_closure = LoopClosureSummary{"implausible", {}};
    const LaterStages none = later_stages(r);
    CHECK(none.loop_outcome == "not applied");
    CHECK(none.applied.empty());
    r.loop_closure = LoopClosureSummary{"too_few_windows", {}};
    CHECK(later_stages(r).loop_outcome == "not run");
}

TEST_CASE("report later stages: a result without a log names the log's parts as not read")
{
    RunResult r;
    r.windows = {window(1, 0.0, 0.4)};
    const LaterStages l = later_stages(r);
    CHECK_FALSE(l.log_read);
    CHECK(l.loop_outcome.empty());
    CHECK_FALSE(l.moved_not_measured.empty()); // and no trajectory either
}

TEST_CASE("report part 4: what held and what pushed at a place, from the per-term queries")
{
    std::vector<ProbeRow> rows;
    for (int w : {4, 5})
    {
        add_source(rows, w, "ndt_indoor", 1000.0, 0.02);
        add_source(rows, w, "velocity_prior", 3000.0, 0.0);
        add_source(rows, w, "accelerometer", 1000.0, -0.03);
    }
    add_source(rows, 9, "ndt_indoor", 1000.0, 0.5); // outside the place
    ReportPlace place;
    place.id = "P4-5";
    place.first_window = 4;
    place.last_window = 5;
    const PlaceTerms t = place_terms(rows, place);
    CHECK(t.recorded);
    REQUIRE(t.directions.size() == 3);
    const PlaceDirectionTerms &along = t.directions[0];
    CHECK(along.unknown == "along");
    CHECK(along.moments == 2);
    REQUIRE(!along.by_stiffness.empty());
    CHECK(along.by_stiffness[0].source == "velocity_prior");
    CHECK(along.by_stiffness[0].stiffness.value() == doctest::Approx(0.6));
    CHECK(along.fighting == 2); // the LiDAR pushes, the accelerometer pulls back
    CHECK(along.largest_fight_window == "w4");
    REQUIRE(along.largest_holder.size() == 1);
    CHECK(along.largest_holder[0].first == "velocity_prior");
    CHECK(along.largest_holder[0].second == 2);
    CHECK(term_source_group("ndt_in_plane") == "LiDAR");
    CHECK(term_source_group("velocity_continuity") == "carried priors");

    ReportPlace elsewhere;
    elsewhere.first_window = 20;
    elsewhere.last_window = 30;
    CHECK_FALSE(place_terms(rows, elsewhere).recorded);
}

TEST_CASE("report later stages: the saved Livox 4 run (real case; needs the saved run)" * doctest::skip())
{
    const std::filesystem::path run = "C:/Users/User/Downloads/dLidar/experiments/p4a_gap/livox4_turn/run";
    const RunResult r = read_run_result(run, run / "dMapper_params_0.1.0_2026-12-12_08-53.toml", std::nullopt);
    std::string why;
    const std::vector<WindowMoved> m = hand_off_to_final(r, why);
    CHECK(why.empty());
    const auto largest = std::max_element(m.begin(), m.end(), [](const WindowMoved &a, const WindowMoved &b)
                                          { return a.distance_m.value_or(-1.0) < b.distance_m.value_or(-1.0); });
    REQUIRE(largest != m.end());
    MESSAGE("largest hand-off to final distance " << largest->distance_m.value_or(-1.0) << " m at window " << largest->window);
    CHECK(largest->window == 495);
    CHECK(largest->distance_m.value() == doctest::Approx(1.2726).epsilon(1e-4));
    CHECK(m[497].window == 498);
    CHECK(m[497].distance_m.value() == doctest::Approx(0.8161).epsilon(1e-4));
}
