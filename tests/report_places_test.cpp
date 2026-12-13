// per-term-probes 9.2: the places to check and the ranked observations (design D34), on made-up feature tables.

#include <doctest/doctest.h>

#include "report_places.h"

#include <algorithm>
#include <iomanip>
#include <sstream>

namespace
{
    std::string text(double v)
    {
        std::ostringstream o;
        o << std::setprecision(9) << v;
        return o.str();
    }

    // a made-up feature table: windows 1..n of 0.4 s, moving 0.4 m along x, not weak, every flag CLEAR
    struct Table
    {
        std::vector<ResultWindow> windows;
        explicit Table(int n)
        {
            for (int k = 1; k <= n; k++)
            {
                ResultWindow w;
                w.window = k;
                w.time_s = 0.4 * (k - 1);
                w.duration_s = 0.4;
                auto &c = w.columns;
                c["information_ratio"] = "0.5";
                c["weak_axis_x"] = "1";
                c["weak_axis_y"] = "0";
                c["weak_axis_z"] = "0";
                c["at_rest"] = "0";
                c["result_move_x"] = "0.4";
                c["result_move_y"] = "0";
                c["result_move_z"] = "0";
                for (const char *f : {"verdict_bent", "verdict_bent_severely", "verdict_fast", "verdict_bias_high"})
                    c[f] = "CLEAR";
                c["stop"] = "iteration limit";
                c["velocity_chi2"] = "1";
                c["heading_bend_deg"] = "0.1";
                c["roll_bend_deg"] = "0.1";
                c["pitch_bend_deg"] = "0.1";
                for (const char *a : {"x", "y", "z"})
                {
                    c[std::string("velocity_start_") + a] = a[0] == 'x' ? "1" : "0";
                    c[std::string("prepared_velocity_prior_") + a + "_mps"] = a[0] == 'x' ? "1" : "0";
                    c[std::string("prepared_velocity_prior_sigma_") + a + "_mps"] = "0.1";
                }
                windows.push_back(w);
            }
        }
        std::map<std::string, std::string> &operator[](int k) { return windows[k - 1].columns; }
        void weak(int k, const Eigen::Vector3d &axis = Eigen::Vector3d::UnitX())
        {
            (*this)[k]["information_ratio"] = "0.01";
            (*this)[k]["weak_axis_x"] = text(axis.x());
            (*this)[k]["weak_axis_y"] = text(axis.y());
            (*this)[k]["weak_axis_z"] = text(axis.z());
        }
    };

    std::vector<std::string> ids(const ReportPlaces &p)
    {
        std::vector<std::string> out;
        for (const ReportPlace &x : p.places)
            out.push_back(x.id);
        return out;
    }

    const LoopOdometryRule kRule; // weak below 0.05, axes within 30 degrees
}

TEST_CASE("report places: a weak run bridges one readable window and is one place")
{
    Table t(12);
    for (int k : {4, 5, 7, 8})
        t.weak(k);
    const ReportPlaces p = find_report_places(t.windows, kRule);
    CHECK(ids(p) == std::vector<std::string>{"P4-8"});
    CHECK(p.places[0].kind == PlaceKind::WeakRun);
    CHECK(p.places[0].weak_windows == 4);
    CHECK(p.places[0].group == 2);
    CHECK_FALSE(p.solver_readings);
}

TEST_CASE("report places: two touching runs whose axes turn by more than 30 degrees are two places")
{
    Table t(12);
    t.weak(4);
    t.weak(5);
    const Eigen::Vector3d turned(std::cos(0.7), std::sin(0.7), 0.0); // about 40 degrees
    t.weak(6, turned);
    t.weak(7, turned);
    CHECK(ids(find_report_places(t.windows, kRule)).size() == 2);
    // within the tolerance (about 17 degrees) they are one
    Table u(12);
    u.weak(4);
    u.weak(5);
    const Eigen::Vector3d near(std::cos(0.3), std::sin(0.3), 0.0);
    u.weak(6, near);
    u.weak(7, near);
    CHECK(ids(find_report_places(u.windows, kRule)) == std::vector<std::string>{"P4-7"});
}

TEST_CASE("report places: a rest is not readable and is not bridged")
{
    Table t(12);
    t.weak(4);
    t.weak(5);
    t[6]["at_rest"] = "1";
    t.weak(7);
    const ReportPlaces p = find_report_places(t.windows, kRule);
    CHECK(ids(p) == std::vector<std::string>{"P4-5", "P7-7"});
    CHECK(p.coverage.readable == 11);
}

TEST_CASE("report places: the order of D34, and the ids do not depend on it")
{
    Table t(60);
    t.weak(4);
    t.weak(5); // a short weak run: small sigma
    for (int k = 20; k <= 27; k++)
        t.weak(k); // a long weak run: larger sigma
    t[40]["verdict_bias_high"] = "TRIGGER"; // a flag place
    t[50]["verdict_bent_severely"] = "TRIGGER";
    t[50]["heading_bend_deg"] = "12"; // a severe bend: first
    t[55]["stop"] = "time limit";     // the time limit is evidence
    t[56]["verdict_fast"] = "TRIGGER"; // next to it: one flag place
    const ReportPlaces p = find_report_places(t.windows, kRule);
    CHECK(ids(p) == std::vector<std::string>{"P50-50", "P20-27", "P4-5", "P55-56", "P40-40"});
    CHECK(p.places[1].sigma_m > p.places[2].sigma_m);
    CHECK(p.places[3].flagged_windows == 2);
    CHECK(p.places[3].time_limit == 1);
    CHECK(p.time_limited_windows == 1);
    // the same result gives the same places: membership, boundaries and ids do not depend on any display
    const ReportPlaces again = find_report_places(t.windows, kRule);
    CHECK(ids(again) == ids(p));
}

TEST_CASE("report places: no two places share a window where flags meet two weak runs (master review 2026-12-13)")
{
    const auto no_shared_window = [](const ReportPlaces &p)
    {
        for (size_t a = 0; a < p.places.size(); a++)
            for (size_t b = a + 1; b < p.places.size(); b++)
                if (p.places[a].first_window <= p.places[b].last_window && p.places[b].first_window <= p.places[a].last_window)
                    return false;
        return true;
    };
    SUBCASE("two touching runs (an axis turn), the bent window inside the second")
    {
        Table t(12);
        t.weak(4);
        t.weak(5);
        const Eigen::Vector3d turned(std::cos(0.7), std::sin(0.7), 0.0);
        t.weak(6, turned);
        t.weak(7, turned);
        t[6]["verdict_bent"] = "TRIGGER";
        const ReportPlaces p = find_report_places(t.windows, kRule);
        std::vector<std::string> got = ids(p);
        std::sort(got.begin(), got.end());
        CHECK(got == std::vector<std::string>{"P4-5", "P6-7"});
        CHECK(no_shared_window(p));
        int bent = 0;
        for (const ReportPlace &x : p.places)
            bent += x.bent;
        CHECK(bent == 1); // window 6's flag is counted once, in P6-7
    }
    SUBCASE("a bridged flag group spanning the gap between two runs")
    {
        Table t(30);
        for (int k = 10; k <= 15; k++)
            t.weak(k);
        for (int k = 18; k <= 25; k++)
            t.weak(k);
        for (int k : {14, 16, 18})
            t[k]["verdict_bias_high"] = "TRIGGER";
        const ReportPlaces p = find_report_places(t.windows, kRule);
        std::vector<std::string> got = ids(p);
        std::sort(got.begin(), got.end());
        CHECK(got == std::vector<std::string>{"P10-17", "P18-25"});
        CHECK(no_shared_window(p));
    }
}

TEST_CASE("report places: a flag place touching a weak run is merged into it; observations attach within five windows")
{
    Table t(40);
    for (int k = 4; k <= 8; k++)
        t.weak(k);
    t[9]["verdict_bias_high"] = "TRIGGER"; // touches the run
    t[12]["velocity_chi2"] = "50";          // a response, 3 windows after the place
    t[30]["velocity_chi2"] = "40";          // far from any place
    const ReportPlaces p = find_report_places(t.windows, kRule);
    REQUIRE(ids(p) == std::vector<std::string>{"P4-9"});
    CHECK(p.places[0].kind == PlaceKind::WeakRun);
    CHECK(p.places[0].bias_high == 1);
    REQUIRE(p.chi2.size() == 40);
    CHECK(p.chi2[0].window == 12);
    CHECK(p.chi2[0].place == "P4-9");
    CHECK(p.chi2[0].attached);
    CHECK(p.chi2[1].window == 30);
    CHECK(p.chi2[1].place.empty());
}

TEST_CASE("report places: the window directly before a place is attached to it")
{
    Table t(20);
    t[10]["verdict_bias_high"] = "TRIGGER"; // a flag place P10-10
    t[9]["heading_bend_deg"] = "2";          // the window before it
    t[3]["heading_bend_deg"] = "1.5";        // far from it
    const ReportPlaces p = find_report_places(t.windows, kRule);
    REQUIRE(p.bend.size() >= 2);
    CHECK(p.bend[0].window == 9);
    CHECK(p.bend[0].place == "P10-10");
    CHECK(p.bend[0].before);
    CHECK_FALSE(p.bend[0].attached);
    CHECK(p.bend[1].window == 3);
    CHECK(p.bend[1].place.empty());
}

TEST_CASE("report places: the jump is read along the weak axis; across it the jump scores zero")
{
    Table t(10);
    t.weak(3); // axis x
    t[3]["velocity_start_x"] = "1.3"; // 0.3 m/s along the axis, sigma 0.1: 3
    t.weak(6); // axis x
    t[6]["velocity_start_y"] = "0.3"; // the same jump, across the axis: 0
    const ReportPlaces p = find_report_places(t.windows, kRule);
    REQUIRE(!p.jump.empty());
    CHECK(p.jump[0].window == 3);
    CHECK(p.jump[0].value == doctest::Approx(3.0));
    for (const ReportObservation &o : p.jump)
        if (o.window == 6)
            CHECK(o.value == doctest::Approx(0.0));
}

TEST_CASE("report places: a clean run has no place, and its observations are still ranked")
{
    Table t(10);
    t[7]["verdict_fast"] = "NOT MEASURED"; // not measured is not a flag
    t[5]["velocity_chi2"] = "9";
    const ReportPlaces p = find_report_places(t.windows, kRule);
    CHECK(p.places.empty());
    CHECK(p.weak_runs == 0);
    CHECK(p.flagged_windows == 0);
    CHECK(p.coverage.fast_measured == 9);
    REQUIRE(!p.chi2.empty());
    CHECK(p.chi2[0].window == 5);
    CHECK(p.chi2[0].place.empty());
    CHECK(p.ratio.size() == 10);
}

TEST_CASE("report places: the solver's own readings, where given, decide the weak runs")
{
    Table t(10);
    t.weak(4); // weak in the table
    std::vector<std::optional<WindowReadings>> solver = table_readings(t.windows);
    solver[3]->information_ratio = 0.5; // the solver's own: not weak
    solver[7]->information_ratio = 0.01; // window 8 weak for the solver
    const ReportPlaces p = find_report_places(t.windows, kRule, &solver);
    CHECK(p.solver_readings);
    CHECK(ids(p) == std::vector<std::string>{"P8-8"});
}
