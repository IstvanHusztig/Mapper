#include <doctest/doctest.h>

#include "result_places.h"

#include <string>
#include <vector>

// The places to check of a saved result (per-term-probes 10.3): the record's windows as the report's rows, the report's
// own places from them, and each in words.

namespace
{
    // 20 windows of 1 s from t = 100 s, judged and with readings: held (ratio 0.5), at rest none
    SavedResult made_up(int windows = 20)
    {
        SavedResult r;
        for (int k = 0; k < windows; k++)
        {
            SavedWindow w;
            w.window = k + 1;
            w.first_time_s = 100.0 + k;
            w.last_time_s = 100.0 + k + 1.0;
            WindowVerdict v;
            v.bent = v.bent_severely = v.fast = v.bias_high = Check::clear;
            v.evidence.window = k + 1;
            v.evidence.heading_bend_deg = 0.2;
            v.evidence.roll_bend_deg = 0.1;
            v.evidence.pitch_bend_deg = 0.1;
            v.evidence.velocity_chi2 = 1.0;
            v.evidence.stop = LmStop::converged;
            w.verdict = v;
            WindowReadings x;
            x.information_ratio = 0.5;
            x.weak_axis = Eigen::Vector3d::UnitX();
            x.placed_move = Eigen::Vector3d(1.0, 0.0, 0.0);
            x.duration_s = 1.0;
            w.readings = x;
            r.windows.push_back(w);
            ResultNode n;
            n.time_s = w.first_time_s;
            r.trajectory.push_back(n);
        }
        return r;
    }
}

TEST_CASE("result places: the record's windows as the report's rows")
{
    SavedResult r = made_up(3);
    r.windows[1].verdict->bent = Check::trigger;
    r.windows[1].verdict->evidence.heading_bend_deg = -4.5;
    r.windows[1].verdict->evidence.stop = LmStop::time_limit;
    r.windows[2].verdict.reset();
    r.windows[2].readings.reset();
    const std::vector<ResultWindow> rows = result_windows_of(r.windows, 100.0);
    REQUIRE(rows.size() == 3);
    CHECK(rows[1].window == 2);
    CHECK(rows[1].time_s == doctest::Approx(1.0));
    CHECK(rows[1].text("verdict_bent") == "TRIGGER");
    CHECK(rows[1].text("verdict_fast") == "CLEAR");
    CHECK(rows[1].text("stop") == "time limit");
    CHECK(rows[1].value("heading_bend_deg") == -4.5);
    CHECK(rows[1].value("information_ratio") == 0.5);
    CHECK(rows[1].value("weak_axis_x") == 1.0);
    CHECK(rows[1].value("result_move_x") == 1.0);
    CHECK(rows[1].value("at_rest") == 0.0);
    // nothing judged, nothing read: no columns of either
    CHECK(rows[2].text("verdict_bent").empty());
    CHECK_FALSE(rows[2].value("information_ratio"));
    // the numbers come back exactly
    r.windows[0].readings->information_ratio = 0.1 + 0.2;
    CHECK(result_windows_of(r.windows, 100.0)[0].value("information_ratio") == 0.1 + 0.2);
}

TEST_CASE("result places: a weak run and a flagged window found from the record, in words, timed from the trajectory's start")
{
    SavedResult r = made_up();
    // windows 6-10: the LiDAR held little along x (the loop closure's weak windows)
    for (int k = 5; k < 10; k++)
        r.windows[k].readings->information_ratio = 0.01;
    // window 15 bent severely and stopped at the time limit
    WindowVerdict &v = *r.windows[14].verdict;
    v.bent = v.bent_severely = Check::trigger;
    v.evidence.heading_bend_deg = 12.3;
    v.evidence.stop = LmStop::time_limit;

    const ResultPlaces found = places_of(r);
    CHECK(found.note.empty());
    REQUIRE(found.places.size() == 2);
    // D34's order: a window bent severely first
    const ResultPlace &bent = found.places[0];
    CHECK(bent.place.id == "P15-15");
    CHECK(bent.place.kind == PlaceKind::Flags);
    CHECK(bent.from_s == doctest::Approx(14.0));
    CHECK(bent.to_s == doctest::Approx(15.0));
    CHECK(bent.words == "A flagged window, 0:14 to 0:15 (1 window): 1 bent (1 severely), 1 stopped at the time limit (largest bend 12.3 deg)");
    const ResultPlace &weak = found.places[1];
    CHECK(weak.place.kind == PlaceKind::WeakRun);
    CHECK(weak.place.first_window == 6);
    CHECK(weak.place.last_window == 10);
    CHECK(weak.from_s == doctest::Approx(5.0));
    CHECK(weak.to_s == doctest::Approx(10.0));
    CHECK(weak.words.rfind("Weak run, 0:05 to 0:10 (5 windows): the LiDAR held little along one direction, placed within +-", 0) == 0);

    // the same places as the report's own function on the same rows (the evidence `--probe report` reads)
    std::vector<std::optional<WindowReadings>> readings;
    for (const SavedWindow &w : r.windows)
        readings.push_back(w.readings);
    const ReportPlaces report = find_report_places(result_windows_of(r.windows, 100.0), loop_odometry_rule(r.settings), &readings);
    REQUIRE(report.places.size() == found.places.size());
    for (std::size_t k = 0; k < report.places.size(); k++)
    {
        CHECK(report.places[k].id == found.places[k].place.id);
        CHECK(report.places[k].sigma_m == found.places[k].place.sigma_m);
    }
}

TEST_CASE("result places: no record, a record without verdicts or readings, a run without places")
{
    SavedResult none;
    none.record_note = "no record_* folder";
    CHECK(places_of(none).places.empty());
    CHECK(places_of(none).note == "no record_* folder");

    SavedResult old = made_up(4);
    for (SavedWindow &w : old.windows)
    {
        w.verdict.reset();
        w.readings.reset();
    }
    CHECK(places_of(old).places.empty());
    CHECK(places_of(old).note.find("no verdicts or readings") != std::string::npos);

    const ResultPlaces clean = places_of(made_up());
    CHECK(clean.places.empty());
    CHECK(clean.note.find("no places to check") != std::string::npos);
}

TEST_CASE("result places: the words of a place")
{
    ReportPlace p;
    p.id = "P3-4";
    p.first_window = 3;
    p.last_window = 4;
    p.kind = PlaceKind::Flags;
    p.flagged_windows = 2;
    p.fast = 2;
    p.bias_high = 1;
    CHECK(place_words(p, 3725.4, 3790.0) == "Flagged windows, 1:02:05 to 1:03:10 (2 windows): 2 too fast, 1 with a high gyro bias");
    p.kind = PlaceKind::WeakRun;
    p.sigma_m = 1.24;
    p.fast = p.bias_high = 0;
    CHECK(place_words(p, 42.0, 61.0) == "Weak run, 0:42 to 1:01 (2 windows): the LiDAR held little along one direction, placed within +-1.2 m along it");
    p.held_by_pattern = true;
    CHECK(place_words(p, 42.0, 61.0) ==
          "Held by the surface pattern, 0:42 to 1:01 (2 windows): little in the scans' shape along one direction, placed within +-1.2 m along it");
}
