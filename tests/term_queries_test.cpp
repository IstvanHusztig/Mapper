// The per-term tool's C++ core (per-term-probes, task group 8): the row form, the moments, who / fights / dominates, and
// `dMapper --probe`'s dispatch and selection. Hand values throughout; the saved Livox 4 case's window 489 is rebuilt from
// its table values.

#include "probe_registry.h"
#include "probe_rows.h"
#include "probe_rows_csv.h"
#include "term_queries.h"
#include "window_term_csv.h"

#include <doctest/doctest.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace
{
    // the rows of one window state with sources given as (name, in_total, weight, pull) for one motion and unknown
    struct Src
    {
        const char *name;
        bool in_total;
        double weight;
        double pull; // NaN: no pull
    };

    std::vector<ProbeRow> table_rows(int window, const std::string &state, const std::string &motion, const std::string &unknown,
                                     const std::vector<Src> &sources, double time_s = 1.0)
    {
        std::vector<ProbeRow> rows;
        for (const Src &s : sources)
        {
            ProbeRow base;
            base.producer = "odometry";
            base.run = "r";
            base.settings_hash = base.commit = kNotRecorded;
            base.stage = "odometry";
            base.window = window;
            base.state = state;
            base.t0 = base.t1 = time_s;
            base.probe = "window_terms";
            base.source = s.name;
            ProbeRow r = base;
            r.quantity = "in_total";
            r.value = s.in_total ? 1.0 : 0.0;
            r.unit = "1";
            rows.push_back(r);
            r = base;
            r.unknown = unknown;
            r.quantity = "weight_" + motion;
            r.value = s.weight;
            r.unit = motion == "turn" ? "1/deg2" : "1/m2";
            rows.push_back(r);
            if (std::isfinite(s.pull))
            {
                r.quantity = "pull_" + motion;
                r.value = s.pull;
                r.unit = motion == "turn" ? "deg" : "m";
                rows.push_back(r);
            }
        }
        return rows;
    }

    const SourceReading &reading(const TermMoment &m, const std::string &name)
    {
        for (const SourceReading &s : m.sources)
            if (s.source == name)
                return s;
        FAIL("no source " << name);
        return m.sources.front();
    }

    constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
}

TEST_CASE("term queries: stiffness and contribution are apart, and the contributions add up to the net")
{
    // window 489 of the saved Livox 4 run, guess, stretch along travel: the velocity prior holds 15,939 of 18,374 of the
    // weight with a pull of zero (design D17); the other values are made up so that the sum is 18,374
    const auto rows = table_rows(489, "guess", "stretch", "along",
                                 {{"ndt_indoor", true, 2000.0, 0.030}, {"velocity_prior", true, 15939.0, 0.0}, {"accelerometer", true, 435.0, -0.050},
                                  {"ndt_unprojected", false, 9000.0, 0.5}, {"total", false, 18374.0, (2000.0 * 0.030 - 435.0 * 0.050) / 18374.0}});
    const std::vector<TermMoment> moments = term_moments(rows, {});
    REQUIRE(moments.size() == 1);
    const TermMoment &m = moments[0];
    CHECK(m.sources.size() == 3); // the rows outside the total are not sources
    CHECK(reading(m, "velocity_prior").stiffness.value() == doctest::Approx(15939.0 / 18374.0));
    CHECK(reading(m, "velocity_prior").contribution == 0.0);
    CHECK(reading(m, "ndt_indoor").contribution == doctest::Approx(2000.0 * 0.030 / 18374.0));
    CHECK(m.net == doctest::Approx(m.table_net.value()));

    SUBCASE("who: the velocity prior leads by stiffness and holds; by contribution the LiDAR leads")
    {
        const auto by_stiffness = term_who(moments, TermQuantity::Stiffness);
        REQUIRE(by_stiffness.size() == 3);
        CHECK(by_stiffness[0].source == "velocity_prior");
        CHECK(by_stiffness[0].role == "holds");
        const auto by_contribution = term_who(moments, TermQuantity::Contribution);
        CHECK(by_contribution[0].source == "ndt_indoor");
        CHECK(by_contribution[0].role == "pushes");
        CHECK(by_contribution[1].source == "accelerometer");
        CHECK(by_contribution[1].role == "against");
    }
    SUBCASE("dominates: the restraint without a pull dominates by stiffness and never by contribution")
    {
        CHECK(term_dominates(moments, "velocity_prior", TermQuantity::Stiffness, 0.5).size() == 1);
        CHECK(term_dominates(moments, "velocity_prior", TermQuantity::Contribution, 0.0).empty());
        const auto lidar = term_dominates(moments, "ndt_indoor", TermQuantity::Contribution, 0.5);
        REQUIRE(lidar.size() == 1);
        CHECK(lidar[0].part == doctest::Approx(60.0 / (60.0 + 21.75)));
    }
}

TEST_CASE("term queries: ranking by contribution, both possible winners (spec: Ranking by contribution)")
{
    // (weight, pull) (1, 5 mm) and (10000, 0.001 mm): 5 against 10 -> the second; (1, 20 mm): 20 against 10 -> the first
    for (const auto &[pull, winner] : {std::pair<double, const char *>{0.005, "b"}, {0.020, "a"}})
    {
        const auto rows = table_rows(1, "result", "shift", "side", {{"a", true, 1.0, pull}, {"b", true, 10000.0, 0.000001}});
        const auto who = term_who(term_moments(rows, {}), TermQuantity::Contribution);
        CHECK(who[0].source == std::string(winner));
    }
}

TEST_CASE("term queries: fights, cancelling sources and the floor")
{
    SUBCASE("two sources that cancel: a fight with a net of zero is measured against the floor")
    {
        const auto rows = table_rows(3, "guess", "shift", "along", {{"a", true, 1.0, 0.05}, {"b", true, 1.0, -0.05}});
        const auto moments = term_moments(rows, {});
        CHECK(moments[0].net == doctest::Approx(0.0));
        const auto f = term_fights(moments);
        REQUIRE(f.size() == 1);
        CHECK(f[0].pushes == "a");
        CHECK(f[0].holds == "b");
        CHECK(f[0].fight == doctest::Approx(0.025 / 1e-3)); // min(|0.025|, |-0.025|) / max(0, 1 mm)
    }
    SUBCASE("below the floor on one side: no fight")
    {
        const auto rows = table_rows(3, "guess", "shift", "along", {{"a", true, 1.0, 0.05}, {"b", true, 1.0, -0.0015}});
        CHECK(term_fights(term_moments(rows, {})).empty()); // b contributes -0.75 mm
    }
    SUBCASE("the turn's floor is 0.01 deg")
    {
        const auto rows = table_rows(3, "guess", "turn", "yaw", {{"a", true, 1.0, 0.03}, {"b", true, 1.0, -0.03}});
        const auto f = term_fights(term_moments(rows, {}));
        REQUIRE(f.size() == 1);
        CHECK(f[0].fight == doctest::Approx(0.015 / 0.01));
    }
    SUBCASE("a source without a pull adds stiffness and no contribution")
    {
        const auto rows = table_rows(3, "guess", "curve", "up", {{"a", true, 4.0, 0.01}, {"b", true, 4.0, kNaN}});
        const auto m = term_moments(rows, {});
        CHECK(reading(m[0], "b").stiffness.value() == doctest::Approx(0.5));
        CHECK(reading(m[0], "b").contribution == 0.0);
        CHECK_FALSE(reading(m[0], "b").pull.has_value());
    }
}

TEST_CASE("term queries: the selection by window, state, motion and unknown")
{
    std::vector<ProbeRow> rows;
    for (int w = 1; w <= 5; w++)
        for (const char *state : {"guess", "result"})
        {
            const auto add = table_rows(w, state, "shift", "along", {{"a", true, 1.0, 0.01 * w}}, 10.0 + w);
            rows.insert(rows.end(), add.begin(), add.end());
            const auto turn = table_rows(w, state, "turn", "yaw", {{"a", true, 1.0, 0.1}}, 10.0 + w);
            rows.insert(rows.end(), turn.begin(), turn.end());
        }
    TermFilter f;
    f.windows = std::make_pair(2, 3);
    f.state = "result";
    f.motion = "shift";
    const auto m = term_moments(rows, f);
    REQUIRE(m.size() == 2);
    CHECK(m[0].window == 2);
    CHECK(m[1].window == 3);
    CHECK(m[0].state == "result");
    CHECK(windows_of_seconds(rows, {12.0, 14.0}) == std::make_pair(2, 4));
    CHECK_FALSE(windows_of_seconds(rows, {30.0, 40.0}).has_value());
    SUBCASE("who sums the contributions over the windows")
    {
        const auto who = term_who(m, TermQuantity::Contribution);
        REQUIRE(who.size() == 1);
        CHECK(who[0].contribution == doctest::Approx(0.02 + 0.03));
    }
}

TEST_CASE("term queries: the fit's share rows are read as means per node")
{
    // one solve, one stretch of 4 nodes: shares summed over the nodes; a solve-level unknown is not divided
    std::vector<ProbeRow> rows;
    ProbeRow base;
    base.producer = "revisit";
    base.run = "fit";
    base.settings_hash = base.commit = kNotRecorded;
    base.stage = "fit";
    base.level = 2;
    base.update = 3;
    base.t0 = 10.0;
    base.t1 = 12.0;
    base.probe = "share";
    ProbeRow nodes = base;
    nodes.quantity = "nodes";
    nodes.value = 4.0;
    nodes.unit = "nodes";
    rows.push_back(nodes);
    for (const auto &[src, value] : {std::pair<const char *, double>{"pairs", 0.040}, {"gyro", -0.020}})
    {
        ProbeRow r = base;
        r.source = src;
        r.unknown = "along";
        r.quantity = "share";
        r.value = value;
        r.unit = "m";
        rows.push_back(r);
    }
    ProbeRow bias = base;
    bias.source = "gyro";
    bias.unknown = "bias_z";
    bias.quantity = "share";
    bias.value = 0.3;
    bias.unit = "deg/s";
    rows.push_back(bias);
    const auto m = term_moments(rows, {});
    REQUIRE(m.size() == 2);
    CHECK(m[0].unknown == "along");
    CHECK(m[0].solve == "fit L2 u3");
    CHECK(reading(m[0], "pairs").contribution == doctest::Approx(0.010));
    CHECK_FALSE(reading(m[0], "pairs").stiffness.has_value());
    CHECK(m[0].net == doctest::Approx(0.005));
    CHECK(reading(m[1], "gyro").contribution == doctest::Approx(0.3));
    const auto f = term_fights(m);
    REQUIRE(f.size() == 1);
    CHECK(f[0].fight == doctest::Approx(0.005 / 0.005));
}

TEST_CASE("term queries: a table's rows read back from the CSV equal the native rows (within its 9 digits)")
{
    WindowTermTable table;
    WindowTermRow a;
    a.name = "ndt_indoor";
    a.cost = 12.5;
    a.residuals = 30;
    for (auto &x : a.weight)
        x = {1.25e6, 2.5e5, 3.0};
    for (auto &x : a.pull)
        x = {0.00123456789, kNaN, -0.5};
    table.rows.push_back(a);
    ProbeRunInfo run;
    run.run = "w";
    const auto native = window_term_table_rows(table, run, 7, "guess", 3.5);
    CHECK(native.size() == 3 + 12 + 8); // in_total, cost, residuals; 12 weights; 8 finite pulls
    CHECK(term_moments(native, {}).size() == 12); // native rows answer: one moment per motion and unknown
    CHECK_FALSE(term_who(term_moments(native, {}), TermQuantity::Stiffness).empty());

    const auto dir = std::filesystem::temp_directory_path() / "dmapper_term_queries_test";
    std::filesystem::create_directories(dir);
    SUBCASE("probe_rows.csv: exact")
    {
        write_probe_rows_csv(dir / "probe_rows.csv", native);
        CHECK(read_probe_rows_csv(dir / "probe_rows.csv") == native);
        CHECK(load_probe_input(dir) == native);
    }
    SUBCASE("window_terms.csv as the table writes it")
    {
        std::ofstream out(dir / "window_terms.csv");
        out << "window,time_s,state,term,in_total,cost,residuals";
        for (const char *kind : {"weight", "pull"})
            for (int m = 0; m < kTermMotions; m++)
                for (const char *d : {"along", "sideways", "vertical"})
                    out << "," << kind << "_" << term_motion_name(m) << "_" << d;
        out << "\n7,3.5,guess,ndt_indoor,1,12.5,30";
        for (int k = 0; k < 2; k++)
            for (int m = 0; m < kTermMotions; m++)
                for (int d = 0; d < 3; d++)
                {
                    const double v = k == 0 ? a.weight[m][d] : a.pull[m][d];
                    char buf[32];
                    std::snprintf(buf, sizeof(buf), "%.9g", v);
                    out << "," << (std::isfinite(v) ? buf : "");
                }
        out << "\n";
        out.close();
        const auto read = read_window_terms_csv(dir / "window_terms.csv", run);
        REQUIRE(read.size() == native.size());
        for (size_t i = 0; i < read.size(); i++)
        {
            CHECK(read[i].quantity == native[i].quantity);
            CHECK(read[i].unknown == native[i].unknown);
            CHECK(read[i].value == doctest::Approx(native[i].value).epsilon(1e-8));
        }
    }
    std::filesystem::remove_all(dir);
}

TEST_CASE("dMapper --probe: an unknown action or option is refused before any input is opened")
{
    int opened = 0;
    const ProbeInputLoader load = [&](const std::string &) -> std::vector<ProbeRow>
    {
        opened++;
        return {};
    };
    std::ostringstream out, err;
    CHECK(run_probe_command({"whoo", "some/result"}, load, out, err) == 2);
    CHECK(err.str().find("unknown action 'whoo'") != std::string::npos);
    CHECK(err.str().find("dominates") != std::string::npos); // the known ones are listed
    CHECK(run_probe_command({"who", "some/result", "--windwos", "3"}, load, out, err) == 2);
    CHECK(run_probe_command({"who", "some/result", "--state", "gues"}, load, out, err) == 2);
    CHECK(run_probe_command({"dominates", "some/result"}, load, out, err) == 2); // needs --source
    CHECK(run_probe_command({"who", "some/result", "--windows", "3", "--seconds", "1-2"}, load, out, err) == 2);
    CHECK(run_probe_command({}, load, out, err) == 2);
    CHECK(opened == 0);
}

TEST_CASE("dMapper --probe: an input without the rows an action reads is refused, naming what it holds")
{
    ProbeRow other;
    other.probe = "pairs";
    const ProbeInputLoader load = [&](const std::string &) { return std::vector<ProbeRow>{other}; };
    std::ostringstream out, err;
    CHECK(run_probe_command({"who", "x"}, load, out, err) == 1);
    CHECK(err.str().find("holds no rows of window_terms or share") != std::string::npos);
    CHECK(err.str().find("pairs") != std::string::npos);
    const ProbeInputLoader broken = [](const std::string &) -> std::vector<ProbeRow> { throw std::runtime_error("x: cannot be read"); };
    CHECK(run_probe_command({"who", "x"}, broken, out, err) == 1);
}

TEST_CASE("dMapper --probe: a time range is turned into window numbers once and named")
{
    std::vector<ProbeRow> rows;
    for (int w = 1; w <= 4; w++)
    {
        const auto add = table_rows(w, "guess", "shift", "along", {{"a", true, 1.0, 0.01}, {"b", true, 1.0, -0.02}}, 10.0 + w);
        rows.insert(rows.end(), add.begin(), add.end());
    }
    const ProbeInputLoader load = [&](const std::string &) { return rows; };
    std::ostringstream out, err;
    CHECK(run_probe_command({"fights", "x", "--seconds", "11.5-13"}, load, out, err) == 0);
    CHECK(out.str().find("11.5-13 s = windows 1-3") != std::string::npos); // window 1 [11, 12) holds 11.5
    CHECK(out.str().find("3 fighting moments of 3") != std::string::npos);
}

TEST_CASE("dMapper --probe: a time is the window whose span holds it, of the selected producer")
{
    // windows 1-4 start at 11..14 s; their travel direction rows carry the duration 0.8 s: spans [10 + w, 10.8 + w)
    std::vector<ProbeRow> rows;
    ProbeRunInfo info;
    info.run = "r";
    for (int w = 1; w <= 4; w++)
    {
        const auto add = table_rows(w, "guess", "shift", "along", {{"a", true, 1.0, 0.01}}, 10.0 + w);
        rows.insert(rows.end(), add.begin(), add.end());
        const auto d = window_direction_rows(info, w, 10.0 + w, 0.8, 1.0, 0.0, 0.5);
        REQUIRE(d.size() == 3);
        CHECK(*d[0].t1 == doctest::Approx(10.8 + w));
        rows.insert(rows.end(), d.begin(), d.end());
    }
    CHECK(windows_of_seconds(rows, {12.4, 12.4}) == std::make_pair(2, 2)); // inside window 2, not its start
    CHECK(windows_of_seconds(rows, {12.9, 12.95}) == std::make_pair(2, 2)); // after window 2's last node: still its points
    CHECK(windows_of_seconds(rows, {13.0, 13.0}) == std::make_pair(3, 3));  // the next window's start is the next window
    CHECK(windows_of_seconds(rows, {14.7, 20.0}) == std::make_pair(4, 4));  // the last window, by its own end
    CHECK_FALSE(windows_of_seconds(rows, {14.9, 20.0}).has_value());        // after the last window's end
    CHECK_FALSE(windows_of_seconds(rows, {12.0, 13.0}, "revisit").has_value()); // another producer's rows only
    // the fit's share rows beside them stay selected by the time range, not dropped by the windows it became
    ProbeRow share;
    share.producer = "revisit";
    share.run = "fit";
    share.stage = "fit";
    share.t0 = 12.0;
    share.t1 = 14.0;
    share.probe = "share";
    share.unknown = "along";
    ProbeRow nodes = share;
    nodes.quantity = "nodes";
    nodes.value = 2.0;
    rows.push_back(nodes);
    for (const auto &[src, value] : {std::pair<const char *, double>{"pairs", 0.04}, {"gyro", -0.02}})
    {
        ProbeRow r = share;
        r.source = src;
        r.quantity = "share";
        r.value = value;
        r.unit = "m";
        rows.push_back(r);
    }
    const ProbeInputLoader load = [&](const std::string &) { return rows; };
    std::ostringstream out, err;
    REQUIRE(run_probe_command({"who", "x", "--seconds", "12.4", "--csv"}, load, out, err) == 0);
    CHECK(out.str().find("12.4-12.4 s = windows 2-2") != std::string::npos);
    CHECK(out.str().find("revisit") != std::string::npos);
}

TEST_CASE("dMapper --probe: two inputs of one run name are refused, naming both")
{
    const auto rows_of = [](double pull)
    { return table_rows(1, "guess", "shift", "along", {{"a", true, 1.0, pull}}, 11.0); };
    const ProbeInputLoader load = [&](const std::string &input) { return rows_of(input == "x/res" ? 0.01 : 0.02); };
    std::ostringstream out, err;
    CHECK(run_probe_command({"table", "x/res", "y/res"}, load, out, err) == 1);
    CHECK(err.str().find("x/res and y/res both hold run 'r'") != std::string::npos);
    CHECK(out.str().empty());
}

TEST_CASE("dMapper --probe: an unknown value, a one-dash option and a time that is not a number are refused")
{
    int opened = 0;
    const ProbeInputLoader load = [&](const std::string &) -> std::vector<ProbeRow>
    {
        opened++;
        return {};
    };
    std::ostringstream out, err;
    CHECK(run_probe_command({"who", "x", "--unknown", "alog"}, load, out, err) == 2);
    CHECK(run_probe_command({"who", "x", "-windows", "3"}, load, out, err) == 2);
    CHECK(run_probe_command({"who", "x", "--seconds", "nan"}, load, out, err) == 2);
    CHECK(run_probe_command({"who", "x", "--seconds", "1-inf"}, load, out, err) == 2);
    CHECK(opened == 0);
}

namespace
{
    std::vector<ProbeRow> run_rows(const std::string &run, double angle_deg, double move_m, double pull_a)
    {
        auto rows = table_rows(5, "result", "shift", "side", {{"a", true, 1.0, pull_a}, {"b", true, 1.0, -0.004}});
        for (ProbeRow &r : rows)
            r.run = run;
        ProbeRunInfo info;
        info.run = run;
        const double rad = angle_deg * 3.14159265358979323846 / 180.0;
        const auto d = window_direction_rows(info, 5, 1.0, 1.0, std::cos(rad), std::sin(rad), move_m);
        rows.insert(rows.end(), d.begin(), d.end());
        return rows;
    }

    std::string table_text(const std::vector<ProbeRow> &rows, std::vector<std::string> args)
    {
        const ProbeInputLoader load = [&](const std::string &) { return rows; };
        std::ostringstream out, err;
        REQUIRE(run_probe_command(args, load, out, err) == 0);
        return out.str();
    }
}

TEST_CASE("term queries: two runs of one window are ranked together only on a common basis")
{
    const auto two = [](double angle, double move_b)
    {
        auto rows = run_rows("A", 0.0, 1.0, 0.010);
        const auto b = run_rows("B", angle, move_b, 0.030);
        rows.insert(rows.end(), b.begin(), b.end());
        return rows;
    };
    const auto moments = [](const std::vector<ProbeRow> &rows) { return term_moments(rows, {}); };
    SUBCASE("exactly 10 degrees apart: common")
    {
        const auto m = moments(two(10.0, 1.0));
        const DirectionCheck c = term_directions_agree(m[0], m[1]);
        CHECK(c.comparable);
        CHECK(c.angle_deg.value() == doctest::Approx(10.0));
        const std::string text = table_text(two(10.0, 1.0), {"table", "x"});
        CHECK(text.find("change of contribution") != std::string::npos);
        CHECK(text.find("a 0.01") != std::string::npos); // a: 30 -> 10 mm halves, contribution change (0.030 - 0.010) / 2
        CHECK(text.find("FLAG") == std::string::npos);
    }
    SUBCASE("above 10 degrees: flagged, no common ranking")
    {
        const auto m = moments(two(10.01, 1.0));
        CHECK_FALSE(term_directions_agree(m[0], m[1]).comparable);
        const std::string text = table_text(two(30.0, 1.0), {"table", "x"});
        CHECK(text.find("FLAG window 5 result shift side, A -> B: directions differ by more than 10 degrees (30 deg)") != std::string::npos);
        CHECK(text.find("change of contribution") == std::string::npos);
    }
    SUBCASE("a fallback direction: flagged even when parallel")
    {
        const auto m = moments(two(0.0, 0.005));
        const DirectionCheck c = term_directions_agree(m[0], m[1]);
        CHECK_FALSE(c.comparable);
        CHECK(c.why.find("fallback") != std::string::npos);
    }
    SUBCASE("a direction not recorded: flagged")
    {
        auto rows = table_rows(5, "result", "shift", "side", {{"a", true, 1.0, 0.01}});
        auto b = rows;
        for (ProbeRow &r : b)
            r.run = "B";
        rows.insert(rows.end(), b.begin(), b.end());
        const auto m = moments(rows);
        REQUIRE(m.size() == 2);
        CHECK(term_directions_agree(m[0], m[1]).why == "direction not recorded");
    }
}

TEST_CASE("term queries: a near tie keeps the rows' order, mixed producers stay apart, a missing quantity is named")
{
    SUBCASE("near tie")
    {
        const auto rows = table_rows(1, "result", "shift", "up", {{"first", true, 1.0, 0.0100000001}, {"second", true, 1.0, 0.0100000002}});
        const auto who = term_who(term_moments(rows, {}), TermQuantity::Stiffness); // equal stiffness: the rows' order
        CHECK(who[0].source == "first");
        const auto by_contribution = term_who(term_moments(rows, {}), TermQuantity::Contribution);
        CHECK(by_contribution[0].source == "second"); // larger by 1e-10 m: still ordered, not merged
    }
    // the odometry table and the fit's share rows in one call
    auto rows = table_rows(1, "result", "shift", "along", {{"ndt_indoor", true, 1.0, 0.01}});
    ProbeRow share;
    share.producer = "revisit";
    share.run = "fit";
    share.stage = "fit";
    share.t0 = 0.5;
    share.t1 = 2.0;
    share.probe = "share";
    share.source = "pairs";
    share.unknown = "along";
    share.quantity = "share";
    share.value = 0.02;
    share.unit = "m";
    rows.push_back(share);
    SUBCASE("mixed producers")
    {
        const auto who = term_who(term_moments(rows, {}), TermQuantity::Contribution);
        REQUIRE(who.size() == 2);
        CHECK(who[0].producer != who[1].producer);
        TermFilter only;
        only.producer = "revisit";
        CHECK(term_moments(rows, only).size() == 1);
        CHECK(table_text(rows, {"who", "x", "--producer", "odometry"}).find("pairs") == std::string::npos);
    }
    SUBCASE("stiffness asked of the fit's rows")
    {
        CHECK(table_text(rows, {"who", "x", "--producer", "revisit"}).find("stiffness: NOT MEASURED") != std::string::npos);
        CHECK(table_text(rows, {"who", "x"}).find("stiffness: NOT MEASURED") == std::string::npos);
        CHECK(table_text(rows, {"dominates", "x", "--source", "nothing"}).find("source 'nothing': no rows (NOT MEASURED)") != std::string::npos);
    }
}

TEST_CASE("dMapper --probe: two tables given by path are named by their folders, as the sink names its runs")
{
    WindowTermRecord r;
    r.window = 3;
    r.time_s = 2.0;
    r.duration_s = 0.5;
    r.result_move = Eigen::Vector3d(0.3, 0.4, 0.0);
    for (WindowTermTable *t : {&r.guess, &r.result})
    {
        t->directions = {Eigen::Vector3d(0.6, 0.8, 0.0), Eigen::Vector3d(-0.8, 0.6, 0.0), Eigen::Vector3d::UnitZ()};
        WindowTermRow a;
        a.name = "ndt_indoor";
        for (int m = 0; m < kTermMotions; m++)
            for (int d = 0; d < kTermDirections; d++)
            {
                a.weight[m][d] = 10.0;
                a.pull[m][d] = 0.01;
            }
        t->rows = {a};
    }
    const auto base = std::filesystem::temp_directory_path() / "dmapper_probe_names_test";
    std::filesystem::remove_all(base);
    for (const char *run : {"base", "variant"})
    {
        FolderWindowTermSink sink(base / run / "out", "");
        sink.write(r);
        REQUIRE(sink.ok());
        FolderWindowTermSink replay(base / run / "out", "set_");
        replay.write(r);
        REQUIRE(replay.ok());
    }
    const ProbeInputLoader load = [](const std::string &input) { return load_probe_input(input); };
    std::ostringstream out, err;
    const std::string a = (base / "base" / "out" / "window_terms.csv").string();
    const std::string b = (base / "variant" / "out" / "window_terms.csv").string();
    // two result folders of one name: refused, naming both
    CHECK(run_probe_command({"table", a, b, "--csv"}, load, out, err) == 1);
    CHECK(err.str().find("both hold run 'out'") != std::string::npos);
    // a run's own table and its replay's in one folder: two runs, compared
    out.str("");
    const std::string replay = (base / "base" / "out" / "set_window_terms.csv").string();
    REQUIRE(run_probe_command({"table", a, replay, "--csv"}, load, out, err) == 0);
    CHECK(out.str().find("out/set") != std::string::npos);
    std::filesystem::remove_all(base);
}

TEST_CASE("term queries: the sink writes the row form beside its tables, from the same values")
{
    WindowTermRecord r;
    r.window = 12;
    r.time_s = 4.123456789012;
    r.duration_s = 0.75;
    r.result_move = Eigen::Vector3d(0.3, 0.4, 0.0);
    for (WindowTermTable *t : {&r.guess, &r.result})
    {
        t->directions = {Eigen::Vector3d(0.6, 0.8, 0.0), Eigen::Vector3d(-0.8, 0.6, 0.0), Eigen::Vector3d::UnitZ()};
        WindowTermRow a;
        a.name = "ndt_indoor";
        a.cost = 1.0 / 3.0;
        a.residuals = 42;
        for (int m = 0; m < kTermMotions; m++)
            for (int d = 0; d < kTermDirections; d++)
            {
                a.weight[m][d] = 1234.56789012345 * (m + 1) + d;
                a.pull[m][d] = d == 1 ? std::numeric_limits<double>::quiet_NaN() : 0.000123456789012345 * (m - 1.5);
            }
        WindowTermRow total = a;
        total.name = "total";
        total.in_total = false;
        t->rows = {a, total};
    }
    const auto dir = std::filesystem::temp_directory_path() / "dmapper_term_sink_test";
    std::filesystem::remove_all(dir);
    {
        FolderWindowTermSink sink(dir, "replay_");
        sink.write(r);
        REQUIRE(sink.ok());
        CHECK(sink.run().run == "dmapper_term_sink_test/replay");
        CHECK(sink.run().settings_hash == kNotRecorded);
        std::vector<ProbeRow> native = window_term_table_rows(r.guess, sink.run(), 12, "guess", r.time_s);
        const auto res = window_term_table_rows(r.result, sink.run(), 12, "result", r.time_s);
        native.insert(native.end(), res.begin(), res.end());
        const auto direction = window_direction_rows(sink.run(), 12, r.time_s, r.duration_s, 0.6, 0.8, 0.5);
        native.insert(native.end(), direction.begin(), direction.end());
        CHECK(read_probe_rows_csv(sink.rows_file()) == native); // exact
        CHECK(load_probe_input(sink.rows_file()) == native);
        CHECK(load_probe_input(dir) == native); // a capture's folder: its one replay's rows
        // the 9-digit table read into rows: the same rows within its digits; the features give the same direction
        ProbeRunInfo run = sink.run();
        const auto from_csv = read_window_terms_csv(sink.terms_file(), run);
        REQUIRE(from_csv.size() + 3 == native.size());
        for (size_t i = 0; i < from_csv.size(); i++)
        {
            CHECK(from_csv[i].quantity == native[i].quantity);
            CHECK(from_csv[i].value == doctest::Approx(native[i].value).epsilon(1e-8));
        }
        const auto directions = read_window_directions_csv(sink.features_file(), run);
        REQUIRE(directions.size() == 3);
        CHECK(*directions[0].t1 == doctest::Approx(r.time_s + 0.75)); // the window's span
        CHECK(directions[2].value == 0.0); // 0.5 m moved: not a fallback
    }
    std::filesystem::remove_all(dir);
}

// per-term-probes 8.8: the Python who / fights / dominates were removed; their planted solves' share rows are fixtures
// here (tests/data/term_probes/share_*.csv, written by the Python share probe from tests/test_term_probes.py's planted
// solves), with the answers the Python queries gave on them
TEST_CASE("term queries: the planted share fixtures give the answers of the removed Python queries")
{
    const std::filesystem::path data = std::filesystem::path(LO_REPO_DIR) / "tests" / "data" / "term_probes";
    SUBCASE("who: A moves 0.6 summed over two updates, B -0.2 against it, the net 0.4")
    {
        TermFilter f;
        f.unknown = "along";
        const auto who = term_who(term_moments(read_probe_rows_csv(data / "share_who.csv"), f), TermQuantity::Contribution);
        REQUIRE(who.size() == 2);
        CHECK(who[0].source == "A");
        CHECK(who[0].contribution == doctest::Approx(0.6));
        CHECK(who[0].role == "pushes");
        CHECK(who[1].source == "B");
        CHECK(who[1].contribution == doctest::Approx(-0.2));
        CHECK(who[1].role == "against");
        CHECK(who[0].net == doctest::Approx(0.4));
    }
    SUBCASE("fights: the planted stretch [2, 4) first with 99, then [0, 2) with 1")
    {
        const auto moments = term_moments(read_probe_rows_csv(data / "share_fights.csv"), {});
        const auto f = term_fights(moments);
        REQUIRE(f.size() == 2);
        CHECK(f[0].moment->t0 == 2.0);
        CHECK(f[0].pushes == "A");
        CHECK(f[0].holds == "B");
        CHECK(f[0].fight == doctest::Approx(99.0).epsilon(1e-6));
        CHECK(f[1].moment->t0 == 0.0);
        CHECK(f[1].fight == doctest::Approx(1.0));
    }
    SUBCASE("dominates: A only in [0, 2), with a part of 0.9 / 0.95")
    {
        const auto moments = term_moments(read_probe_rows_csv(data / "share_dominates.csv"), {});
        const auto d = term_dominates(moments, "A", TermQuantity::Contribution, 0.5);
        REQUIRE(d.size() == 1);
        CHECK(d[0].moment->t0 == 0.0);
        CHECK(d[0].moment->unknown == "along");
        CHECK(d[0].part == doctest::Approx(0.9 / 0.95));
    }
}

// per-term-probes 8.8: `--probe summary` replaces tools/window_terms.py's range summary; its numbers on the fixture
// window_terms_50_51.csv (result, stretch along) as the Python tool printed them
TEST_CASE("dMapper --probe summary gives the former window_terms.py summary")
{
    const std::filesystem::path f = std::filesystem::path(LO_REPO_DIR) / "tests" / "data" / "term_probes" / "window_terms_50_51.csv";
    const ProbeInputLoader load = [](const std::string &input) { return load_probe_input(input); };
    std::ostringstream out, err;
    REQUIRE(run_probe_command({"summary", f.string(), "--state", "result", "--motion", "stretch", "--unknown", "along", "--csv"}, load, out, err) == 0);
    std::istringstream in(out.str());
    std::vector<std::vector<std::string>> rows;
    std::string line;
    while (std::getline(in, line))
        if (line.rfind("# ", 0) != 0 && line.rfind("state,", 0) != 0)
        {
            std::vector<std::string> cells;
            std::stringstream ss(line);
            for (std::string c; std::getline(ss, c, ',');)
                cells.push_back(c);
            rows.push_back(cells);
        }
    // source, holds most, median hold, median pull, |largest pull| (the Python's 4-digit print)
    const std::vector<std::tuple<std::string, int, double, double, double>> python = {
        {"ndt_indoor", 2, 2.57e-04, 0.0015, 0.0041}, {"ndt_outdoor", 0, 4.16e-04, -0.0028, 0.0077},
        {"velocity_prior", 0, 1.48e-03, -0.0063, 0.0221}, {"edge_position", 0, 1.89e-03, -0.0062, 0.0182}};
    REQUIRE(rows.size() >= python.size() + 1);
    for (size_t i = 0; i < python.size(); i++)
    {
        const auto &[source, strongest, hold, pull, largest] = python[i];
        CAPTURE(source);
        CHECK(rows[i][3] == source);
        CHECK(std::stoi(rows[i][5]) == strongest);
        CHECK(std::stod(rows[i][6]) == doctest::Approx(hold).epsilon(0.005));
        CHECK(std::abs(std::stod(rows[i][7]) - pull) <= 0.00005);
        CHECK(std::abs(std::abs(std::stod(rows[i][8])) - largest) <= 0.00005);
    }
    CHECK(rows[4][3] == "accelerometer"); // hold 1.82e+02, no pull
    CHECK(std::stod(rows[4][6]) == doctest::Approx(182.0).epsilon(0.005));
}
