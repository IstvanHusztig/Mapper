// per-term-probes 9.5: the report of one run as text and CSV (design D26), on a made-up result.

#include <doctest/doctest.h>

#include "report_command.h"

#include <sstream>
#include <stdexcept>

namespace
{
    // 12 windows, a weak run at windows 4-6, window 9 flagged; no per-term rows, no trajectory, no log
    RunResult made_up()
    {
        RunResult r;
        r.run = "made_up";
        r.settings_version = "0.1.0";
        for (int k = 1; k <= 12; k++)
        {
            ResultWindow w;
            w.window = k;
            w.time_s = 0.4 * (k - 1);
            w.duration_s = 0.4;
            auto &c = w.columns;
            c["information_ratio"] = (k >= 4 && k <= 6) ? "0.01" : "0.5";
            c["weak_axis_x"] = "1";
            c["weak_axis_y"] = "0";
            c["weak_axis_z"] = "0";
            c["at_rest"] = "0";
            c["result_move_x"] = "0.4";
            c["result_move_y"] = "0";
            c["result_move_z"] = "0";
            for (const char *f : {"verdict_bent", "verdict_bent_severely", "verdict_fast"})
                c[f] = "CLEAR";
            c["verdict_bias_high"] = k == 9 ? "TRIGGER" : "CLEAR";
            c["stop"] = "iteration limit";
            c["velocity_chi2"] = std::to_string(k);
            r.windows.push_back(w);
        }
        r.not_recorded = {"per-term rows (window_terms.csv)"};
        return r;
    }

    int run(const std::vector<std::string> &args, std::string &out, std::string &err, bool fail = false)
    {
        std::ostringstream o, e;
        const int code = run_report_command(
            args,
            [&](const auto &, const auto &, const auto &) -> RunResult
            {
                if (fail)
                    throw std::runtime_error("x/window_features.csv: no windows");
                return made_up();
            },
            o, e);
        out = o.str();
        err = e.str();
        return code;
    }
}

TEST_CASE("report command: a loop closure that was switched off is not reported as not read")
{
    for (const bool on : {false, true})
    {
        RunResult r = made_up();
        r.settings.use_loop_closure = on;
        std::ostringstream out;
        print_run_report(make_run_report(r, 5), out);
        CHECK((out.str().find("loop closure: switched off in the settings") != std::string::npos) == !on);
        CHECK((out.str().find("loop closure: not read (no log named)") != std::string::npos) == on);
    }
}

TEST_CASE("report command: the six parts and the scope line are in the text")
{
    std::string out, err;
    REQUIRE(run({"report", "res", "--params", "p.toml"}, out, err) == 0);
    for (const char *part : {"1. THE RUN", "2. WHERE", "3. WHAT WAS MEASURED", "4. WHAT HELD AND WHAT PUSHED", "5. WHAT THE LATER STAGES DID",
                             "6. WHAT THE REPORT COULD NOT MEASURE"})
        CHECK(out.find(part) != std::string::npos);
    CHECK(out.find("scope: the report says where the run was weak") != std::string::npos);
    CHECK(out.find("1. P4-6  weak run") != std::string::npos);
    CHECK(out.find("2. P9-9  flagged windows") != std::string::npos);
    CHECK(out.find("weak runs from the feature table's readings (the loop closure's own may differ)") != std::string::npos);
    CHECK(out.find("group") == std::string::npos);
    CHECK(out.find("(no window flagged bent)") != std::string::npos);
    CHECK(out.find("not recorded: the run was made without the per-term table") != std::string::npos);
    CHECK(out.find("not read (no log named)") != std::string::npos);
    CHECK(out.find("not measured: the loop edges applied") != std::string::npos);
    CHECK(out.find("w12 12.00 (after P9-9)") != std::string::npos); // the largest chi-square, 3 windows after a place

    SUBCASE("--top cuts what is shown, never the places or their ids")
    {
        REQUIRE(run({"report", "res", "--params", "p.toml", "--top", "1"}, out, err) == 0);
        CHECK(out.find("1. P4-6") != std::string::npos);
        CHECK(out.find("  2. P9-9") == std::string::npos);
        // a place not shown keeps its flagged windows in sight, and its observations name its rank
        CHECK(out.find("not shown, with flagged windows: 2. P9-9") != std::string::npos);
        CHECK(out.find("(after P9-9, not shown: rank 2)") != std::string::npos);
        CHECK(out.find("places to check (2;") != std::string::npos);
    }
}

TEST_CASE("report command: the CSV holds every part's values")
{
    std::string out, err;
    REQUIRE(run({"report", "res", "--params", "p.toml", "--csv"}, out, err) == 0);
    CHECK(out.rfind("part,place,window,item,value,unit\n", 0) == 0);
    CHECK(out.find("2,P4-6,,first_window,4,") != std::string::npos);
    CHECK(out.find("2,P9-9,,rank,2,") != std::string::npos);
    CHECK(out.find("2,P9-9,12,velocity_chi2_after,12,") != std::string::npos);
    CHECK(out.find("6,,,not_measured,") != std::string::npos);
}

TEST_CASE("report command: a wrong command line opens nothing (exit 2); an unreadable result exits 1")
{
    std::string out, err;
    CHECK(run({"report", "res"}, out, err) == 0); // the folder's own parameters file and log (11.4)
    CHECK(run({"report", "--params", "p.toml"}, out, err) == 2);
    CHECK(run({"report", "res", "--params", "p.toml", "--wat"}, out, err) == 2);
    CHECK(run({"report", "res", "--params", "p.toml", "--top", "0"}, out, err) == 2);
    CHECK(run({"report", "res", "other", "--params", "p.toml"}, out, err) == 2);
    CHECK(run({"report", "res", "--params", "p.toml"}, out, err, true) == 1);
    CHECK(err.find("no windows") != std::string::npos);
}
