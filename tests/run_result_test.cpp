// per-term-probes 9.1: the result reader of the report of one run, on made-up results.

#include <doctest/doctest.h>

#include "dmapper_version.h"
#include "run_result.h"
#include "run_result_folder.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>

namespace fs = std::filesystem;

namespace
{
    ResultWindow window_of(int n, double time, double duration)
    {
        ResultWindow w;
        w.window = n;
        w.time_s = time;
        w.duration_s = duration;
        return w;
    }

    std::vector<ResultNode> nodes_at(const std::vector<double> &times)
    {
        std::vector<ResultNode> out;
        for (double t : times)
        {
            ResultNode n;
            n.time_s = t;
            out.push_back(n);
        }
        return out;
    }

    void write_chunk(const fs::path &folder, int n, const std::vector<std::pair<double, Eigen::Vector3d>> &nodes)
    {
        std::ofstream out(folder / ("trajectory_lio_" + std::to_string(n) + ".csv"));
        out << "timestamp_nanoseconds pose00 pose01 pose02 pose03 pose10 pose11 pose12 pose13 pose20 pose21 pose22 pose23 "
               "timestampUnix_nanoseconds om_rad fi_rad ka_rad\n";
        for (const auto &[t, p] : nodes)
            out << std::setprecision(20) << t * 1e9 << std::setprecision(10) << " 1 0 0 " << p.x() << " 0 1 0 " << p.y() << " 0 0 1 " << p.z()
                << " 0 0 0 0\n";
    }

    void write_mrp(const fs::path &folder, const std::vector<Eigen::Affine3d> &poses)
    {
        std::ofstream out(folder / "session_poses.mrp");
        out << poses.size() << "\n";
        for (size_t i = 0; i < poses.size(); i++)
        {
            out << "scan_lio_" << i << ".laz\n" << std::setprecision(17);
            for (int r = 0; r < 4; r++)
                out << poses[i].matrix()(r, 0) << " " << poses[i].matrix()(r, 1) << " " << poses[i].matrix()(r, 2) << " "
                    << poses[i].matrix()(r, 3) << "\n";
        }
    }

    // a result of two windows in two chunks: window 1 nodes 0.0..0.3 s, window 2 nodes 0.4..0.7 s, the second chunk
    // turned by 90 degrees about z and moved to (10, 0, 0)
    fs::path made_up_result(const std::string &name)
    {
        const fs::path dir = fs::temp_directory_path() / name;
        fs::remove_all(dir);
        fs::create_directories(dir);
        {
            std::ofstream f(dir / "window_features.csv");
            f << "window,time_s,duration_s,information_ratio,stop\n1,0,0.3,0.5,converged\n2,0.4,0.3,NOT MEASURED,time limit\n";
        }
        write_chunk(dir, 0, {{1.0, {0, 0, 0}}, {1.1, {1, 0, 0}}, {1.2, {2, 0, 0}}, {1.3, {3, 0, 0}}});
        write_chunk(dir, 1, {{1.4, {0, 0, 0}}, {1.5, {1, 0, 0}}, {1.6, {2, 0, 0}}, {1.7, {3, 0, 0}}});
        Eigen::Affine3d second = Eigen::Affine3d::Identity();
        second.linear() = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        second.translation() = Eigen::Vector3d(10, 0, 0);
        write_mrp(dir, {Eigen::Affine3d::Identity(), second});
        {
            std::ofstream p(dir / "params.toml");
            p << "[version_info]\nsoftware_version = \"" << dmapper_version() << "\"\nconfig_version = \"1.0\"\n";
        }
        return dir;
    }
}

TEST_CASE("run result: half a unit of the 9th significant digit")
{
    CHECK(printed_half_step(1234.56789) == doctest::Approx(5e-6));
    CHECK(printed_half_step(12.3456789) == doctest::Approx(5e-8));
    CHECK(printed_half_step(1.0) == doctest::Approx(5e-9)); // written "1": 1.00000000
    CHECK(printed_half_step(-0.002) == doctest::Approx(5e-12));
    CHECK(printed_half_step(0.0) == 0.0);
}

TEST_CASE("run result: each window is matched to exactly one node within its printed precision")
{
    // the first window at the trajectory's first node; nodes placed around the second window's times
    const auto match = [](double second_time, double second_duration, const std::vector<double> &extra)
    {
        std::vector<double> t = {0.0, 0.1};
        t.insert(t.end(), extra.begin(), extra.end());
        std::sort(t.begin(), t.end());
        return match_windows_to_nodes({window_of(1, 0.0, 0.1), window_of(2, second_time, second_duration)}, nodes_at(t));
    };
    SUBCASE("an offset near zero")
    {
        const auto m = match(0.2, 0.3, {0.2 + 1e-13, 0.5});
        CHECK(m[0].first == 0);
        CHECK(m[0].last == 1);
        CHECK(m[1].first == 2);
        CHECK(m[1].last == 3);
    }
    SUBCASE("at the edge of the printed precision (5e-6 s at 1234.56789 s)")
    {
        CHECK(match(1234.56789, 0.3, {1234.56789 + 4.9e-6, 1234.86789})[1].first == 2);
        CHECK_THROWS_WITH(match(1234.56789, 0.3, {1234.56789 + 5.2e-6, 1234.86789}), doctest::Contains("fits 0 nodes"));
    }
    SUBCASE("another decimal exponent: 6e-8 s is outside at 12.3456789 s, inside at 1234.56789 s")
    {
        CHECK_THROWS_WITH(match(12.3456789, 0.3, {12.3456789 + 6e-8, 12.6456789}), doctest::Contains("window 2"));
        CHECK(match(1234.56789, 0.3, {1234.56789 + 6e-8, 1234.86789})[1].first == 2);
    }
    SUBCASE("a time that fits two nodes is refused")
    {
        CHECK_THROWS_WITH(match(1234.56789, 0.3, {1234.56789, 1234.56789 + 3e-6, 1234.86789}), doctest::Contains("fits 2 nodes"));
    }
}

TEST_CASE("run result: a folder is read, the rotated second chunk placed by its pose")
{
    const fs::path dir = made_up_result("dmapper_run_result_test");
    const RunResult r = read_run_result(dir, dir / "params.toml");
    REQUIRE(r.windows.size() == 2);
    CHECK(r.windows[1].text("stop") == "time limit");
    CHECK_FALSE(r.windows[1].value("information_ratio").has_value()); // NOT MEASURED
    CHECK(*r.windows[0].value("information_ratio") == doctest::Approx(0.5));
    CHECK(r.settings_read);
    CHECK(r.settings_version == dmapper_version());
    REQUIRE(r.trajectory.size() == 8);
    // the second chunk's node 1 m along its x lies 1 m along the world's y from (10, 0, 0)
    CHECK(r.trajectory[5].pose.translation().isApprox(Eigen::Vector3d(10, 1, 0), 1e-9));
    CHECK(r.trajectory[5].chunk == 1);
    CHECK(r.trajectory[5].time_s == doctest::Approx(1.5));
    const auto m = match_windows_to_nodes(r.windows, r.trajectory);
    CHECK(m[1].first == 4);
    CHECK(m[1].last == 7);
    // no per-term rows and no log: read, and named
    CHECK_FALSE(r.terms_recorded);
    REQUIRE(r.not_recorded.size() == 3);
    CHECK(r.not_recorded[0].find("per-term rows") != std::string::npos);
    CHECK(r.not_recorded[1].find("solver's own readings") != std::string::npos);
    CHECK_FALSE(r.solver_readings.has_value());
    CHECK(r.not_recorded[2].find("log") != std::string::npos);
    fs::remove_all(dir);
}

TEST_CASE("run result: the newest of a run's files is the one of the last date, whatever the version")
{
    const fs::path dir = fs::temp_directory_path() / "dmapper_newest_run_file_test";
    fs::remove_all(dir);
    fs::create_directories(dir);
    for (const char *name : {"dMapper_params_27.1a_2027-01-08_10-00.toml", "dMapper_params_27.1_2027-03-01_09-00.toml",
                             "dMapper_params_0.1.0_2026-12-28_12-00.toml", "dMapper_results_27.1a_2027-04-01_09-00.json"})
        std::ofstream(dir / name) << "\n";
    const auto newest = newest_run_file(dir, "dMapper_params_", ".toml");
    REQUIRE(newest);
    CHECK(newest->filename() == "dMapper_params_27.1_2027-03-01_09-00.toml");
    CHECK_FALSE(newest_run_file(dir, "dMapper_log_", ".txt"));
    fs::remove_all(dir);
}

TEST_CASE("run result: rows of more than one invocation and a missing feature table are refused")
{
    const fs::path dir = made_up_result("dmapper_run_result_mixed_test");
    {
        std::ofstream f(dir / "window_features.csv", std::ios::app);
        f << "1,0,0.3,0.5,converged\n"; // a second invocation appended
    }
    CHECK_THROWS_WITH(read_run_result(dir, dir / "params.toml"), doctest::Contains("more than one invocation"));
    fs::remove(dir / "window_features.csv");
    CHECK_THROWS_WITH(read_run_result(dir, dir / "params.toml"), doctest::Contains("no window_features.csv"));
    // a replay's prefixed table beside it is not taken for the run's own
    {
        std::ofstream f(dir / "replay_window_features.csv");
        f << "window,time_s,duration_s\n1,0,0.3\n";
    }
    CHECK_THROWS_WITH(read_run_result(dir, dir / "params.toml"), doctest::Contains("no window_features.csv"));
    fs::remove_all(dir);
}
