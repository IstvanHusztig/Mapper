// per-term-probes 10.2: the result loader of the result view, on made-up results (no recording, no cache).

#include <doctest/doctest.h>

#include "gui_view_model.h"
#include "laz_export.h"
#include "run_view.h"
#include "saved_result.h"
#include "saved_result_folder.h"
#include "window_record_file.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    class NullLogger : public Logger
    {
    public:
        void write(LogLevel, std::string_view) override {}
    };

    // two windows in two chunks, nodes every 0.1 s: chunk 0 from 1.0 s, chunk 1 from 1.4 s, turned by 90 degrees about z
    // and moved to (10, 0, 0)
    const double kChunkStart[2] = {1.0, 1.4};

    Eigen::Affine3d second_chunk_pose()
    {
        Eigen::Affine3d p = Eigen::Affine3d::Identity();
        p.linear() = Eigen::AngleAxisd(M_PI / 2, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        p.translation() = Eigen::Vector3d(10, 0, 0);
        return p;
    }

    void write_chunk_trajectory(const fs::path &folder, int n)
    {
        std::ofstream out(folder / ("trajectory_lio_" + std::to_string(n) + ".csv"));
        out << "timestamp_nanoseconds pose00 pose01 pose02 pose03 pose10 pose11 pose12 pose13 pose20 pose21 pose22 pose23 "
               "timestampUnix_nanoseconds om_rad fi_rad ka_rad\n";
        for (int k = 0; k < 4; k++)
            out << std::llround((kChunkStart[n] + 0.1 * k) * 1e9) << " 1 0 0 " << k << " 0 1 0 0 0 0 1 0 0 0 0 0\n";
    }

    void write_mrp(const fs::path &folder)
    {
        const Eigen::Affine3d poses[2] = {Eigen::Affine3d::Identity(), second_chunk_pose()};
        std::ofstream out(folder / "session_poses.mrp");
        out << 2 << "\n";
        for (int i = 0; i < 2; i++)
        {
            out << "scan_lio_" << i << ".laz\n" << std::setprecision(17);
            for (int r = 0; r < 4; r++)
                out << poses[i].matrix()(r, 0) << " " << poses[i].matrix()(r, 1) << " " << poses[i].matrix()(r, 2) << " "
                    << poses[i].matrix()(r, 3) << "\n";
        }
    }

    // the chunk's points in the chunk's frame: a 1 m line along x, one point every 5 cm, in time over the chunk's nodes;
    // `time_scale` 1 saves seconds as the result sink does (exportLaz writes nanoseconds)
    void write_chunk_cloud(const fs::path &folder, int n, double time_scale = 1.0)
    {
        std::vector<Eigen::Vector3d> points;
        std::vector<unsigned short> intensity;
        std::vector<double> times;
        for (int k = 0; k < 20; k++)
        {
            points.emplace_back(0.05 * k, 1.0, 0.5);
            intensity.push_back(static_cast<unsigned short>(10 + k));
            times.push_back((kChunkStart[n] + 0.015 * k) * time_scale);
        }
        REQUIRE(exportLaz((folder / ("scan_lio_" + std::to_string(n) + ".laz")).string(), points, intensity, times));
    }

    // a record of the two windows: window 1 judged (bent), window 2 not
    void write_record(const fs::path &folder)
    {
        WindowRecord record;
        record.n_windows = 2;
        for (int w = 0; w < 2; w++)
        {
            WindowRecordRow row;
            row.window = static_cast<std::size_t>(w);
            row.first_time_s = kChunkStart[w];
            row.last_time_s = kChunkStart[w] + 0.3;
            row.nodes = 4;
            row.poses.assign(4, Eigen::Affine3d::Identity());
            row.handoff_done = true;
            row.stop = LmStop::converged;
            row.readings.emplace();
            row.readings->information_ratio = 0.25 + w;
            if (w == 0)
            {
                WindowVerdict v;
                v.bent = Check::trigger;
                v.bent_severely = Check::clear;
                v.fast = Check::clear;
                v.bias_high = Check::not_measured;
                v.evidence.heading_bend_deg = 4.5;
                row.verdict = v;
            }
            record.rows.push_back(row);
        }
        const fs::path rf = folder / "record_2026-12-14_10-00-00";
        std::string why;
        REQUIRE_MESSAGE(write_window_record(rf, record, OdometryConfig(), why), why);
    }

    fs::path made_up_result(const std::string &name, bool with_record = true)
    {
        const fs::path dir = fs::temp_directory_path() / ("dmapper_saved_result_" + name);
        fs::remove_all(dir);
        fs::create_directories(dir);
        for (int n = 0; n < 2; n++)
        {
            write_chunk_trajectory(dir, n);
            write_chunk_cloud(dir, n);
        }
        write_mrp(dir);
        if (with_record)
            write_record(dir);
        return dir;
    }
}

TEST_CASE("saved result: a made-up result loads from its folder alone, placed by its chunk poses, with its record's verdicts")
{
    const fs::path dir = made_up_result("loads");
    NullLogger logger;
    const SavedResult r = read_saved_result(dir, SavedResultOptions{0.01, 1000}, nullptr, logger);

    CHECK(r.name == dir.filename().string());
    REQUIRE(r.trajectory.size() == 8);
    CHECK(r.trajectory.front().time_s == doctest::Approx(1.0));
    // the second chunk's node 3 m along its x lies at (10, 3, 0) in the world
    CHECK((r.trajectory[7].pose.translation() - Eigen::Vector3d(10, 3, 0)).norm() < 1e-9);

    CHECK(r.record_note.empty());
    REQUIRE(r.windows.size() == 2);
    REQUIRE(r.windows[0].verdict);
    CHECK(r.windows[0].verdict->bent == Check::trigger);
    CHECK(r.windows[0].verdict->evidence.heading_bend_deg == 4.5);
    CHECK_FALSE(r.windows[1].verdict);
    REQUIRE(r.windows[1].readings);
    CHECK(r.windows[1].readings->information_ratio == 1.25);

    const std::vector<std::size_t> of = windows_of_nodes(r.trajectory, r.windows);
    CHECK(of == std::vector<std::size_t>{0, 0, 0, 0, 1, 1, 1, 1});

    // every point read and kept (5 cm apart, a 1 cm grid); the cloud's time on the trajectory's clock, in seconds
    CHECK(r.points_read == 40);
    REQUIRE(r.cloud.size() == 40);
    CHECK_FALSE(r.cloud_capped);
    CHECK(r.coverage.empty());
    CHECK(r.cloud.front().time_s == doctest::Approx(1.0).epsilon(1e-9));
    CHECK(r.cloud.front().reflectivity == 10.0f);
    // the second chunk's first point (0, 1, 0.5) in its frame: (9, 0, 0.5) in the world
    CHECK((r.cloud[20].position - Eigen::Vector3f(9, 0, 0.5f)).norm() < 1e-3f);
    fs::remove_all(dir);
}

TEST_CASE("saved result: a missing chunk cloud is named with the time it leaves without points; no record is said")
{
    const fs::path dir = made_up_result("coverage", false);
    fs::remove(dir / "scan_lio_1.laz");
    NullLogger logger;
    const SavedResult r = read_saved_result(dir, SavedResultOptions{0.01, 1000}, nullptr, logger);
    CHECK(r.trajectory.size() == 8);
    CHECK(r.points_read == 20);
    REQUIRE(r.coverage.size() == 1);
    CHECK(r.coverage[0].find("scan_lio_1.laz is missing") != std::string::npos);
    CHECK(r.coverage[0].find("from 0.4 s to 0.7 s") != std::string::npos);
    CHECK(r.windows.empty());
    CHECK_FALSE(r.record_note.empty());
    fs::remove_all(dir);
}

TEST_CASE("saved result: points saved in other time units are refused, naming the file")
{
    const fs::path dir = made_up_result("units");
    write_chunk_cloud(dir, 1, 1e9); // nanoseconds where seconds belong: the file holds 1e18
    NullLogger logger;
    std::string message;
    try
    {
        read_saved_result(dir, SavedResultOptions{}, nullptr, logger);
    }
    catch (const std::runtime_error &e)
    {
        message = e.what();
    }
    CHECK(message.find("scan_lio_1.laz") != std::string::npos);
    CHECK(message.find("time units") != std::string::npos);
    fs::remove_all(dir);
}

TEST_CASE("saved result: a folder without a trajectory is refused; a cancelled read says so")
{
    NullLogger logger;
    const fs::path empty = fs::temp_directory_path() / "dmapper_saved_result_empty";
    fs::remove_all(empty);
    fs::create_directories(empty);
    CHECK_THROWS(read_saved_result(empty, SavedResultOptions{}, nullptr, logger));
    fs::remove_all(empty);

    const fs::path dir = made_up_result("cancel");
    const std::atomic<bool> cancel{true};
    std::string message;
    try
    {
        read_saved_result(dir, SavedResultOptions{}, &cancel, logger);
    }
    catch (const std::runtime_error &e)
    {
        message = e.what();
    }
    CHECK(message.find("cancelled") != std::string::npos);
    fs::remove_all(dir);
}

TEST_CASE("saved result: the overview keeps one point per voxel, the first, up to its cap")
{
    std::vector<SavedPoint> out;
    VoxelThinning thin(0.10, 3);
    const auto at = [](float x, double t)
    {
        SavedPoint p;
        p.position = Eigen::Vector3f(x, 0.0f, 0.0f);
        p.time_s = t;
        return p;
    };
    CHECK(thin.add(at(0.01f, 1.0), out));
    CHECK_FALSE(thin.add(at(0.05f, 2.0), out)); // the same voxel: the first stays
    CHECK(thin.add(at(-0.01f, 3.0), out));       // the voxel below zero
    CHECK(thin.add(at(0.25f, 4.0), out));
    CHECK(thin.capped());
    CHECK_FALSE(thin.add(at(5.0f, 5.0), out));
    REQUIRE(out.size() == 3);
    CHECK(out[0].time_s == 1.0);

    // the overview's own grid on the made-up result: the 5 cm points of a chunk fall into ten 10 cm voxels
    const fs::path dir = made_up_result("thin");
    NullLogger logger;
    const SavedResult r = read_saved_result(dir, SavedResultOptions{0.10, 1000}, nullptr, logger);
    CHECK(r.points_read == 40);
    CHECK(r.cloud.size() == 20);
    // over the cap the whole walk is thinned on a coarser grid: both chunks keep points, the second is not dropped
    const SavedResult capped = read_saved_result(dir, SavedResultOptions{0.01, 25}, nullptr, logger);
    CHECK(capped.cloud.size() <= 25);
    CHECK(capped.cloud.size() > 0);
    CHECK(capped.cloud_capped);
    CHECK(capped.cloud_voxel_m > 0.01);
    const double middle = (r.trajectory.front().time_s + r.trajectory.back().time_s) / 2.0;
    CHECK(std::any_of(capped.cloud.begin(), capped.cloud.end(), [&](const SavedPoint &p) { return p.time_s < middle; }));
    CHECK(std::any_of(capped.cloud.begin(), capped.cloud.end(), [&](const SavedPoint &p) { return p.time_s > middle; }));
    REQUIRE(capped.coverage.size() == 1);
    CHECK(capped.coverage[0].find("instead of 0.01 m") != std::string::npos);
    CHECK(r.cloud_voxel_m == 0.10); // under the cap: the asked grid
    fs::remove_all(dir);
}

TEST_CASE("saved result: the cap thins the whole walk evenly on a coarser grid, never drops its end")
{
    // a line of 100 points 1 cm apart, the first half early, the second late
    std::vector<SavedPoint> points;
    for (int i = 0; i < 100; i++)
    {
        SavedPoint p;
        p.position = Eigen::Vector3f(0.005f + 0.01f * static_cast<float>(i), 0.0f, 0.0f);
        p.time_s = i;
        points.push_back(p);
    }
    std::vector<SavedPoint> same = points;
    CHECK(thin_to_cap(same, 0.01, 100) == 0.01); // fits: unchanged
    CHECK(same.size() == 100);
    const double used = thin_to_cap(points, 0.01, 30);
    CHECK(used > 0.01);
    CHECK(points.size() <= 30);
    CHECK(points.size() >= 15); // each step at most 1.25 coarser: not far below the cap
    CHECK(points.front().time_s == 0.0); // the first point of each voxel, in order
    CHECK(points.back().time_s >= 90.0); // the end of the line is kept
    for (std::size_t i = 1; i < points.size(); i++)
        CHECK(points[i].time_s > points[i - 1].time_s);
    std::vector<SavedPoint> none = points;
    thin_to_cap(none, 0.01, 0);
    CHECK(none.empty());
    // a cancel stops it, as it stops the reading (branch review)
    std::vector<SavedPoint> line(points);
    const std::atomic<bool> cancel{true};
    CHECK_THROWS_WITH(thin_to_cap(line, 0.001, 3, &cancel), "reading the result was cancelled");
}

TEST_CASE("saved result: nodes go to the window whose last node is not before them, within a microsecond")
{
    std::vector<ResultNode> nodes(5);
    const double t[5] = {1.0, 1.3 + 4e-7, 1.4, 1.7, 1.9};
    for (int k = 0; k < 5; k++)
        nodes[k].time_s = t[k];
    std::vector<SavedWindow> windows(2);
    windows[0].first_time_s = 1.0;
    windows[0].last_time_s = 1.3;
    windows[1].first_time_s = 1.3;
    windows[1].last_time_s = 1.7;
    CHECK(windows_of_nodes(nodes, windows) == std::vector<std::size_t>{0, 0, 1, 1, 2});
    CHECK(windows_of_nodes(nodes, {}) == std::vector<std::size_t>{0, 0, 0, 0, 0});
    CHECK(cloud_times_fit(1.0, 1.7, 1.0, 1.7));
    CHECK_FALSE(cloud_times_fit(1e9, 1.7e9, 1.0, 1.7));
}

TEST_CASE("saved result: the GUI opens a result off the main thread; a newer open overtakes an older one")
{
    const fs::path a = made_up_result("gui_a");
    const fs::path b = made_up_result("gui_b", false);
    GuiViewModel model;
    CHECK_FALSE(model.shown_result().result);
    CHECK_FALSE(model.open_result((a / "not_there").string()));
    CHECK_FALSE(model.result_error().empty());

    const std::uint64_t first = model.open_result(a.string());
    const std::uint64_t second = model.open_result(b.string()); // before a is read, or after: b is what is shown
    REQUIRE(first != 0);
    REQUIRE(second > first);
    CHECK_FALSE(model.result_pending(first)); // overtaken: its answer will not come (master review)
    model.wait_for_result();
    const GuiViewModel::ShownResult shown = model.shown_result();
    REQUIRE(shown.result);
    CHECK(shown.result->name == b.filename().string());
    CHECK(shown.number == second);
    CHECK(model.result_loading().empty());
    CHECK(model.result_error().empty());

    // a folder that is no result: refused with the reason, the result shown before stays
    const fs::path empty = fs::temp_directory_path() / "dmapper_saved_result_gui_empty";
    fs::remove_all(empty);
    fs::create_directories(empty);
    const std::uint64_t failing = model.open_result(empty.string());
    REQUIRE(failing != 0);
    model.wait_for_result();
    CHECK(model.result_error().find("session_poses.mrp") != std::string::npos);
    CHECK(model.result_failed() == failing); // the view tells its own open failed by its number
    CHECK_FALSE(model.result_pending(failing)); // nor will it come: the view rebuilds its own preview
    CHECK(model.shown_result().number == shown.number);
    fs::remove_all(empty);
    fs::remove_all(a);
    fs::remove_all(b);
}

TEST_CASE("saved result: the session shows the result: its cloud, its nodes with their windows, the windows' verdicts")
{
    const fs::path dir = made_up_result("session");
    NullLogger logger;
    const SavedResult r = read_saved_result(dir, SavedResultOptions{0.01, 1000}, nullptr, logger);
    Session session;
    session.add_point({Eigen::Vector3f(100, 0, 0), 1.0f, 0.0f, 0.0f}); // what was shown before goes
    show_saved_result(session, r);
    CHECK(session.name == dir.filename().string());
    CHECK(session.points() == 40);
    REQUIRE(session.nodes().size() == 8);
    CHECK(session.nodes().front().time_s == 0.0f);
    CHECK(session.nodes()[3].window == 0);
    CHECK(session.nodes()[4].window == 1);
    CHECK(session.nodes()[7].time_s == doctest::Approx(0.7f));
    REQUIRE(session.windows.size() == 2);
    CHECK(window_state(session.window(0)) == WindowState::Warning); // bent
    CHECK(window_state(session.window(1)) == WindowState::NotJudged);
    CHECK(session.window(0).lidar != LidarHold::NotMeasured);
    fs::remove_all(dir);
}
