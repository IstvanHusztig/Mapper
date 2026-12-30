// per-term-probes 10.2: the result loader of the result view, on made-up results (no recording, no cache).

#include <atomic>
#include <limits>
#include <doctest/doctest.h>

#include "overview_thinning.h"
#include "opened_results.h"
#include "gui_view_model.h"
#include "place_marks.h"
#include "place_notes_file.h"
#include "laz_export.h"
#include "place_export.h"
#include "place_exporter.h"
#include "run_view.h"
#include "saved_result.h"
#include "saved_result_folder.h"
#include "session_places.h"
#include "still_recording.h"
#include "truth_statistics.h"
#include "window_record_file.h"

#include <algorithm>
#include <chrono>
#include <tuple>
#include <array>
#include <cmath>
#include <cstdio>
#include <share.h>
#include <filesystem>
#include <fstream>
#include <future>
#include <iomanip>
#include <iterator>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    class NullLogger : public Logger
    {
    public:
        void write(LogLevel, std::string_view) override {}
    };

    // the messages, to look for one
    class KeptLog : public Logger
    {
    public:
        void write(LogLevel, std::string_view message) override
        {
            std::lock_guard<std::mutex> lock(mutex_);
            messages_.emplace_back(message);
        }
        std::size_t count(const std::string &text) const
        {
            std::lock_guard<std::mutex> lock(mutex_);
            return std::count_if(messages_.begin(), messages_.end(), [&](const std::string &m) { return m.find(text) != std::string::npos; });
        }

    private:
        mutable std::mutex mutex_;
        std::vector<std::string> messages_;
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

TEST_CASE("saved result: the loader thins by shape, a wall coarse and a rail in front of it fine")
{
    const fs::path dir = made_up_result("shape");
    // chunk 0 holds a 2 x 2 m wall (y = 2, 1 cm of noise) and a rail 0.3 m in front of it, over the chunk's nodes' time
    std::vector<Eigen::Vector3d> points;
    truth_stats::Rng rng(5);
    for (double x = 0.0; x <= 2.0; x += 0.01)
        for (double z = 0.0; z <= 2.0; z += 0.01)
            points.emplace_back(x, 2.0 + 0.01 * rng.normal(), z);

    for (double x = 0.0; x <= 2.0; x += 0.005)
        points.emplace_back(x, 1.7 + 0.005 * rng.normal(), 1.0 + 0.005 * rng.normal());
    std::vector<unsigned short> intensity(points.size(), 10);
    std::vector<double> times(points.size());
    for (std::size_t i = 0; i < points.size(); i++)
        times[i] = kChunkStart[0] + 0.3 * static_cast<double>(i) / static_cast<double>(points.size());
    REQUIRE(exportLaz((dir / "scan_lio_0.laz").string(), points, intensity, times));

    NullLogger logger;
    const SavedResult by_shape = read_saved_result(dir, SavedResultOptions{0.025, 0.10, 10000000}, nullptr, logger);
    const SavedResult fine = read_saved_result(dir, SavedResultOptions{0.025, 0.025, 10000000}, nullptr, logger);
    const auto count = [](const SavedResult &r, bool rail)
    {
        return std::count_if(r.cloud.begin(), r.cloud.end(), [&](const SavedPoint &p)
                             { return std::abs(p.position.y() - (rail ? 1.7f : 2.0f)) < 0.1f && p.position.z() > -0.5f; });
    };
    CHECK(by_shape.cells_by_kind[0] > 100);                      // the wall's inside is flat
    CHECK(count(by_shape, false) < count(fine, false) / 3);       // and thinned on the coarsest grid
    CHECK(count(by_shape, true) == count(fine, true));            // the rail keeps the finest grid
    CHECK(by_shape.cloud_grids_m == std::array<double, 3>{0.10, std::sqrt(0.025 * 0.10), 0.025});
    CHECK(by_shape.overview_shape.find("detail for") != std::string::npos);
    CHECK(fine.overview_shape.find("not judged") != std::string::npos);
    fs::remove_all(dir);
}

TEST_CASE("saved result: a made-up result loads from its folder alone, placed by its chunk poses, with its record's verdicts")
{
    const fs::path dir = made_up_result("loads");
    NullLogger logger;
    const SavedResult r = read_saved_result(dir, SavedResultOptions{0.01, 0.01, 1000}, nullptr, logger);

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
    const SavedResult r = read_saved_result(dir, SavedResultOptions{0.01, 0.01, 1000}, nullptr, logger);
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
    const SavedResult r = read_saved_result(dir, SavedResultOptions{0.10, 0.10, 1000}, nullptr, logger);
    CHECK(r.points_read == 40);
    CHECK(r.cloud.size() == 20);
    // over the cap the whole walk is thinned on a coarser grid: both chunks keep points, the second is not dropped
    const SavedResult capped = read_saved_result(dir, SavedResultOptions{0.01, 0.01, 25}, nullptr, logger);
    CHECK(capped.cloud.size() <= 25);
    CHECK(capped.cloud.size() > 0);
    CHECK(capped.cloud_capped);
    CHECK(capped.cloud_grids_m[0] > 0.01);
    const double middle = (r.trajectory.front().time_s + r.trajectory.back().time_s) / 2.0;
    CHECK(std::any_of(capped.cloud.begin(), capped.cloud.end(), [&](const SavedPoint &p) { return p.time_s < middle; }));
    CHECK(std::any_of(capped.cloud.begin(), capped.cloud.end(), [&](const SavedPoint &p) { return p.time_s > middle; }));
    REQUIRE(capped.coverage.size() == 1);
    CHECK(capped.coverage[0].find("coarser than asked") != std::string::npos);
    CHECK(r.cloud_grids_m == std::array<double, 3>{0.10, 0.10, 0.10}); // under the cap: the asked grids
    CHECK_FALSE(r.cloud_capped);
    fs::remove_all(dir);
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
    CHECK_FALSE(model.result().shown_result().result);
    CHECK_FALSE(model.result().open_result((a / "not_there").string()));
    CHECK_FALSE(model.result().result_error().empty());

    const std::uint64_t first = model.result().open_result(a.string());
    const std::uint64_t second = model.result().open_result(b.string()); // before a is read, or after: b is what is shown
    REQUIRE(first != 0);
    REQUIRE(second > first);
    model.result().wait_for_result();
    const OpenResult::ShownResult shown = model.result().shown_result();
    REQUIRE(shown.result);
    CHECK(shown.result->name == b.filename().string());
    CHECK(shown.number == second);
    CHECK(model.result().result_loading().empty());
    CHECK(model.result().result_error().empty());

    // a folder that is no result: refused with the reason, the result shown before stays
    const fs::path empty = fs::temp_directory_path() / "dmapper_saved_result_gui_empty";
    fs::remove_all(empty);
    fs::create_directories(empty);
    const std::uint64_t failing = model.result().open_result(empty.string());
    REQUIRE(failing != 0);
    model.result().wait_for_result();
    CHECK(model.result().result_error().find("session_poses.mrp") != std::string::npos);
    CHECK(model.result().result_failed() == failing); // the view tells its own open failed by its number
    CHECK(model.result().shown_result().number == shown.number);
    fs::remove_all(empty);
    fs::remove_all(a);
    fs::remove_all(b);
}

TEST_CASE("saved result: the session shows the result: its cloud, its nodes with their windows, the windows' verdicts")
{
    const fs::path dir = made_up_result("session");
    NullLogger logger;
    const SavedResult r = read_saved_result(dir, SavedResultOptions{0.01, 0.01, 1000}, nullptr, logger);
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
    // the places to check (per-term-probes 10.3): the bent window is one, located on its nodes
    REQUIRE(session.places.size() == 1);
    const ScenePlace &place = session.places.front();
    CHECK(place.id == "P1-1");
    CHECK(place.first_window == 0);
    CHECK(place.last_window == 0);
    REQUIRE(place.located);
    CHECK(place.centre == session.nodes()[1].position); // the middle one of its four
    CHECK(place.radius_m > 0.0f);
    CHECK(place.title.find("1 bent") != std::string::npos);
    CHECK(session.places_note.empty());
    fs::remove_all(dir);
}

namespace
{
    // every file of a result but its saved overview, with its size and time
    std::vector<std::tuple<std::string, std::uintmax_t, fs::file_time_type>> result_files(const fs::path &dir)
    {
        std::vector<std::tuple<std::string, std::uintmax_t, fs::file_time_type>> files;
        for (const fs::directory_entry &e : fs::recursive_directory_iterator(dir))
            if (e.is_regular_file() && e.path().parent_path().filename() != "overview")
                files.emplace_back(fs::relative(e.path(), dir).string(), e.file_size(), e.last_write_time());
        std::sort(files.begin(), files.end());
        return files;
    }

    bool same_points(const std::vector<SavedPoint> &a, const std::vector<SavedPoint> &b)
    {
        if (a.size() != b.size())
            return false;
        for (std::size_t i = 0; i < a.size(); i++)
            if (a[i].position != b[i].position || a[i].reflectivity != b[i].reflectivity || a[i].time_s != b[i].time_s)
                return false;
        return true;
    }
}

TEST_CASE("saved result: the overview is saved at the first opening and read by the next, without the chunk clouds")
{
    const fs::path dir = made_up_result("saved_overview");
    NullLogger logger;
    const auto before = result_files(dir);
    const SavedResultOptions options{0.025, 0.10, 1000};
    const SavedResult first = read_saved_result(dir, options, nullptr, logger);
    CHECK_FALSE(first.overview_reused);
    CHECK(first.overview_note.find("and saved") != std::string::npos);
    CHECK(fs::is_regular_file(dir / "overview" / "overview.bin"));
    CHECK(result_files(dir) == before); // no file of the result changes

    // the chunk clouds made unreadable, with their size and time kept: the next opening must not read them
    for (int n = 0; n < 2; n++)
    {
        const fs::path laz = dir / ("scan_lio_" + std::to_string(n) + ".laz");
        const auto size = fs::file_size(laz);
        const auto time = fs::last_write_time(laz);
        {
            std::ofstream out(laz, std::ios::binary | std::ios::trunc);
            out << std::string(size, 'x');
        }
        fs::last_write_time(laz, time);
    }
    const SavedResult second = read_saved_result(dir, options, nullptr, logger);
    CHECK(second.overview_reused);
    CHECK(same_points(second.cloud, first.cloud));
    CHECK(second.points_read == first.points_read);
    CHECK(second.cloud_grids_m == first.cloud_grids_m);
    CHECK(second.cells_by_kind == first.cells_by_kind);
    CHECK(second.overview_shape == first.overview_shape);
    CHECK(second.coverage == first.coverage);
    CHECK(second.trajectory.size() == first.trajectory.size());
    fs::remove_all(dir);
}

TEST_CASE("saved result: another grid, cap or chunk cloud, a damaged file or none kept builds the overview again")
{
    const fs::path dir = made_up_result("overview_again");
    NullLogger logger;
    const SavedResultOptions options{0.025, 0.10, 1000};
    const SavedResult first = read_saved_result(dir, options, nullptr, logger);
    REQUIRE(read_saved_result(dir, options, nullptr, logger).overview_reused);

    // other grids, another cap: built again, and saved with them
    for (const SavedResultOptions other : {SavedResultOptions{0.05, 0.10, 1000}, SavedResultOptions{0.025, 0.10, 30}})
    {
        const SavedResult r = read_saved_result(dir, other, nullptr, logger);
        CHECK_FALSE(r.overview_reused);
        // the grids or rule, or another most points (master review of 12e81a05: its own words)
        CHECK(r.overview_note.find("the saved overview was built") != std::string::npos);
        CHECK(read_saved_result(dir, other, nullptr, logger).overview_reused);
    }

    // a chunk cloud saved again: built from the new one
    read_saved_result(dir, options, nullptr, logger);
    REQUIRE(read_saved_result(dir, options, nullptr, logger).overview_reused);
    write_chunk_cloud(dir, 1);
    fs::last_write_time(dir / "scan_lio_1.laz", fs::last_write_time(dir / "scan_lio_1.laz") + std::chrono::seconds(5));
    CHECK_FALSE(read_saved_result(dir, options, nullptr, logger).overview_reused);
    // the chunks' poses alone rewritten (master review of 9f5c0945): built again
    REQUIRE(read_saved_result(dir, options, nullptr, logger).overview_reused);
    write_mrp(dir);
    fs::last_write_time(dir / "session_poses.mrp", fs::last_write_time(dir / "session_poses.mrp") + std::chrono::seconds(5));
    CHECK_FALSE(read_saved_result(dir, options, nullptr, logger).overview_reused);
    // no temporary file is left beside the saved one
    for (const fs::directory_entry &e : fs::directory_iterator(dir / "overview"))
        CHECK(e.path().filename() == "overview.bin");
    // a missing one too
    fs::remove(dir / "scan_lio_1.laz");
    const SavedResult missing = read_saved_result(dir, options, nullptr, logger);
    CHECK_FALSE(missing.overview_reused);
    CHECK(missing.cloud.size() < first.cloud.size());
    CHECK(read_saved_result(dir, options, nullptr, logger).coverage == missing.coverage); // the line saved with it

    // a damaged file: built again, saying why
    const fs::path file = dir / "overview" / "overview.bin";
    fs::resize_file(file, fs::file_size(file) - 7);
    const SavedResult damaged = read_saved_result(dir, options, nullptr, logger);
    CHECK_FALSE(damaged.overview_reused);
    CHECK(damaged.overview_note.find("damaged") != std::string::npos);
    CHECK(same_points(damaged.cloud, missing.cloud));

    // none kept: nothing written, nothing read
    fs::remove_all(dir / "overview");
    SavedResultOptions none = options;
    none.keep_overview = false;
    CHECK_FALSE(read_saved_result(dir, none, nullptr, logger).overview_reused);
    CHECK_FALSE(fs::exists(dir / "overview"));
    fs::remove_all(dir);
}

TEST_CASE("saved result: the full density is every point of each chunk, placed by its pose; a missing chunk is empty")
{
    const fs::path dir = made_up_result("full_density");
    const FullDensityReader reader(dir);
    REQUIRE(reader.chunks() == 2);
    CHECK(reader.times()[0].first_s == doctest::Approx(kChunkStart[0]));
    CHECK(reader.times()[1].first_s == doctest::Approx(kChunkStart[1]));
    for (std::size_t c = 0; c < 2; c++)
    {
        const std::vector<SavedPoint> points = reader.read(c, nullptr);
        REQUIRE(points.size() == 20); // every point: none thinned, though they lie 5 cm apart
        for (int k = 0; k < 20; k++)
        {
            const Eigen::Vector3d local(0.05 * k, 1.0, 0.5);
            const Eigen::Vector3d placed = c == 0 ? local : second_chunk_pose() * local;
            CHECK((points[static_cast<std::size_t>(k)].position.cast<double>() - placed).norm() < 1e-4);
            CHECK(points[static_cast<std::size_t>(k)].time_s == doctest::Approx(kChunkStart[c] + 0.015 * k));
        }
    }
    CHECK(reader.read(5, nullptr).empty());
    std::atomic<bool> cancel{true};
    CHECK_THROWS(reader.read(0, &cancel));
    fs::remove(dir / "scan_lio_1.laz");
    CHECK(reader.read(1, nullptr).empty());
    fs::remove_all(dir);
}

TEST_CASE("saved result: a marked section loads at full density from its own chunks only; one the memory does not hold is not loaded")
{
    const fs::path dir = made_up_result("gui_sections");
    const auto before = result_files(dir);
    GuiViewModel model;
    ResultViewOptions options;
    options.overview_finest_cm = options.overview_coarsest_cm = 10.0f; // the overview thins the 5 cm rows
    model.result().set_result_view(options);
    std::atomic<std::size_t> memory{1000000}; // what it holds for one more section, in points
    model.result().set_section_memory([&] { return memory.load(); });
    CHECK(model.result().load_section(1.0, 2.0, 1) == 0); // no result shown yet
    const std::uint64_t number = model.result().open_result(dir.string());
    REQUIRE(number != 0);
    model.result().wait_for_result();
    RunView view;
    view.update(model);
    const Session &session = view.scene().sessions[RunView::result_index];
    const std::size_t overview = session.points();
    REQUIRE(overview < 40);

    // chunk 0 only: its points from 1.0 to 1.285 s; 1.0-1.1 s holds 7 of them (every 15 ms)
    fs::remove(dir / "scan_lio_1.laz"); // never read for this section
    const std::uint64_t a = model.result().load_section(1.0, 1.1, number);
    REQUIRE(a != 0);
    model.result().wait_for_sections();
    view.update(model);
    REQUIRE(session.sections().size() == 1);
    CHECK(session.sections()[0].id == a);
    CHECK(session.section_points() == 7);
    CHECK(session.shown_cloud_points() < overview); // the overview's own points there give way
    CHECK(model.result().section_state().find("7 points") != std::string::npos);

    // a second one beside it, whole too
    const std::uint64_t b = model.result().load_section(1.2, 1.3, number);
    model.result().wait_for_sections();
    view.update(model);
    CHECK(session.sections().size() == 2);
    CHECK(session.section_points() == 13);
    CHECK(model.result().full_density_state().loaded_points == 13);
    // one the memory does not hold: not loaded, never thinned; the others stay (the user, 2026-12-17: no silent swap)
    memory = 5;
    const std::uint64_t c = model.result().load_section(1.0, 1.1, number);
    model.result().wait_for_sections();
    view.update(model);
    CHECK(session.sections().size() == 2);
    CHECK(model.result().section_status(c) == SectionStatus::NoMemory);
    CHECK(model.result().section_wanted(c)); // not asked again every frame
    memory = 1000000;
    CHECK(model.result().take_sections(number).added.empty()); // taken once
    CHECK(model.result().load_section(1.0, 1.1, number + 1) == 0); // not for a result other than the one shown
    // their marks deleted: a loaded section goes at once, the overview comes back there; one not loaded is forgotten
    model.result().drop_section(c);
    CHECK_FALSE(model.result().section_wanted(c));
    model.result().drop_section(b);
    model.result().drop_section(a);
    view.update(model);
    CHECK(session.sections().empty());
    CHECK(session.shown_cloud_points() == overview);
    CHECK(model.result().section_state().find(" 0 points") != std::string::npos);
    // deleted while it waits or is read: never shown
    const std::uint64_t d = model.result().load_section(1.0, 1.1, number);
    model.result().drop_section(d);
    model.result().wait_for_sections();
    view.update(model);
    CHECK(session.sections().empty());
    // a part of its time without a chunk cloud is named (10.5, D39): chunk 1 starts at 1.4 s, its file is gone
    const std::uint64_t e = model.result().load_section(1.2, 1.5, number);
    model.result().wait_for_sections();
    view.update(model);
    REQUIRE(session.sections().size() == 1);
    REQUIRE(session.sections()[0].no_cloud.size() == 1);
    CHECK(session.sections()[0].no_cloud[0][0] == doctest::Approx(1.4));
    CHECK(session.sections()[0].no_cloud[0][1] == doctest::Approx(1.5));
    model.result().drop_section(e);
    view.update(model);

    // the option off: nothing loaded
    options.marked_full_density = false;
    model.result().set_result_view(options);
    CHECK(model.result().load_section(1.0, 1.1, number) == 0);
    // a newer open: the sections go with the cloud
    write_chunk_cloud(dir, 1);
    model.result().open_result(dir.string());
    model.result().wait_for_result();
    view.update(model);
    CHECK(session.sections().empty());
    fs::remove_all(dir / "overview");
    CHECK(result_files(dir).size() == before.size());
}

TEST_CASE("saved result: the opening reports its steps and every chunk read, for the window to show")
{
    // the user, 2026-12-15: a large result opened for minutes without a sign that it was working
    const fs::path dir = made_up_result("progress");
    NullLogger logger;
    SavedResultProgress progress;
    std::atomic<int> calls{0};
    progress.changed = [&] { calls++; };
    const SavedResult r = read_saved_result(dir, SavedResultOptions{0.01, 0.01, 1000}, nullptr, logger, &progress);
    CHECK(progress.step == SavedResultProgress::Done);
    CHECK(progress.chunks == 2);
    CHECK(progress.chunks_done == progress.chunks);
    // the steps (the trajectory, the saved overview looked for, the clouds, the shape, saving, the levels, done) and each chunk
    CHECK(calls >= 7 + 2);
    CHECK(std::string(progress_step_words(SavedResultProgress::ChunkClouds)) == "reading the chunk clouds");
    // opened again: its saved overview is read, no chunk cloud
    SavedResultProgress again;
    read_saved_result(dir, SavedResultOptions{0.01, 0.01, 1000}, nullptr, logger, &again);
    CHECK(again.step == SavedResultProgress::Done);
    CHECK(again.chunks_done == 0);
    fs::remove_all(dir);
}

TEST_CASE("saved result: a places list that can't be read is never written over; notes are saved only for the result they belong to")
{
    const fs::path dir = made_up_result("gui_unusable_notes");
    const fs::path file = dir / "places_to_check.json";
    const std::string unusable = "{\"schema\": 2, \"places\": []}";
    {
        std::ofstream out(file, std::ios::binary);
        out << unusable;
    }
    GuiViewModel model;
    const std::uint64_t number = model.result().open_result(dir.string());
    REQUIRE(number != 0);
    model.result().wait_for_result();
    PlaceNotes notes;
    notes.places.push_back(PlaceNote{});
    notes.places.back().id = "A1";
    notes.places.back().title = "added";
    const std::string why = model.result().save_place_notes(notes, number);
    CHECK_FALSE(why.empty());
    CHECK(why.find("left as it is") != std::string::npos);
    const auto text = [&] {
        std::ifstream in(file, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    };
    CHECK(text() == unusable);
    // the session shown says so before any change
    RunView view;
    view.update(model);
    CHECK_FALSE(view.scene().sessions[RunView::result_index].places_file_problem.empty());
    CHECK(view.scene().sessions[RunView::result_index].result_number == number);

    // a usable result: saved for its own number, refused for another (a newer open already read)
    fs::remove(file);
    const std::uint64_t again = model.result().open_result(dir.string());
    model.result().wait_for_result();
    CHECK_FALSE(model.result().save_place_notes(notes, again - 1).empty());
    CHECK_FALSE(fs::exists(file));
    CHECK(model.result().save_place_notes(notes, again).empty());
    CHECK(fs::exists(file));
}

TEST_CASE("saved result: a section dropped or given up while it is read is never shown; loaded ones stay wanted")
{
    std::atomic<std::uint64_t> held{0};
    std::atomic<bool> release{false};
    const fs::path dir = made_up_result("gui_sections_held");
    GuiViewModel model;
    ResultViewOptions options;
    options.overview_finest_cm = options.overview_coarsest_cm = 10.0f;
    model.result().set_result_view(options);
    const std::uint64_t number = model.result().open_result(dir.string());
    REQUIRE(number != 0);
    model.result().wait_for_result();
    RunView view;
    view.update(model);
    const Session &session = view.scene().sessions[RunView::result_index];
    // the reader held at the start of each section until released
    model.result().set_section_read_hook([&](std::uint64_t id) {
        held = id;
        while (!release.load())
            std::this_thread::yield();
    });
    const auto wait_held = [&](std::uint64_t id) {
        while (held.load() != id)
            std::this_thread::yield();
    };

    // its mark deleted while it is read
    const std::uint64_t a = model.result().load_section(1.0, 1.1, number);
    wait_held(a);
    CHECK(model.result().section_wanted(a));
    model.result().drop_section(a);
    release = true;
    model.result().wait_for_sections();
    view.update(model);
    CHECK(session.sections().empty());
    CHECK_FALSE(model.result().section_wanted(a));

    // a newer open while it is read: given up, never added for the result it was asked for
    release = false;
    const std::uint64_t b = model.result().load_section(1.0, 1.1, number);
    wait_held(b);
    const std::uint64_t again = model.result().open_result(dir.string());
    release = true;
    model.result().wait_for_sections();
    model.result().wait_for_result();
    CHECK(model.result().take_sections(number).added.empty());
    CHECK_FALSE(model.result().section_wanted(b));

    // both loaded and wanted: going to either asks nothing again
    view.update(model);
    const std::uint64_t c = model.result().load_section(1.0, 1.1, again); // 7 points
    const std::uint64_t d = model.result().load_section(1.2, 1.3, again); // 6 points
    model.result().wait_for_sections();
    CHECK(model.result().section_wanted(c));
    CHECK(model.result().section_wanted(d));
    CHECK(model.result().full_density_state().loaded_points == 13);
    model.result().set_section_read_hook(nullptr);
}

TEST_CASE("saved result: no marked section is read while a run goes; what it held back is read afterwards")
{
    // master review of 2026-12-23: the sections still waiting were read during the run
    std::atomic<std::uint64_t> held{0};
    std::atomic<int> reads{0};
    std::atomic<bool> release{false};
    const fs::path dir = made_up_result("gui_sections_run");
    GuiViewModel model;
    ResultViewOptions options;
    options.overview_finest_cm = options.overview_coarsest_cm = 10.0f;
    model.result().set_result_view(options);
    const std::uint64_t number = model.result().open_result(dir.string());
    REQUIRE(number != 0);
    model.result().wait_for_result();
    model.result().set_section_read_hook([&](std::uint64_t id) {
        held = id;
        reads++;
        while (!release.load())
            std::this_thread::yield();
    });
    const std::uint64_t a = model.result().load_section(1.0, 1.1, number); // 7 points
    while (held.load() != a)
        std::this_thread::yield();
    const std::uint64_t b = model.result().load_section(1.2, 1.3, number); // 6 points

    model.results().hold(); // as a run's start does
    release = true;
    model.result().wait_for_sections();
    CHECK(reads == 1); // the second was not begun
    CHECK(model.result().full_density_state().loaded_points == 0);
    CHECK(model.result().section_status(a) == SectionStatus::Asked);
    CHECK(model.result().section_status(b) == SectionStatus::Asked);
    CHECK(model.result().load_section(1.0, 1.3, number) == 0); // nor is one taken on, also between two runs of the queue

    CHECK_FALSE(model.open_next_result()); // no run goes or waits: the sections are read on, no result waits
    model.result().wait_for_sections();
    CHECK(model.result().full_density_state().loaded_points == 13);
    CHECK(model.result().section_status(a) == SectionStatus::Shown);
    CHECK(model.result().section_status(b) == SectionStatus::Shown);
    CHECK(model.result().load_section(1.0, 1.3, number) != 0);
    model.result().wait_for_sections();
    model.result().set_section_read_hook(nullptr);
}

namespace
{
    // holds the reader at its first message until it is released, as a long step does
    struct HoldingLog : Logger
    {
        std::atomic<bool> reached{false}, release{false};
        void write(LogLevel, std::string_view message) override
        {
            if (message.find("the overview keeps at most") == std::string_view::npos)
                return;
            reached = true;
            while (!release.load())
                std::this_thread::yield();
        }
        bool wait_reached() const
        {
            const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(20);
            while (!reached.load() && std::chrono::steady_clock::now() < end)
                std::this_thread::yield();
            return reached.load();
        }
    };

    // released at the end of a test in any case, before what waits for the reader is destroyed
    struct Released
    {
        HoldingLog &log;
        ~Released() { log.release = true; }
    };
}

TEST_CASE("saved result: a cancelled load that is still stopping never holds up the window; the result is read when it has stopped")
{
    HoldingLog log;
    const fs::path dir = made_up_result("gui_load_stopping");
    OpenedResults results(log, [] {}, [] { return false; });
    const Released released{log};
    results.select(1);
    results.ask(1, dir.string());
    REQUIRE(results.open_next());
    REQUIRE(log.wait_reached());
    results.hold(); // Start pressed while it loads
    CHECK(results.waiting(1) == dir.string());
    CHECK_FALSE(results.open_next()); // comes back at once, with the reader still held: before, it waited here for good
    CHECK(results.waiting(1) == dir.string());
    log.release = true;
    results.of(1).wait_for_result();
    REQUIRE(results.open_next());
    results.of(1).wait_for_result();
    CHECK(results.of(1).shown_result().result != nullptr);
}

TEST_CASE("saved result: closing a tab that still loads never holds up the window; the next result is read when it has stopped")
{
    HoldingLog log;
    const fs::path dir = made_up_result("gui_close_loading");
    OpenedResults results(log, [] {}, [] { return false; });
    const Released released{log};
    results.select(1);
    results.ask(1, dir.string());
    REQUIRE(results.open_next());
    REQUIRE(log.wait_reached());
    results.close(1); // comes back with the reader still held: before, it waited here for good
    CHECK(results.find(1) == nullptr);
    CHECK(results.reading()); // a run that goes on waits for it
    results.ask(2, dir.string());
    CHECK_FALSE(results.open_next());
    log.release = true;
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(20);
    while (results.reading() && std::chrono::steady_clock::now() < end)
        std::this_thread::yield();
    REQUIRE_FALSE(results.reading());
    REQUIRE(results.open_next());
    results.of(2).wait_for_result();
    CHECK(results.of(2).shown_result().result != nullptr);
}

TEST_CASE("saved result: the coarser levels can be cancelled")
{
    const std::vector<SavedPoint> points(1000);
    const std::atomic<bool> cancelled{true}, wanted{false};
    CHECK_THROWS(coarser_levels(points, 0.05, &cancelled));
    CHECK(coarser_levels(points, 0.05, &wanted) == coarser_levels(points, 0.05));
}

TEST_CASE("saved result: a paused run lets the marked sections be read; resumed, it goes on only when the reading has stopped")
{
    const fs::path dir = made_up_result("gui_sections_pause");
    const fs::path recording = fs::temp_directory_path() / "dmapper_pause_recording";
    fs::remove_all(recording);
    fs::create_directories(recording);
    REQUIRE(write_still_recording(recording));
    std::atomic<std::uint64_t> held{0};
    std::atomic<bool> release{false};
    GuiViewModel model;
    ResultViewOptions options;
    options.overview_finest_cm = options.overview_coarsest_cm = 10.0f;
    model.result().set_result_view(options);
    const std::uint64_t number = model.result().open_result(dir.string());
    REQUIRE(number != 0);
    CHECK(model.results().reading());
    model.result().wait_for_result();
    CHECK_FALSE(model.results().reading());

    REQUIRE(model.pick_recording(recording.string()));
    REQUIRE(model.start_run());
    CHECK(model.result().load_section(1.0, 1.1, number) == 0); // the run computes
    model.pause_run();
    const auto until = std::chrono::steady_clock::now() + std::chrono::minutes(1);
    while (!model.may_read() && model.running() && std::chrono::steady_clock::now() < until)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    REQUIRE(model.running());
    REQUIRE(model.may_read());
    const double stands = model.elapsed_seconds();
    std::this_thread::sleep_for(std::chrono::milliseconds(30));
    CHECK(model.elapsed_seconds() == doctest::Approx(stands).epsilon(0.001)); // so does the clock

    // paused: what waits is read, also with another run in the queue
    model.select_setup(2);
    REQUIRE(model.pick_recording(recording.string()));
    REQUIRE(model.start_run());
    CHECK(model.runs_waiting() == 1);
    CHECK_FALSE(model.results_held());
    CHECK(model.leave_queue());
    model.select_setup(0);
    model.open_next_result();
    const std::uint64_t a = model.result().load_section(1.0, 1.1, number); // 7 points
    REQUIRE(a != 0);
    model.result().wait_for_sections();
    CHECK(model.result().section_status(a) == SectionStatus::Shown);

    // resumed while another is being read
    model.result().set_section_read_hook([&](std::uint64_t id) {
        held = id;
        while (!release.load())
            std::this_thread::yield();
    });
    const std::uint64_t b = model.result().load_section(1.2, 1.3, number); // 6 points
    while (held.load() != b)
        std::this_thread::yield();
    model.resume_run();
    CHECK(model.resuming());
    CHECK(model.progress().parked());        // the reading would slow its next window
    CHECK_FALSE(model.may_read());
    CHECK_FALSE(model.open_next_result());
    release = true;
    model.result().wait_for_sections();
    CHECK_FALSE(model.results().reading());
    model.continue_run();
    CHECK_FALSE(model.resuming());
    CHECK_FALSE(model.progress().paused());
    CHECK(model.result().section_status(b) == SectionStatus::Asked); // stopped, and not forgotten
    model.wait_for_run();
    CHECK(model.status().state == RunState::Finished);

    model.open_next_result();
    model.result().wait_for_sections();
    CHECK(model.result().section_status(b) == SectionStatus::Shown);
    model.result().set_section_read_hook(nullptr);
    fs::remove_all(recording);
}

TEST_CASE("saved result: a refused run start or an open that fails leaves the shown result's marked sections")
{
    // master review of eee39258: both emptied the sections' queue while the result stayed shown, and its places kept
    // numbers never asked again
    std::atomic<std::uint64_t> held{0};
    std::atomic<bool> release{false};
    const fs::path dir = made_up_result("gui_sections_kept");
    const fs::path empty = fs::temp_directory_path() / "dmapper_saved_result_not_a_result";
    fs::remove_all(empty);
    fs::create_directories(empty);
    GuiViewModel model;
    ResultViewOptions options;
    options.overview_finest_cm = options.overview_coarsest_cm = 10.0f;
    model.result().set_result_view(options);
    const std::uint64_t number = model.result().open_result(dir.string());
    REQUIRE(number != 0);
    model.result().wait_for_result();
    RunView view;
    view.update(model);
    const Session &session = view.scene().sessions[RunView::result_index];
    model.result().set_section_read_hook([&](std::uint64_t id) {
        held = id;
        while (!release.load())
            std::this_thread::yield();
    });
    const std::uint64_t a = model.result().load_section(1.0, 1.1, number); // held while it is read
    while (held.load() != a)
        std::this_thread::yield();
    const std::uint64_t b = model.result().load_section(1.2, 1.3, number); // asked, waiting its turn

    // a run refused by its settings: the result stays shown, and so do its sections
    OdometryConfig refused = model.config();
    refused.use_passage_fit = true;
    refused.use_loop_closure = false;
    REQUIRE(model.edit_settings(refused));
    REQUIRE(model.pick_recording(empty.string()));
    CHECK_FALSE(model.start_run());
    CHECK(model.status().state == RunState::Refused);
    CHECK(model.result().shown_result().number == number);
    CHECK(model.result().section_wanted(a));
    CHECK(model.result().section_wanted(b));
    // an open that fails: the same
    model.result().open_result(empty.string());
    model.result().wait_for_result();
    CHECK_FALSE(model.result().result_error().empty());
    CHECK(model.result().shown_result().number == number);
    CHECK(model.result().section_wanted(a));
    CHECK(model.result().section_wanted(b));

    release = true;
    model.result().wait_for_sections();
    view.update(model);
    CHECK(session.sections().size() == 2);
    model.result().set_section_read_hook(nullptr);
    fs::remove_all(empty);
}

TEST_CASE("saved result: a save that failed is tried again until the file is free; another window's change is never written over")
{
    const fs::path dir = made_up_result("gui_notes_retry");
    const fs::path file = dir / "places_to_check.json";
    GuiViewModel model;
    const std::uint64_t number = model.result().open_result(dir.string());
    REQUIRE(number != 0);
    model.result().wait_for_result();
    RunView view;
    view.update(model);
    Session session = view.scene().sessions[RunView::result_index];
    PlaceMarks marks;
    PlaceRequest edited;
    edited.places_changed = true;
    marks.apply(edited, session, std::nullopt, model.result());
    REQUIRE(fs::exists(file));
    CHECK(marks.view(session, true).save_error.empty());
    {
        // another program holds the list open (without delete sharing, as an indexer or a scanner may): the save fails
        std::ifstream hold(file, std::ios::binary);
        REQUIRE(hold);
        marks.apply(edited, session, std::nullopt, model.result());
        CHECK_FALSE(marks.view(session, true).save_error.empty());
        CHECK_FALSE(model.result().place_notes_refused());
        CHECK(marks.retry_save(session, model.result(), 10.0)); // waits 2 s
        CHECK(marks.retry_save(session, model.result(), 11.0));
    }
    CHECK_FALSE(marks.retry_save(session, model.result(), 12.5)); // the file free: saved
    CHECK(marks.view(session, true).save_error.empty());
    {
        const PlaceNotesRead saved = read_place_notes(dir);
        REQUIRE(saved.notes);
        CHECK(saved.notes->places.size() == session.places.size());
    }
    marks.apply(edited, session, std::nullopt, model.result()); // this window's own writes go on after the retry's
    CHECK(marks.view(session, true).save_error.empty());
    {
        // a scanner holding the list without any sharing (MSVC's _wfsopen, _SH_DENYRW): it can't be read, which is no
        // change by another window
        std::FILE *hold = _wfsopen(file.wstring().c_str(), L"rb", _SH_DENYRW);
        REQUIRE(hold != nullptr);
        marks.apply(edited, session, std::nullopt, model.result());
        CHECK_FALSE(marks.view(session, true).save_error.empty());
        CHECK_FALSE(model.result().place_notes_refused());
        CHECK(marks.retry_save(session, model.result(), 20.0));
        std::fclose(hold);
    }
    CHECK_FALSE(marks.retry_save(session, model.result(), 22.5));
    CHECK(marks.view(session, true).save_error.empty());

    // a second window on the same result: after the first one's change it may not write over it
    GuiViewModel other;
    const std::uint64_t other_number = other.result().open_result(dir.string());
    other.result().wait_for_result();
    PlaceNotes notes;
    PlaceNotes changed = place_notes_of(session);
    changed.places.push_back(PlaceNote{});
    changed.places.back().id = "A9";
    changed.places.back().title = "added in the first window";
    CHECK(model.result().save_place_notes(changed, number).empty()); // the first window's change, after the other read it
    CHECK_FALSE(other.result().save_place_notes(notes, other_number).empty());
    CHECK(other.result().place_notes_refused());
    {
        const PlaceNotesRead kept = read_place_notes(dir); // the first window's list is still the file's
        REQUIRE(kept.notes);
        CHECK(std::any_of(kept.notes->places.begin(), kept.notes->places.end(), [](const PlaceNote &p) { return p.id == "A9"; }));
    }
    PlaceMarks other_marks;
    Session other_session;
    other_session.result_number = other_number;
    other_marks.apply(edited, other_session, std::nullopt, other.result());
    CHECK_FALSE(other_marks.retry_save(other_session, other.result(), 100.0)); // refused for good: not tried again
}

TEST_CASE("saved result: a save still pending gets its last try when the list leaves the view")
{
    const fs::path dir = made_up_result("gui_notes_leave");
    const fs::path file = dir / "places_to_check.json";
    GuiViewModel model;
    const std::uint64_t number = model.result().open_result(dir.string());
    REQUIRE(number != 0);
    model.result().wait_for_result();
    RunView view;
    view.update(model);
    Session session = view.scene().sessions[RunView::result_index];
    PlaceMarks marks;
    PlaceRequest edited;
    edited.places_changed = true;
    marks.apply(edited, session, std::nullopt, model.result());
    const std::size_t before = session.places.size();
    REQUIRE(before > 0);
    {
        std::FILE *hold = _wfsopen(file.wstring().c_str(), L"rb", _SH_DENYRW);
        REQUIRE(hold != nullptr);
        session.places.pop_back(); // a place deleted while another program holds the file: not saved
        marks.apply(edited, session, std::nullopt, model.result());
        CHECK_FALSE(marks.view(session, true).save_error.empty());
        std::fclose(hold);
    }
    const auto saved_places = [&] {
        const PlaceNotesRead saved = read_place_notes(dir);
        REQUIRE(saved.notes);
        return saved.notes->places.size();
    };
    REQUIRE(saved_places() == before);
    marks.leave(session, model.result()); // another result opened, or a run started
    CHECK(saved_places() == before - 1);
    CHECK_FALSE(marks.retry_save(session, model.result(), 100.0)); // forgotten: nothing pending
}

TEST_CASE("saved result: a last try that fails says the changes are lost; while another result is read the list can't change")
{
    const fs::path dir = made_up_result("gui_notes_lost");
    const fs::path file = dir / "places_to_check.json";
    GuiViewModel model;
    REQUIRE(model.result().open_result(dir.string()) != 0);
    model.result().wait_for_result();
    RunView view;
    view.update(model);
    Session session = view.scene().sessions[RunView::result_index];
    PlaceMarks marks;
    PlaceRequest edited;
    edited.places_changed = true;
    marks.apply(edited, session, std::nullopt, model.result());
    {
        std::FILE *hold = _wfsopen(file.wstring().c_str(), L"rb", _SH_DENYRW);
        REQUIRE(hold != nullptr);
        REQUIRE(!session.places.empty());
        session.places.pop_back();
        marks.apply(edited, session, std::nullopt, model.result());
        const std::string lost = marks.last_try(session, model.result()); // still held: the last try fails
        CHECK(lost.find("the changes since the last save are lost") != std::string::npos);
        std::fclose(hold);
    }
    marks.forget();
    CHECK(marks.last_try(session, model.result()).empty()); // nothing pending any more

    // another result being read: the list shows it and refuses changes; once shown (or the open failed) they go again
    const std::size_t places = session.places.size();
    CHECK(marks.view(session, true, true).opening);
    PlaceRequest add;
    add.add_place = true;
    CHECK_FALSE(marks.apply(add, session, 0, model.result()));
    CHECK(session.places.size() == places);
    CHECK_FALSE(marks.view(session, true, false).opening);
    CHECK(marks.apply(add, session, 0, model.result()));
    CHECK(session.places.size() == places + 1);
}

TEST_CASE("saved result: an undo or redo of the places takes back what they show: the line, the ring and the full density")
{
    // the user, 2026-12-17: Ctrl+Z on a new section took its ring away but left its line and its cloud; a section deleted
    // with the bin and brought back by Ctrl+Z came back without them
    const fs::path dir = made_up_result("gui_sections_undo");
    GuiViewModel model;
    ResultViewOptions options;
    options.overview_finest_cm = options.overview_coarsest_cm = 10.0f;
    model.result().set_result_view(options);
    const std::uint64_t number = model.result().open_result(dir.string());
    REQUIRE(number != 0);
    model.result().wait_for_result();
    RunView view;
    view.update(model);
    Session &session = view.result_session();
    PlaceMarks marks;
    // one frame as App::draw_panels and RunView::update do it
    const auto frame = [&](const PlaceRequest &request, std::optional<std::size_t> picked) {
        marks.view(session, true);
        const bool changed = marks.apply(request, session, picked, model.result());
        PlaceMarks::ask_full_density(session, model.result());
        model.result().wait_for_sections();
        view.update(model);
        return changed;
    };
    const std::size_t found = session.places.size();
    const auto sections_shown = [&] { return session.sections().size(); };
    const auto marked = [&]() -> const ScenePlace * {
        for (const ScenePlace &p : session.places)
            if (p.end_time_s)
                return &p;
        return nullptr;
    };

    PlaceRequest start, end, undo, redo;
    start.start_section = true;
    end.end_section = true;
    undo.undo = true;
    redo.redo = true;
    REQUIRE(frame(start, 1));
    REQUIRE(frame(end, 5));
    REQUIRE(marked());
    CHECK(marked()->located);
    CHECK(sections_shown() == 1);

    REQUIRE(frame(undo, std::nullopt)); // the section goes, with its cloud
    CHECK(session.places.size() == found);
    CHECK_FALSE(marked());
    CHECK(sections_shown() == 0);
    REQUIRE(frame(redo, std::nullopt)); // back, with its line and its cloud
    REQUIRE(marked());
    CHECK(marked()->located);
    CHECK(sections_shown() == 1);

    PlaceRequest bin;
    bin.delete_place = session.places.size() - 1;
    REQUIRE(frame(bin, std::nullopt));
    CHECK_FALSE(marked());
    CHECK(sections_shown() == 0);
    REQUIRE(frame(undo, std::nullopt));
    REQUIRE(marked());
    CHECK(marked()->located);
    CHECK(marked()->first_node == 1);
    CHECK(marked()->last_node == 5);
    CHECK(sections_shown() == 1);
    fs::remove_all(dir);
}

TEST_CASE("saved result: a section's points hidden, shown, unloaded and loaded again from its box")
{
    // 10.4d (the user, 2026-12-18): hidden sections are not drawn so the view stays fast; unloaded, the note stays
    const fs::path dir = made_up_result("gui_sections_eye");
    GuiViewModel model;
    ResultViewOptions options;
    options.overview_finest_cm = options.overview_coarsest_cm = 10.0f;
    model.result().set_result_view(options);
    const std::uint64_t number = model.result().open_result(dir.string());
    REQUIRE(number != 0);
    model.result().wait_for_result();
    RunView view;
    view.update(model);
    Session &session = view.result_session();
    PlaceMarks marks;
    const auto frame = [&](const PlaceRequest &request, std::optional<std::size_t> picked) {
        marks.view(session, true);
        marks.apply(request, session, picked, model.result());
        PlaceMarks::density(request, session, model.result());
        PlaceMarks::ask_full_density(session, model.result());
        model.result().wait_for_sections();
        view.update(model);
    };
    PlaceRequest start, end;
    start.start_section = true;
    end.end_section = true;
    frame(start, 1);
    frame(end, 5);
    std::size_t k = session.places.size();
    for (std::size_t i = 0; i < session.places.size(); i++)
        if (session.places[i].end_time_s)
            k = i;
    REQUIRE(k < session.places.size());
    REQUIRE(session.sections().size() == 1);
    const std::size_t points = session.section_points();
    CHECK(points > 0);
    const std::uint64_t id = session.places[k].full_density.front();
    CHECK(model.result().section_status(id) == SectionStatus::Shown);
    CHECK(place_density(session, model.result())[k].shown == 1);

    PlaceRequest hide, show, unload, reload;
    hide.hide_place = show.show_place = unload.unload_place = reload.reload_place = k;
    frame(hide, std::nullopt);
    CHECK(session.places[k].hidden);
    CHECK(model.result().section_status(id) == SectionStatus::Hidden);
    CHECK(session.section_points() == 0);     // not drawn
    CHECK(session.sections().size() == 1);    // in memory
    CHECK(model.result().full_density_state().loaded_points == 0); // not counted
    frame(PlaceRequest{}, std::nullopt);      // a frame later: still hidden
    CHECK(model.result().section_status(id) == SectionStatus::Hidden);

    frame(show, std::nullopt);
    CHECK_FALSE(session.places[k].hidden);
    CHECK(session.section_points() == points);

    frame(unload, std::nullopt);
    CHECK(session.places[k].unloaded);
    CHECK(session.sections().empty());
    const auto none_asked = [&] {
        return std::all_of(session.places[k].full_density.begin(), session.places[k].full_density.end(), [](std::uint64_t n) { return n == 0; });
    };
    CHECK(none_asked());
    frame(PlaceRequest{}, std::nullopt); // not asked again on its own
    CHECK(none_asked());
    CHECK(session.sections().empty());

    frame(reload, std::nullopt);
    CHECK_FALSE(session.places[k].unloaded);
    CHECK(session.section_points() == points);
}

namespace
{
    struct LasPoint
    {
        Eigen::Vector3d at;
        int intensity = 0, source = 0;
        double time = 0.0;
    };
    std::vector<LasPoint> las_points(const fs::path &file)
    {
        laszip_POINTER reader = nullptr;
        laszip_BOOL compressed = 0;
        REQUIRE(laszip_create(&reader) == 0);
        REQUIRE(laszip_open_reader(reader, file.string().c_str(), &compressed) == 0);
        laszip_header *header = nullptr;
        laszip_point *point = nullptr;
        laszip_get_header_pointer(reader, &header);
        laszip_get_point_pointer(reader, &point);
        std::vector<LasPoint> points(header->number_of_point_records);
        for (LasPoint &p : points)
        {
            laszip_read_point(reader);
            laszip_get_coordinates(reader, p.at.data());
            p.intensity = point->intensity;
            p.source = point->point_source_ID;
            p.time = point->gps_time;
        }
        laszip_close_reader(reader);
        laszip_destroy(reader);
        return points;
    }
}

TEST_CASE("saved result: an export waits while a run goes and is made after it")
{
    // the user, 2026-12-23 (10.6k): its load could change the run through the time limit of its windows
    const fs::path dir = made_up_result("export_held");
    PlaceExport place;
    place.result_folder = dir;
    place.name = "Place 1";
    const std::vector<SavedPoint> first = FullDensityReader(dir).read(0, nullptr);
    place.ranges = {{first.front().time_s, first.back().time_s}};
    place.file = dir / "place_1.laz";
    PlaceExport second = place;
    second.name = "Place 2";
    second.file = dir / "place_2.laz";

    KeptLog log;
    PlaceExporter *running = nullptr;
    std::atomic<bool> hold_at_first_report{true};
    {
        // a run starts while the first is under way: before its first chunk is read
        PlaceExporter exporter(log, [&] {
            if (hold_at_first_report.exchange(false))
                running->hold();
        });
        running = &exporter;
        exporter.start(place);
        exporter.wait();
        CHECK_FALSE(fs::exists(place.file));
        exporter.start(second); // asked during the run
        CHECK_FALSE(exporter.progress().running);
        CHECK(exporter.progress().held == 2);
        CHECK(exporter.files() == std::vector<fs::path>{place.file, second.file}); // the one stopped is the first again
        CHECK_FALSE(fs::exists(second.file));

        exporter.release();
        exporter.release(); // asked every frame
        exporter.wait();
        CHECK(exporter.progress().held == 0);
        CHECK(exporter.files().empty());
        CHECK(las_points(place.file).size() == 20);
        CHECK(las_points(second.file).size() == 20);
        CHECK(log.count("cannot be exported") == 0);

        // the window closed during a run: what still waits is named
        exporter.hold();
        fs::remove(second.file);
        exporter.start(second);
    }
    CHECK_FALSE(fs::exists(second.file));
    fs::remove(place.file);
    {
        // the run ended before the export had stopped: it is taken up again by itself, none twice, none lost
        std::atomic<bool> first_report{true};
        PlaceExporter exporter(log, [&] {
            if (first_report.exchange(false))
            {
                running->hold();
                running->release();
            }
        });
        running = &exporter;
        exporter.start(place);
        exporter.start(second);
        exporter.wait();
        CHECK(exporter.files().empty());
        CHECK_FALSE(exporter.progress().running);
        CHECK(las_points(place.file).size() == 20);
        CHECK(las_points(second.file).size() == 20);
        CHECK(log.count("cannot be exported") == 0);
    }
    CHECK(log.count("Place 2 was not exported: dMapper was closed first") == 1);
    CHECK(log.count("Place 1 was not exported") == 0);
}

TEST_CASE("saved result: a place is exported with every recorded point, where the map has them, and its passes told apart")
{
    // the user, 2026-12-18: a place as a cloud for CloudCompare
    const fs::path dir = made_up_result("export");
    const FullDensityReader reader(dir);
    std::vector<SavedPoint> all;
    for (const std::size_t c : {0, 1})
        for (const SavedPoint &p : reader.read(c, nullptr))
            all.push_back(p);
    REQUIRE(all.size() == 40);
    const double start = all.front().time_s, end = all.back().time_s;

    Session session;
    ScenePlace section;
    section.title = "wall: north/south?";
    section.time_s = start;
    section.end_time_s = end;
    ScenePlace found; // of the run's readings: no points of its own
    ScenePlace spot;
    spot.spot = spot.centre = all[5].position;
    spot.analysis.emplace().passes = {{all[0].time_s, all[9].time_s}, {all[10].time_s, all[19].time_s}};
    session.places = {section, found, spot};
    CHECK_FALSE(export_of(session, 1, 1.5f, dir));
    CHECK_FALSE(export_of(session, 3, 1.5f, dir));
    std::optional<PlaceExport> place = export_of(session, 0, 1.5f, dir);
    REQUIRE(place);
    CHECK(place->file == dir / "place_1_wall_ north_south_.laz");
    CHECK_FALSE(place->ball);

    std::size_t of = 0;
    const PlaceExported done = export_place(*place, 1000, nullptr, [&](std::size_t, std::size_t chunks) { of = chunks; });
    CHECK(done.points == 40);
    CHECK(done.empty_chunks == 0);
    CHECK(of == 2);
    std::vector<LasPoint> points = las_points(place->file);
    REQUIRE(points.size() == 40);
    for (std::size_t i = 0; i < points.size(); i++)
    {
        CHECK((points[i].at - all[i].position.cast<double>()).norm() < 2e-4);
        CHECK(points[i].intensity == static_cast<int>(all[i].reflectivity));
        CHECK(points[i].time == doctest::Approx(all[i].time_s * 1e9));
        CHECK(points[i].source == 1);
    }

    // a spot: only around it, each point with its pass
    place = export_of(session, 2, 0.26f, dir);
    REQUIRE(place);
    REQUIRE(place->ball);
    CHECK(place->file.filename() == "place_3.laz");
    CHECK(export_place(*place, 1000, nullptr, [](std::size_t, std::size_t) {}).points == 11); // 5 cm apart, 5 on either side
    points = las_points(place->file);
    CHECK(std::count_if(points.begin(), points.end(), [](const LasPoint &p) { return p.source == 1; }) == 10);
    CHECK(std::count_if(points.begin(), points.end(), [](const LasPoint &p) { return p.source == 2; }) == 1);

    // refused: an older file stays as it was, nothing half written is left
    const auto files = result_files(dir).size();
    const auto nothing = [](std::size_t, std::size_t) {};
    CHECK_THROWS_WITH(export_place(*place, 10, nullptr, nothing), doctest::Contains("free memory"));
    PlaceExport own = *place;
    own.file = dir / "scan_lio_0.laz";
    CHECK_THROWS_WITH(export_place(own, 1000, nullptr, nothing), doctest::Contains("scan_lio_"));
    own.file = dir / "SCAN_LIO_0.LAZ";
    CHECK_THROWS_WITH(export_place(own, 1000, nullptr, nothing), doctest::Contains("scan_lio_"));
    own.file = dir / "places_to_check.json";
    CHECK_THROWS_WITH(export_place(own, 1000, nullptr, nothing), doctest::Contains(".laz or .las"));
    // another result's cloud is as little to be written over (master review of bc66114a)
    fs::create_directories(dir / "other result");
    own.file = dir / "other result" / "scan_lio_3.laz";
    CHECK_THROWS_WITH(export_place(own, 1000, nullptr, nothing), doctest::Contains("scan_lio_"));
    fs::remove(dir / "other result");

    PlaceExport elsewhere = *place;
    elsewhere.file = dir / "no such folder" / "a.laz";
    CHECK_THROWS(export_place(elsewhere, 1000, nullptr, nothing));
    PlaceExport empty = *place;
    empty.ranges = {{end + 100.0, end + 200.0}};
    CHECK_THROWS_WITH(export_place(empty, 1000, nullptr, nothing), doctest::Contains("no recorded point"));
    const std::atomic<bool> cancelled{true};
    CHECK_THROWS(export_place(*place, 1000, &cancelled, nothing));
    CHECK(las_points(place->file).size() == 11);
    CHECK(result_files(dir).size() == files);
    CHECK(reader.read(0, nullptr).size() == 20);

    // a name the system's code page does not hold
    PlaceExport accented = *place;
    accented.file = dir / L"erd\u0151.laz";
    CHECK(export_place(accented, 1000, nullptr, nothing).points == 11);
    CHECK(fs::file_size(accented.file) == fs::file_size(place->file));

    // through the window's exporter: one after the other, what failed in the log
    NullLogger log;
    std::atomic<int> changes{0};
    PlaceExporter exporter(log, [&] { changes++; });
    fs::remove(place->file);
    exporter.start(*export_of(session, 0, 1.5f, dir));
    exporter.start(empty);
    exporter.start(*place);
    exporter.wait();
    CHECK_FALSE(exporter.progress().running);
    CHECK(exporter.files().empty());
    CHECK(changes > 3);
    CHECK(las_points(place->file).size() == 11);
}

// The save dialog asks about the name as typed. The ending added afterwards makes another name, which the dialog did
// not ask about: a file of that name is not replaced (master review of bc66114a).
TEST_CASE("saved result: an export's file name is completed, and never onto a file the dialog did not ask about")
{
    const fs::path dir = fs::temp_directory_path() / "dmapper_export_name_test";
    fs::remove_all(dir);
    fs::create_directories(dir);
    const auto make = [](const fs::path &file) { std::ofstream(file) << "x"; };

    CHECK(export_file_for(dir / "wall.laz") == dir / "wall.laz");
    CHECK(export_file_for(dir / "wall.LAS") == dir / "wall.LAS");
    CHECK(export_file_for(dir / "wall") == dir / "wall.laz");
    CHECK(export_file_for(dir / "spot 1.5 m") == dir / "spot 1.5 m.laz"); // a dot in the name is no ending
    CHECK(export_file_for(dir / L"erd\u0151") == dir / L"erd\u0151.laz");

    make(dir / "wall.laz");
    CHECK(export_file_for(dir / "wall") == dir / "wall (2).laz");
    make(dir / "wall (2).laz");
    CHECK(export_file_for(dir / "wall") == dir / "wall (3).laz");
    CHECK(export_file_for(dir / "wall.laz") == dir / "wall.laz"); // typed with its ending: the dialog asked
    make(dir / "spot 1.5 m.laz");
    CHECK(export_file_for(dir / "spot 1.5 m") == dir / "spot 1.5 m (2).laz");

    // asked for and not there yet: the dialog could not ask about it (master review of 5fe37ea7)
    const std::vector<fs::path> waiting{dir / "new.laz", dir / "new (2).laz", dir / "flat.las"};
    CHECK(export_file_for(dir / "new", waiting) == dir / "new (3).laz");
    CHECK(export_file_for(dir / "NEW.laz", waiting) == dir / "NEW (3).laz");
    CHECK(export_file_for(dir / "flat.las", waiting) == dir / "flat (2).las");
    CHECK(export_file_for(dir / "other.laz", waiting) == dir / "other.laz");

    // waiting too, but on the disk: the dialog asked, and "Replace" holds (review of b30b9287). An older file exported
    // again, and one finished while the dialog was open
    CHECK(export_file_for(dir / "wall.laz", {dir / "wall.laz"}) == dir / "wall.laz");
    make(dir / "new.laz");
    CHECK(export_file_for(dir / "new.laz", waiting) == dir / "new.laz");
    CHECK(export_file_for(dir / "new", waiting) == dir / "new (3).laz"); // completed afterwards: still not asked about
    fs::remove_all(dir);
}

// The exporter names the files of what it has not finished, the one being read included.
TEST_CASE("saved result: the exporter names the files it has not finished")
{
    const fs::path dir = made_up_result("export files");
    NullLogger log;
    std::promise<void> seen, go_on;
    std::shared_future<void> released = go_on.get_future().share();
    std::atomic<bool> first{true};
    // the exporter's thread is held at its first report: the first export taken, the second waiting
    PlaceExporter exporter(log, [&] {
        if (first.exchange(false))
        {
            seen.set_value();
            released.wait();
        }
    });
    PlaceExport a;
    a.result_folder = dir;
    a.name = "a";
    a.ranges = {{kChunkStart[0], kChunkStart[0] + 1.0}};
    a.file = dir / "a.laz";
    PlaceExport b = a;
    b.file = dir / "b.laz";
    exporter.start(a);
    seen.get_future().wait();
    exporter.start(b);
    const std::vector<fs::path> files = exporter.files();
    go_on.set_value();
    CHECK(files == std::vector<fs::path>{a.file, b.file});
    exporter.wait();
    CHECK(exporter.files().empty());
    fs::remove_all(dir);
}

// Closed with exports still waiting: each is written, refused as cancelled or named as not exported, one line each,
// never dropped without one (master review of bc66114a).
TEST_CASE("saved result: exports still waiting when the window closes are named in the log")
{
    const fs::path dir = made_up_result("export closing");
    struct Lines : Logger
    {
        std::mutex mutex;
        std::vector<std::string> texts;
        void write(LogLevel, std::string_view message) override
        {
            const std::lock_guard<std::mutex> lock(mutex);
            texts.emplace_back(message);
        }
    } lines;
    PlaceExport waiting;
    waiting.result_folder = dir;
    waiting.name = "waiting place";
    waiting.ranges = {{kChunkStart[0], kChunkStart[0] + 1.0}};
    waiting.file = dir / "waiting.laz";
    {
        PlaceExporter closing(lines, [] {});
        for (int n = 0; n < 3; n++)
            closing.start(waiting);
    }
    CHECK(std::count_if(lines.texts.begin(), lines.texts.end(), [](const std::string &t) { return t.find("waiting place") != std::string::npos; }) == 3);
    fs::remove_all(dir);
}

TEST_CASE("saved result: the reflectivity as recorded and normalized, each from its own field, kept by the saved overview")
{
    const fs::path dir = made_up_result("reflectivity");
    NullLogger logger;
    const SavedResultOptions options{0.01, 0.01, 1000};
    CHECK_FALSE(read_saved_result(dir, options, nullptr, logger).normalized_reflectivity); // saved as recorded

    // chunk 0 as a run with normalize_reflectivity writes it
    std::vector<Eigen::Vector3d> points;
    std::vector<unsigned short> intensity;
    std::vector<double> times;
    ReflectivityFields fields;
    for (int k = 0; k < 20; k++)
    {
        points.emplace_back(0.05 * k, 1.0, 0.5);
        intensity.push_back(static_cast<unsigned short>(200 + k));
        times.push_back(kChunkStart[0] + 0.015 * k);
        fields.raw_intensity.push_back(static_cast<std::uint16_t>(50 + k));
        fields.range_m.push_back(1.0f);
        fields.incidence_deg.push_back(10.0f);
        fields.mark.push_back(0);
    }
    REQUIRE(exportLaz((dir / "scan_lio_0.laz").string(), points, intensity, times, 0.0, 0.0, 0.0, &fields));
    for (const bool reused : {false, true})
    {
        const SavedResult r = read_saved_result(dir, options, nullptr, logger);
        CHECK(r.overview_reused == reused);
        CHECK(r.normalized_reflectivity);
        int both = 0, alone = 0;
        for (const SavedPoint &p : r.cloud)
        {
            both += p.normalized == p.reflectivity + 150 ? 1 : 0;
            alone += p.normalized == p.reflectivity ? 1 : 0; // chunk 1 has the recorded one only
        }
        CHECK(both == 20);
        CHECK(alone == 20);
        Session session;
        show_saved_result(session, r);
        CHECK(session.normalized_reflectivity);
        CHECK(session.range(ColourMode::NormalizedReflectivity).high > 200.0f);
        CHECK(session.range(ColourMode::Reflectivity).high < 100.0f);
    }
}

TEST_CASE("saved result: the report of the places is written with the list, and again once a spot's passes are known")
{
    const fs::path dir = made_up_result("gui_places_report");
    const fs::path file = dir / "places_report.txt";
    const auto report = [&] {
        std::ifstream in(file, std::ios::binary);
        return std::string((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    };
    const auto has = [&](const std::string &part) { return report().find(part) != std::string::npos; };
    GuiViewModel model;
    ResultViewOptions options;
    options.overview_finest_cm = options.overview_coarsest_cm = 10.0f;
    model.result().set_result_view(options);
    REQUIRE(model.result().open_result(dir.string()) != 0);
    model.result().wait_for_result();
    RunView view;
    view.update(model);
    Session &session = view.result_session();
    PlaceMarks marks;
    // a frame as the window's: the marks, the full density, the report followed
    const auto frame = [&](const PlaceRequest &request) {
        marks.view(session, true);
        marks.apply(request, session, std::nullopt, model.result());
        PlaceMarks::ask_full_density(session, model.result());
        model.result().wait_for_sections();
        view.update(model);
        marks.follow_report(session, model.result());
    };
    std::vector<fs::path> before;
    for (const auto &e : fs::directory_iterator(dir))
        before.push_back(e.path());

    PlaceRequest saved;
    saved.places_changed = true;
    frame(saved);
    CHECK(fs::exists(dir / "places_to_check.json"));
    CHECK_FALSE(fs::exists(file)); // only found places: no mark of the user's

    PlaceRequest spot;
    spot.add_spot = SpotAt{Eigen::Vector3f(0.5f, 1.0f, 0.5f), 1.1};
    marks.view(session, true);
    REQUIRE(marks.apply(spot, session, std::nullopt, model.result()));
    CHECK(has("were not loaded")); // saved before its points are read
    frame(PlaceRequest());
    CHECK(has("Pass 1: 0:00 to 0:00, window 1"));
    CHECK_FALSE(has("were not loaded"));
    CHECK_FALSE(has(dir.parent_path().string())); // no path
    CHECK_FALSE(has(dir.parent_path().generic_string()));

    session.places.back().words = "the sign stands twice";
    frame(saved);
    CHECK(has("Note: the sign stands twice"));

    // its points unloaded and the list changed: the report keeps the passes (master review of 81532658)
    PlaceRequest unload;
    unload.unload_place = session.places.size() - 1;
    PlaceMarks::density(unload, session, model.result());
    session.places.front().words = "and here";
    frame(saved);
    CHECK(has("Note: and here"));
    CHECK(has("Pass 1: 0:00 to 0:00, window 1"));
    CHECK_FALSE(has("were not loaded"));

    // loaded again as far as another setting says: the report follows without a change of the list
    PlaceRequest again;
    again.reload_place = session.places.size() - 1;
    options.spot_detail_m = 0.3f;
    model.result().set_result_view(options);
    PlaceMarks::density(again, session, model.result());
    frame(PlaceRequest());
    CHECK(has("loaded only within 0.30 m"));
    options.spot_detail_m = 1.5f;
    model.result().set_result_view(options);
    PlaceMarks::density(again, session, model.result());
    frame(PlaceRequest());
    CHECK_FALSE(has("loaded only within"));
    CHECK(has("Pass 1: 0:00 to 0:00, window 1"));

    // opened again: nothing is written by looking
    std::ofstream(file, std::ios::binary) << "as it was";
    marks.forget();
    frame(PlaceRequest());
    CHECK(report() == "as it was");

    // the last mark deleted: the report says so
    PlaceRequest bin;
    bin.delete_place = session.places.size() - 1;
    frame(bin);
    CHECK(has("Places: " + std::to_string(session.places.size())));
    CHECK_FALSE(has("the sign stands twice"));
    for (const fs::path &path : before)
        CHECK(fs::exists(path));
    std::size_t files = 0;
    for (const auto &e : fs::directory_iterator(dir))
        files += e.path() != file && e.path().filename() != "places_to_check.json";
    CHECK(files == before.size()); // no other file, no temporary one left
}

TEST_CASE("saved result: why a result is not judged is told without the folder's path, in the report too")
{
    const fs::path dir = made_up_result("no_record_report", false);
    for (const fs::path &named : {dir, dir / ""})
    {
        NullLogger logger;
        const SavedResult r = read_saved_result(named, SavedResultOptions{0.01, 0.01, 1000}, nullptr, logger);
        CHECK(r.record_note.starts_with("no record in dmapper_saved_result_no_record_report"));
    }
    GuiViewModel model;
    REQUIRE(model.result().open_result(dir.string()) != 0);
    model.result().wait_for_result();
    RunView view;
    view.update(model);
    Session &session = view.result_session();
    PlaceMarks marks;
    marks.view(session, true);
    PlaceRequest spot;
    spot.add_spot = SpotAt{Eigen::Vector3f(0.5f, 1.0f, 0.5f), 1.1};
    REQUIRE(marks.apply(spot, session, std::nullopt, model.result()));
    const std::string report = read_places_report(dir);
    INFO(report);
    CHECK(report.find("dMapper: Not judged: no record in dmapper_saved_result_no_record_report") != std::string::npos);
    CHECK(report.find(dir.parent_path().string()) == std::string::npos);

    // a record that is partial names its file from the result's folder on
    fs::create_directories(dir / "record_1");
    NullLogger logger;
    const SavedResult partial = read_saved_result(dir, SavedResultOptions{0.01, 0.01, 1000}, nullptr, logger);
    CHECK(partial.record_note.find("is missing: a partial record") != std::string::npos);
    CHECK(partial.record_note.find(dir.parent_path().string()) == std::string::npos);

    // a result named from the working folder: only its own folder is cut from the message, nothing else in it
    const fs::path before = fs::current_path();
    fs::current_path(dir.parent_path());
    const SavedResult relative = read_saved_result(fs::path(".") / dir.filename(), SavedResultOptions{0.01, 0.01, 1000}, nullptr, logger);
    fs::current_path(before);
    CHECK(relative.record_note == partial.record_note);
}
