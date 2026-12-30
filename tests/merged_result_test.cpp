// Two saved results joined into one (merged_result.h), on made-up results: read back by the loader every result uses.

#include <doctest/doctest.h>

#include "laz_export.h"
#include "merged_result.h"
#include "place_notes_file.h"
#include "run_result_folder.h"
#include "saved_result.h"
#include "saved_result_folder.h"
#include "window_record_file.h"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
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

    class Warnings : public Logger
    {
    public:
        int count = 0;
        void write(LogLevel level, std::string_view) override { count += level == LogLevel::Warning; }
    };

    constexpr double PI = 3.14159265358979323846;

    struct Folder
    {
        fs::path path;
        explicit Folder(const std::string &name) : path(fs::temp_directory_path() / ("dmapper_merge_" + name))
        {
            fs::remove_all(path);
            fs::create_directories(path);
        }
        ~Folder()
        {
            std::error_code ignored;
            fs::remove_all(path, ignored);
        }
    };

    // the merge of the tests: a quarter turn, 20 m along x and 3 m up
    Eigen::Affine3d known_move()
    {
        return Eigen::Translation3d(20, 0, 3) * Eigen::AngleAxisd(PI / 2, Eigen::Vector3d::UnitZ()) * Eigen::Affine3d::Identity();
    }

    // one chunk and window per entry of `x`: nodes every 0.1 s from 1.0 s on, walking along x; a cloud of 20 points a chunk,
    // with the reflectivity's extra fields (unless not wanted); a record, one marked spot and one found place
    void make_result(const fs::path &folder, int chunks, const std::string &sha, bool with_fields = true)
    {
        fs::create_directories(folder);
        std::ofstream mrp(folder / "session_poses.mrp");
        mrp << chunks << "\n";
        WindowRecord record;
        record.n_windows = chunks;
        record.recording = {{"lidar", "scan.laz", 100, sha}};
        std::vector<Eigen::Vector3d> all;
        std::vector<unsigned short> all_intensity;
        std::vector<double> all_times;
        ReflectivityFields fields;
        for (int c = 0; c < chunks; c++)
        {
            mrp << "scan_lio_" << c << ".laz\n1 0 0 " << 5 * c << "\n0 1 0 0\n0 0 1 0\n0 0 0 1\n";
            std::ofstream trajectory(folder / ("trajectory_lio_" + std::to_string(c) + ".csv"));
            trajectory << "header\n";
            WindowRecordRow row;
            row.window = c;
            row.first_time_s = 1.0 + c;
            row.last_time_s = 1.3 + c;
            row.nodes = 4;
            row.handoff_done = true;
            for (int k = 0; k < 4; k++)
            {
                trajectory << std::llround((1.0 + c + 0.1 * k) * 1e9) << " 1 0 0 " << k << " 0 1 0 0 0 0 1 0 1794565125506232832 0 0 0\n";
                row.poses.push_back(Eigen::Affine3d(Eigen::Translation3d(5 * c + k, 0, 0)));
            }
            record.rows.push_back(row);
            std::vector<Eigen::Vector3d> points;
            std::vector<unsigned short> intensity;
            std::vector<double> times;
            fields = {};
            for (int k = 0; k < 20; k++)
            {
                points.emplace_back(0.2 * k, 1.0, 0.5);
                intensity.push_back(static_cast<unsigned short>(100 + k));
                times.push_back(1.0 + c + 0.015 * k);
                fields.raw_intensity.push_back(static_cast<unsigned short>(200 + k));
                fields.range_m.push_back(2.0f);
                fields.incidence_deg.push_back(10.0f);
                fields.mark.push_back(0);
                all.push_back(points.back() + Eigen::Vector3d(5 * c, 0, 0));
                all_intensity.push_back(intensity.back());
                all_times.push_back(times.back());
            }
            REQUIRE(exportLaz((folder / ("scan_lio_" + std::to_string(c) + ".laz")).string(), points, intensity, times, 0, 0, 0, with_fields ? &fields : nullptr));
        }
        ReflectivityFields merged;
        for (std::size_t k = 0; k < all.size(); k++)
        {
            merged.raw_intensity.push_back(static_cast<unsigned short>(200 + k % 20));
            merged.range_m.push_back(2.0f);
            merged.incidence_deg.push_back(10.0f);
            merged.mark.push_back(0);
        }
        REQUIRE(exportLaz((folder / "scan_lio_merged.laz").string(), all, all_intensity, all_times, 0, 0, 0, with_fields ? &merged : nullptr));
        std::string why;
        REQUIRE(write_window_record(folder / "record_test", record, OdometryConfig{}, why));
        PlaceNotes notes;
        PlaceNote found, spot;
        found.id = "P1-1";
        found.title = "found";
        found.first_window = found.last_window = 1;
        spot.id = "A1";
        spot.title = "rock";
        spot.added = true;
        spot.first_window = spot.last_window = 1;
        spot.time_s = 1.1;
        spot.spot = {2.0, 1.0, 0.5};
        spot.analysis.emplace().passes = {{1.0, 1.3}};
        notes.places = {found, spot};
        REQUIRE(write_place_notes(folder, notes).empty());
    }

    MergeRequest request_of(const fs::path &first, const fs::path &second, const fs::path &out)
    {
        MergeRequest request;
        request.first = first;
        request.second = second;
        request.out = out;
        request.fit.second_in_first = known_move();
        return request;
    }

    void merge(const MergeRequest &request)
    {
        NullLogger logger;
        std::size_t done = 0, of = 1;
        write_merged_result(request, nullptr, [&](std::size_t d, std::size_t n) { done = d, of = n; }, logger);
        CHECK(done == of);
    }

    SavedResult load(const fs::path &folder)
    {
        NullLogger logger;
        return read_saved_result(folder, SavedResultOptions{}, nullptr, logger);
    }
}

TEST_CASE("merged result: read as any other, the second cloud moved, after the first in time, its windows and marks numbered on")
{
    Folder work("read");
    make_result(work.path / "a", 2, "aa");
    make_result(work.path / "b", 3, "bb");
    merge(request_of(work.path / "a", work.path / "b", work.path / "m"));
    CHECK_FALSE(fs::exists(work.path / "m_running"));

    const SavedResult m = load(work.path / "m");
    REQUIRE(m.trajectory.size() == 20);
    CHECK(m.trajectory[7].time_s == doctest::Approx(2.3));
    CHECK(m.trajectory[8].time_s == doctest::Approx(2.3 + merge_gap_s)); // the first node of the second
    CHECK((m.trajectory[8].pose.translation() - Eigen::Vector3d(20, 0, 3)).norm() < 1e-9);
    CHECK((m.trajectory[9].pose.translation() - Eigen::Vector3d(20, 1, 3)).norm() < 1e-9); // walked along x, now along y
    CHECK(m.points_read == 100);
    CHECK(m.coverage.empty());
    CHECK(m.normalized_reflectivity);
    REQUIRE(m.windows.size() == 5);
    CHECK(m.windows[2].window == 3);
    CHECK(m.windows[2].first_time_s == doctest::Approx(2.3 + merge_gap_s));
    REQUIRE(m.windows[2].last_position);
    CHECK((*m.windows[2].last_position - Eigen::Vector3d(20, 3, 3)).norm() < 1e-9);

    REQUIRE(m.place_notes);
    const std::vector<PlaceNote> &places = m.place_notes->places;
    REQUIRE(places.size() == 4);
    CHECK(places[2].id == "P3-3");
    CHECK(places[3].id == "A2");
    CHECK(places[3].first_window == 3);
    CHECK(*places[3].time_s == doctest::Approx(1.1 + 1.3 + merge_gap_s));
    REQUIRE(places[3].analysis);
    CHECK(places[3].analysis->passes[0][0] == doctest::Approx(1.0 + 1.3 + merge_gap_s));
    CHECK((*places[3].spot)[0] == doctest::Approx(19.0)); // (2, 1, 0.5) turned to (-1, 2, 0.5) and moved
    CHECK((*places[3].spot)[1] == doctest::Approx(2.0));
    CHECK((*places[3].spot)[2] == doctest::Approx(3.5));
}

TEST_CASE("merged result: every point of the second cloud lies where the move puts it, its fields kept, in the merged cloud too")
{
    Folder work("points");
    make_result(work.path / "a", 2, "aa");
    make_result(work.path / "b", 1, "bb");
    merge(request_of(work.path / "a", work.path / "b", work.path / "m"));
    const std::vector<SavedPoint> own = FullDensityReader(work.path / "b").read(0, nullptr), moved = FullDensityReader(work.path / "m").read(2, nullptr);
    REQUIRE(own.size() == 20);
    REQUIRE(moved.size() == 20);
    for (std::size_t k = 0; k < own.size(); k++)
    {
        CHECK((moved[k].position.cast<double>() - known_move() * own[k].position.cast<double>()).norm() < 1e-4);
        CHECK(moved[k].time_s == doctest::Approx(own[k].time_s + 1.3 + merge_gap_s));
        CHECK(moved[k].normalized == own[k].normalized);
        CHECK(moved[k].reflectivity == 200 + k);
    }
    // the merged cloud read as if it were a chunk of a result with one
    fs::create_directories(work.path / "all");
    fs::copy_file(work.path / "m" / "scan_lio_merged.laz", work.path / "all" / "scan_lio_0.laz");
    fs::copy_file(work.path / "a" / "trajectory_lio_0.csv", work.path / "all" / "trajectory_lio_0.csv");
    std::ofstream(work.path / "all" / "session_poses.mrp") << "1\nscan_lio_0.laz\n1 0 0 0\n0 1 0 0\n0 0 1 0\n0 0 0 1\n";
    const std::vector<SavedPoint> all = FullDensityReader(work.path / "all").read(0, nullptr);
    REQUIRE(all.size() == 60);
    CHECK((all[20].position - Eigen::Vector3f(5.0f, 1.0f, 0.5f)).norm() < 1e-4f);
    for (std::size_t k = 0; k < 20; k++)
        CHECK((all[40 + k].position - moved[k].position).norm() < 3e-4f);
    CHECK(all[40].reflectivity == 200);
}

TEST_CASE("merged result: merged again with a third one; the two it was made from are untouched")
{
    Folder work("again");
    for (const char *name : {"a", "b", "c"})
        make_result(work.path / name, 1, name);
    const auto written = fs::last_write_time(work.path / "a" / "scan_lio_0.laz");
    merge(request_of(work.path / "a", work.path / "b", work.path / "ab"));
    merge(request_of(work.path / "ab", work.path / "c", work.path / "abc"));
    const SavedResult m = load(work.path / "abc");
    CHECK(m.windows.size() == 3);
    CHECK(m.points_read == 60);
    CHECK(m.trajectory.back().time_s == doctest::Approx(1.3 + 2 * (0.3 + merge_gap_s)));
    REQUIRE(m.place_notes);
    CHECK(m.place_notes->places.size() == 6);
    CHECK(fs::last_write_time(work.path / "a" / "scan_lio_0.laz") == written);

    WindowRecord record;
    WindowRecordManifest manifest;
    fs::path folder;
    std::string why;
    REQUIRE(find_window_record(work.path / "abc", folder, why));
    REQUIRE(read_window_record(folder, record, manifest, why));
    CHECK(record.end == RecordEnd::merged);
    CHECK(record.recording.size() == 3);
}

TEST_CASE("merged result: a cancelled or failed merge leaves nothing, a folder that is there is not written over")
{
    Folder work("cancel");
    make_result(work.path / "a", 1, "aa");
    make_result(work.path / "b", 1, "bb");
    NullLogger logger;
    std::atomic<bool> cancel{true};
    const auto nothing = [](std::size_t, std::size_t) {};
    CHECK_THROWS(write_merged_result(request_of(work.path / "a", work.path / "b", work.path / "m"), &cancel, nothing, logger));
    CHECK_FALSE(fs::exists(work.path / "m"));
    CHECK_FALSE(fs::exists(work.path / "m_running"));
    CHECK_THROWS(write_merged_result(request_of(work.path / "a", work.path / "b", work.path / "a"), nullptr, nothing, logger));
    CHECK(fs::exists(work.path / "a" / "scan_lio_0.laz"));
    CHECK(next_merged_result(work.path / "a").filename() == "merged_result_0");
    fs::create_directories(work.path / "merged_result_0");
    CHECK(next_merged_result(work.path / "a").filename() == "merged_result_1");
}

TEST_CASE("merged result: a cloud cut off before its first point is refused by name, by the loader and by the merge")
{
    Folder work("cut");
    make_result(work.path / "a", 1, "aa");
    make_result(work.path / "b", 1, "bb");
    NullLogger logger;
    const auto nothing = [](std::size_t, std::size_t) {};
    const auto said_by = [](const auto &action) -> std::string {
        try
        {
            action();
        }
        catch (const std::exception &e)
        {
            return e.what();
        }
        return {};
    };
    for (const char *name : {"scan_lio_0.laz", "scan_lio_merged.laz"})
    {
        CAPTURE(std::string(name));
        const fs::path cloud = work.path / "b" / name, whole = work.path / "whole.laz";
        fs::copy_file(cloud, whole, fs::copy_options::overwrite_existing);
        std::uint32_t points_start = 0;
        {
            std::ifstream in(whole, std::ios::binary);
            in.seekg(96); // the LAS header's offset to the point data
            in.read(reinterpret_cast<char *>(&points_start), sizeof(points_start));
        }
        REQUIRE(points_start > 227);
        REQUIRE(points_start + 8 < fs::file_size(whole));
        for (const std::uint32_t size : {points_start - 1, points_start, points_start + 7})
        {
            CAPTURE(size);
            fs::copy_file(whole, cloud, fs::copy_options::overwrite_existing);
            fs::resize_file(cloud, size);
            if (std::string(name) == "scan_lio_0.laz") // the loader reads the chunks' clouds only
                CHECK(said_by([&] { load(work.path / "b"); }).find(name) != std::string::npos);
            CHECK(said_by([&] { write_merged_result(request_of(work.path / "a", work.path / "b", work.path / "m"), nullptr, nothing, logger); }).find(name) !=
                  std::string::npos);
            CHECK_FALSE(fs::exists(work.path / "m"));
        }
        fs::copy_file(whole, cloud, fs::copy_options::overwrite_existing);
    }
    merge(request_of(work.path / "a", work.path / "b", work.path / "m")); // whole again: merged
}

TEST_CASE("merged result: two results whose points have different fields are joined without the merged cloud, and the log says so")
{
    Folder work("fields");
    make_result(work.path / "a", 1, "aa");
    make_result(work.path / "b", 2, "bb", false);
    Warnings log;
    std::size_t done = 0, of = 1;
    write_merged_result(request_of(work.path / "a", work.path / "b", work.path / "m"), nullptr, [&](std::size_t d, std::size_t n) { done = d, of = n; }, log);
    CHECK(done == of);
    CHECK(log.count == 1);
    CHECK_FALSE(fs::exists(work.path / "m" / "scan_lio_merged.laz"));
    CHECK(load(work.path / "m").points_read == 60);
}

TEST_CASE("merged result: poses or a session file that cannot be written fail the merge, and nothing is left")
{
    Folder work("poses");
    make_result(work.path / "a", 1, "aa");
    make_result(work.path / "b", 1, "bb");
    NullLogger logger;
    for (const char *name : {"session_ini_poses.mri", "session_poses.mrp", "session.mjs"})
    {
        CAPTURE(name);
        // a folder where the file belongs, made while the clouds are written: the file cannot be opened
        const auto block = [&](std::size_t, std::size_t) { fs::create_directories(work.path / "m_running" / name); };
        CHECK_THROWS(write_merged_result(request_of(work.path / "a", work.path / "b", work.path / "m"), nullptr, block, logger));
        CHECK_FALSE(fs::exists(work.path / "m"));
        CHECK_FALSE(fs::exists(work.path / "m_running"));
    }
}
