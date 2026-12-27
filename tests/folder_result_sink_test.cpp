#include <doctest/doctest.h>

#include "folder_result_sink.h"
#include "lidar_odometry.h"
#include "loop_closure_summary_json.h"
#include "memory_point_store.h"
#include "synthetic_recording.h"
#include "toml_config_repository.h"

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

namespace fs = std::filesystem;

TEST_CASE("FolderResultSink writes the chunk poses with full precision")
{
    // a chunk pose about a kilometre from the origin: with the stream's default 6 significant digits its translation
    // came back rounded to 1234.57 (5 mm off); it must round-trip exactly
    const fs::path folder = fs::temp_directory_path() / "lidar_odometry_tests_result_sink";
    fs::remove_all(folder);
    fs::create_directories(folder);
    TomlConfigRepository repository;
    synthetic::NullLogger logger;
    FolderResultSink sink(folder, repository, logger);

    Eigen::Affine3d pose = Eigen::Affine3d::Identity();
    pose.linear() = Eigen::AngleAxisd(0.123456789, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    pose.translation() = Eigen::Vector3d(1234.56789012, -987.654321098, 12.3456789);
    sink.chunk_poses({pose});

    for (const char *name : {"session_poses.mrp", "session_ini_poses.mri"})
    {
        std::ifstream in(folder / name);
        REQUIRE(in.good());
        std::string count, file_name;
        std::getline(in, count);
        std::getline(in, file_name);
        Eigen::Matrix<double, 3, 4> m;
        for (int r = 0; r < 3; r++)
            for (int c = 0; c < 4; c++)
                in >> m(r, c);
        CHECK(m.block<3, 3>(0, 0) == pose.linear());
        CHECK(m.col(3) == pose.translation());
    }
    fs::remove_all(folder);
}

TEST_CASE("FolderResultSink says which file could not be written, and a save that misses one says so")
{
    const fs::path dir = fs::temp_directory_path() / "lidar_odometry_tests_not_written";
    fs::remove_all(dir);
    // a folder in the place of a file: it cannot be written
    fs::create_directories(dir / "scan_lio_0.laz");
    synthetic::NullLogger logger;
    TomlConfigRepository repository;
    const std::vector<Eigen::Vector3d> points = {{0, 0, 0}, {1, 2, 3}};
    FolderResultSink sink(dir, repository, logger);
    REQUIRE(sink.begin());
    sink.chunk_cloud(1, points, {1, 2}, {0.5, 0.6}, nullptr);
    CHECK(sink.not_written().empty());
    sink.chunk_cloud(0, points, {1, 2}, {0.5, 0.6}, nullptr);
    CHECK(sink.not_written().find("scan_lio_0.laz") != std::string::npos);
    fs::create_directories(dir / "session.mjs");
    sink.session({});
    CHECK(sink.not_written().find("scan_lio_0.laz") != std::string::npos); // the first one is kept

    // a run whose points are gone from the store: the rest is saved, and it is named
    std::vector<Window> windows(1);
    windows[0].poses = {Eigen::Affine3d::Identity(), Eigen::Affine3d::Identity()};
    windows[0].timestamps = {{0.0, 0.0}, {0.1, 0.1}};
    windows[0].imu_angles = {Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero()};
    OdometryConfig config;
    config.normalize_reflectivity = false;
    MemoryPointStore store;
    FolderResultSink second(dir / "second", repository, logger);
    CHECK(save_result(windows, config, OdometryState{}, GuiPreferences{}, 0.0, second, store, logger) == "the points of window 1");
    CHECK(fs::exists(dir / "second" / "session.mjs"));
    fs::remove_all(dir);
}

TEST_CASE("FolderResultSink writes a folder named with an umlaut in UTF-8, and its parameters read back")
{
    // a recording folder with an umlaut could be picked from 2026-12-15 on (the user); its paths are kept in the code
    // page's string, and nlohmann refused them at dump (master review of 2909cd64), TOML is UTF-8
    // the name from its code point: this file is read in the code page without /utf-8 (master review of d9b8cb4c)
    const fs::path folder = fs::temp_directory_path() / fs::path(L"lidar_odometry_tests_result_sink_H\u00F6hle");
    fs::remove_all(folder);
    fs::create_directories(folder);
    TomlConfigRepository repository;
    synthetic::NullLogger logger;
    FolderResultSink sink(folder, repository, logger);

    SessionSummary summary;
    summary.chunk_count = 2;
    REQUIRE_NOTHROW(sink.session(summary));
    {
        std::ifstream in(folder / "session.mjs", std::ios::binary);
        const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        // every path field in UTF-8: the folder twice, the three pose files, the sizes, each chunk's file (2), and
        // neither the code page's byte nor a second encoding
        std::size_t found = 0;
        for (std::size_t at = text.find("H\xC3\xB6hle"); at != std::string::npos; at = text.find("H\xC3\xB6hle", at + 1))
            found++;
        CHECK(found >= 7);
        CHECK(text.find("H\xF6hle") == std::string::npos);
        CHECK(text.find("\xC3\x83") == std::string::npos);
    } // closed before the folder is removed

    OdometryConfig config;
    RunPaths paths;
    paths.current_output_dir = folder.string();
    paths.working_directory_preview = (folder / "preview").string();
    REQUIRE_NOTHROW(sink.parameters(config, paths, GuiPreferences{}));
    fs::path params;
    for (const fs::directory_entry &e : fs::directory_iterator(folder))
        if (e.path().extension() == ".toml")
            params = e.path();
    REQUIRE_FALSE(params.empty());
    OdometryConfig read_config;
    RunPaths read_paths;
    GuiPreferences read_gui;
    REQUIRE(repository.load(params.string(), read_config, read_paths, read_gui));
    CHECK(read_paths.current_output_dir == paths.current_output_dir);
    CHECK(read_paths.working_directory_preview == paths.working_directory_preview);
    fs::remove_all(folder);
}

TEST_CASE("the results file gives back the loop closure's outcome and edges; without the block or with a broken one it says so")
{
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "lidar_odometry_tests_loop_summary";
    std::filesystem::remove_all(folder);
    std::filesystem::create_directories(folder);
    const auto written = [&](const std::string &text)
    {
        std::ofstream(folder / "results.json", std::ios::binary) << text;
        return folder / "results.json";
    };
    std::string why;
    const LoopClosureSummary s{"applied", {{3, 14, false}, {2, 15, true}}};
    const std::optional<LoopClosureSummary> back = read_loop_closure_summary(written(nlohmann::json{{"loop_closure", loop_closure_summary_to_json(s)}}.dump()), why);
    REQUIRE(back);
    CHECK(why.empty());
    CHECK(back->applied());
    REQUIRE(back->edges.size() == 2);
    CHECK(back->edges[0].segment_i == 3);
    CHECK(back->edges[0].segment_j == 14);
    CHECK_FALSE(back->edges[0].cross_floor);
    CHECK(back->edges[1].cross_floor);

    CHECK_FALSE(read_loop_closure_summary(written("{\"elapsed_time_seconds\": 1.0}"), why)); // an older result
    CHECK(why.empty());
    CHECK_FALSE(read_loop_closure_summary(written("{\"loop_closure\": {\"outcome\": \"applied\"}}"), why));
    CHECK(why.find("results.json") != std::string::npos);
    std::filesystem::remove_all(folder);
}
