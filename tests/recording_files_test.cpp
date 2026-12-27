#include <doctest/doctest.h>

#include "laz_export.h"
#include "recording_files.h"
#include "recording_folder_source.h"
#include "still_recording.h"

#include <algorithm>
#include <array>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace
{
struct NullLogger : Logger
{
    std::vector<std::string> messages;
    void write(LogLevel, std::string_view message) override { messages.emplace_back(message); }
};

// a fresh folder; pairing only looks at the names, so the files are never created
fs::path test_folder()
{
    const fs::path folder = fs::temp_directory_path() / "lidar_odometry_tests_recording";
    fs::create_directories(folder);
    return folder;
}

std::vector<std::string> names(const fs::path &folder, std::vector<std::string> files)
{
    for (auto &f : files)
        f = (folder / f).string();
    return files;
}
} // namespace

TEST_CASE("pair_recording_files takes a folder's one laz and one csv, and refuses two of each")
{
    const fs::path folder = test_folder();
    NullLogger logger;
    RecordingFiles files;
    // upper-case extension, an unrelated file
    REQUIRE(pair_recording_files(names(folder, {"lidar0001.LAZ", "imu0001.csv", "notes.txt"}), files, logger));
    CHECK(files.pair_count() == 1);
    CHECK(fs::path(files.laz[0]).filename() == "lidar0001.LAZ");
    CHECK(fs::path(files.csv[0]).filename() == "imu0001.csv");
    CHECK(files.folder == folder.string());

    logger.messages.clear();
    CHECK_FALSE(pair_recording_files(names(folder, {"lidar0002.laz", "imu0002.csv", "imu0001.csv", "lidar0001.LAZ", "notes.txt"}), files, logger));
    REQUIRE(logger.messages.size() == 1);
    CHECK(logger.messages[0] == "The folder holds 2 laz files and 2 csv files. A recording is "
                                "one laz and one IMU csv: keep each recording in a folder of its own.");
}

TEST_CASE("pair_recording_files refuses several laz files, also when a partner in the middle is missing")
{
    const fs::path folder = test_folder();
    NullLogger logger;
    RecordingFiles files;
    CHECK_FALSE(pair_recording_files(names(folder, {"lidar0001.laz", "lidar0002.laz", "lidar0003.laz", "imu0001.csv", "imu0003.csv"}), files, logger));
    REQUIRE(logger.messages.size() == 1);
    CHECK(logger.messages[0].find("3 laz files") != std::string::npos);
}

TEST_CASE("pair_recording_files refuses a second laz beside one csv, and a second csv beside one laz")
{
    const fs::path folder = test_folder();
    NullLogger logger;
    RecordingFiles files;
    CHECK_FALSE(pair_recording_files(names(folder, {"lidar0001.laz", "lidar0002.laz", "imu0001.csv"}), files, logger));
    CHECK_FALSE(pair_recording_files(names(folder, {"lidar0001.laz", "imu0001.csv", "imu0002.csv"}), files, logger));
    REQUIRE(logger.messages.size() == 2);
    CHECK(logger.messages[0].starts_with("The folder holds 2 laz files. "));
    CHECK(logger.messages[1].starts_with("The folder holds 2 csv files. "));
}

TEST_CASE("pair_recording_files needs at least two files and an existing folder")
{
    const fs::path folder = test_folder();
    NullLogger logger;
    RecordingFiles files;
    CHECK_FALSE(pair_recording_files(names(folder, {"lidar0001.laz"}), files, logger));
    CHECK_FALSE(pair_recording_files({}, files, logger));
    const fs::path missing = folder / "does_not_exist";
    CHECK_FALSE(pair_recording_files(names(missing, {"lidar0001.laz", "imu0001.csv"}), files, logger));
}

TEST_CASE("loading points: the xy filter drops points without a return, written as (0, 0, 0)")
{
    // some sensors write a missing return as a point at the origin; the inner xy filter must reject it
    const fs::path file = test_folder() / "origin_points.laz";
    const std::vector<Eigen::Vector3d> points = {{0.0, 0.0, 0.0}, {1.0, 0.5, 0.2}, {0.0, 0.0, 0.0}, {0.1, 0.1, 2.0}, {30.0, 0.0, 0.0}};
    REQUIRE(exportLaz(file.string(), points, {10, 20, 30, 40, 50}, {1.0, 1.1, 1.2, 1.3, 1.4}));
    NullLogger logger;
    const std::vector<Point3Di> loaded = load_point_cloud(file.string(), false, 0.35, 25.0, Eigen::Vector3d::Zero(), logger);
    // a run paused or cancelled while it is read: asked from the first point on, and the file is let go
    int asked = 0;
    CHECK(load_point_cloud(file.string(), false, 0.35, 25.0, Eigen::Vector3d::Zero(), logger, [&] { asked++; }).size() == loaded.size());
    CHECK(asked >= 1);
    CHECK_THROWS_AS(load_point_cloud(file.string(), false, 0.35, 25.0, Eigen::Vector3d::Zero(), logger, [] { throw RunCancelled(); }), RunCancelled);
    REQUIRE(loaded.size() == 1); // only (1, 0.5, 0.2): the origin and (0.1, 0.1) are inside 0.35 m, (30, 0) is beyond 25 m
    CHECK(loaded[0].point.x() == doctest::Approx(1.0).epsilon(1e-3));
    CHECK(loaded[0].point.y() == doctest::Approx(0.5).epsilon(1e-3));
    fs::remove(file);
}

TEST_CASE("load_imu scales the gyro as parsed, one rounding to float, axes at 1 untouched")
{
    // values as the Livox recorder writes them (17 significant digits)
    const std::vector<std::array<double, 3>> gyro = {{0.00301514565944672, -0.01316380687057972, -0.00219087721779943},
                                                     {-0.00337643921375275, 0.00707621872425079, -0.00645193504169583},
                                                     {0.51234567890123456, -1.2345678901234567, 2.3456789012345678}};
    const fs::path file = test_folder() / "imu_scale.csv";
    {
        std::ofstream out(file);
        out << "gyroX gyroY gyroZ accX accY accZ imuId timestamp timestampUnix\n";
        out << std::setprecision(17);
        for (std::size_t i = 0; i < gyro.size(); ++i)
            out << gyro[i][0] << " " << gyro[i][1] << " " << gyro[i][2] << " 0.1 0.2 0.97 0 " << (i + 1) * 2000000 << " "
                << 1794586153591994709LL + (long long)i * 2000000 << "\n";
    }
    NullLogger logger;
    const Imu plain = load_imu(file.string(), 0, logger);
    ImuCalibration calibration;
    calibration.gyro_scale = Eigen::Vector3d(1.0, 1.0, 1.004);
    const Imu scaled = load_imu(file.string(), 0, logger, calibration);
    REQUIRE(plain.size() == gyro.size());
    REQUIRE(scaled.size() == gyro.size());
    for (std::size_t i = 0; i < gyro.size(); ++i)
    {
        CHECK(plain[i].gyro.x() == static_cast<float>(gyro[i][0]));
        CHECK(plain[i].gyro.z() == static_cast<float>(gyro[i][2]));
        CHECK(scaled[i].gyro.x() == plain[i].gyro.x());
        CHECK(scaled[i].gyro.y() == plain[i].gyro.y());
        CHECK(scaled[i].gyro.z() == static_cast<float>(gyro[i][2] * 1.004));
        CHECK(scaled[i].acc == plain[i].acc);
        CHECK(scaled[i].timestamps == plain[i].timestamps);
    }
    fs::remove(file);
}

TEST_CASE("loading points: a file that is no point cloud ends with an error that names it")
{
    const fs::path file = test_folder() / "not_a_cloud.laz";
    std::ofstream(file, std::ios::binary) << "this is not a point cloud";
    NullLogger logger;
    std::string said;
    try
    {
        load_point_cloud(file.string(), false, 0.35, 25.0, Eigen::Vector3d::Zero(), logger);
    }
    catch (const std::runtime_error &e)
    {
        said = e.what();
    }
    CHECK(said.find("'not_a_cloud.laz' cannot be opened") != std::string::npos);
    fs::remove(file); // let go by the reader
    CHECK_FALSE(fs::exists(file));
}

TEST_CASE("loading points: a file that breaks off gives the points before the break, and says so")
{
    const fs::path folder = test_folder() / "breaks_off";
    fs::create_directories(folder);
    REQUIRE(write_still_recording(folder));
    const fs::path file = folder / "lidar0000.laz";
    NullLogger logger;
    std::string broken_off;
    const std::size_t whole = load_point_cloud(file.string(), false, 0.0, 100.0, Eigen::Vector3d::Zero(), logger, {}, &broken_off).size();
    CHECK(whole == 80000);
    CHECK(broken_off.empty());

    fs::resize_file(file, fs::file_size(file) / 2);
    const std::size_t part = load_point_cloud(file.string(), false, 0.0, 100.0, Eigen::Vector3d::Zero(), logger, {}, &broken_off).size();
    CHECK(part > 0);
    CHECK(part < whole);
    CHECK(broken_off == "The point cloud file 'lidar0000.laz' breaks off: " + std::to_string(part) +
                            " of its 80000 points could be read, and only they are processed.");
    CHECK(std::find(logger.messages.begin(), logger.messages.end(), broken_off) != logger.messages.end());

    // the recording's source keeps the sentence for the result
    RecordingFiles files;
    files.laz = {file.string()};
    files.csv = {(folder / "imu0000.csv").string()};
    RecordingFolderSource source(files);
    PointFilter filter;
    filter.xy_inner = 0.0;
    filter.xy_outer = 100.0;
    CHECK(source.problems().empty());
    CHECK(source.read_points(0, filter, logger).size() <= part);
    CHECK(source.problems() == std::vector<std::string>{broken_off});
    std::error_code ignored;
    fs::remove_all(folder, ignored);
}
