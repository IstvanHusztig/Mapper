#include <doctest/doctest.h>

#include "laz_export.h"
#include "recording_files.h"
#include "recording_folder_source.h"
#include "still_recording.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <numeric>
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

TEST_CASE("load_imu: damaged lines are left out and named, the lines after them are read")
{
    const fs::path file = test_folder() / "imu_damaged.csv";
    // 100 lines (2 to 101 of the file), the gyro's x the line's number; the lines given are damaged
    const auto write = [&](const std::vector<std::pair<int, std::string>> &damaged)
    {
        std::ofstream out(file, std::ios::binary);
        out << "gyroX gyroY gyroZ accX accY accZ imuId timestamp timestampUnix\n";
        for (int i = 2; i <= 101; i++)
        {
            const auto d = std::find_if(damaged.begin(), damaged.end(), [&](const auto &p) { return p.first == i; });
            if (d != damaged.end())
                out << d->second;
            else
                out << i << " 0 0 0 0 1 0 " << i * 5000000 << " " << i * 5000000 << "\n";
        }
    };
    const auto numbers = [](const Imu &imu)
    {
        std::vector<int> n;
        for (const ImuSample &s : imu)
            n.push_back(static_cast<int>(s.gyro.x()));
        return n;
    };
    std::vector<int> all(100);
    std::iota(all.begin(), all.end(), 2);
    const auto without = [&](std::vector<int> left_out)
    {
        std::vector<int> n = all;
        std::erase_if(n, [&](int i) { return std::find(left_out.begin(), left_out.end(), i) != left_out.end(); });
        return n;
    };

    NullLogger logger;
    std::string said;
    write({});
    CHECK(numbers(load_imu(file.string(), 0, logger, {}, &said)) == all);
    CHECK(said.empty());

    write({{50, "50 0 0 0 0 1 0 2500#0000 250000000\n"}}); // one wrong character
    CHECK(numbers(load_imu(file.string(), 0, logger, {}, &said)) == without({50}));
    CHECK(said == "The IMU file 'imu_damaged.csv' is damaged: 1 of its 100 lines could not be read and was left out (line 50).");
    CHECK(std::find(logger.messages.begin(), logger.messages.end(), said) != logger.messages.end());

    write({{20, "20 0 0 0\n"}, {60, "60 0 0 0 0 1 0 300000000 300000000 7 7\n"}}); // values missing, and too many
    CHECK(numbers(load_imu(file.string(), 0, logger, {}, &said)) == without({20, 60}));
    CHECK(said == "The IMU file 'imu_damaged.csv' is damaged: 2 of its 100 lines could not be read and were left out (the first is line 20).");

    write({{101, "101 0 0 0 0"}}); // cut off in its last line
    CHECK(numbers(load_imu(file.string(), 0, logger, {}, &said)) == without({101}));
    CHECK(said.find("(line 101). Its last line is one of them: the file may end too early.") != std::string::npos);

    write({{30, "30 \"0 0 0 0 1 0 1500#0000 150000000\n"}}); // a quote is a wrong character like any other
    CHECK(numbers(load_imu(file.string(), 0, logger, {}, &said)) == without({30}));
    CHECK(said.find("(line 30).") != std::string::npos);
    fs::remove(file);
}

TEST_CASE("load_imu: a missing column is said as that, not as damaged lines")
{
    const fs::path file = test_folder() / "imu_column.csv";
    std::ofstream(file, std::ios::binary) << "gyroX gyroY accX accY accZ timestamp timestampUnix\n0 0 0 0 1 5000000 5000000\n";
    NullLogger logger;
    std::string said;
    CHECK(load_imu(file.string(), 0, logger, {}, &said).empty());
    CHECK(said == "The IMU file 'imu_column.csv' lacks one of the columns it needs: timestamp,timestampUnix,gyroX,gyroY,gyroZ,accX,accY,accZ");
    fs::remove(file);
}

TEST_CASE("load_imu: a whole file with Windows line ends is not called damaged where the parser's part ends inside one")
{
    // the parser reads parts of 10,000,000 bytes: here the first one ends between the two characters of a line's end
    constexpr std::size_t part = 10'000'000;
    const fs::path file = test_folder() / "imu_line_ends.csv";
    std::string text = "gyroX gyroY gyroZ accX accY accZ timestamp timestampUnix\r\n";
    std::size_t lines = 0;
    const auto line = [&](std::size_t zeros)
    {
        lines++;
        const std::string time = std::to_string(1'000'000'000 + 5'000'000 * lines);
        return "0." + std::string(zeros, '0') + " 0 0 0 0 1 " + time + " " + time + "\r\n";
    };
    while (text.size() + 200 < part)
        text += line(1);
    const std::size_t left = part + 1 - text.size(); // the line's CR is the part's last byte
    text += line(1);
    if (text.size() < part + 1) // lengthened by zeros behind the decimal point of its first value
        text.insert(part + 1 - left + 3, part + 1 - text.size(), '0');
    REQUIRE(text[part - 1] == '\r');
    REQUIRE(text[part] == '\n');
    for (int k = 0; k < 10; k++)
        text += line(1);
    std::ofstream(file, std::ios::binary) << text;

    NullLogger logger;
    std::string said;
    CHECK(load_imu(file.string(), 0, logger, {}, &said).size() == lines);
    CHECK(said.empty());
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

TEST_CASE("loading points: a file cut off at any place before or just after the start of its points gives an error or the points read")
{
    const fs::path folder = test_folder() / "cut_early";
    fs::create_directories(folder);
    REQUIRE(write_still_recording(folder));
    const fs::path whole = folder / "lidar0000.laz", cut = folder / "cut.laz";
    std::uint32_t points_start = 0;
    {
        std::ifstream in(whole, std::ios::binary);
        in.seekg(96); // the LAS header's offset to the point data
        in.read(reinterpret_cast<char *>(&points_start), sizeof(points_start));
    }
    REQUIRE(points_start > 227);
    REQUIRE(points_start < 2000);
    NullLogger logger;
    for (std::uint32_t size = 0; size < points_start + 100; size++)
    {
        CAPTURE(size);
        fs::copy_file(whole, cut, fs::copy_options::overwrite_existing);
        fs::resize_file(cut, size);
        std::string said;
        std::size_t read = 0;
        try
        {
            read = load_point_cloud(cut.string(), false, 0.0, 100.0, Eigen::Vector3d::Zero(), logger).size();
        }
        catch (const std::runtime_error &e)
        {
            said = e.what();
        }
        CHECK(read < 80000);
        if (size < points_start + 8)
            CHECK(said.find("'cut.laz' cannot be opened") != std::string::npos);
    }
    std::error_code ignored;
    fs::remove_all(folder, ignored);
}
