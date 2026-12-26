// Which scans of a dLidar can be fetched, and whether it is recording (src/application/remote_scans; change scan-downloader).

#include <doctest/doctest.h>

#include "memory_scanner.h"

#include <remote_scans.h>

namespace
{
MemoryScanner::Folder finished(const std::string &number, std::int64_t modified_s, const std::string &began = "1796640401000000000")
{
    return {modified_s,
            {{"lidar" + number + ".laz", std::string(300, 'l')},
             {"imu" + number + ".csv", std::string(20, 'i')},
             {"timing" + number + ".json", "{\"zero\": 1, \"epoch_offset_ns\": " + began + ", \"span_s\": 12}"},
             {"packets" + number + ".bin", std::string(500, 'p')},
             {"packetstate" + number + ".tsv", std::string(500, 's')}}};
}
} // namespace

TEST_CASE("remote scans: a finished scan gives its three files, the newest scan first, with when it began")
{
    MemoryScanner scanner;
    scanner.scans["a"] = finished("0001", 100);
    scanner.scans["Barlang bejárat"] = finished("0002", 200, "1796640999000000000");
    scanner.scans[".hidden"] = finished("0003", 300);
    const auto scans = list_scans(scanner, scanner.root);
    REQUIRE(scans.size() == 2);
    CHECK(scans[0].name == "Barlang bejárat");
    CHECK(scans[0].can_be_fetched());
    CHECK(scans[0].began_ns == 1796640999000000000);
    REQUIRE(scans[0].files.size() == 3);
    CHECK(scans[0].files[0].name == "timing0002.json");
    CHECK(scans[0].files[1] == RemoteFile{"imu0002.csv", 20});
    CHECK(scans[0].files[2] == RemoteFile{"lidar0002.laz", 300});
    CHECK(scans[0].bytes() == 320 + scans[0].files[0].size);
    CHECK(scans[1].name == "a");
}

TEST_CASE("remote scans: a scan that is recorded, interrupted or incomplete can't be fetched and says why")
{
    const RemoteEntry folder{"s", true, 0, 1};
    const auto file = [](const std::string &name) { return RemoteEntry{name, false, 10, 0}; };
    // the points' file is there until the scan is saved, also beside a finished LAZ
    CHECK_FALSE(judge_scan(folder, {file("lidar0001.laz"), file("imu0001.csv"), file("points_temp0001.bin")}).can_be_fetched());
    CHECK_FALSE(judge_scan(folder, {file("lidar0001.laz.tmp"), file("imu0001.csv")}).can_be_fetched());
    CHECK_FALSE(judge_scan(folder, {file("lidar0001.laz")}).can_be_fetched());
    CHECK_FALSE(judge_scan(folder, {}).can_be_fetched());
    CHECK_FALSE(judge_scan(folder, {file("lidar0001.laz"), file("imu0001.csv"), file("lidar0002.laz")}).can_be_fetched());
    // an old scan without a timing file, and one whose summary is not written yet, are whole
    const RemoteScan old = judge_scan(folder, {file("lidar0001.laz"), file("imu0001.csv")});
    CHECK(old.can_be_fetched());
    CHECK(old.files.size() == 2);
    CHECK_FALSE(old.began_ns);
}

TEST_CASE("remote scans: when a scan began is read from its timing file, or not at all")
{
    CHECK(began_of("{\n  \"epoch_offset_ns\" : 1796640401123456789,\n") == 1796640401123456789);
    CHECK_FALSE(began_of("{\"epoch_offset_ns\": null}"));
    CHECK_FALSE(began_of("{\"epoch_offset_ns\":"));
    CHECK_FALSE(began_of("{}"));
}

TEST_CASE("remote scans: a recording is seen while its files grow, until it is saved")
{
    MemoryScanner scanner;
    scanner.scans["old"] = finished("0001", 100);
    scanner.scans["left over"] = {50, {{"points_temp0000.bin", "xx"}}};
    RecordingWatch watch(scanner.root);
    CHECK_FALSE(watch.look(scanner, 0));
    CHECK_FALSE(watch.look(scanner, 3)); // the leftover does not grow
    auto &scan = scanner.scans["new"];
    scan = {200, {{"points_temp0002.bin", "x"}}};
    CHECK(watch.look(scanner, 13));
    scan.files["points_temp0002.bin"] = "xxx";
    CHECK(watch.look(scanner, 23));
    CHECK(watch.look(scanner, 33)); // saving has begun: nothing grows for a moment
    scan.files["lidar0002.laz.tmp"] = "l";
    scan.modified_s = 210;
    CHECK(watch.look(scanner, 80));
    scan = finished("0002", 220);
    CHECK_FALSE(watch.look(scanner, 90));
}

TEST_CASE("remote scans: a recording that is already going is seen at the second look, and one that broke off is let go")
{
    MemoryScanner scanner;
    scanner.scans["new"] = {200, {{"points_temp0002.bin", "x"}}};
    RecordingWatch watch(scanner.root);
    watch.look(scanner, 0);
    scanner.scans["new"].files["points_temp0002.bin"] = "xx";
    CHECK(watch.look(scanner, 3));
    CHECK(watch.look(scanner, 60));
    CHECK_FALSE(watch.look(scanner, 70)); // over a minute without growth
}

TEST_CASE("remote scans: a recording with the sensor covered is seen by its IMU file")
{
    MemoryScanner scanner;
    scanner.scans["new"] = {200, {{"points_temp0002.bin", "x"}, {"imu0002.csv", "i"}}};
    scanner.scans["old"] = finished("0001", 100);
    RecordingWatch watch(scanner.root);
    watch.look(scanner, 0);
    for (int k = 1; k <= 20; k++) // over three minutes in which no point comes
    {
        scanner.scans["new"].files["imu0002.csv"] += "i";
        CHECK(watch.look(scanner, 10.0 * k));
    }
    CHECK_FALSE(watch.look(scanner, 270)); // broken off
    scanner.scans["old"].files["imu0001.csv"] += "i"; // a finished one is not watched
    scanner.scans["old"].modified_s++;
    CHECK_FALSE(watch.look(scanner, 280));
}

TEST_CASE("remote scans: a look lists only the root and what changed")
{
    MemoryScanner scanner;
    for (int i = 0; i < 20; ++i)
        scanner.scans["scan " + std::to_string(i)] = finished("0001", i);
    RecordingWatch watch(scanner.root);
    watch.look(scanner, 0);
    scanner.listed.clear();
    CHECK_FALSE(watch.look(scanner, 10));
    CHECK(scanner.listed == std::vector<std::string>{scanner.root});
}
