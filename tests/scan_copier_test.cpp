// Copying a scan from dLidar to the PC (src/infrastructure/scan_copier; change scan-downloader).

#include <doctest/doctest.h>

#include "laz_export.h"
#include "memory_scanner.h"

#include <scan_copier.h>

#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>

namespace fs = std::filesystem;

namespace
{
std::string content(const fs::path &file)
{
    std::ifstream in(file, std::ios::binary);
    return {std::istreambuf_iterator<char>(in), {}};
}

// a scanner with one scan with a real LAZ, and an empty destination
struct Copying
{
    fs::path folder = fs::temp_directory_path() / "lidar_odometry_tests_scan_copier";
    fs::path destination = folder / "Letöltés";
    MemoryScanner scanner;
    std::string laz;

    Copying()
    {
        fs::remove_all(folder);
        fs::create_directories(destination);
        std::vector<Eigen::Vector3d> points;
        std::vector<double> times;
        for (int i = 0; i < 120000; ++i) // several LASzip chunks of 50000 points
        {
            points.emplace_back(0.001 * (i % 977), 0.002 * (i % 1013), 0.0005 * (i % 509));
            times.push_back(1e-5 * i);
        }
        const fs::path file = folder / "made.laz";
        REQUIRE(exportLaz(file.string(), points, std::vector<unsigned short>(points.size(), 7), times));
        laz = content(file);
        add("dLidar-scan-0007", "1796640401000000000");
    }
    ~Copying() { fs::remove_all(folder); }

    void add(const std::string &name, const std::string &began)
    {
        scanner.scans[name] = {100,
                               {{"lidar0007.laz", laz},
                                {"imu0007.csv", std::string(5000, 'i')},
                                {"timing0007.json", "{\"epoch_offset_ns\": " + began + "}"},
                                {"packets0007.bin", "diagnostics"}}};
    }
    RemoteScan scan(const std::string &name = "dLidar-scan-0007")
    {
        for (const RemoteScan &s : list_scans(scanner, scanner.root))
            if (s.name == name)
                return s;
        FAIL("no such scan");
        return {};
    }
    fs::path copy(const RemoteScan &s, const CopyHooks &hooks = {}) { return copy_scan(scanner, scanner.root, s, destination, hooks); }
    std::size_t folders() const { return static_cast<std::size_t>(std::distance(fs::directory_iterator(destination), fs::directory_iterator())); }
};

// after a power cut a file can have its size, but nothing in its last part
void empty_the_end(const fs::path &file, std::uint64_t bytes)
{
    const std::uint64_t size = fs::file_size(file);
    fs::resize_file(file, size - bytes);
    fs::resize_file(file, size); // zeros
}
} // namespace

TEST_CASE("scan copier: the three files arrive as they are on dLidar, and nothing else")
{
    Copying c;
    std::uint64_t reported = 0;
    const RemoteScan scan = c.scan();
    const fs::path copy = c.copy(scan, {[&](std::uint64_t bytes) { reported = bytes; }, {}});
    CHECK(copy == c.destination / "dLidar-scan-0007");
    CHECK(content(copy / "lidar0007.laz") == c.laz);
    CHECK(content(copy / "imu0007.csv") == std::string(5000, 'i'));
    CHECK(fs::exists(copy / "timing0007.json"));
    CHECK_FALSE(fs::exists(copy / "packets0007.bin"));
    CHECK(c.folders() == 1);
    CHECK(reported == scan.bytes());
}

TEST_CASE("scan copier: an interrupted copy goes on where it stopped, also when the scan was renamed on dLidar")
{
    Copying c;
    int reads = 0;
    const RemoteScan before = c.scan();
    c.scanner.before_read = [&] {
        if (++reads == 40)
            throw RemoteError(RemoteError::Kind::Lost, "Wi-Fi");
    };
    CHECK_THROWS_AS(c.copy(before), RemoteError);
    c.scanner.before_read = nullptr;
    CHECK(fs::exists(c.destination / "dLidar-scan-0007.part"));
    CHECK_FALSE(fs::exists(c.destination / "dLidar-scan-0007"));
    CHECK_FALSE(copy_already_there(before, c.destination));
    auto renamed = c.scanner.scans.extract("dLidar-scan-0007");
    renamed.key() = "Entrance";
    c.scanner.scans.insert(std::move(renamed));
    const RemoteScan scan = c.scan("Entrance");
    CHECK(bytes_to_copy(scan, c.destination) < scan.bytes());
    c.scanner.opened.clear();
    const fs::path copy = c.copy(scan, {.read_again = 1000});
    CHECK(copy == c.destination / "Entrance");
    CHECK(content(copy / "lidar0007.laz") == c.laz);
    REQUIRE(c.scanner.opened.size() == 1); // the small files were whole
    CHECK_FALSE(c.scanner.opened.front().ends_with("@0"));
    CHECK(c.folders() == 1);
}

TEST_CASE("scan copier: what a power cut left empty at the end of an interrupted copy is read again")
{
    Copying c;
    const RemoteScan scan = c.scan();
    int reads = 0;
    c.scanner.before_read = [&] {
        if (++reads == 60)
            throw RemoteError(RemoteError::Kind::Lost, "Wi-Fi");
    };
    CHECK_THROWS_AS(c.copy(scan), RemoteError);
    c.scanner.before_read = nullptr;
    const fs::path part = c.destination / "dLidar-scan-0007.part";
    REQUIRE(fs::file_size(part / "lidar0007.laz") > 20000);
    empty_the_end(part / "lidar0007.laz", 9000);
    CHECK(bytes_to_copy(scan, c.destination, 10000) == bytes_to_copy(scan, c.destination, 0) + 10000);
    c.scanner.opened.clear();
    const fs::path copy = c.copy(scan, {.read_again = 10000});
    CHECK(content(copy / "lidar0007.laz") == c.laz);
    CHECK_FALSE(c.scanner.opened.front().ends_with("@0")); // not all of it
}

TEST_CASE("scan copier: a copy interrupted again and again never has less than before, and arrives")
{
    Copying c;
    const RemoteScan scan = c.scan();
    const fs::path laz = c.destination / "dLidar-scan-0007.part" / "lidar0007.laz";
    int left = 0;
    c.scanner.before_read = [&] {
        if (left-- == 0)
            throw RemoteError(RemoteError::Kind::Lost, "Wi-Fi");
    };
    left = 40;
    CHECK_THROWS_AS(c.copy(scan), RemoteError);
    const std::uint64_t first = fs::file_size(laz);
    REQUIRE(first > 10000);
    for (const int parts : {0, 3, 3}) // each time less than what is read again
    {
        left = parts;
        CHECK_THROWS_AS(c.copy(scan, {.read_again = 10000}), RemoteError);
        CHECK(fs::file_size(laz) == first);
    }

    // in one program it goes on exactly where the connection was lost
    WrittenHere written;
    const CopyHooks hooks{.read_again = 10000, .written = &written};
    std::uint64_t to_copy = bytes_to_copy(scan, c.destination, 10000, &written);
    CHECK(to_copy == scan.bytes() - (fs::file_size(laz) - 10000) - scan.files[0].size - scan.files[1].size);
    for (int start = 0; start < 5; ++start)
    {
        left = 3; // of 1000 bytes
        CHECK_THROWS_AS(c.copy(scan, hooks), RemoteError);
        const std::uint64_t now = bytes_to_copy(scan, c.destination, 10000, &written);
        CHECK(now == to_copy - 3000);
        to_copy = now;
    }
    c.scanner.before_read = nullptr;
    CHECK(content(c.copy(scan, hooks) / "lidar0007.laz") == c.laz);
}

TEST_CASE("scan copier: only what is forced to the disk counts as written, also after an interruption")
{
    Copying c;
    const RemoteScan scan = c.scan();
    WrittenHere written;
    const fs::path laz = c.destination / "dLidar-scan-0007.part" / "lidar0007.laz";
    int reads = 0;
    c.scanner.before_read = [&] {
        if (written.contains(laz) && fs::file_size(laz) > 0)
        {
            CHECK(written.at(laz) == 0); // under 32 MB nothing is forced yet
            if (++reads == 20)
                throw RemoteError(RemoteError::Kind::Lost, "Wi-Fi");
        }
    };
    CHECK_THROWS_AS(c.copy(scan, {.written = &written}), RemoteError);
    REQUIRE(reads == 20);
    REQUIRE(written.contains(laz));
    CHECK(written.at(laz) == fs::file_size(laz)); // forced when the copy was interrupted
    c.scanner.before_read = nullptr;
    CHECK(content(c.copy(scan, {.written = &written}) / "lidar0007.laz") == c.laz);
}

TEST_CASE("scan copier: what is read again needs no more room on the disk")
{
    Copying c;
    const RemoteScan scan = c.scan();
    CHECK(room_needed(scan, c.destination) == scan.bytes());
    int reads = 0;
    c.scanner.before_read = [&] {
        if (++reads == 40)
            throw RemoteError(RemoteError::Kind::Lost, "Wi-Fi");
    };
    CHECK_THROWS_AS(c.copy(scan), RemoteError);
    c.scanner.before_read = nullptr;
    const std::uint64_t there = fs::file_size(c.destination / "dLidar-scan-0007.part" / "lidar0007.laz");
    CHECK(room_needed(scan, c.destination) == scan.files.back().size - there);
    CHECK(bytes_to_copy(scan, c.destination) == scan.files.back().size); // under 64 MB: all of it is read again
    c.copy(scan);
    CHECK(room_needed(scan, c.destination) == 0);
}

TEST_CASE("scan copier: a small file whose copy was the last thing done is copied anew")
{
    Copying c;
    const RemoteScan scan = c.scan();
    const fs::path copy = c.copy(scan);
    const fs::path part = c.destination / "dLidar-scan-0007.part";
    fs::rename(copy, part);
    fs::remove(part / "lidar0007.laz");
    empty_the_end(part / "imu0007.csv", 4000);
    CHECK(content(c.copy(scan) / "imu0007.csv") == std::string(5000, 'i'));
}

TEST_CASE("scan copier: a point cloud whole by its size but without its end is copied again by the next Start")
{
    Copying c;
    const RemoteScan scan = c.scan();
    const fs::path part = c.destination / "dLidar-scan-0007.part";
    fs::rename(c.copy(scan), part);
    empty_the_end(part / "lidar0007.laz", 2000);
    CHECK_THROWS_AS(c.copy(scan, {.read_again = 0}), CopyError);
    CHECK_FALSE(copy_already_there(scan, c.destination));
    CHECK(content(c.copy(scan, {.read_again = 0}) / "lidar0007.laz") == c.laz);
}

TEST_CASE("scan copier: a scan already there is not copied again, and another of the same name overwrites nothing")
{
    Copying c;
    const RemoteScan scan = c.scan();
    const fs::path first = c.copy(scan);
    c.scanner.opened.clear();
    CHECK(copy_already_there(scan, c.destination) == first);
    CHECK(bytes_to_copy(scan, c.destination) == 0);
    CHECK(c.copy(scan) == first);
    CHECK(c.scanner.opened.empty());
    c.add("dLidar-scan-0007", "1796649999000000000"); // another recording: the card was written anew
    const RemoteScan other = c.scan();
    CHECK_FALSE(copy_already_there(other, c.destination));
    CHECK(c.copy(other) == c.destination / "dLidar-scan-0007 (2)");
    CHECK(content(first / "timing0007.json") != content(c.destination / "dLidar-scan-0007 (2)" / "timing0007.json"));
}

TEST_CASE("scan copier: a point cloud cut off on dLidar is found and gets no final folder")
{
    Copying c;
    c.laz.resize(c.laz.size() / 2);
    c.add("dLidar-scan-0007", "1796640401000000000");
    CHECK_THROWS_AS(c.copy(c.scan()), CopyError);
    CHECK_FALSE(fs::exists(c.destination / "dLidar-scan-0007"));
}

TEST_CASE("scan copier: the checkpoint can end a copy, which leaves only its part")
{
    Copying c;
    struct Stopped
    {
    };
    const RemoteScan scan = c.scan();
    CHECK_THROWS_AS(c.copy(scan, {{}, [] { throw Stopped{}; }}), Stopped);
    CHECK_FALSE(copy_already_there(scan, c.destination));
    CHECK(fs::exists(c.copy(scan) / "lidar0007.laz"));
}

TEST_CASE("scan copier: dLidar's names become folder names that Windows takes")
{
    CHECK(safe_folder_name("dLidar-scan-0007") == "dLidar-scan-0007");
    CHECK(safe_folder_name("Barlang bejárat") == "Barlang bejárat");
    CHECK(safe_folder_name("a:b*c?\"<>|\\/d") == "a_b_c_______d");
    CHECK(safe_folder_name("entrance. ") == "entrance");
    CHECK(safe_folder_name("..") == "scan");
    CHECK(safe_folder_name("con") == "_con");
    CHECK(safe_folder_name("Com1.old") == "_Com1.old");
    CHECK(safe_folder_name("combine") == "combine");
    CHECK(safe_folder_name("x.part") == "x.part_");
}
