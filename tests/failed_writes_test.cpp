// A file that opens but whose last part can't be written, as on a disk that fills up at the last moment: its writer must
// say so. Windows refuses the write here because another handle holds the file's bytes locked; what is written is smaller
// than the stream's buffer, so the refusal comes only when the buffer is written out.
#ifdef _WIN32
#include <doctest/doctest.h>

#include "structures.h"
#include "toml_config_repository.h"
#include "window_record_file.h"

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#define NOMINMAX
#include <windows.h>

namespace fs = std::filesystem;

namespace
{
struct TestFolder
{
    fs::path path = fs::temp_directory_path() / "lidar_odometry_tests_failed_writes";
    TestFolder()
    {
        fs::remove_all(path);
        fs::create_directories(path);
    }
    ~TestFolder()
    {
        std::error_code ignored;
        fs::remove_all(path, ignored);
    }
};

// while it lives the file can be opened and emptied by others, but not written
class UnwritableFile
{
public:
    explicit UnwritableFile(const fs::path &file)
        : handle_(CreateFileW(file.c_str(), GENERIC_READ | GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE | FILE_SHARE_DELETE, nullptr,
                              OPEN_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr))
    {
        REQUIRE(handle_ != INVALID_HANDLE_VALUE);
        REQUIRE(LockFile(handle_, 0, 0, MAXDWORD, 0));
        // the known answer: opening and writing look fine, only the closing tells
        std::ofstream out(file, std::ios::binary);
        out << "x";
        REQUIRE(bool(out));
        out.close();
        REQUIRE_FALSE(bool(out));
    }
    ~UnwritableFile() { CloseHandle(handle_); }
    UnwritableFile(const UnwritableFile &) = delete;
    UnwritableFile &operator=(const UnwritableFile &) = delete;

private:
    HANDLE handle_;
};
} // namespace

TEST_CASE("failed writes: a parameters file that can't be opened or written is not reported as saved")
{
    const TestFolder folder;
    TomlConfigRepository repo;
    CHECK_FALSE(repo.save((folder.path / "no such folder" / "params.toml").string(), {}, {}, {}));

    const fs::path file = folder.path / "params.toml";
    {
        const UnwritableFile locked(file);
        CHECK_FALSE(repo.save(file.string(), {}, {}, {}));
    }
    CHECK(repo.save(file.string(), {}, {}, {}));
}

TEST_CASE("failed writes: a window's points that didn't reach the disk are not reported as saved")
{
    const TestFolder folder;
    const std::string file = (folder.path / "points.cache").string();
    const std::vector<Point3Di> points(3);
    const std::vector<double> values(3, 1.0);
    {
        const UnwritableFile locked(file);
        CHECK_FALSE(save_vector_data(file, points));
        CHECK_FALSE(save_vector_data(file, values));
    }
    CHECK(save_vector_data(file, points));
    CHECK(save_vector_data(file, values));
}

TEST_CASE("failed writes: a window record with a part that didn't reach the disk fails and names the file")
{
    const TestFolder folder;
    const WindowRecord record;
    std::string why;
    REQUIRE(write_window_record(folder.path, record, {}, why));
    for (const char *name : {"window_record.csv", "window_record_nodes.bin", "run_manifest.json.tmp"})
    {
        CAPTURE(name);
        const UnwritableFile locked(folder.path / name);
        why.clear();
        CHECK_FALSE(write_window_record(folder.path, record, {}, why));
        CHECK(why.find(name) != std::string::npos);
        CHECK_FALSE(fs::exists(folder.path / "run_manifest.json")); // without it the record counts as partial
    }
}
#endif
