// Paths with any letter (the user, 2026-12-19: a folder named erdő was not found by dMapper-cmd, ő not being in the code
// page 1252): UTF-8 is the programs' code page (src/presentation/utf8.manifest), and so the narrow string of a path, the
// form the command line hands in and the whole program keeps, reaches the files. This test program has the same
// manifest.

#include <doctest/doctest.h>

#include "laz_export.h"
#include "recording_folder_source.h"
#include "run_reporting.h"
#include "toml_config_repository.h"

#include <Eigen/Core>

#include <cstdio>
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

#ifdef _WIN32
#include <windows.h>
#endif

namespace fs = std::filesystem;

namespace
{
struct QuietLogger : Logger
{
    void write(LogLevel, std::string_view) override {}
};

// the folder's name as UTF-8 bytes, as the command line hands it in: erdő (o with double acute, U+0151)
const std::string folder_name = "lidar_odometry_tests_erd\xC5\x91";

fs::path from_utf8(const std::string &text) { return fs::path(std::u8string(text.begin(), text.end())); }
} // namespace

TEST_CASE("utf8 paths: the program's code page is UTF-8")
{
#ifdef _WIN32
    CHECK(GetACP() == CP_UTF8); // the manifest is in this program (dmapper_utf8 in CMakeLists.txt)
#endif
    CHECK(fs::path(folder_name) == from_utf8(folder_name)); // a narrow string is read as UTF-8
}

TEST_CASE("utf8 paths: a cloud and the settings in a folder named erdő are written and read through the narrow string")
{
    const fs::path folder = fs::temp_directory_path() / from_utf8(folder_name);
    fs::remove_all(folder);
    fs::create_directories(folder);
    const std::string narrow = (fs::temp_directory_path() / fs::path(folder_name)).string();
    CHECK(fs::is_directory(narrow));

    // the LAZ through LASzip (the C runtime's fopen) both ways
    const std::string cloud = narrow + "/lidar0006.laz";
    REQUIRE(exportLaz(cloud, {{1.0, 0.5, 0.2}}, {10}, {1.0}));
    CHECK(fs::exists(folder / "lidar0006.laz"));
    QuietLogger logger;
    CHECK(load_point_cloud(cloud, false, 0.35, 25.0, Eigen::Vector3d::Zero(), logger).size() == 1);

    // the settings, with a path in them, through the TOML repository
    TomlConfigRepository repository;
    OdometryConfig config;
    RunPaths paths;
    paths.current_output_dir = narrow;
    REQUIRE(repository.save(narrow + "/params.toml", config, paths, GuiPreferences{}));
    CHECK(fs::exists(folder / "params.toml"));
    OdometryConfig read_config;
    RunPaths read_paths;
    GuiPreferences read_gui;
    REQUIRE(repository.load(narrow + "/params.toml", read_config, read_paths, read_gui));
    CHECK(read_paths.current_output_dir == narrow);
    fs::remove_all(folder);
}

#ifdef _WIN32
TEST_CASE("utf8 paths: dMapper-cmd beside this program names a folder erdő as it is, not erdo")
{
    // the command line's own manifest: its answer about a folder that does not exist names the folder as given
    wchar_t own[MAX_PATH];
    REQUIRE(GetModuleFileNameW(nullptr, own, MAX_PATH) > 0);
    const fs::path cmd = fs::path(own).parent_path() / "dMapper-cmd.exe";
    if (!fs::exists(cmd))
    {
        MESSAGE("dMapper-cmd.exe not built beside the tests: not checked");
        return;
    }
    const std::string missing = (fs::temp_directory_path() / fs::path(folder_name) / "no_result").string();
    const std::string command = "\"\"" + cmd.string() + "\" --probe report \"" + missing + "\" --params none.toml 2>&1\"";
    std::FILE *pipe = _wpopen(fs::path(std::u8string(command.begin(), command.end())).wstring().c_str(), L"r");
    REQUIRE(pipe != nullptr);
    std::string answer;
    char buffer[512];
    while (std::fgets(buffer, sizeof buffer, pipe))
        answer += buffer;
    _pclose(pipe);
    INFO(answer);
    CHECK(answer.find("lidar_odometry_tests_erd\xC5\x91") != std::string::npos);
    CHECK(answer.find("lidar_odometry_tests_erdo") == std::string::npos);
}
#endif
