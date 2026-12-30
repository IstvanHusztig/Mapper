#include <doctest/doctest.h>

#include "toml_config_repository.h"

#include <dmapper_version.h>

#include <filesystem>
#include <fstream>

namespace fs = std::filesystem;

TEST_CASE("TomlConfigRepository saves and loads the settings")
{
    TomlConfigRepository repo;
    const fs::path file = fs::temp_directory_path() / "lidar_odometry_tests_repository.toml";

    SUBCASE("defaults")
    {
        OdometryConfig config;
        RunPaths paths;
        GuiPreferences gui;
        REQUIRE(repo.save(file.string(), config, paths, gui));

        OdometryConfig loaded;
        loaded.decimation = 123.0;
        RunPaths loaded_paths;
        GuiPreferences loaded_gui;
        REQUIRE(repo.load(file.string(), loaded, loaded_paths, loaded_gui));
        CHECK(loaded.decimation == config.decimation);
        CHECK(loaded.nr_iter == config.nr_iter);
        CHECK(loaded.use_loop_closure == config.use_loop_closure);
    }

    SUBCASE("changed values of each kind")
    {
        OdometryConfig config;
        config.use_loop_closure = !config.use_loop_closure; // bool
        config.nr_iter = 77;                                // int
        config.decimation = 0.0625;                         // double
        config.config_version = "test-version";             // string
        config.software_version = "9.9.9";                  // replaced by the build's version on loading
        RunPaths paths;
        paths.current_output_dir = "out_dir";
        paths.working_directory_preview = "preview_dir";
        GuiPreferences gui;
        gui.clear_color[0] = 0.25f;
        REQUIRE(repo.save(file.string(), config, paths, gui));

        OdometryConfig loaded;
        RunPaths loaded_paths;
        GuiPreferences loaded_gui;
        REQUIRE(repo.load(file.string(), loaded, loaded_paths, loaded_gui));
        CHECK(loaded.use_loop_closure == config.use_loop_closure);
        CHECK(loaded.nr_iter == 77);
        CHECK(loaded.decimation == 0.0625);
        CHECK(loaded.config_version == "test-version");
        CHECK(loaded.software_version == dmapper_version());
        CHECK(loaded_paths.current_output_dir == "out_dir");
        CHECK(loaded_paths.working_directory_preview == "preview_dir");
        CHECK(loaded_gui.clear_color[0] == 0.25f);
    }

    SUBCASE("the version a file was written for")
    {
        const auto warning_of = [&](const std::string &version) {
            std::ofstream(file, std::ios::binary) << "[version_info]\nsoftware_version = \"" << version << "\"\nconfig_version = \"1.0\"\nbuild_date = \"\"\n";
            return repo.version_warning(file.string());
        };
        CHECK(warning_of(dmapper_version()).empty());
        const std::string older = warning_of("0.1.0");
        CHECK(older.find("0.1.0") != std::string::npos);
        CHECK(older.find(dmapper_version()) != std::string::npos);
    }

    SUBCASE("a background colour in whole numbers is read, one that is no number is refused")
    {
        const auto load_colour = [&](const std::string &colour, GuiPreferences &gui) {
            std::ofstream(file, std::ios::binary) << "[misc]\nclear_color = " << colour << "\n";
            OdometryConfig config;
            RunPaths paths;
            return repo.load(file.string(), config, paths, gui);
        };
        GuiPreferences gui;
        REQUIRE(load_colour("[0, 1, 0.5, 1]", gui));
        CHECK(gui.clear_color[0] == 0.0f);
        CHECK(gui.clear_color[1] == 1.0f);
        CHECK(gui.clear_color[2] == 0.5f);
        CHECK(gui.clear_color[3] == 1.0f);
        CHECK_FALSE(load_colour("[0.1, 0.2, \"blue\", 1.0]", gui));
        CHECK(repo.load_error().find("clear_color") != std::string::npos);
    }

    SUBCASE("missing file")
    {
        OdometryConfig loaded;
        RunPaths loaded_paths;
        GuiPreferences loaded_gui;
        CHECK_FALSE(repo.load((fs::temp_directory_path() / "lidar_odometry_tests_no_such_file.toml").string(), loaded, loaded_paths, loaded_gui));
        CHECK_FALSE(repo.load_error().empty());
    }

    SUBCASE("a refused file says why, and the next one that loads no longer does")
    {
        const fs::path refused = fs::temp_directory_path() / "lidar_odometry_tests_refused.toml";
        std::ofstream(refused) << "[loop_closure]\nno_such_setting = 1\n";
        OdometryConfig loaded;
        RunPaths loaded_paths;
        GuiPreferences loaded_gui;
        CHECK_FALSE(repo.load(refused.string(), loaded, loaded_paths, loaded_gui));
        CHECK(repo.load_error().find("no_such_setting") != std::string::npos);
        std::ofstream(refused) << "[loop_closure]\nuse_loop_closure = true\n";
        CHECK(repo.load(refused.string(), loaded, loaded_paths, loaded_gui));
        CHECK(repo.load_error().empty());
        fs::remove(refused);
    }
}
