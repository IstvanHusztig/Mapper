#include <doctest/doctest.h>

#include "odometry_snapshot_file.h"
#include "settings_refusals.h"
#include "toml_config_repository.h"
#include "toml_io.h"

#include <algorithm>
#include <filesystem>
#include <set>
#include <string>
#include <variant>
#include <vector>

// The passage stage's settings (change passage-fit-stage, design D7): what a run is refused for before any data is
// read, each with its message; the [passage_fit] table loaded and saved; and the odometry settings hash, which leaves
// [passage_fit] out (a snapshot serves any of its values) and counts gyro_bias_from_rests.

namespace
{
    // the settings the stage accepts: settings/livox-vertical-passages.toml's differences from a sensor file
    OdometryConfig accepted_settings()
    {
        OdometryConfig c;
        c.use_passage_fit = true;
        c.use_loop_closure = true;
        c.loop_closure_skip_blind_edges = true;
        c.loop_closure_odometry_from_readings = true;
        c.loop_closure_fine_time_placement = false;
        c.use_consistency = false;
        c.use_gyro_bias_estimation = false;
        c.gyro_bias_from_rests = true;
        return c;
    }

    bool names(const std::vector<std::string> &refusals, const std::string &text)
    {
        return std::any_of(refusals.begin(), refusals.end(), [&](const std::string &r) { return r.find(text) != std::string::npos; });
    }

    struct TempFile
    {
        std::filesystem::path path;
        explicit TempFile(const char *name) : path(std::filesystem::temp_directory_path() / name) {}
        ~TempFile()
        {
            std::error_code ec;
            std::filesystem::remove(path, ec);
        }
    };
} // namespace

TEST_CASE("settings refusals: a window's settled step is 0 or above")
{
    OdometryConfig c;
    for (const double ok : {0.0, 1e-5})
    {
        c.window_settled_step_m = ok;
        CHECK(settings_refusals(c).empty());
    }
    c.window_settled_step_m = -1e-5;
    REQUIRE(settings_refusals(c).size() == 1);
    CHECK(settings_refusals(c)[0].find("window_settled_step_m") != std::string::npos);
}

TEST_CASE("settings refusals: a window has at least two nodes")
{
    OdometryConfig c;
    for (const int refused : {0, 1, -180})
    {
        c.threshold_nr_poses = refused;
        REQUIRE(settings_refusals(c).size() == 1);
        CHECK(settings_refusals(c)[0].find("threshold_nr_poses = " + std::to_string(refused)) != std::string::npos);
    }
    c.threshold_nr_poses = 2;
    CHECK(settings_refusals(c).empty());
}

TEST_CASE("settings refusals: nothing is refused with the passage stage off, or with the settings it was accepted with")
{
    CHECK(settings_refusals(OdometryConfig{}).empty());
    OdometryConfig off = accepted_settings();
    off.use_passage_fit = false;
    off.use_consistency = true; // any combination is the user's own with the stage off
    off.passage_fit_updates_whole = 0;
    CHECK(settings_refusals(off).empty());
    CHECK(settings_refusals(accepted_settings()).empty());
    CHECK(settings_refusals(accepted_settings(), SettingsUse::PassageReplay).empty());
}

TEST_CASE("settings refusals: the passage stage refuses each setting it has never run with, naming it and the reason")
{
    {
        OdometryConfig c = accepted_settings();
        c.use_loop_closure = false;
        const auto r = settings_refusals(c, SettingsUse::PassageReplay);
        REQUIRE(r.size() == 1);
        CHECK(r[0] == "use_passage_fit needs use_loop_closure = true: the passage stage runs after the loop closure, on its trajectory");
    }
    {
        OdometryConfig c = accepted_settings();
        c.loop_closure_skip_blind_edges = false;
        for (const SettingsUse use : {SettingsUse::Run, SettingsUse::PassageReplay})
        {
            const auto r = settings_refusals(c, use);
            REQUIRE(r.size() == 1);
            CHECK(names(r, "use_passage_fit needs loop_closure_skip_blind_edges = true"));
            CHECK(names(r, "loop edges in a blind stretch"));
        }
    }
    {
        // R53: with the readings rule off the loop closure refuses the blind-edge setting and does not run at all
        OdometryConfig c = accepted_settings();
        c.loop_closure_odometry_from_readings = false;
        for (const SettingsUse use : {SettingsUse::Run, SettingsUse::PassageReplay})
        {
            const auto r = settings_refusals(c, use);
            REQUIRE(r.size() == 1);
            CHECK(names(r, "use_passage_fit needs loop_closure_odometry_from_readings = true"));
            CHECK(names(r, "the loop closure refuses"));
        }
    }
    {
        OdometryConfig c = accepted_settings();
        c.loop_closure_fine_time_placement = true;
        const auto r = settings_refusals(c, SettingsUse::PassageReplay);
        REQUIRE(r.size() == 1);
        CHECK(names(r, "use_passage_fit refuses loop_closure_fine_time_placement = true"));
        CHECK(names(r, "stations place the blind stretches"));
    }
    {
        OdometryConfig c = accepted_settings();
        c.use_consistency = true;
        const auto r = settings_refusals(c, SettingsUse::PassageReplay);
        REQUIRE(r.size() == 1);
        CHECK(names(r, "use_passage_fit refuses use_consistency = true"));
        CHECK(names(r, "never run after the passage stage"));
    }
    {
        OdometryConfig c = accepted_settings();
        c.use_gyro_bias_estimation = true;
        const auto r = settings_refusals(c, SettingsUse::PassageReplay);
        REQUIRE(r.size() == 1);
        CHECK(names(r, "use_passage_fit refuses use_gyro_bias_estimation = true"));
        CHECK(names(r, "the running estimate off"));
    }
    {
        OdometryConfig c = accepted_settings();
        c.gyro_bias_from_rests = false;
        const auto r = settings_refusals(c);
        REQUIRE(r.size() == 1);
        CHECK(names(r, "use_passage_fit needs gyro_bias_from_rests = true"));
        // the replay of the stage on a capture takes the capture's own IMU and odometry: the rests are not asked for
        CHECK(settings_refusals(c, SettingsUse::PassageReplay).empty());
    }
    {
        OdometryConfig c = accepted_settings();
        c.passage_fit_updates_whole = 0;
        c.passage_fit_updates_capped = -3;
        c.passage_fit_updates_damped = 0;
        const auto r = settings_refusals(c, SettingsUse::PassageReplay);
        REQUIRE(r.size() == 3);
        CHECK(r[0] == "passage_fit_updates_whole = 0: every stage of the passage fit's schedule needs at least 1 update");
        CHECK(names(r, "passage_fit_updates_capped = -3"));
        CHECK(names(r, "passage_fit_updates_damped = 0"));
        c.passage_fit_updates_whole = c.passage_fit_updates_capped = c.passage_fit_updates_damped = 1;
        CHECK(settings_refusals(c, SettingsUse::PassageReplay).empty());
    }
    {
        // every refusal at once: the stage on in an otherwise default file
        OdometryConfig c;
        c.use_passage_fit = true;
        c.use_consistency = true;
        c.loop_closure_fine_time_placement = true;
        CHECK(settings_refusals(c).size() == 7);
        CHECK(settings_refusals(c, SettingsUse::PassageReplay).size() == 6);
    }
}

TEST_CASE("settings refusals: reflectivity_response takes two values, and 'fitted' no range factor of the cosine's")
{
    OdometryConfig c;
    c.reflectivity_range_k = -0.5;
    CHECK(settings_refusals(c).empty());
    c.reflectivity_response = "fitted";
    REQUIRE(settings_refusals(c).size() == 1);
    CHECK(settings_refusals(c)[0].find("reflectivity_range_k") != std::string::npos);
    c.reflectivity_range_k = 0.0;
    CHECK(settings_refusals(c).empty());
    c.reflectivity_response = "fited";
    REQUIRE(settings_refusals(c).size() == 1);
    CHECK(settings_refusals(c)[0].find("'cosine' or 'fitted'") != std::string::npos);
}

TEST_CASE("settings refusals: the [passage_fit] table and gyro_bias_from_rests are loaded and saved")
{
    TomlConfigRepository repo;
    const TempFile file("lidar_odometry_tests_passage_fit_table.toml");
    const OdometryConfig defaults;
    CHECK_FALSE(defaults.use_passage_fit);
    CHECK(defaults.passage_fit_margin_s == 20.0);
    CHECK(defaults.passage_fit_updates_whole == 4);
    CHECK(defaults.passage_fit_updates_capped == 12);
    CHECK(defaults.passage_fit_updates_damped == 30);
    CHECK(defaults.passage_fit_dense_max_unknowns == 12000);
    CHECK(defaults.passage_fit_max_unknowns == 60000);
    CHECK_FALSE(defaults.passage_fit_strict);
    CHECK_FALSE(defaults.gyro_bias_from_rests);

    OdometryConfig c;
    c.use_passage_fit = true;
    c.passage_fit_margin_s = 5.0;
    c.passage_fit_updates_whole = 3;
    c.passage_fit_updates_capped = 7;
    c.passage_fit_updates_damped = 11;
    c.passage_fit_dense_max_unknowns = 900;
    c.passage_fit_max_unknowns = 30000;
    c.passage_fit_strict = true;
    c.gyro_bias_from_rests = true;
    RunPaths paths;
    GuiPreferences gui;
    REQUIRE(repo.save(file.path.string(), c, paths, gui));
    OdometryConfig l;
    REQUIRE(repo.load(file.path.string(), l, paths, gui));
    CHECK(l.use_passage_fit);
    CHECK(l.passage_fit_margin_s == 5.0);
    CHECK(l.passage_fit_updates_whole == 3);
    CHECK(l.passage_fit_updates_capped == 7);
    CHECK(l.passage_fit_updates_damped == 11);
    CHECK(l.passage_fit_dense_max_unknowns == 900);
    CHECK(l.passage_fit_max_unknowns == 30000);
    CHECK(l.passage_fit_strict);
    CHECK(l.gyro_bias_from_rests);
}

TEST_CASE("settings refusals: an odometry snapshot serves any [passage_fit] values and is refused for another gyro_bias_from_rests")
{
    const OdometryConfig config;
    const TempFile file("dmapper_snapshot_passage_fit.bin");
    OdometrySnapshot written;
    written.windows.resize(1);
    std::string why;
    REQUIRE(write_odometry_snapshot(file.path, written, config, why));
    OdometrySnapshot read;
    REQUIRE(read_odometry_snapshot(file.path, config, read, why));

    OdometryConfig stage = config;
    stage.use_passage_fit = true;
    stage.passage_fit_margin_s = 5.0;
    stage.passage_fit_updates_whole = 1;
    stage.passage_fit_updates_capped = 2;
    stage.passage_fit_updates_damped = 3;
    stage.passage_fit_dense_max_unknowns = 100;
    stage.passage_fit_max_unknowns = 200;
    stage.passage_fit_strict = true;
    CHECK(read_odometry_snapshot(file.path, stage, read, why));
    CHECK(odometry_settings_hash(stage) == odometry_settings_hash(config));

    OdometryConfig rests = config;
    rests.gyro_bias_from_rests = true;
    CHECK_FALSE(read_odometry_snapshot(file.path, rests, read, why));
    CHECK(why.find("odometry settings") != std::string::npos);
    // and the other way: a snapshot made with the rests is refused without them
    REQUIRE(write_odometry_snapshot(file.path, written, rests, why));
    CHECK(read_odometry_snapshot(file.path, rests, read, why));
    CHECK_FALSE(read_odometry_snapshot(file.path, config, read, why));
}

// settings/livox-vertical-passages.toml is the sensor's file with exactly the settings the accepted passage chain changes
// (design D3; tools/passage_chain.py's CHANGES for its capture run, and the stage itself) and the loop edge rule the stage
// needs (change loop-edges-blind-stretch), and the stage accepts it; the seventh is the time-support limit, on in the sensor's
// file since 2026-12-10 and not in the passages file, which was measured without it (change loop-edge-time-support-limit); the
// eighth is the limit for loops between floors, 0.1 in the sensor's file since 2026-12-31, for the same reason
TEST_CASE("settings refusals: livox-vertical-passages.toml differs from livox-vertical.toml in exactly eight settings and is not refused")
{
    const std::filesystem::path settings = std::filesystem::path(LO_REPO_DIR) / "settings";
    TomlConfigRepository repo;
    OdometryConfig sensor, passages;
    RunPaths sensor_paths, passages_paths;
    GuiPreferences gui;
    REQUIRE(repo.load((settings / "livox-vertical.toml").string(), sensor, sensor_paths, gui));
    REQUIRE(repo.load((settings / "livox-vertical-passages.toml").string(), passages, passages_paths, gui));

    std::set<std::string> different;
    for (const auto &[name, member] : TomlIO().POINTERS)
        if (!std::visit([&](auto pointer) { return sensor.*pointer == passages.*pointer; }, member))
            different.insert(name);
    CHECK(different == std::set<std::string>{"gyro_bias_from_rests", "imu_acceleration_offset_rw_mps2_sqrt_s", "loop_closure_cross_floor_min_information_ratio",
                                             "loop_closure_fine_time_placement", "loop_closure_skip_blind_edges", "loop_closure_time_support_limit",
                                             "use_gyro_bias_estimation", "use_passage_fit"});
    CHECK(sensor.loop_closure_time_support_limit);
    CHECK_FALSE(passages.loop_closure_time_support_limit);
    CHECK(sensor.loop_closure_cross_floor_min_information_ratio == 0.1);
    CHECK(passages.loop_closure_cross_floor_min_information_ratio == 0.0);
    CHECK(passages.use_passage_fit);
    CHECK(passages.gyro_bias_from_rests);
    CHECK_FALSE(passages.use_gyro_bias_estimation);
    CHECK_FALSE(passages.loop_closure_fine_time_placement);
    CHECK(passages.loop_closure_skip_blind_edges);
    CHECK(passages.loop_closure_odometry_from_readings); // the rule the setting needs
    CHECK(passages.imu_acceleration_offset_rw_mps2_sqrt_s == 0.0001);
    // the settings outside the table (the NDT grids, the motion model correction) are odometry settings: with the three
    // odometry settings of the six copied over, the sensor file's odometry settings hash is the passages file's
    OdometryConfig copied = sensor;
    copied.use_gyro_bias_estimation = passages.use_gyro_bias_estimation;
    copied.gyro_bias_from_rests = passages.gyro_bias_from_rests;
    copied.imu_acceleration_offset_rw_mps2_sqrt_s = passages.imu_acceleration_offset_rw_mps2_sqrt_s;
    CHECK(odometry_settings_hash(copied) == odometry_settings_hash(passages));
    CHECK(odometry_settings_hash(sensor) != odometry_settings_hash(passages));
    CHECK(passages_paths.current_output_dir == sensor_paths.current_output_dir);
    CHECK(passages_paths.working_directory_preview == sensor_paths.working_directory_preview);

    CHECK(settings_refusals(passages).empty());
    CHECK(settings_refusals(passages, SettingsUse::PassageReplay).empty());
    CHECK(settings_refusals(sensor).empty()); // the stage is off there
}

TEST_CASE("settings refusals: the passage fit's margin is between the 10 s that carry the rest of the walk and the most a portion is widened by")
{
    OdometryConfig c = accepted_settings();
    for (const double ok : {10.0, 60.0})
    {
        c.passage_fit_margin_s = ok;
        CHECK(settings_refusals(c).empty());
    }
    c.passage_fit_margin_s = 61.0;
    CHECK(names(settings_refusals(c), "passage_fit_margin_s = 61: it must be between 10 and 60 s"));
    c.passage_fit_margin_s = 9.5;
    REQUIRE(settings_refusals(c).size() == 1);
    CHECK(names(settings_refusals(c), "passage_fit_margin_s = 9.5: it must be between 10 and 60 s"));
    c.use_passage_fit = false;
    CHECK(settings_refusals(c).empty());
}
