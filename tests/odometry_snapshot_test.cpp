#include <doctest/doctest.h>
#include "consistency.h"
#include "memory_point_store.h"
#include "odometry_pipeline.h"
#include "odometry_snapshot_file.h"
#include "synthetic_recording.h"
#include "toml_io.h"
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <optional>
#include <random>
#include <sstream>

// The odometry snapshot (save_odometry_snapshot, dMapper ... --from-snapshot): written and read back bit for bit, refused
// for other odometry settings or another recording, and the post-processing after a restore gives the same windows as
// after the odometry itself (on the synthetic loop recording, see synthetic_recording.h).

using namespace synthetic;

namespace
{
    struct SilentProgress : ProgressReporter
    {
        void stage_started(RunStage) override {}
        void progress(std::size_t, std::size_t) override {}
        void checkpoint() override {}
    };

    // a temporary file, removed when the test ends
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

    // the loop recording's windows with every snapshot field filled (the bias, velocity and accelerometer values too)
    OdometrySnapshot sample_snapshot()
    {
        OdometrySnapshot s;
        s.windows = loop_recording(1).windows;
        std::mt19937 rng(7);
        std::uniform_real_distribution<double> u(-1.0, 1.0);
        for (Window &w : s.windows)
        {
            w.gyro_bias.mean = Eigen::Vector3d(u(rng), u(rng), u(rng)) * 1e-3;
            w.gyro_bias.covariance = Eigen::Matrix3d::Identity() * (1e-6 + u(rng) * 1e-7);
            w.velocity.start = Eigen::Vector3d(u(rng), u(rng), u(rng));
            w.velocity.end = Eigen::Vector3d(u(rng), u(rng), u(rng));
            w.velocity.end_covariance(0, 1) = w.velocity.end_covariance(1, 0) = u(rng) * 1e-3;
            w.imu_acc.assign(w.poses.size(), Eigen::Vector3d(u(rng), u(rng), 1.0 + u(rng) * 0.01));
            w.imu_angles.assign(w.poses.size(), Eigen::Vector3d(u(rng), u(rng), u(rng)));
            WindowReadings r;
            r.information_ratio = 0.5 + 0.5 * u(rng);
            r.weak_axis = Eigen::Vector3d(u(rng), u(rng), u(rng)).normalized();
            r.at_rest = u(rng) > 0.5;
            r.pattern_measured = u(rng) > 0.5;
            r.place_found_again = u(rng) > 0.5;
            r.placed_move = Eigen::Vector3d(u(rng), u(rng), u(rng));
            r.duration_s = 0.4 + 0.01 * u(rng);
            w.readings = r;
        }
        s.windows.front().readings.reset(); // a window without readings
        s.m_g = s.windows.front().poses.front();
        s.total_length_of_calculated_trajectory = 44.4 + u(rng);
        s.consecutive_distance = 12.3 + u(rng);
        return s;
    }

    bool same(const Eigen::Affine3d &a, const Eigen::Affine3d &b) { return a.matrix() == b.matrix(); }

    bool same(const std::optional<WindowReadings> &a, const std::optional<WindowReadings> &b)
    {
        if (a.has_value() != b.has_value())
            return false;
        return !a || (a->information_ratio == b->information_ratio && a->weak_axis == b->weak_axis && a->at_rest == b->at_rest && a->pattern_measured == b->pattern_measured && a->place_found_again == b->place_found_again &&
                      a->placed_move == b->placed_move && a->duration_s == b->duration_s);
    }

    bool same(const Window &a, const Window &b)
    {
        if (a.poses.size() != b.poses.size() || a.motion_model_poses.size() != b.motion_model_poses.size() || a.timestamps != b.timestamps ||
            a.imu_angles != b.imu_angles || a.imu_acc != b.imu_acc)
            return false;
        for (size_t k = 0; k < a.poses.size(); k++)
            if (!same(a.poses[k], b.poses[k]))
                return false;
        for (size_t k = 0; k < a.motion_model_poses.size(); k++)
            if (!same(a.motion_model_poses[k], b.motion_model_poses[k]))
                return false;
        return a.gyro_bias.mean == b.gyro_bias.mean && a.gyro_bias.covariance == b.gyro_bias.covariance &&
               a.velocity.start == b.velocity.start && a.velocity.end == b.velocity.end && a.velocity.end_covariance == b.velocity.end_covariance &&
               same(a.readings, b.readings);
    }

    bool same(const std::vector<Window> &a, const std::vector<Window> &b)
    {
        if (a.size() != b.size())
            return false;
        for (size_t i = 0; i < a.size(); i++)
            if (!same(a[i], b[i]))
                return false;
        return true;
    }
}

TEST_CASE("odometry snapshot: written and read back bit for bit")
{
    const OdometrySnapshot written = sample_snapshot();
    const OdometryConfig config;
    TempFile file("dmapper_snapshot_roundtrip.bin");
    std::string why;
    REQUIRE(write_odometry_snapshot(file.path, written, config, why));
    OdometrySnapshot read;
    REQUIRE(read_odometry_snapshot(file.path, config, read, why));
    CHECK(same(read.windows, written.windows));
    CHECK(same(read.m_g, written.m_g));
    CHECK(read.total_length_of_calculated_trajectory == written.total_length_of_calculated_trajectory);
    CHECK(read.consecutive_distance == written.consecutive_distance);
}

TEST_CASE("odometry snapshot: a format 1 file (before the readings) is read with the windows' readings absent")
{
    const OdometrySnapshot written = sample_snapshot();
    const OdometryConfig config;
    TempFile file("dmapper_snapshot_format1.bin");
    std::string why;
    REQUIRE(write_odometry_snapshot(file.path, written, config, why));
    // format 1 is format 2 without the readings block at the end
    std::string bytes;
    {
        std::ifstream in(file.path, std::ios::binary);
        bytes.assign(std::istreambuf_iterator<char>(in), {});
    }
    size_t block = 8;
    for (const Window &w : written.windows)
        block += 1 + (w.readings ? 8 + 24 + 1 + 24 + 8 : 0);
    REQUIRE(bytes.size() > block + 12);
    bytes.resize(bytes.size() - block);
    const std::uint32_t version = 1;
    std::memcpy(&bytes[8], &version, sizeof(version));
    {
        std::ofstream out(file.path, std::ios::binary | std::ios::trunc);
        out.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));
    }
    OdometrySnapshot read;
    REQUIRE(read_odometry_snapshot(file.path, config, read, why));
    REQUIRE(read.windows.size() == written.windows.size());
    for (const Window &w : read.windows)
        CHECK_FALSE(w.readings.has_value());
    CHECK(read.consecutive_distance == written.consecutive_distance);

    // format 2 with its readings block cut short is damaged
    REQUIRE(write_odometry_snapshot(file.path, written, config, why));
    std::filesystem::resize_file(file.path, std::filesystem::file_size(file.path) - 3);
    CHECK_FALSE(read_odometry_snapshot(file.path, config, read, why));
    CHECK(why.find("window readings") != std::string::npos);
}

TEST_CASE("odometry snapshot: refused for other odometry settings, accepted for other post-processing settings")
{
    const OdometryConfig config;
    TempFile file("dmapper_snapshot_settings.bin");
    std::string why;
    REQUIRE(write_odometry_snapshot(file.path, sample_snapshot(), config, why));
    OdometrySnapshot read;

    OdometryConfig odometry = config;
    odometry.nr_iter += 1;
    CHECK_FALSE(read_odometry_snapshot(file.path, odometry, read, why));
    CHECK(why.find("odometry settings") != std::string::npos);
    OdometryConfig grid = config;
    grid.in_out_params_indoor.resolution_X += 0.01;
    CHECK_FALSE(read_odometry_snapshot(file.path, grid, read, why));
    OdometryConfig holdout = config;
    holdout.holdout_block_s = 0.01; // the hold-out mode changes the odometry
    CHECK_FALSE(read_odometry_snapshot(file.path, holdout, read, why));

    OdometryConfig post = config;
    post.use_loop_closure = !post.use_loop_closure;
    post.loop_closure_cross_floor_max_vertical_m = 6.0;
    post.use_consistency = !post.use_consistency;
    post.log_window_diagnostics = !post.log_window_diagnostics;
    post.log_weak_axis_diagnostics = !post.log_weak_axis_diagnostics;
    post.save_odometry_snapshot = !post.save_odometry_snapshot;
    post.loop_closure_odometry_from_readings = !post.loop_closure_odometry_from_readings;
    post.loop_closure_odometry_weak_ratio = 0.1;
    // the fine-time step's settings are loop closure settings (category loop_closure, outside the hash): a snapshot written
    // before they existed carries no trace of them and loads with any value
    post.loop_closure_fine_time_placement = !post.loop_closure_fine_time_placement;
    post.loop_closure_fine_time_min_sigma_m = 2.5;
    CHECK(read_odometry_snapshot(file.path, post, read, why));

    // the [output] table (the normalized reflectivity) is applied when saving: outside the hash
    OdometryConfig output = config;
    output.normalize_reflectivity = !output.normalize_reflectivity;
    output.reflectivity_saturation_value = 255;
    output.reflectivity_max_incidence_deg = 60.0;
    output.reflectivity_range_k = -0.5;
    output.reflectivity_response = "fitted";
    CHECK(read_odometry_snapshot(file.path, output, read, why));
}

// The odometry settings hash is pinned: of the built-in defaults and of each shipped settings file. Snapshots, window
// captures and loop closure captures store it and are refused when it differs, so a hash that moves by accident (a
// setting removed without its place in removed_hashed, one added without its added_later entry) silently retires every
// capture made with that file. A literal moves only together with the change that explains it.
TEST_CASE("odometry snapshot: the stop rule's limit enters the settings hash only when it is on")
{
    OdometryConfig on;
    on.window_settled_step_m = 1e-5;
    CHECK(odometry_settings_hash(on) != odometry_settings_hash(OdometryConfig{})); // the default's hash is pinned below
}

TEST_CASE("odometry snapshot: the settings hash of the defaults and of the shipped settings files is pinned")
{
    const auto pin = [](const char *what, std::uint64_t actual, std::uint64_t pinned)
    {
        if (actual == pinned)
            return;
        std::ostringstream message;
        message << "the odometry settings hash of " << what << " is now 0x" << std::hex << actual << std::dec << " ("
                << actual << "), pinned 0x" << std::hex << pinned << std::dec << " (" << pinned
                << "). Every odometry snapshot, window capture and loop closure capture made with these settings is"
                   " refused from now on. Change the literal only together with the change that explains it (a shipped"
                   " setting's value, or a decision that older snapshots and captures are refused).";
        FAIL_CHECK(message.str());
    };
    const auto file_hash = [](const char *file)
    {
        OdometryConfig params;
        RunPaths paths;
        GuiPreferences gui;
        REQUIRE(TomlIO().LoadParametersFromTomlFile((std::filesystem::path(LO_REPO_DIR) / "settings" / file).string(), params,
                                                    paths, gui));
        return odometry_settings_hash(params);
    };
    // computed on cd2ce5d (2026-11-25, openspec change check-register)
    // use_surface_pattern built in as on since 2026-12-23 (the user); switched off, the hash is the one from before, so what
    // was made without it is still taken
    pin("the built-in defaults", odometry_settings_hash(OdometryConfig{}), 0x899cc468dd646ce0ull);
    OdometryConfig pattern_off;
    pattern_off.use_surface_pattern = false;
    pin("the built-in defaults, the surface pattern off", odometry_settings_hash(pattern_off), 0x1ad4c1d5688ff94aull);
    pin("settings/l2-vertical.toml", file_hash("l2-vertical.toml"), 0xf86ccbfcd39e2f17ull);
    // window_settled_step_m on since 2026-12-20 (change window-stop-rule; 0xf0a7bd2da34ca441 before); use_ground_pattern on
    // since 2026-12-20 (change ground-pattern-hold; 0x7673c05426372dae before); use_place_after_lost_hold on since
    // 2026-12-22 (change place-after-lost-hold; 0xad6e03e9908e2513 before); use_surface_pattern in place of
    // use_ground_pattern since the same day (change surface-pattern-hold; 0x25866e69c7601b4e before)
    pin("settings/livox-vertical.toml", file_hash("livox-vertical.toml"), 0x62fb273e505fe371ull);
}

TEST_CASE("odometry snapshot: a file that isn't a snapshot is refused")
{
    TempFile file("dmapper_snapshot_damaged.bin");
    {
        std::ofstream out(file.path, std::ios::binary);
        out << "not a snapshot";
    }
    OdometrySnapshot read;
    std::string why;
    CHECK_FALSE(read_odometry_snapshot(file.path, OdometryConfig{}, read, why));
    CHECK_FALSE(read_odometry_snapshot(std::filesystem::temp_directory_path() / "dmapper_no_such_snapshot.bin", OdometryConfig{}, read, why));
}

TEST_CASE("odometry snapshot: restore refuses another recording and takes the windows and run state otherwise")
{
    const OdometryConfig config;
    NullLogger logger;
    SilentProgress progress;
    const OdometrySnapshot snapshot = sample_snapshot();
    std::string why;

    OdometryPipeline fewer(config, logger, progress);
    fewer.windows.assign(snapshot.windows.begin(), snapshot.windows.end() - 1);
    CHECK_FALSE(fewer.restore_odometry(snapshot, why));
    CHECK(why.find("windows") != std::string::npos);

    OdometryPipeline other_time(config, logger, progress);
    other_time.windows = snapshot.windows;
    other_time.windows[3].timestamps[2].first += 1e-6;
    CHECK_FALSE(other_time.restore_odometry(snapshot, why));
    CHECK(why.find("window 4") != std::string::npos);

    // the recording's windows as load() cuts them (the truth here), then the odometry's result from the snapshot
    OdometryPipeline pipeline(config, logger, progress);
    pipeline.windows = loop_recording(1).windows;
    REQUIRE(pipeline.restore_odometry(snapshot, why));
    CHECK(same(pipeline.windows, snapshot.windows));
    CHECK(same(pipeline.state.m_g, snapshot.m_g));
    CHECK(pipeline.state.total_length_of_calculated_trajectory == snapshot.total_length_of_calculated_trajectory);
    CHECK(pipeline.state.consecutive_distance == snapshot.consecutive_distance);
    CHECK(same(pipeline.snapshot().windows, snapshot.windows));
}

TEST_CASE("odometry snapshot: the post-processing after a restore gives the same windows as after the odometry")
{
    // the odometry's result: the loop recording's windows, every window after the first moved by a small offset
    Recording r = loop_recording(1);
    std::mt19937 rng(3);
    std::uniform_real_distribution<double> shift(-0.02, 0.02);
    for (size_t w = 1; w < r.windows.size(); w++)
        for (auto &pose : r.windows[w].poses)
            pose.translation() += Eigen::Vector3d(shift(rng), shift(rng), shift(rng));

    OdometryConfig config;
    config.use_consistency = true;
    config.num_constistency_iter = 2;
    config.in_out_params_indoor.resolution_X = config.in_out_params_indoor.resolution_Y = config.in_out_params_indoor.resolution_Z = 0.15;
    MemoryPointStore store;
    for (size_t w = 0; w < r.points.size(); w++)
        store.save(PointSet::WindowIntermediate, w, r.points[w]);
    NullLogger logger;

    // directly after the odometry
    std::vector<Window> direct = r.windows;
    run_consistency(direct, config, store, logger);

    // through the snapshot file
    OdometrySnapshot written;
    written.windows = r.windows;
    TempFile file("dmapper_snapshot_postprocess.bin");
    std::string why;
    REQUIRE(write_odometry_snapshot(file.path, written, config, why));
    OdometrySnapshot read;
    REQUIRE(read_odometry_snapshot(file.path, config, read, why));
    std::vector<Window> restored = read.windows;
    run_consistency(restored, config, store, logger);

    CHECK(same(restored, direct));
}
