#include <doctest/doctest.h>

#include "gui_view_model.h"
#include "setting_file.h"
#include "setting_list.h"
#include "laz_export.h"
#include "memory_point_store.h"
#include "planned_stages.h"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <future>
#include <string>
#include <thread>
#include <vector>

// The GUI's view-model without a display: the settings and their source, starting a run, and the progress window's
// Pause/Resume.

namespace fs = std::filesystem;

namespace
{
    const fs::path repo_dir = LO_REPO_DIR;

    // an empty folder of its own, removed again at the end of the test
    struct TemporaryFolder
    {
        fs::path path = fs::temp_directory_path() / "lo_gui_view_model_test_empty";
        TemporaryFolder()
        {
            fs::remove_all(path);
            fs::create_directories(path);
        }
        ~TemporaryFolder() { fs::remove_all(path); }
    };

    // Four seconds of a sensor at rest in front of two walls and above a floor, as lidar0000.laz and imu0000.csv (200
    // samples and 20,000 points per second). time_shift_s: the points' times against the IMU's.
    bool write_still_recording(const fs::path &folder, double time_shift_s = 0.0)
    {
        std::ofstream imu(folder / "imu0000.csv", std::ios::binary);
        imu << "timestamp gyroX gyroY gyroZ accX accY accZ imuId timestampUnix\n";
        std::vector<Eigen::Vector3d> points;
        std::vector<unsigned short> intensity;
        std::vector<double> times;
        for (long long i = 0; i < 800; i++)
            imu << 1000000000000ll + i * 5000000ll << " 0 0 0 0 0 1 0 " << 1000000000000ll + i * 5000000ll << "\n";
        for (int i = 0; i < 80000; i++)
        {
            const double a = std::fmod(i * 0.754877, 1.0), b = std::fmod(i * 0.569840, 1.0);
            const double u = 8.0 * a - 4.0, v = 3.0 * b - 1.0;
            points.push_back(i % 3 == 0 ? Eigen::Vector3d(4.0, u, v) : i % 3 == 1 ? Eigen::Vector3d(u, 4.0, v) : Eigen::Vector3d(u, 8.0 * b - 4.0, -1.0));
            intensity.push_back(100);
            times.push_back((1000.0 + i * 4.0 / 80000) * 1e-9 + time_shift_s * 1e-9); // exportLaz writes 1e9 times this
        }
        return imu.good() && exportLaz((folder / "lidar0000.laz").string(), points, intensity, times);
    }
}

TEST_CASE("gui view-model: default settings, and their source")
{
    GuiViewModel model;
    CHECK(model.active_parameters() == "built-in defaults");

    SUBCASE("a missing default file keeps the built-in defaults")
    {
        model.load_default_parameters(repo_dir / "tests" / "data" / "no_such_settings.toml");
        CHECK(model.active_parameters() == "built-in defaults");
        CHECK_FALSE(model.config().use_loop_closure);
    }
    SUBCASE("a default file is loaded and named")
    {
        const fs::path file = repo_dir / "tests" / "data" / "l2_vertical.golden.toml";
        model.load_default_parameters(file);
        CHECK(model.active_parameters() == file.string());
        CHECK(model.config().use_loop_closure);
        CHECK(model.config().threshold_nr_poses == 360);
    }
}

TEST_CASE("gui view-model: Load parameters")
{
    GuiViewModel model;
    const std::string file = (repo_dir / "tests" / "data" / "l2_vertical.golden.toml").string();
    REQUIRE(model.load_parameters(file));
    CHECK(model.active_parameters() == file);
    CHECK(model.config().use_consistency);

    // an unreadable file changes nothing
    CHECK_FALSE(model.load_parameters((repo_dir / "tests" / "data" / "no_such_settings.toml").string()));
    CHECK(model.active_parameters() == file);
    CHECK(model.config().use_consistency);
}

TEST_CASE("gui view-model: the settings as a list, and edited")
{
    GuiViewModel model;
    const TemporaryFolder folder;
    const std::string file = (folder.path / "settings.toml").string();
    fs::copy_file(repo_dir / "tests" / "data" / "l2_vertical.golden.toml", file);
    REQUIRE(model.load_parameters(file));
    OdometryConfig config = model.config();

    // unchanged: nothing is edited
    CHECK(model.edit_settings(config));
    CHECK(model.active_parameters() == file);

    const auto setting = [&](const std::string &name) {
        for (const SettingGroup &group : setting_list(config))
            for (const Setting &s : group.settings)
                if (s.name == name)
                    return s;
        FAIL("no such setting: " << name);
        return Setting();
    };
    const bool loop_closure = model.config().use_loop_closure;
    *std::get<bool *>(setting("use_loop_closure").value) = !loop_closure;
    *std::get<int *>(setting("nr_iter").value) = 77;
    *std::get<double *>(setting("max_distance_lidar").value) = 12.5;
    CHECK(changed_settings(model.config(), config) == std::vector<std::string>{"nr_iter", "max_distance_lidar", "use_loop_closure"});
    REQUIRE(model.edit_settings(config));
    CHECK(model.config().use_loop_closure != loop_closure);
    CHECK(model.config().nr_iter == 77);
    CHECK(model.config().max_distance_lidar == 12.5);
    CHECK(model.active_parameters() == file);

    // they are saved in the file
    GuiViewModel other;
    REQUIRE(other.load_parameters(file));
    CHECK(changed_settings(other.config(), model.config()).empty());

    // a file that is gone: they hold, and the window says that they aren't saved
    fs::remove(file);
    config.nr_iter = 78;
    REQUIRE(model.edit_settings(config));
    CHECK(model.config().nr_iter == 78);
    CHECK(model.active_parameters() == file + " (edited)");
    CHECK(model.parameters_warning().find("not saved") != std::string::npos);
}

TEST_CASE("gui view-model: an edited setting changes only its own value in the file")
{
    const std::string text = "# a # comment\r\n[lidar_odometry_control]\r\nnr_iter = 100   # rounds\r\n# nr_iter = 5\r\n\r\n[loop_closure]\r\n"
                             "loop_closure_cross_floor_only_near = \"a # b\" # where\r\n";
    OdometryConfig before, after;
    after.nr_iter = 77;
    after.loop_closure_cross_floor_only_near = "1 2 3";
    after.use_loop_closure = !before.use_loop_closure;
    after.in_out_params_outdoor.resolution_X = 2.0;
    CHECK(with_changed_settings(text, before, after) ==
          "# a # comment\r\n[lidar_odometry_control]\r\nnr_iter = 77   # rounds\r\n# nr_iter = 5\r\n\r\n[loop_closure]\r\nuse_loop_closure = true\r\n"
          "loop_closure_cross_floor_only_near = \"1 2 3\" # where\r\n\r\n[in_out_params_outdoor]\r\nresolution_X = 2.0\r\n");
}

TEST_CASE("gui view-model: Load parameters keeps nothing of the file loaded before")
{
    GuiViewModel model;
    const fs::path first = fs::temp_directory_path() / "lo_gui_view_model_test_first.toml";
    const fs::path second = fs::temp_directory_path() / "lo_gui_view_model_test_second.toml";
    std::ofstream(first, std::ios::binary) << "[passage_fit]\nuse_passage_fit = true\n[misc]\nclear_color = [0.1, 0.2, 0.3, 1.0]\n";
    std::ofstream(second, std::ios::binary) << "[loop_closure]\nuse_loop_closure = true\n";
    const GuiPreferences built_in;

    const bool first_loaded = model.load_parameters(first.string());
    const bool passage_fit_after_first = model.config().use_passage_fit;
    const float colour_after_first = model.preferences().clear_color[0];
    const bool second_loaded = model.load_parameters(second.string());
    fs::remove(first);
    fs::remove(second);

    REQUIRE(first_loaded);
    REQUIRE(passage_fit_after_first);
    REQUIRE(colour_after_first == doctest::Approx(0.1));
    REQUIRE(second_loaded);
    CHECK(model.config().use_loop_closure);
    CHECK_FALSE(model.config().use_passage_fit);
    CHECK(model.preferences().clear_color[0] == built_in.clear_color[0]);
}

TEST_CASE("gui view-model: a recording folder that doesn't exist isn't picked, and no run starts")
{
    GuiViewModel model;
    CHECK(model.status().state == RunState::NothingLoaded);
    CHECK_FALSE(model.pick_recording((fs::temp_directory_path() / "lo_gui_view_model_test_no_such_folder").string()));
    CHECK(model.recording().empty());
    CHECK_FALSE(model.can_start());
    CHECK_FALSE(model.start_run());
    CHECK_FALSE(model.running());
    model.wait_for_run();
    CHECK(model.status().state == RunState::NothingLoaded);
    CHECK(model.run_parameters().empty());
}

TEST_CASE("gui view-model: picking a recording starts nothing")
{
    TemporaryFolder folder;
    GuiViewModel model;
    REQUIRE(model.pick_recording(folder.path.string()));
    CHECK(model.recording() == folder.path.string());
    CHECK(model.status().state == RunState::Ready);
    CHECK(model.can_start());
    CHECK_FALSE(model.running());
    CHECK(model.run_parameters().empty());
    CHECK(fs::is_empty(folder.path));
}

TEST_CASE("gui view-model: a run the loaded settings refuse doesn't start, and the status says why")
{
    TemporaryFolder folder;
    GuiViewModel model;
    // the passage stage switched on in an otherwise default file: it needs the loop closure, the rests, and the running
    // gyro bias estimate off (settings_refusals.h)
    const fs::path file = fs::temp_directory_path() / "lo_gui_view_model_test_refused.toml";
    std::ofstream(file, std::ios::binary) << "[passage_fit]\nuse_passage_fit = true\n";
    REQUIRE(model.load_parameters(file.string()));
    fs::remove(file);

    REQUIRE(model.pick_recording(folder.path.string()));
    CHECK_FALSE(model.start_run());
    CHECK_FALSE(model.running());
    model.wait_for_run();
    const RunStatus status = model.status();
    CHECK(status.state == RunState::Refused);
    CHECK(status.reason.find("use_passage_fit needs use_loop_closure = true") != std::string::npos);
    CHECK(status.reason.find("gyro_bias_from_rests") != std::string::npos);
    CHECK_FALSE(status.summary.has_value());
    CHECK(model.run_parameters().empty()); // no run started
    CHECK_FALSE(fs::exists(folder.path / "cache"));

    // other settings: the refusal is gone, and the run may start
    REQUIRE(model.load_parameters((repo_dir / "tests" / "data" / "l2_vertical.golden.toml").string()));
    CHECK(model.status().state == RunState::Ready);
    CHECK(model.status().reason.empty());
    CHECK(model.can_start());
}

TEST_CASE("gui view-model: a run on an empty folder fails to load, and another may start")
{
    TemporaryFolder folder;
    GuiViewModel model;
    const std::string file = (repo_dir / "tests" / "data" / "l2_vertical.golden.toml").string();
    REQUIRE(model.load_parameters(file));

    REQUIRE(model.pick_recording(folder.path.string()));
    REQUIRE(model.start_run());
    model.wait_for_run();
    CHECK_FALSE(model.running());
    const RunStatus status = model.status();
    CHECK(status.state == RunState::Failed);
    CHECK(status.reason.find(folder.path.string()) != std::string::npos);
    CHECK_FALSE(status.summary.has_value());
    CHECK(model.run_parameters() == file); // the source when the run started
    CHECK(model.working_directory().empty()); // no file to take it from
    CHECK_FALSE(fs::exists(folder.path / "cache"));
    const std::vector<StageEntry> stages = model.progress().stages();
    REQUIRE_FALSE(stages.empty());
    CHECK(stages[0].stage == RunStage::Loading);
    CHECK(stages[0].state == StageEntry::State::Stopped);
    CHECK(model.can_start());
}

TEST_CASE("gui view-model: a parameter file that can't be loaded or is of another version leaves a warning")
{
    GuiViewModel model;
    CHECK(model.parameters_warning().empty());
    CHECK_FALSE(model.load_parameters((repo_dir / "tests" / "data" / "no_such_settings.toml").string()));
    CHECK(model.parameters_warning().find("no_such_settings.toml") != std::string::npos);

    const fs::path file = fs::temp_directory_path() / "lo_gui_view_model_test_version.toml";
    std::ofstream(file, std::ios::binary) << "[version_info]\nsoftware_version = \"99.0.0\"\nconfig_version = \"1.0\"\nbuild_date = \"\"\n";
    const bool loaded = model.load_parameters(file.string());
    fs::remove(file);
    REQUIRE(loaded);
    CHECK(model.parameters_warning().find("99.0.0") != std::string::npos);

    REQUIRE(model.load_parameters((repo_dir / "settings" / "l2-vertical.toml").string()));
    CHECK(model.parameters_warning().empty());
}

TEST_CASE("gui view-model: a recording that gives no window fails to load, and nothing is saved")
{
    TemporaryFolder folder;
    REQUIRE(write_still_recording(folder.path, 3600.0)); // the points an hour after the IMU
    GuiViewModel model;
    REQUIRE(model.pick_recording(folder.path.string()));
    REQUIRE(model.start_run());
    model.wait_for_run();
    CHECK(model.status().state == RunState::Failed);
    CHECK_FALSE(model.status().reason.empty());
    CHECK_FALSE(fs::exists(folder.path / "lio_result_0"));
}

TEST_CASE("gui view-model: a saved run's summary says what was saved")
{
    // a short recording as dMapper reads it: the sensor still in front of two walls and a floor
    TemporaryFolder folder;
    REQUIRE(write_still_recording(folder.path));
    const fs::path file = fs::temp_directory_path() / "lo_gui_view_model_test_saved.toml";
    std::ofstream(file, std::ios::binary) << "[loop_closure]\nuse_loop_closure = true\n[consistency]\nuse_consistency = true\nnum_constistency_iter = 1\n";
    GuiViewModel model;
    const bool loaded = model.load_parameters(file.string());
    fs::remove(file);
    REQUIRE(loaded);
    REQUIRE(model.pick_recording(folder.path.string()));
    REQUIRE(model.start_run());
    CHECK_FALSE(model.can_start());
    CHECK_FALSE(model.pick_recording(folder.path.string()));
    model.wait_for_run();
    const RunStatus status = model.status();
    INFO(status.reason);
    REQUIRE(status.state == RunState::Finished);
    REQUIRE(status.summary.has_value());
    CHECK(fs::path(status.summary->folder) == folder.path / "lio_result_0");
    CHECK(fs::exists(fs::path(status.summary->folder) / "session.mjs"));
    CHECK(status.summary->elapsed_seconds > 0.0);
    CHECK(status.summary->trajectory_length_m == model.run().state.total_length_of_calculated_trajectory);
    CHECK(status.summary->loops_closed == 0);
    CHECK_FALSE(status.summary->passage_fit.ran);
    CHECK(model.run().windows.size() > 10);
    CHECK(status.summary->windows_judged == static_cast<int>(model.run().windows.size()));
    CHECK(status.summary->windows_flagged.has_value());
    CHECK_FALSE(fs::exists(folder.path / "lio_result_0" / "window_terms.csv"));

    // again with the per-term table: the same trajectory, and the table's files
    const double length_m = status.summary->trajectory_length_m;
    AnalysisOptions analysis;
    analysis.window_terms = true;
    model.set_analysis(analysis);
    REQUIRE(model.start_run());
    model.wait_for_run();
    REQUIRE(model.status().state == RunState::Finished);
    CHECK(model.run_config().log_window_terms);
    CHECK_FALSE(model.config().log_window_terms);
    CHECK(model.status().summary->trajectory_length_m == length_m);
    CHECK(fs::exists(folder.path / "lio_result_1" / "window_terms.csv"));
    CHECK(fs::exists(folder.path / "lio_result_1" / "window_features.csv"));

    // every stage the run reported was planned, and the other way round
    std::vector<RunStage> reported;
    for (const StageEntry &s : model.progress().stages())
    {
        CHECK(s.state == StageEntry::State::Done);
        reported.push_back(s.stage);
    }
    CHECK(reported == planned_stages(model.config()));
}

namespace
{
    struct SilentReporter : ProgressReporter
    {
        void stage_started(RunStage) override {}
        void progress(std::size_t, std::size_t) override {}
        void checkpoint() override {}
    };
}

TEST_CASE("gui progress: finished windows are read only during the odometry, and a stage change waits for a read")
{
    SilentReporter console;
    GuiProgress progress(console);
    int reads = 0;
    std::size_t seen = 0;
    const auto record = [&](std::size_t windows_done) {
        reads++;
        seen = windows_done;
    };

    progress.read_finished_windows(record); // loading: nothing to read
    CHECK(reads == 0);

    progress.stage_started(RunStage::Odometry);
    progress.progress(5, 10);
    progress.read_finished_windows(record);
    CHECK(reads == 1);
    CHECK(seen == 5);

    // a read in progress holds the change to loop closure back until it returns
    std::promise<void> reading, release;
    std::shared_future<void> released = release.get_future().share();
    std::thread viewer([&] { progress.read_finished_windows([&](std::size_t) {
        reading.set_value();
        released.wait();
    }); });
    reading.get_future().wait();
    std::atomic<bool> changed{false};
    std::thread run([&] {
        progress.stage_started(RunStage::LoopClosure);
        changed = true;
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    CHECK_FALSE(changed.load());
    CHECK(progress.stage() == RunStage::Odometry);
    release.set_value();
    viewer.join();
    run.join();
    CHECK(changed.load());
    CHECK(progress.stage() == RunStage::LoopClosure);

    progress.read_finished_windows(record); // post-processing: nothing to read
    CHECK(reads == 1);
}

TEST_CASE("gui progress: pause holds the run at its next checkpoint until resume; reset starts afresh")
{
    SilentReporter console;
    GuiProgress progress(console);

    progress.stage_started(RunStage::Odometry);
    progress.progress(3, 10);
    CHECK(progress.windows_done() == 3);
    CHECK(progress.fraction() == doctest::Approx(0.3));

    progress.set_paused(true);
    std::atomic<bool> passed{false};
    std::thread run([&] {
        progress.checkpoint();
        passed = true;
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    CHECK_FALSE(passed.load());
    progress.set_paused(false);
    run.join();
    CHECK(passed.load());

    progress.set_paused(true);
    progress.reset();
    CHECK_FALSE(progress.paused());
    CHECK(progress.windows_done() == 0);
    CHECK(progress.stage() == RunStage::Loading);
    CHECK(progress.fraction() == 0.0f);
}

TEST_CASE("planned stages: the stages switched on in the settings, in the run's order")
{
    OdometryConfig config;
    config.use_loop_closure = config.use_passage_fit = config.use_consistency = false;
    CHECK(planned_stages(config) == std::vector<RunStage>{RunStage::Loading, RunStage::Odometry, RunStage::Saving});
    config.use_loop_closure = config.use_passage_fit = config.use_consistency = true;
    config.num_constistency_iter = 1;
    CHECK(planned_stages(config) == std::vector<RunStage>{RunStage::Loading, RunStage::Odometry, RunStage::LoopClosure, RunStage::PassageFit,
                                                          RunStage::Consistency, RunStage::Saving});
    config.num_constistency_iter = 0; // a consistency pass of no iterations is none
    CHECK(planned_stages(config) == std::vector<RunStage>{RunStage::Loading, RunStage::Odometry, RunStage::LoopClosure, RunStage::PassageFit,
                                                          RunStage::Saving});
}

TEST_CASE("planned stages: the post-processing a run reports, with the loop closure and the passage fit on or off")
{
    // (with the consistency pass: the saved run above, on real windows)
    for (int bits = 0; bits < 4; bits++)
    {
        CAPTURE(bits);
        OdometryConfig config;
        config.use_loop_closure = bits & 1;
        config.use_passage_fit = bits & 2;
        config.use_consistency = false;
        struct Stages : SilentReporter
        {
            std::vector<RunStage> reported;
            void stage_started(RunStage stage) override { reported.push_back(stage); }
        } stages;
        ConsoleReporter console;
        RunInputs inputs;
        inputs.points = std::make_unique<MemoryPointStore>();
        OdometryPipeline pipeline(config, console, stages, std::move(inputs)); // no windows: every stage has nothing to do
        pipeline.post_process();
        std::vector<RunStage> planned = planned_stages(config);
        planned.erase(planned.begin(), planned.begin() + 2); // loading, odometry
        planned.pop_back();                                  // saving
        CHECK(stages.reported == planned);
    }
}

TEST_CASE("gui stage model: one stage after the other, with their times")
{
    using State = StageEntry::State;
    StageModel model;
    model.plan({RunStage::Loading, RunStage::Odometry, RunStage::Saving});
    model.start(RunStage::Loading, 10.0);
    model.start(RunStage::Loading, 11.0); // reported again: the same start
    std::vector<StageEntry> s = model.stages(14.0);
    REQUIRE(s.size() == 3);
    CHECK(s[0].state == State::Running);
    CHECK(s[0].seconds == doctest::Approx(4.0));
    CHECK(s[1].state == State::ToCome);

    model.start(RunStage::Odometry, 15.0);
    model.progress(412, 663);
    s = model.stages(20.0);
    CHECK(s[0].state == State::Done);
    CHECK(s[0].seconds == doctest::Approx(5.0));
    CHECK(s[0].total == 0);
    CHECK(s[1].state == State::Running);
    CHECK(s[1].done == 412);
    CHECK(s[1].total == 663);

    SUBCASE("a stage the plan doesn't name goes after those started")
    {
        model.start(RunStage::PassageFit, 30.0);
        s = model.stages(31.0);
        REQUIRE(s.size() == 4);
        CHECK(s[2].stage == RunStage::PassageFit);
        CHECK(s[2].state == State::Running);
        CHECK(s[3].stage == RunStage::Saving);
        CHECK(s[3].state == State::ToCome);
    }
    SUBCASE("the run's end ends its last stage")
    {
        model.start(RunStage::Saving, 30.0);
        model.finish(true, 33.0);
        s = model.stages(99.0);
        CHECK(s[2].state == State::Done);
        CHECK(s[2].seconds == doctest::Approx(3.0));
    }
    SUBCASE("an error stops the stage it came in; a new plan starts afresh")
    {
        model.finish(false, 25.0);
        s = model.stages(99.0);
        CHECK(s[1].state == State::Stopped);
        CHECK(s[1].seconds == doctest::Approx(10.0));
        CHECK(s[2].state == State::ToCome);
        model.plan({RunStage::Loading});
        s = model.stages(99.0);
        REQUIRE(s.size() == 1);
        CHECK(s[0].state == State::ToCome);
    }
}
