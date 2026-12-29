#include <doctest/doctest.h>

#include "gui_view_model.h"
#include "setting_file.h"
#include "setting_list.h"
#include "memory_point_store.h"
#include "planned_stages.h"
#include "still_recording.h"

#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <future>
#include <iterator>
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

    // the file is back: the same settings are saved after all, the ones edited before too
    CHECK(model.settings_unsaved());
    fs::copy_file(repo_dir / "tests" / "data" / "l2_vertical.golden.toml", file);
    GuiViewModel old;
    REQUIRE(old.load_parameters(file));
    REQUIRE(old.edit_settings(other.config())); // as it was when it went
    REQUIRE(model.edit_settings(config));
    CHECK_FALSE(model.settings_unsaved());
    CHECK(model.active_parameters() == file);
    REQUIRE(other.load_parameters(file));
    CHECK(changed_settings(other.config(), config).empty());
}

TEST_CASE("gui view-model: edited settings that can't be saved leave the file as it is")
{
    const TemporaryFolder folder;
    const fs::path file = folder.path / "settings.toml";
    const auto text_of = [](const fs::path &f) {
        std::ifstream in(f, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    };
    const auto write = [&](const std::string &text) { std::ofstream(file, std::ios::binary) << text; };
    OdometryConfig before, after;
    after.nr_iter = 77;
    std::string why;

    SUBCASE("a file that would not load")
    {
        write("[lidar_odometry_control]\nnr_iter = 100\nthis is no TOML\n");
        const std::string text = text_of(file);
        CHECK_FALSE(save_changed_settings(file, before, after, why));
        CHECK(why.find("would not load") != std::string::npos);
        CHECK(text_of(file) == text);
    }
    SUBCASE("a file that someone else changed meanwhile")
    {
        write("[lidar_odometry_control]\nnr_iter = 100\nmax_distance_lidar = 12.5\n");
        const std::string text = text_of(file);
        CHECK_FALSE(save_changed_settings(file, before, after, why));
        CHECK(why.find("max_distance_lidar") != std::string::npos);
        CHECK(text_of(file) == text);
    }
    SUBCASE("a write-protected file")
    {
        write("[lidar_odometry_control]\nnr_iter = 100\n");
        const std::string text = text_of(file);
        fs::permissions(file, fs::perms::owner_write | fs::perms::group_write | fs::perms::others_write, fs::perm_options::remove);
        const bool saved = save_changed_settings(file, before, after, why);
        fs::permissions(file, fs::perms::owner_write, fs::perm_options::add);
        CHECK_FALSE(saved);
        CHECK(text_of(file) == text);
    }
    CHECK_FALSE(fs::exists(folder.path / "settings.toml.tmp"));
}

// Every setting of every settings file, changed and saved on its own: the file then differs in that setting's line alone,
// and gives every other setting the value it had.
TEST_CASE("gui view-model: each setting of the shipped files, edited and saved, changes no other")
{
    const auto lines_of = [](const std::string &text) {
        std::vector<std::string> lines;
        std::size_t from = 0;
        for (std::size_t end; (end = text.find('\n', from)) != std::string::npos; from = end + 1)
            lines.push_back(text.substr(from, end - from));
        lines.push_back(text.substr(from));
        return lines;
    };
    const TemporaryFolder folder;
    const fs::path file = folder.path / "settings.toml";
    int files = 0, saved = 0, added = 0;
    for (const fs::directory_entry &entry : fs::directory_iterator(repo_dir / "settings"))
    {
        if (entry.path().extension() != ".toml")
            continue;
        files++;
        std::ifstream in(entry.path(), std::ios::binary);
        const std::string text((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        GuiViewModel shipped;
        REQUIRE(shipped.load_parameters(entry.path().string()));
        const OdometryConfig before = shipped.config();
        OdometryConfig counted = before;
        const std::vector<SettingGroup> groups = setting_list(counted);
        for (std::size_t g = 0; g < groups.size(); g++)
            for (std::size_t k = 0; k < groups[g].settings.size(); k++)
            {
                OdometryConfig after = before;
                const Setting setting = setting_list(after)[g].settings[k];
                CAPTURE(entry.path().filename().string());
                CAPTURE(groups[g].name);
                CAPTURE(setting.name);
                CHECK_FALSE(setting_description(setting.name).empty());
                if (bool *const *on = std::get_if<bool *>(&setting.value))
                    **on = !**on;
                else if (int *const *whole = std::get_if<int *>(&setting.value))
                    **whole += 1;
                else if (double *const *number = std::get_if<double *>(&setting.value))
                    **number = -**number / 3.0 + 0.1;
                else
                    **std::get_if<std::string *>(&setting.value) += "1-2";
                REQUIRE(changed_settings(before, after).size() == 1);

                fs::copy_file(entry.path(), file, fs::copy_options::overwrite_existing);
                std::string why;
                REQUIRE_MESSAGE(save_changed_settings(file, before, after, why), why);
                GuiViewModel model;
                REQUIRE(model.load_parameters(file.string()));
                CHECK(changed_settings(model.config(), after).empty());
                saved++;

                // the lines before and after the changed one are the file's own
                std::ifstream out(file, std::ios::binary);
                const std::vector<std::string> a = lines_of(text),
                                               b = lines_of(std::string((std::istreambuf_iterator<char>(out)), std::istreambuf_iterator<char>()));
                std::size_t head = 0, tail = 0;
                while (head < a.size() && head < b.size() && a[head] == b[head])
                    head++;
                while (tail < a.size() - head && tail < b.size() - head && a[a.size() - 1 - tail] == b[b.size() - 1 - tail])
                    tail++;
                const std::size_t gone = a.size() - head - tail, come = b.size() - head - tail;
                CHECK(gone <= 1);
                CHECK((gone == 1 ? come == 1 : come <= 3));
                added += gone == 0 ? 1 : 0;
            }
    }
    CHECK(files == 4);
    MESSAGE(saved << " settings saved in " << files << " files, " << added << " of them not in the file before");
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
    // named, so the pick doesn't fail without a word (the user, 2026-12-15)
    CHECK(model.recording_problem().find("lo_gui_view_model_test_no_such_folder") != std::string::npos);
    CHECK_FALSE(model.can_start());
    CHECK_FALSE(model.start_run());
    CHECK_FALSE(model.running());
    model.wait_for_run();
    CHECK(model.status().state == RunState::NothingLoaded);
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
    // the log and the settings stay, in a folder named as failed (11.10)
    int left = 0, logs = 0;
    for (const auto &entry : fs::directory_iterator(folder.path / "lio_result_0_failed"))
    {
        left++;
        logs += entry.path().filename().string().starts_with("dMapper_log_");
    }
    CHECK(left == 2);
    CHECK(logs == 1);
}

TEST_CASE("gui view-model: a point cloud that cannot be opened fails the run with the file's name, and the window goes on")
{
    TemporaryFolder folder;
    REQUIRE(write_still_recording(folder.path));
    std::ofstream(folder.path / "lidar0000.laz", std::ios::binary) << "this is not a point cloud";
    GuiViewModel model;
    REQUIRE(model.pick_recording(folder.path.string()));
    REQUIRE(model.start_run());
    model.wait_for_run();
    CHECK(model.status().state == RunState::Failed);
    INFO(model.status().reason);
    CHECK(model.status().reason.find("'lidar0000.laz' cannot be opened") != std::string::npos);
    CHECK(model.can_start());
}

TEST_CASE("gui view-model: a point cloud that breaks off is processed as far as it goes, and the result card says so")
{
    TemporaryFolder folder;
    REQUIRE(write_still_recording(folder.path));
    fs::resize_file(folder.path / "lidar0000.laz", fs::file_size(folder.path / "lidar0000.laz") * 3 / 4);
    GuiViewModel model;
    REQUIRE(model.pick_recording(folder.path.string()));
    REQUIRE(model.start_run());
    model.wait_for_run();
    INFO(model.status().reason);
    REQUIRE(model.status().state == RunState::Finished);
    REQUIRE(model.status().summary.has_value());
    REQUIRE(model.status().summary->warnings.size() == 1);
    CHECK(model.status().summary->warnings[0].find("'lidar0000.laz' breaks off") != std::string::npos);
}

TEST_CASE("gui view-model: a damaged line in the IMU file does not end the walk there, and the result card says so")
{
    TemporaryFolder folder;
    REQUIRE(write_still_recording(folder.path));
    const auto windows_of_run = [&](std::vector<std::string> &warnings)
    {
        GuiViewModel model;
        REQUIRE(model.pick_recording(folder.path.string()));
        REQUIRE(model.start_run());
        model.wait_for_run();
        INFO(model.status().reason);
        REQUIRE(model.status().state == RunState::Finished);
        REQUIRE(model.status().summary.has_value());
        warnings = model.status().summary->warnings;
        return model.run().windows.size();
    };
    std::vector<std::string> warnings;
    const std::size_t whole = windows_of_run(warnings);
    CHECK(warnings.empty());

    const fs::path file = folder.path / "imu0000.csv";
    std::string text;
    {
        std::ifstream in(file, std::ios::binary);
        text.assign(std::istreambuf_iterator<char>(in), {});
    }
    const std::size_t middle = text.find('\n', text.size() / 2) + 4; // inside a time stamp, half way through the walk
    text[middle] = '#';
    std::ofstream(file, std::ios::binary) << text;
    CHECK(windows_of_run(warnings) >= whole - 1);
    REQUIRE(warnings.size() == 1);
    CHECK(warnings[0].find("'imu0000.csv' is damaged: 1 of its 800 lines") != std::string::npos);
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
    CHECK(status.summary->warnings.empty());
    CHECK_FALSE(status.summary->passage_fit.ran);
    CHECK(model.run().windows.size() > 10);
    CHECK(status.summary->windows_judged == static_cast<int>(model.run().windows.size()));
    CHECK(status.summary->windows_flagged.has_value());
    CHECK_FALSE(fs::exists(folder.path / "lio_result_0" / "window_terms.csv"));
    // the window record, on by default since 2026-12-14: one record_* folder with its manifest (master review)
    {
        int records = 0;
        for (const auto &entry : fs::directory_iterator(folder.path / "lio_result_0"))
            if (entry.is_directory() && entry.path().filename().string().rfind("record_", 0) == 0)
                records += fs::exists(entry.path() / "run_manifest.json") ? 1 : 100;
        CHECK(records == 1);
    }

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

TEST_CASE("gui view-model: a folder with a second laz is refused when it is picked, and again at Start if one came since")
{
    const fs::path one = fs::temp_directory_path() / "dmapper_one_laz", two = fs::temp_directory_path() / "dmapper_two_laz";
    for (const fs::path &folder : {one, two})
    {
        fs::remove_all(folder);
        fs::create_directories(folder);
        for (const char *name : {"lidar0001.laz", "imu0001.csv"})
            std::ofstream(folder / name) << "x"; // only counted, never read
    }
    std::ofstream(two / "lidar0002.laz") << "x";
    const std::string why = "The folder holds 2 laz files. A recording is one laz and one IMU csv: keep each recording in a "
                            "folder of its own.";
    GuiViewModel model;
    CHECK_FALSE(model.pick_recording(two.string()));
    CHECK(model.recording_problem() == why);
    CHECK(model.recording().empty());
    CHECK_FALSE(model.can_start());

    REQUIRE(model.pick_recording(one.string()));
    CHECK(model.recording_problem().empty());
    CHECK_FALSE(model.pick_recording(two.string())); // the good one picked before is not left for Start
    CHECK(model.recording_problem() == why);
    CHECK(model.recording().empty());
    CHECK_FALSE(model.can_start());
    CHECK(model.status().state == RunState::NothingLoaded);
    REQUIRE(model.pick_recording(one.string()));
    std::ofstream(one / "lidar0002.laz") << "x";
    CHECK_FALSE(model.start_run());
    CHECK(model.recording_problem() == why);
    CHECK_FALSE(model.running());
    CHECK_FALSE(model.run_tab()); // nothing was begun, so nothing that is read was stopped
    fs::remove_all(one);
    fs::remove_all(two);
}

TEST_CASE("gui progress: pause holds the run at its next checkpoint until resume; reset starts afresh")
{
    SilentReporter console;
    std::atomic<int> changes{0};
    GuiProgress progress(console, [&] { changes++; });

    progress.stage_started(RunStage::Odometry);
    progress.progress(3, 10);
    CHECK(progress.windows_done() == 3);
    CHECK(progress.fraction() == doctest::Approx(0.3));

    progress.checkpoint(); // not paused: passes
    progress.set_paused(true);
    CHECK_FALSE(progress.parked()); // it still computes, up to its next checkpoint
    const int before = changes;
    std::atomic<bool> passed{false};
    std::thread run([&] {
        progress.checkpoint();
        passed = true;
    });
    std::this_thread::sleep_for(std::chrono::milliseconds(50));
    CHECK_FALSE(passed.load());
    CHECK(progress.parked());
    CHECK(changes == before + 1); // the window is told: what waits may be read now
    progress.set_paused(false);
    CHECK_FALSE(progress.parked());
    run.join();
    CHECK(passed.load());

    progress.set_paused(true);
    progress.reset();
    CHECK_FALSE(progress.paused());
    CHECK(progress.windows_done() == 0);
    CHECK(progress.stage() == RunStage::Loading);
    CHECK(progress.fraction() == 0.0f);
}

TEST_CASE("gui progress: a cancelled run ends at its next checkpoint, a paused one at once; the next run isn't")
{
    SilentReporter console;
    GuiProgress progress(console);
    progress.stage_started(RunStage::Odometry);
    progress.set_paused(true);
    std::atomic<bool> ended{false};
    std::thread run([&] {
        try
        {
            progress.checkpoint();
        }
        catch (const RunCancelled &)
        {
            ended = true;
        }
    });
    while (!progress.parked())
        std::this_thread::yield();
    progress.cancel();
    run.join();
    CHECK(ended.load());
    CHECK_FALSE(progress.parked());
    CHECK_THROWS_AS(progress.checkpoint(), RunCancelled);
    progress.reset();
    CHECK_FALSE(progress.cancelled());
    progress.checkpoint();
}

TEST_CASE("gui progress: the clock of a stage stands while the run is paused")
{
    StageModel model;
    model.plan({RunStage::Loading, RunStage::Odometry});
    model.start(RunStage::Loading, 10.0);
    model.pause(14.0);
    model.pause(15.0); // another reading thread comes to its checkpoint: the pause began before
    CHECK(model.stages(100.0)[0].seconds == doctest::Approx(4.0));
    CHECK(model.paused_seconds(100.0) == doctest::Approx(86.0));
    model.resume(114.0);
    CHECK(model.stages(116.0)[0].seconds == doctest::Approx(6.0));
    model.start(RunStage::Odometry, 117.0);
    CHECK(model.stages(120.0)[0].seconds == doctest::Approx(7.0));
    model.pause(119.0);
    model.finish(false, 200.0); // stopped while paused
    CHECK(model.stages(300.0)[1].seconds == doctest::Approx(2.0));
    CHECK(model.paused_seconds(300.0) == doctest::Approx(181.0));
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

TEST_CASE("gui view model: the session's log also goes to a file, flushed at once; the session before kept beside it")
{
    // the user, 2026-12-17: the window's log must be readable after it is closed
    const std::filesystem::path dir = std::filesystem::temp_directory_path() / "dmapper_gui_log_test";
    std::filesystem::remove_all(dir);
    const std::filesystem::path file = dir / "gui_log.txt";
    const auto text = [](const std::filesystem::path &f) {
        std::ifstream in(f, std::ios::binary);
        return std::string(std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>());
    };
    {
        GuiViewModel model;
        log_info(model.log()) << "before the file";
        REQUIRE(model.write_log_to(file));
        log_warning(model.log()) << "first session";
        CHECK(text(file).find("first session") != std::string::npos); // readable while the window is open
        CHECK(text(file).find("before the file") != std::string::npos); // kept until the file opened
        // another path from the settings: the log goes on there
        REQUIRE(model.write_log_to(dir / "moved.txt"));
        log_info(model.log()) << "after the move";
        CHECK(text(dir / "moved.txt").find("after the move") != std::string::npos);
        CHECK(text(dir / "moved.txt").find("before the file") == std::string::npos);
        CHECK(text(file).find("after the move") == std::string::npos);
    }
    {
        GuiViewModel model;
        REQUIRE(model.write_log_to(file));
        log_info(model.log()) << "second session";
        CHECK(text(file).find("second session") != std::string::npos);
        CHECK(text(file).find("first session") == std::string::npos);
        CHECK(text(dir / "gui_log.previous.txt").find("WARNING first session") != std::string::npos);
    }
    std::filesystem::remove_all(dir); // the file closed with its window
}
