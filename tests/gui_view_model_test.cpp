#include <doctest/doctest.h>

#include "gui_view_model.h"

#include <chrono>
#include <filesystem>
#include <fstream>
#include <future>
#include <string>
#include <thread>
#include <vector>

// The GUI's view-model without a display: the settings and their source, starting a run, and the progress window's
// Pause/Resume. A recording notifier stands in for the view's message boxes.

namespace fs = std::filesystem;

namespace
{
    const fs::path repo_dir = LO_REPO_DIR;

    struct RecordingNotifier : RunNotifier
    {
        std::vector<std::string> refusals;
        std::vector<std::string> load_failures;
        std::vector<std::string> run_failures;
        int saved = 0;
        void run_refused(const std::string &reason) override { refusals.push_back(reason); }
        void load_failed(const std::string &folder) override { load_failures.push_back(folder); }
        void run_failed(const std::string &reason) override { run_failures.push_back(reason); }
        void run_saved(const std::string &, double, double) override { saved++; }
    };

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
    RecordingNotifier notifier;
    GuiViewModel model(notifier);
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
    RecordingNotifier notifier;
    GuiViewModel model(notifier);
    const std::string file = (repo_dir / "tests" / "data" / "l2_vertical.golden.toml").string();
    REQUIRE(model.load_parameters(file));
    CHECK(model.active_parameters() == file);
    CHECK(model.config().use_consistency);

    // an unreadable file changes nothing
    CHECK_FALSE(model.load_parameters((repo_dir / "tests" / "data" / "no_such_settings.toml").string()));
    CHECK(model.active_parameters() == file);
    CHECK(model.config().use_consistency);
}

TEST_CASE("gui view-model: Load parameters keeps nothing of the file loaded before")
{
    RecordingNotifier notifier;
    GuiViewModel model(notifier);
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

TEST_CASE("gui view-model: a run on a folder that doesn't exist doesn't start")
{
    RecordingNotifier notifier;
    GuiViewModel model(notifier);
    CHECK_FALSE(model.start_run((fs::temp_directory_path() / "lo_gui_view_model_test_no_such_folder").string()));
    CHECK_FALSE(model.running());
    model.wait_for_run();
    CHECK(notifier.load_failures.empty());
    CHECK(model.run_parameters().empty());
}

TEST_CASE("gui view-model: a run the loaded settings refuse doesn't start, and the reason goes to the notifier")
{
    TemporaryFolder folder;
    RecordingNotifier notifier;
    GuiViewModel model(notifier);
    // the passage stage switched on in an otherwise default file: it needs the loop closure, the rests, and the running
    // gyro bias estimate off (settings_refusals.h)
    const fs::path file = fs::temp_directory_path() / "lo_gui_view_model_test_refused.toml";
    std::ofstream(file, std::ios::binary) << "[passage_fit]\nuse_passage_fit = true\n";
    REQUIRE(model.load_parameters(file.string()));
    fs::remove(file);

    CHECK_FALSE(model.start_run(folder.path.string()));
    CHECK_FALSE(model.running());
    model.wait_for_run();
    REQUIRE(notifier.refusals.size() == 1);
    CHECK(notifier.refusals[0].find("use_passage_fit needs use_loop_closure = true") != std::string::npos);
    CHECK(notifier.refusals[0].find("gyro_bias_from_rests") != std::string::npos);
    CHECK(notifier.load_failures.empty());
    CHECK(notifier.saved == 0);
    CHECK(model.run_parameters().empty()); // no run started
    CHECK_FALSE(fs::exists(folder.path / "cache"));
}

TEST_CASE("gui view-model: a run on an empty folder fails to load")
{
    TemporaryFolder folder;
    RecordingNotifier notifier;
    GuiViewModel model(notifier);
    const std::string file = (repo_dir / "tests" / "data" / "l2_vertical.golden.toml").string();
    REQUIRE(model.load_parameters(file));

    REQUIRE(model.start_run(folder.path.string()));
    model.wait_for_run();
    CHECK_FALSE(model.running());
    REQUIRE(notifier.load_failures.size() == 1);
    CHECK(notifier.load_failures[0] == folder.path.string());
    CHECK(notifier.saved == 0);
    CHECK(model.run_parameters() == file); // the source when the run started
    CHECK(model.working_directory().empty()); // no file to take it from
    CHECK_FALSE(fs::exists(folder.path / "cache"));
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
