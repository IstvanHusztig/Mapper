// The Processing tabs' setups and their queue, and the Results tabs' contents (per-term-probes 10.6d, design D38):
// without a window.

#include <doctest/doctest.h>

#include "gui_view_model.h"
#include "run_follower.h"
#include "run_queue.h"
#include "still_recording.h"

#include <atomic>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <functional>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    struct Folder
    {
        fs::path path;
        explicit Folder(const std::string &name) : path(fs::temp_directory_path() / ("dmapper_queue_" + name))
        {
            fs::remove_all(path);
            fs::create_directories(path);
        }
        ~Folder()
        {
            std::error_code error;
            fs::remove_all(path, error);
        }
        std::string text() const { return path.string(); }
    };
}

TEST_CASE("run queue: in the order added, each tab once; one taken out does not run")
{
    RunQueue queue;
    CHECK_FALSE(queue.next());
    queue.add(3);
    queue.add(1);
    queue.add(2);
    queue.add(3); // keeps its place
    CHECK(queue.size() == 3);
    CHECK(queue.place(3) == 1);
    CHECK(queue.place(2) == 3);
    CHECK(queue.place(7) == 0);
    CHECK(queue.take_out(1));
    CHECK_FALSE(queue.take_out(1));
    CHECK(queue.next() == 3);
    CHECK(queue.next() == 2);
    CHECK_FALSE(queue.next());
}

TEST_CASE("processing tabs: each its own settings and recording; a new one starts with the defaults")
{
    const Folder a("a"), b("b");
    GuiViewModel model;
    model.select_setup(1);
    REQUIRE(model.pick_recording(a.text()));
    OdometryConfig changed = model.config();
    changed.use_loop_closure = !changed.use_loop_closure;
    model.edit_settings(changed); // no file is loaded: they hold for this tab only
    model.select_setup(2);
    CHECK(model.recording().empty());
    CHECK(model.status().state == RunState::NothingLoaded);
    CHECK(model.config().use_loop_closure != changed.use_loop_closure);
    REQUIRE(model.pick_recording(b.text()));
    model.select_setup(1);
    CHECK(model.recording() == a.text());
    CHECK(model.config().use_loop_closure == changed.use_loop_closure);
    CHECK(model.recording_of(2) == b.text());
    CHECK(model.close_setup(1));
    CHECK(model.recording_of(1).empty());
    CHECK(model.recording_of(2) == b.text());
}

namespace
{
    // holds the run's thread at its first message until released, so a run surely goes while the test looks
    struct HeldRun
    {
        std::thread::id window = std::this_thread::get_id();
        std::atomic<bool> held{true};
        std::function<void()> callback()
        {
            return [this] {
                while (held && std::this_thread::get_id() != window)
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
            };
        }
    };
}

TEST_CASE("processing tabs: a tab's settings are those of the file it names, also when another tab changed it")
{
    // master review of 2026-12-23: a new tab named the edited file and ran with the settings from the program's start
    const Folder files("settings"), recording("recording");
    const std::string file = (std::filesystem::path(files.text()) / "settings.toml").string();
    std::filesystem::copy_file(std::filesystem::path(LO_REPO_DIR) / "settings" / "livox-vertical.toml", file);
    GuiViewModel model;
    model.load_default_parameters(file);
    const auto apply = [&](int iterations) {
        OdometryConfig edited = model.config();
        edited.nr_iter = iterations;
        REQUIRE(model.edit_settings(edited));
    };
    model.select_setup(2);
    model.select_setup(1);
    apply(77);
    REQUIRE(model.active_parameters() == file); // saved
    model.select_setup(3); // new
    CHECK(model.config().nr_iter == 77);
    CHECK(model.active_parameters() == file);
    model.select_setup(2); // open since before the edit
    CHECK(model.config().nr_iter == 77);
    CHECK_FALSE(model.settings_unsaved());

    // changed while the tab is in front (another window, an editor): its Start uses the file as it is then
    GuiViewModel other;
    REQUIRE(other.load_parameters(file));
    OdometryConfig elsewhere = other.config();
    elsewhere.nr_iter = 78;
    REQUIRE(other.edit_settings(elsewhere));
    model.select_setup(2); // as the window does in every frame: the file is not read each time
    CHECK(model.config().nr_iter == 77);
    REQUIRE(model.pick_recording(recording.text()));
    REQUIRE(model.start_run()); // it fails to load, which is enough here
    model.wait_for_run();
    CHECK(model.run_config().nr_iter == 78);

    // edits the file hasn't got stay with their tab, and a file that is gone changes nothing
    std::filesystem::remove(file);
    apply(79);
    CHECK(model.settings_unsaved());
    model.select_setup(3);
    CHECK(model.config().nr_iter == 77);
    std::filesystem::copy_file(std::filesystem::path(LO_REPO_DIR) / "settings" / "livox-vertical.toml", file);
    model.select_setup(2);
    CHECK(model.config().nr_iter == 79);
    CHECK(model.active_parameters() == file + " (edited)");
}

TEST_CASE("processing tabs: started runs go one after the other in the order of Start; a failed one does not stop the rest")
{
    // empty folders: each run fails to load, on the run's own thread as a real one
    const Folder a("run_a"), b("run_b"), c("run_c"), d("run_d");
    const Folder *const folders[] = {&a, &b, &c, &d};
    HeldRun run;
    GuiViewModel model(run.callback());
    for (std::uint64_t tab = 1; tab <= 4; tab++)
    {
        model.select_setup(tab);
        REQUIRE(model.pick_recording(folders[tab - 1]->text()));
    }
    for (const std::uint64_t tab : {1, 3, 2, 4})
    {
        model.select_setup(tab);
        REQUIRE(model.start_run());
        CHECK(model.busy());
        CHECK_FALSE(model.start_run());                      // once is enough
        CHECK_FALSE(model.pick_recording(a.text()));         // fixed while it goes or waits
        // so are its settings: what the tab shows is what its run reads
        CHECK_FALSE(model.load_parameters(LO_REPO_DIR "/settings/l2-vertical.toml"));
        CHECK_FALSE(model.edit_settings(OdometryConfig{}));
        CHECK(model.active_parameters() == "built-in defaults");
    }
    CHECK(model.run_tab() == 1);
    CHECK(model.runs_waiting() == 3);
    CHECK(model.status_of(3).state == RunState::Queued);
    CHECK_FALSE(model.close_setup(1)); // its run goes
    CHECK_FALSE(model.start_waiting_run());

    model.select_setup(2);
    CHECK(model.queue_place() == 2);
    CHECK(model.leave_queue());
    CHECK(model.status().state == RunState::Ready);
    CHECK(model.close_setup(4)); // a waiting one: off the queue
    CHECK(model.runs_waiting() == 1);

    run.held = false;
    model.wait_for_run();
    CHECK(model.status_of(1).state == RunState::Failed);
    REQUIRE(model.start_waiting_run());
    CHECK(model.run_tab() == 3);
    model.wait_for_run();
    CHECK(model.status_of(3).state == RunState::Failed);
    CHECK_FALSE(model.start_waiting_run());
    CHECK(model.status_of(2).state == RunState::Ready); // taken out: it did not run
}

TEST_CASE("run queue: the PC stays awake while a run goes or waits for its turn, not for a paused one")
{
    const Folder a("awake_a"), b("awake_b");
    HeldRun run;
    GuiViewModel model(run.callback());
    model.select_setup(1);
    REQUIRE(model.pick_recording(a.text()));
    CHECK_FALSE(model.must_stay_awake());
    REQUIRE(model.start_run());
    CHECK(model.must_stay_awake());
    model.pause_run();
    CHECK_FALSE(model.must_stay_awake());
    model.resume_run();
    CHECK(model.must_stay_awake());
    model.select_setup(2);
    REQUIRE(model.pick_recording(b.text()));
    REQUIRE(model.start_run());
    run.held = false;
    model.wait_for_run();
    CHECK_FALSE(model.running());
    CHECK(model.must_stay_awake()); // the next one is about to start
    REQUIRE(model.start_waiting_run());
    model.wait_for_run();
    CHECK_FALSE(model.must_stay_awake());
}

TEST_CASE("results tabs: what is asked for is read one after the other, the tab in front first; a run holds them back")
{
    const Folder a("result_a"), b("result_b"), c("result_c"); // no results: each load ends with its reason
    ConsoleReporter console;
    bool run_going = false;
    OpenedResults results(console, [] {}, [&] { return run_going; });
    results.ask(5, a.text());
    results.ask(6, b.text());
    results.ask(7, c.text());
    results.select(6);
    CHECK(results.folder(5) == a.text()); // it stands for it already while it waits
    run_going = true;
    results.hold();
    CHECK(results.waiting(6) == b.text());
    run_going = false;
    REQUIRE(results.open_next());
    CHECK(results.waiting(6).empty()); // the tab in front first
    CHECK(results.waiting(5) == a.text());
    results.of(6).wait_for_result();
    CHECK_FALSE(results.of(6).result_error().empty());
    CHECK(results.folder(6).empty());
    results.close(5); // not read any more
    CHECK(results.find(5) == nullptr);
    REQUIRE(results.open_next());
    CHECK(results.waiting(7).empty());
    results.of(7).wait_for_result();
    CHECK_FALSE(results.open_next());
    CHECK(results.selected() == 6);
    results.close(6);
    CHECK(results.selected() == 0); // the empty one that is always there
    CHECK(results.folder(0).empty());
}

namespace
{
    // the window's parts that follow the runs, driven as App does it
    struct Followed
    {
        GuiViewModel model;
        RunView view;
        TabBook tabs;
        RunFollower runs{model, view, tabs, "Results"};

        // a Processing tab with this recording, in front
        std::uint64_t tab(const Folder &folder)
        {
            tabs.choose_type("Processing");
            const std::uint64_t id = tabs.front().empty() ? tabs.front().id : tabs.add();
            show(id);
            REQUIRE(model.pick_recording(folder.text()));
            tabs.fill(id, folder.text(), "a recording");
            return id;
        }
        void show(std::uint64_t id)
        {
            tabs.bring_to_front(id);
            model.select_setup(id);
            view.show_run(id);
        }
        void start(std::uint64_t id)
        {
            show(id);
            runs.start();
        }
        // until nothing runs, waits or is read any more
        void finish()
        {
            const auto end = std::chrono::steady_clock::now() + std::chrono::minutes(2);
            while (std::chrono::steady_clock::now() < end)
            {
                const bool more = runs.update();
                bool reading = false;
                for (const Tab &t : tabs.tabs())
                    if (const OpenResult *r = model.results().find(t.id))
                        reading = reading || !r->result_loading().empty() || !model.results().waiting(t.id).empty();
                if (!more && !reading && !model.running() && !runs.run_to_take())
                {
                    runs.update(); // what was read last goes into the view
                    return;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
            FAIL("the runs did not end");
        }
        const Tab *result_tab(const Folder &folder, int number)
        {
            return tabs.find_folder("Results", (folder.path / ("lio_result_" + std::to_string(number))).string());
        }
    };
}

TEST_CASE("runs followed: each finished run's result gets a tab and is read when the queue is done; the watched one comes to the front")
{
    const Folder a("follow_a"), broken("follow_broken"), b("follow_b");
    REQUIRE(write_still_recording(a.path));
    REQUIRE(write_still_recording(b.path));
    Followed f;
    const std::uint64_t first = f.tab(a), second = f.tab(broken), third = f.tab(b);
    f.start(first);
    f.start(second);
    f.start(third); // stays in front
    f.finish();
    CHECK(f.model.status_of(first).state == RunState::Finished);
    CHECK(f.model.status_of(second).state == RunState::Failed);
    CHECK(f.model.status_of(third).state == RunState::Finished);
    const Tab *of_a = f.result_tab(a, 0), *of_b = f.result_tab(b, 0);
    REQUIRE(of_a);
    REQUIRE(of_b);
    CHECK(of_a->marked_new);
    CHECK(f.tabs.front().id == of_b->id);
    CHECK(f.tabs.tabs().size() == 5);
    // each result in the session of its own tab
    f.view.show_result(of_a->id);
    f.runs.update(); // the frame after the tab came to the front: what it read goes into its session
    CHECK(f.view.front_session().nodes().size() > 100);
    CHECK(f.view.front_session().points() > 0);
    CHECK(f.view.scene().points() == f.view.front_session().points()); // only the shown tab's
    f.view.close(of_a->id);
    f.view.show_result(of_b->id);
    f.runs.update();
    CHECK(f.view.front_session().points() > 0); // the other tab's is untouched
}

TEST_CASE("runs followed: a Start pressed before an ended run was taken does not lose that run")
{
    const Folder a("ended_a"), b("ended_b");
    REQUIRE(write_still_recording(a.path));
    REQUIRE(write_still_recording(b.path));
    Followed f;
    const std::uint64_t first = f.tab(a), second = f.tab(b);
    f.start(first);
    f.model.wait_for_run();
    CHECK(f.runs.run_to_take());
    f.start(second); // no update in between
    f.finish();
    CHECK(f.result_tab(a, 0));
    CHECK(f.result_tab(b, 0));
}

TEST_CASE("runs followed: a tab run twice brings its last result to the front")
{
    const Folder a("twice_a"), b("twice_b");
    REQUIRE(write_still_recording(a.path));
    REQUIRE(write_still_recording(b.path));
    Followed f;
    const std::uint64_t first = f.tab(a), second = f.tab(b);
    f.start(first);
    f.start(second);
    while (f.model.run_tab() != second)
    {
        f.runs.update();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    f.start(first); // again, its first result still waiting to be read
    f.finish();
    REQUIRE(f.result_tab(a, 1));
    CHECK(f.tabs.front().id == f.result_tab(a, 1)->id);
    CHECK(f.result_tab(a, 0)->marked_new);
}

TEST_CASE("runs followed: a preview still being rebuilt does not stop the queue when another run starts")
{
    const Folder a("rebuild_a"), b("rebuild_b"), c("rebuild_c");
    REQUIRE(write_still_recording(a.path));
    Followed f;
    const std::uint64_t first = f.tab(a), second = f.tab(b), third = f.tab(c);
    f.start(first);
    f.start(second);
    f.model.wait_for_run();
    f.runs.update(); // the run is taken, its preview begun
    REQUIRE(f.view.rebuilding());
    f.show(second);
    REQUIRE(f.model.leave_queue());
    f.start(third);
    f.start(second);
    f.finish();
    CHECK(f.model.status_of(third).state == RunState::Failed); // empty folders: they ran
    CHECK(f.model.status_of(second).state == RunState::Failed);
}

TEST_CASE("run queue: a run stopped by closing its tab saves nothing, touches no older result, and the next in the queue runs")
{
    const Folder a("stopped_a"), b("stopped_b");
    REQUIRE(write_still_recording(a.path));
    REQUIRE(write_still_recording(b.path));
    fs::create_directories(a.path / "lio_result_0"); // an older result
    std::ofstream(a.path / "lio_result_0" / "mine.txt") << "kept";
    for (const bool paused : {false, true})
    {
        CAPTURE(paused);
        Followed f;
        const std::uint64_t first = f.tab(a);
        f.start(first);
        if (paused)
            f.model.pause_run();
        const std::uint64_t second = f.tab(b);
        f.start(second);
        CHECK(f.model.runs_waiting() == 1);
        CHECK_FALSE(f.model.close_setup(first)); // its run goes
        f.model.cancel_run();
        f.model.cancel_run(); // once is enough
        f.model.wait_for_run();
        CHECK(f.model.status_of(first).state == RunState::Cancelled);
        CHECK(f.model.close_setup(first));
        f.finish();
        CHECK(f.model.status_of(second).state == RunState::Finished);
        std::vector<std::string> results;
        for (const auto &entry : fs::directory_iterator(a.path))
            if (entry.path().filename().string().starts_with("lio_result"))
                results.push_back(entry.path().filename().string());
        CHECK(results == std::vector<std::string>{"lio_result_0"});
        CHECK(fs::exists(a.path / "lio_result_0" / "mine.txt"));
    }
}

TEST_CASE("run queue: a run stopped while its result is written leaves no part of it")
{
    const Folder a("stopped_saving");
    REQUIRE(write_still_recording(a.path));
    GuiViewModel model;
    REQUIRE(model.pick_recording(a.text()));
    REQUIRE(model.start_run());
    const auto until = std::chrono::steady_clock::now() + std::chrono::minutes(1);
    const auto begun = [&] { return fs::exists(a.path / "lio_result_0"); }; // lio_result_0_running from the start
    while (model.running() && !begun() && std::chrono::steady_clock::now() < until)
        std::this_thread::yield();
    model.cancel_run();
    model.wait_for_run();
    if (model.status().state == RunState::Finished) // it was done before the stop came: then all of it is there
        CHECK(begun());
    else
    {
        CHECK(model.status().state == RunState::Cancelled);
        CHECK_FALSE(begun());
        CHECK_FALSE(fs::exists(a.path / "lio_result_0_running"));
    }
}

TEST_CASE("run queue: a run stopped while saving, which then fails, leaves no part of its result either")
{
    const Folder a("stopped_failing");
    REQUIRE(write_still_recording(a.path));
    const fs::path part = a.path / "lio_result_0";
    GuiViewModel *run = nullptr;
    bool done = false; // on the run's thread only
    GuiViewModel model([&] {
        if (done || !run || !run->running() || run->progress().stage() != RunStage::Saving)
            return;
        done = true;
        fs::create_directories(part); // begun, then stopped, then an error before the run's next checkpoint
        std::ofstream(part / "part.txt") << "part";
        run->cancel_run();
        throw std::runtime_error("the disk is full");
    });
    run = &model;
    REQUIRE(model.pick_recording(a.text()));
    REQUIRE(model.start_run());
    model.wait_for_run();
    CHECK(done);
    CHECK(model.status().state == RunState::Cancelled);
    CHECK_FALSE(fs::exists(part));
}

TEST_CASE("run queue: a run stopped just as its recording turns out not to be loadable leaves nothing")
{
    const Folder a("stopped_loading");
    REQUIRE(write_still_recording(a.path));
    const fs::path settings = a.path / "settings.toml"; // no rest of 4 s in the recording: the load fails
    std::ofstream(settings, std::ios::binary) << "[gyro_bias_estimation]\ngyro_bias_from_rests = true\n";
    GuiViewModel *run = nullptr;
    bool stop = false, stopped = false; // on the run's thread while it goes
    GuiViewModel model([&] {
        if (!stop || stopped || !run->running())
            return;
        for (const LogEntry &entry : run->log_buffer().read(0).entries)
            stopped = stopped || entry.text.find("gyro_bias_from_rests = true: ") != std::string::npos;
        if (stopped)
            run->cancel_run();
    });
    run = &model;
    REQUIRE(model.load_parameters(settings.string()));
    REQUIRE(model.pick_recording(a.text()));
    for (const bool with_stop : {true, false})
    {
        CAPTURE(with_stop);
        stop = with_stop;
        REQUIRE(model.start_run());
        model.wait_for_run();
        CHECK(model.status().state == (with_stop ? RunState::Cancelled : RunState::Refused));
        CHECK_FALSE(fs::exists(a.path / "lio_result_0_running"));
        CHECK(fs::exists(a.path / "lio_result_0_failed") == !with_stop);
    }
    CHECK(stopped);
}

TEST_CASE("run queue: the duration saved with a result leaves out the pauses")
{
    using Clock = std::chrono::steady_clock;
    const Folder a("paused_duration");
    REQUIRE(write_still_recording(a.path));
    GuiViewModel *run = nullptr;
    std::optional<Clock::time_point> odometry, saving; // on the run's thread until it is over
    GuiViewModel model([&] {
        if (!run || !run->running())
            return;
        const RunStage stage = run->progress().stage();
        if (stage == RunStage::Odometry && !odometry)
        {
            odometry = Clock::now();
            run->progress().set_paused(true);
        }
        if (stage == RunStage::Saving && !saving)
            saving = Clock::now();
    });
    run = &model;
    REQUIRE(model.pick_recording(a.text()));
    REQUIRE(model.start_run());
    const auto until = Clock::now() + std::chrono::minutes(1);
    while (model.running() && !model.progress().parked() && Clock::now() < until)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    CHECK(model.progress().parked());
    std::this_thread::sleep_for(std::chrono::seconds(1));
    model.progress().set_paused(false);
    model.wait_for_run();
    const RunStatus status = model.status();
    REQUIRE(status.state == RunState::Finished);
    REQUIRE((odometry && saving && status.summary));
    const double with_pause = std::chrono::duration<double>(*saving - *odometry).count();
    CHECK(status.summary->elapsed_seconds > 0.0);
    CHECK(status.summary->elapsed_seconds < with_pause - 0.9);
}

namespace
{
    // a run from whose cache one window's points are gone once the stage begins
    RunStatus run_without_points(const Folder &recording, RunStage stage, const std::string &points)
    {
        REQUIRE(write_still_recording(recording.path));
        GuiViewModel *run = nullptr;
        std::atomic<bool> gone{false};
        GuiViewModel model([&] {
            if (!gone && run && run->running() && run->progress().stage() == stage)
                gone = fs::remove(recording.path / "cache" / points);
        });
        run = &model;
        REQUIRE(model.pick_recording(recording.text()));
        REQUIRE(model.start_run());
        model.wait_for_run();
        CHECK(gone);
        return model.status();
    }
}

TEST_CASE("run queue: a run whose result could not be saved whole has failed, and says what is missing")
{
    const Folder a("not_whole");
    const RunStatus status = run_without_points(a, RunStage::Saving, "original_points_2.cache");
    CHECK(status.state == RunState::Failed);
    CHECK(status.reason.find("The result is not complete, this could not be saved: the points of window 3") != std::string::npos);
}

TEST_CASE("run queue: a run whose odometry stopped early has failed, with what it reached saved")
{
    const Folder a("stopped_early");
    const RunStatus status = run_without_points(a, RunStage::Odometry, "intermediate_points_2.cache");
    CHECK(status.state == RunState::Failed);
    CHECK(status.reason.find("The odometry stopped before the end of the recording") != std::string::npos);
    REQUIRE(status.summary);
    CHECK(fs::exists(fs::path(status.summary->folder) / "session_poses.mrp"));
}
