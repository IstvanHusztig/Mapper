#include <doctest/doctest.h>

#include "app_settings.h"
#include "odometry_config.h"
#include "setting_list.h"
#include "toml_io.h"

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <set>
#include <string>
#include <string_view>
#include <vector>

namespace fs = std::filesystem;

namespace
{
    struct Messages : Logger
    {
        std::vector<std::string> texts;
        void write(LogLevel, std::string_view message) override { texts.emplace_back(message); }
        bool name(const std::string &text) const
        {
            return std::any_of(texts.begin(), texts.end(), [&](const std::string &t) { return t.find(text) != std::string::npos; });
        }
    };

    struct File
    {
        fs::path path = fs::temp_directory_path() / "dmapper_app_settings_test" / "app_settings.toml";
        File() { fs::remove_all(path.parent_path()); }
        ~File() { fs::remove_all(path.parent_path()); }
        void write(const std::string &text) const
        {
            fs::create_directories(path.parent_path());
            std::ofstream(path, std::ios::binary) << text;
        }
    };
}

TEST_CASE("gui app settings: every one is saved and read again")
{
    const File file;
    Messages log;
    AppSettings s;
    // each differs from its default
    s.view.point_cloud = s.view.trajectory = s.view.view_cube = s.view.map_axes = s.view.dark = false;
    s.view.colour_mode = ColourMode::Distance;
    s.view.point_size_px = 4.5f;
    s.view.edge_shading = 0.75f;
    s.view.hide_behind = true;
    s.view.fill_surfaces = true;
    s.view.folded = {true, true, true, true};
    s.view.hide_gap_m = 0.25f;
    s.view.hide_margin_m = 0.5f;
    s.run_panel_open = s.log_open = false;
    s.log_height = 250.0f;
    s.analysis = {true, true, true, true, true, true};
    s.result_view.overview_finest_cm = 3.0f;
    s.result_view.overview_coarsest_cm = 12.5f;
    s.result_view.spot_detail_m = 3.0f;
    s.result_view.place_marker_colour = {1.0f, 128.0f / 255.0f, 0.0f};
    s.result_view.section_colour = {0.0f, 1.0f, 64.0f / 255.0f};
    s.log_file = "D:/logs/d\xC3\xA9mapper log.txt"; // UTF-8, with a space
    REQUIRE(save_app_settings(file.path, s, log));
    CHECK(load_app_settings(file.path, log) == s);
    s.view.colour_mode = ColourMode::NormalizedReflectivity;
    REQUIRE(save_app_settings(file.path, s, log));
    CHECK(load_app_settings(file.path, log) == s);
    // over the file that is there
    REQUIRE(save_app_settings(file.path, AppSettings(), log));
    CHECK(load_app_settings(file.path, log) == AppSettings());
    CHECK(log.texts.empty());
}

TEST_CASE("gui app settings: a missing, damaged or partly wrong file")
{
    const File file;
    Messages log;
    CHECK(load_app_settings(file.path, log) == AppSettings());
    CHECK(log.texts.empty());

    file.write("[view\ndark_theme = ");
    CHECK(load_app_settings(file.path, log) == AppSettings());
    CHECK(log.name("can't be read"));

    file.write("loose = 1\n[result_view]\nplace_marker_colour = \"#12345\"\n[view]\ndark_theme = 3\npoint_size_px = 99\ncolour_mode = \"smell\"\nno_such = 1\nview_cube = false\n");
    AppSettings expected;
    expected.view.view_cube = false;
    expected.view.point_size_px = 10.0f; // the nearest it may have
    CHECK(load_app_settings(file.path, log) == expected);
    for (const char *name : {"loose", "dark_theme", "colour_mode", "no_such", "place_marker_colour"})
        CHECK_MESSAGE(log.name(std::string("'") + name + "'"), name);
}

TEST_CASE("gui app settings: a GUI run's diagnostics come from the analysis options alone")
{
    OdometryConfig file;
    file.log_window_terms = file.log_stage_timing = file.save_odometry_snapshot = true;
    file.capture_loop_closure_max_tries = 5;
    file.nr_iter = 77;
    AnalysisOptions analysis;
    analysis.stage_timing = analysis.window_noise = true;
    std::vector<std::string> ignored;
    const OdometryConfig run = with_analysis(file, analysis, &ignored);
    CHECK_FALSE(run.log_window_terms);
    CHECK(run.log_stage_timing);
    CHECK(run.log_window_noise);
    CHECK_FALSE(run.save_odometry_snapshot);
    CHECK(run.capture_loop_closure_max_tries == 0);
    CHECK(run.nr_iter == 77);
    CHECK(ignored == std::vector<std::string>{"log_window_terms", "save_odometry_snapshot", "capture_loop_closure_max_tries"});
    // the window record follows the option too, on by default (2026-12-14), off when the option is off (master review)
    CHECK(run.write_window_record);
    analysis.window_record = false;
    CHECK_FALSE(with_analysis(file, analysis).write_window_record);
}

TEST_CASE("gui app settings: the weak-axis check is an option of its own, apart from the window diagnostics")
{
    AnalysisOptions analysis;
    analysis.window_diagnostics = true;
    OdometryConfig run = with_analysis(OdometryConfig{}, analysis);
    CHECK(run.log_window_diagnostics);
    CHECK_FALSE(run.log_weak_axis_diagnostics); // the slow check stays off (the user, 2026-12-21)
    analysis.window_diagnostics = false;
    analysis.weak_axis_diagnostics = true;
    run = with_analysis(OdometryConfig{}, analysis);
    CHECK_FALSE(run.log_window_diagnostics);
    CHECK(run.log_weak_axis_diagnostics);
}

// separate-app-settings, design D1: a new section needs a decision
TEST_CASE("gui app settings: the settings editor lists the run settings' sections and no other")
{
    OdometryConfig config;
    std::set<std::string> listed;
    for (const SettingGroup &group : setting_list(config))
    {
        listed.insert(group.name);
        for (const Setting &setting : group.settings)
            CHECK_MESSAGE(!setting_description(setting.name).empty(), setting.name);
    }
    const std::set<std::string> run = {"performance", "filter_points", "madgwick_filter", "lidar_odometry_control", "in_out_params_indoor",
                                       "in_out_params_outdoor", "sensor_calibration", "lidar_imu_extrinsics", "motion_model_uncertainty",
                                       "motion_model_correction", "motion_model_first_node_prior_uncertainty", "gyro_bias_estimation",
                                       "imu_translation", "surface_pattern", "place_after_lost_hold", "loop_closure", "passage_fit", "consistency", "evaluation", "output"};
    CHECK(listed == run);
    std::set<std::string> all = run;
    all.insert({"version_info", "lidar_odometry_debug_info", "paths", "misc"});
    for (const auto &[section, names] : TomlIO().CATEGORIES)
        CHECK_MESSAGE(all.contains(section), section);
}

TEST_CASE("gui app settings: the shortcuts as text, a key taken from another action, saved and read again")
{
    // the user, 2026-12-15: the fixed directions are the view cube's, every shortcut can be changed in the settings
    CHECK(shortcut_text(Shortcut{"R", false, true}) == "Shift+R");
    CHECK(shortcut_text(Shortcut{"F5", true, true, true}) == "Ctrl+Shift+Alt+F5");
    CHECK(shortcut_text(Shortcut{}) == "none");
    CHECK(parse_shortcut("Ctrl+O") == Shortcut{"O", true});
    CHECK(parse_shortcut("none") == Shortcut{});
    CHECK(parse_shortcut("F12") == Shortcut{"F12"});
    CHECK_FALSE(parse_shortcut("F13"));
    CHECK_FALSE(parse_shortcut("F0"));
    CHECK_FALSE(parse_shortcut("Ctrl+Ctrl+O"));
    CHECK_FALSE(parse_shortcut("Super+O"));
    CHECK_FALSE(parse_shortcut("r"));
    CHECK_FALSE(parse_shortcut(""));
    for (std::size_t a = 0; a < action_count; a++)
        CHECK(parse_shortcut(shortcut_text(Shortcuts{}.keys[a])) == Shortcuts{}.keys[a]);

    Shortcuts keys;
    CHECK(keys.of(Action::RotateAroundPickedNode) == Shortcut{"R"});
    CHECK(keys.of(Action::HideBehind) == Shortcut{"H", true});
    // Z taken by the axes: reset loses it
    const std::optional<Action> lost = keys.assign(Action::MapAxes, Shortcut{"Z"});
    REQUIRE(lost);
    CHECK(*lost == Action::ResetView);
    CHECK(keys.of(Action::ResetView) == Shortcut{});
    CHECK(keys.of(Action::MapAxes) == Shortcut{"Z"});
    // Shift+Z (lock Z) is another key: kept
    CHECK(keys.of(Action::LockZ) == Shortcut{"Z", false, true});
    // no key takes nothing from the others
    CHECK_FALSE(keys.assign(Action::Orthographic, Shortcut{}));

    const File file;
    Messages log;
    AppSettings s;
    s.shortcuts = keys;
    REQUIRE(save_app_settings(file.path, s, log));
    CHECK(load_app_settings(file.path, log) == s);
    // a shortcut the file gives wrong keeps its default, with a message
    file.write("[shortcuts]\nreset_view = \"Hyper+Q\"\nmap_axes = \"Shift+A\"\n");
    const AppSettings read = load_app_settings(file.path, log);
    CHECK(read.shortcuts.of(Action::ResetView) == Shortcut{"Z"});
    CHECK(read.shortcuts.of(Action::MapAxes) == Shortcut{"A", false, true});
    CHECK(log.name("reset_view"));
}

TEST_CASE("gui app settings: one key given to two actions in the file is kept for the first, the second has none")
{
    // master review of d9b8cb4c: a file edited by hand, or one from before an action was added
    const File file;
    Messages log;
    file.write("[shortcuts]\nreset_view = \"O\"\n");
    const AppSettings read = load_app_settings(file.path, log);
    // reset_view comes before orthographic in the actions' order
    CHECK(read.shortcuts.of(Action::ResetView) == Shortcut{"O"});
    CHECK(read.shortcuts.of(Action::Orthographic) == Shortcut{});
    CHECK(log.name("orthographic"));
    for (std::size_t a = 0; a < action_count; a++)
        for (std::size_t b = 0; b < a; b++)
            CHECK((read.shortcuts.keys[a].key.empty() || !(read.shortcuts.keys[a] == read.shortcuts.keys[b])));
}

TEST_CASE("gui app settings: a key the file gives an action is kept for it, the action that had it by default has none")
{
    // master review of 8166caf8: orthographic comes after reset_view, whose default is Z
    {
        const File file;
        Messages log;
        file.write("[shortcuts]\northographic = \"Z\"\n");
        const AppSettings read = load_app_settings(file.path, log);
        CHECK(read.shortcuts.of(Action::Orthographic) == Shortcut{"Z"});
        CHECK(read.shortcuts.of(Action::ResetView) == Shortcut{});
        CHECK(log.name("reset_view"));
        CHECK(log.name("kept for 'orthographic'"));
    }
    // three on one key, two of them set by the file: the first of those keeps it (master review of c86d22e8)
    {
        const File file;
        Messages log;
        file.write("[shortcuts]\northographic = \"Z\"\nlock_z = \"Z\"\n");
        const AppSettings read = load_app_settings(file.path, log);
        CHECK(read.shortcuts.of(Action::Orthographic) == Shortcut{"Z"});
        CHECK(read.shortcuts.of(Action::ResetView) == Shortcut{});
        CHECK(read.shortcuts.of(Action::LockZ) == Shortcut{});
    }
    // both set by the file: the first in the actions' order keeps it
    {
        const File file;
        Messages log;
        file.write("[shortcuts]\northographic = \"Q\"\nreset_view = \"Q\"\n");
        const AppSettings read = load_app_settings(file.path, log);
        CHECK(read.shortcuts.of(Action::ResetView) == Shortcut{"Q"});
        CHECK(read.shortcuts.of(Action::Orthographic) == Shortcut{});
    }
}

TEST_CASE("gui app settings: the log file is the one set, else gui_log.txt beside the app settings")
{
    AppSettings s;
    if (!app_settings_file().empty())
        CHECK(log_file_path(s) == app_settings_file().parent_path() / "gui_log.txt");
    s.log_file = "D:/logs/x.txt";
    CHECK(log_file_path(s) == std::filesystem::path("D:/logs/x.txt"));
}

TEST_CASE("gui app settings: the overview's density, down to full density at 0")
{
    ResultViewOptions options;
    CHECK(overview_density_of(options).finest_m == doctest::Approx(0.02)); // the default: one even grid of 2 cm
    CHECK(overview_density_of(options).coarsest_m == doctest::Approx(0.02));
    options.overview_coarsest_cm = 10.0f;
    CHECK(overview_density_of(options).finest_m == doctest::Approx(0.025));
    CHECK(overview_density_of(options).coarsest_m == doctest::Approx(0.10));
    options.overview_coarsest_cm = 1.0f; // below the finest: it takes it along
    CHECK(overview_density_of(options).finest_m == doctest::Approx(0.01));
    CHECK(overview_density_of(options).coarsest_m == doctest::Approx(0.01));
    options.overview_coarsest_cm = 0.0f;
    CHECK(overview_density_of(options).finest_m == doctest::Approx(0.001));
    CHECK(overview_density_of(options).finest_m == overview_density_of(options).coarsest_m);
}

TEST_CASE("gui app settings: the Downloader's settings and the result view's others are saved and read back")
{
    const File file;
    Messages log;
    AppSettings s;
    s.downloader = {"a-dlidar.local", "someone", "D:/scans/erd\xC5\x91", "a-dlidar.local ecdsa-sha2-nistp256 SHA256:one"};
    s.result_view.marked_full_density = !s.result_view.marked_full_density;
    s.result_view.spot_near_m = 42.0f;
    REQUIRE(s.downloader != AppSettings().downloader);
    REQUIRE(save_app_settings(file.path, s, log));
    const AppSettings read = load_app_settings(file.path, log);
    CHECK(read.downloader.host == s.downloader.host);
    CHECK(read.downloader.user == s.downloader.user);
    CHECK(read.downloader.destination == s.downloader.destination);
    CHECK(read.downloader.known_keys == s.downloader.known_keys);
    CHECK(read.result_view.marked_full_density == s.result_view.marked_full_density);
    CHECK(read.result_view.spot_near_m == s.result_view.spot_near_m);
    CHECK(read == s);
}
