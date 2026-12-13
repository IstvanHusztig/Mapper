#include <doctest/doctest.h>

#include "replay_command.h"
#include "replay_diff.h"
#include "replay_poses_csv.h"
#include "setting_list.h"
#include "setting_reach.h"
#include "toml_io.h"
#include "window_noise_model.h"

#include <filesystem>
#include <set>
#include <sstream>
#include <string>
#include <vector>

// Cause tracing (per-term-probes D31, tasks 18.1-18.6): the replay's command line, the reach of every setting, --set's
// typing, the replay's poses file and the diff of two replays.

namespace fs = std::filesystem;

namespace
{
    int parse(std::vector<std::string> args, ReplayCommand &c, std::string &why)
    {
        return parse_replay_command(args, c, why);
    }

    std::vector<std::string> every_toml_key()
    {
        TomlIO io;
        std::set<std::string> keys;
        for (const auto &[section, names] : io.CATEGORIES)
            for (const std::string &n : names)
                keys.insert(n);
        for (const auto &[n, member] : io.POINTERS)
            keys.insert(n);
        for (const auto &[n, member] : io.MOTION_MODEL_CORRECTION_POINTERS)
            keys.insert(n);
        for (const auto &[n, member] : io.RUN_PATH_POINTERS)
            keys.insert(n);
        for (const char *n : {"resolution_X", "resolution_Y", "resolution_Z", "bounding_box_extension"})
            keys.insert(n);
        return {keys.begin(), keys.end()};
    }

    ReplayWindowPoses window(int number, double t0, double x0)
    {
        ReplayWindowPoses w;
        w.window = number;
        for (int n = 0; n < 4; n++)
        {
            Eigen::Affine3d p = Eigen::Affine3d::Identity();
            p.translation() = Eigen::Vector3d(x0 + 0.5 * n, 0.1 * n, 0.0);
            p.linear() = Eigen::AngleAxisd(0.01 * n, Eigen::Vector3d::UnitZ()).toRotationMatrix();
            w.times.push_back(t0 + 0.1 * n);
            w.poses.push_back(p);
        }
        return w;
    }
}

TEST_CASE("replay command: the options, one change, and a change makes the replay clock-free")
{
    ReplayCommand c;
    std::string why;
    REQUIRE(parse({"cap.bin", "p.toml"}, c, why) == 0);
    CHECK(c.capture == "cap.bin");
    CHECK(c.params == "p.toml");
    CHECK_FALSE(c.clock_free);
    CHECK(c.change_name().empty());

    REQUIRE(parse({"cap.bin", "--clock-free", "p.toml", "--out", "o"}, c, why) == 0);
    CHECK(c.clock_free);
    CHECK(c.out == "o");

    REQUIRE(parse({"cap.bin", "p.toml", "--set", "nr_iter=3"}, c, why) == 0);
    CHECK(c.clock_free);
    CHECK(c.change_name() == "set:nr_iter=3");

    REQUIRE(parse({"cap.bin", "p.toml", "--term-scale", "velocity_prior=0.5"}, c, why) == 0);
    CHECK(c.clock_free);
    CHECK(c.scale_source == "velocity_prior");
    CHECK(c.scale_k == 0.5);
    CHECK(c.change_name() == "scale:velocity_prior=0.5");

    REQUIRE(parse({"cap.bin", "p.toml", "--term-scale", "ndt_indoor=0"}, c, why) == 0);
    CHECK(c.scale_k == 0.0);
}

TEST_CASE("replay command: usage errors are exit 2, before anything is opened")
{
    ReplayCommand c;
    std::string why;
    CHECK(parse({"cap.bin"}, c, why) == 2);
    CHECK(parse({"cap.bin", "p.toml", "extra"}, c, why) == 2);
    CHECK(parse({"cap.bin", "p.toml", "--fast"}, c, why) == 2);
    CHECK(why.find("--fast") != std::string::npos);
    CHECK(parse({"cap.bin", "p.toml", "--set"}, c, why) == 2);
    CHECK(parse({"cap.bin", "p.toml", "--set", "nr_iter"}, c, why) == 2);
    CHECK(parse({"cap.bin", "p.toml", "--set", "nr_iter=3", "--term-scale", "velocity_prior=0.5"}, c, why) == 2);
    CHECK(why.find("one change") != std::string::npos);
    CHECK(parse({"cap.bin", "p.toml", "--set", "a=1", "--set", "b=2"}, c, why) == 2);
    CHECK(parse({"cap.bin", "p.toml", "--term-scale", "velocity_prior=-1"}, c, why) == 2);
    CHECK(parse({"cap.bin", "p.toml", "--term-scale", "velocity_prior=abc"}, c, why) == 2);
    CHECK(parse({"cap.bin", "p.toml", "--term-scale", "velocity_prior=inf"}, c, why) == 2);
    CHECK(parse({"cap.bin", "p.toml", "--term-scale", "no_such=0.5"}, c, why) == 2);
    for (const std::string &s : scalable_term_sources()) // the refusal lists the sources
        CHECK(why.find(s) != std::string::npos);
}

TEST_CASE("setting reach: every key of the parameters file has one, and a planted key is found")
{
    const std::vector<std::string> keys = every_toml_key();
    CHECK(keys.size() > 150);
    const std::vector<std::string> missing = keys_without_reach(keys);
    for (const std::string &k : missing)
        MESSAGE("no reach: ", k);
    CHECK(missing.empty());
    // and every setting the --set list offers
    OdometryConfig config{};
    for (const SettingGroup &g : setting_list(config))
        for (const Setting &s : g.settings)
        {
            CAPTURE(s.name);
            CHECK(setting_reach(s.name).has_value());
        }
    std::vector<std::string> planted = keys;
    planted.push_back("a_key_added_later");
    CHECK(keys_without_reach(planted) == std::vector<std::string>{"a_key_added_later"});

    CHECK(*setting_reach("nr_iter") == SettingReach::replayable);
    CHECK(*setting_reach("decimation") == SettingReach::mixed);
    CHECK(*setting_reach("lidar_imu_lever_arm_x_m") == SettingReach::full_run);
    CHECK(*setting_reach("use_loop_closure") == SettingReach::later_stage);
    CHECK(*setting_reach("log_window_terms") == SettingReach::no_effect);
    CHECK(std::string(setting_reach_name(SettingReach::full_run)) == "needs a full run");
}

TEST_CASE("replay set option: typed as the TOML loader types it")
{
    OdometryConfig c{};
    std::string why;
    CHECK(set_setting_from_text(c, "nr_iter", "7", why));
    CHECK(c.nr_iter == 7);
    CHECK_FALSE(set_setting_from_text(c, "nr_iter", "7.5", why));
    CHECK_FALSE(set_setting_from_text(c, "nr_iter", "seven", why));
    CHECK(c.nr_iter == 7);
    CHECK(set_setting_from_text(c, "lm_factor_initial", "1e-3", why));
    CHECK(c.lm_factor_initial == 1e-3);
    CHECK(set_setting_from_text(c, "use_motion_from_previous_step", "false", why));
    CHECK_FALSE(c.use_motion_from_previous_step);
    CHECK_FALSE(set_setting_from_text(c, "use_motion_from_previous_step", "1", why));
    CHECK(set_setting_from_text(c, "resolution_X", "0.4", why)); // the first grid's (in_out_params_indoor)
    CHECK(c.in_out_params_indoor.resolution_X == 0.4);
    CHECK_FALSE(set_setting_from_text(c, "no_such_setting", "1", why));
    CHECK(why.find("no_such_setting") != std::string::npos);
}

TEST_CASE("replay poses: written and read back bit for bit")
{
    std::vector<ReplayWindowPoses> w{window(6, 10.0, 0.0), window(7, 10.4, 2.0 / 3.0)};
    w[1].poses[2].translation().x() = 0.1 + 0.2; // a value without a short decimal form
    w[1].undetermined = true;
    const fs::path file = fs::temp_directory_path() / "lidar_odometry_tests_window_poses.csv";
    std::string why;
    REQUIRE(write_replay_poses(file, w, why));
    std::vector<ReplayWindowPoses> back;
    REQUIRE(read_replay_poses(file, back, why));
    fs::remove(file);
    REQUIRE(back.size() == 2);
    for (std::size_t k = 0; k < 2; k++)
    {
        CHECK(back[k].window == w[k].window);
        CHECK(back[k].undetermined == w[k].undetermined);
        CHECK(back[k].times == w[k].times);
        REQUIRE(back[k].poses.size() == w[k].poses.size());
        for (std::size_t n = 0; n < w[k].poses.size(); n++)
            CHECK(back[k].poses[n].matrix() == w[k].poses[n].matrix());
    }
    CHECK_FALSE(read_replay_poses(fs::temp_directory_path() / "lidar_odometry_tests_no_such_poses.csv", back, why));
}

TEST_CASE("replay diff: the first different window, the incoming move apart from the response")
{
    const std::vector<ReplayWindowPoses> base{window(6, 10.0, 0.0), window(7, 10.4, 1.5), window(8, 10.8, 3.0)};
    ReplayDiff same = diff_replays(base, base, {}, {});
    CHECK(same.refused.empty());
    CHECK_FALSE(same.first_different.has_value());

    // window 7 moves its whole self by 2 cm (what came in), window 8 stretches its last node by 5 cm (its response)
    std::vector<ReplayWindowPoses> changed = base;
    for (auto &p : changed[1].poses)
        p.translation().y() += 0.02;
    changed[2].poses.back().translation().x() += 0.05;
    const ReplayDiff d = diff_replays(base, changed, {}, {});
    REQUIRE(d.first_different.has_value());
    CHECK(*d.first_different == 7);
    REQUIRE(d.windows.size() == 3);
    CHECK(d.windows[0].identical);
    CHECK(d.windows[1].start_m == doctest::Approx(0.02));
    CHECK(d.windows[1].handoff_m == doctest::Approx(0.02));
    CHECK(d.windows[1].own_move_m == doctest::Approx(0.0).epsilon(1e-12));
    CHECK(d.windows[2].start_m == 0.0);
    CHECK(d.windows[2].own_move_m == doctest::Approx(0.05));

    // not the same windows: refused
    std::vector<ReplayWindowPoses> other = base;
    other[1].times[0] += 1e-9;
    CHECK_FALSE(diff_replays(base, other, {}, {}).refused.empty());
    other = base;
    other.pop_back();
    CHECK_FALSE(diff_replays(base, other, {}, {}).refused.empty());
}

TEST_CASE("probe diff: the command's exit codes and its answer")
{
    const std::vector<ReplayWindowPoses> base{window(6, 10.0, 0.0), window(7, 10.4, 1.5)};
    std::vector<ReplayWindowPoses> changed = base;
    changed[1].poses.back().translation().x() += 0.05;
    const ReplayLoader load = [&](const std::string &f, std::vector<ReplayWindowPoses> &p, std::vector<ProbeRow> &, std::string &why)
    {
        if (f == "base.csv")
            p = base;
        else if (f == "changed.csv")
            p = changed;
        else
        {
            why = f + ": cannot be read";
            return false;
        }
        return true;
    };
    std::ostringstream out, err;
    CHECK(run_replay_diff_command({"diff", "base.csv"}, load, out, err) == 2);
    CHECK(run_replay_diff_command({"diff", "base.csv", "changed.csv", "--motion", "spin"}, load, out, err) == 2);
    CHECK(run_replay_diff_command({"diff", "base.csv", "changed.csv", "--top", "0"}, load, out, err) == 2);
    CHECK(run_replay_diff_command({"diff", "base.csv", "missing.csv"}, load, out, err) == 1);
    out.str("");
    CHECK(run_replay_diff_command({"diff", "base.csv", "changed.csv"}, load, out, err) == 0);
    CHECK(out.str().find("first window that differs: 7") != std::string::npos);
    CHECK(out.str().find("NOT MEASURED") != std::string::npos); // no per-term rows given
    out.str("");
    CHECK(run_replay_diff_command({"diff", "base.csv", "base.csv"}, load, out, err) == 0);
    CHECK(out.str().find("identical") != std::string::npos);
    out.str("");
    CHECK(run_replay_diff_command({"diff", "base.csv", "changed.csv", "--csv"}, load, out, err) == 0);
    CHECK(out.str().find("first,,first_different_window,,,7") != std::string::npos);
}
