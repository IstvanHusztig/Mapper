#include <doctest/doctest.h>

#include "replay_command.h"
#include "replay_diff.h"
#include "replay_poses_csv.h"
#include "setting_list.h"
#include "setting_reach.h"
#include "solve_snapshot_file.h"
#include "window_replay.h"
#include "toml_io.h"
#include "window_noise_model.h"

#include <filesystem>
#include <fstream>
#include <iterator>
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

    // per-term rows of one replay: per window one result-state stretch row per source (weight, pull) and the direction
    struct Src
    {
        const char *name;
        double weight, pull;
    };
    std::vector<ProbeRow> replay_rows(const std::string &run, int window, const std::vector<Src> &sources)
    {
        std::vector<ProbeRow> rows;
        ProbeRow b;
        b.producer = "odometry";
        b.run = run;
        b.settings_hash = b.commit = kNotRecorded;
        b.stage = "odometry";
        b.window = window;
        b.t0 = b.t1 = 10.0 + window;
        b.state = "result";
        b.probe = "window_terms";
        for (const Src &src : sources)
        {
            ProbeRow r = b;
            r.source = src.name;
            r.quantity = "in_total";
            r.value = 1.0;
            r.unit = "1";
            rows.push_back(r);
            r.unknown = "along";
            r.quantity = "weight_stretch";
            r.value = src.weight;
            r.unit = "1/m2";
            rows.push_back(r);
            r.quantity = "pull_stretch";
            r.value = src.pull;
            r.unit = "m";
            rows.push_back(r);
        }
        ProbeRow d = b;
        d.state.clear();
        d.probe = "window_direction";
        d.quantity = "along_x";
        d.value = 1.0;
        d.unit = "1";
        rows.push_back(d);
        d.quantity = "along_y";
        d.value = 0.0;
        rows.push_back(d);
        return rows;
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
    CHECK(*setting_reach("holdout_block_s") == SettingReach::mixed); // master review 2026-12-13: the odometry reads it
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

TEST_CASE("replay diff with the change: the scaled source's ratio, the weights, the velocities and the hand-off's axes")
{
    CHECK(replay_change_of_run("cap/livox4/scale:velocity_prior=0.5") == "scale:velocity_prior=0.5");
    CHECK(replay_change_of_run("cap/livox4/clock-free") == "clock-free");
    CHECK(replay_change_of_run("cap/livox4/set:nr_iter=3") == "set:nr_iter=3");
    CHECK(replay_change_of_run("result_folder") == "");

    std::vector<ReplayWindowPoses> base{window(6, 10.0, 0.0), window(7, 10.4, 1.5)};
    std::vector<ReplayWindowPoses> changed = base;
    // window 6 hands off 4 mm further along its travel (x) and 1 mm up
    changed[0].poses.back().translation() += Eigen::Vector3d(0.004, 0.0, 0.001);
    for (auto &p : changed[1].poses)
        p.translation() += Eigen::Vector3d(0.004, 0.0, 0.001);
    // velocities: window 7's handed-on sigma grows 20 times (left open), window 6's only twice
    base[0].velocity = {Eigen::Vector3d(0.5, 0, 0), Eigen::Vector3d(0.01, 0, 0), Eigen::Vector3d(0.01, 0, 0)};
    base[1].velocity = {Eigen::Vector3d(0.5, 0, 0), Eigen::Vector3d(0.01, 0, 0), Eigen::Vector3d(0.01, 0, 0)};
    changed[0].velocity = {Eigen::Vector3d(0.5, 0, 0), Eigen::Vector3d(0.01, 0, 0), Eigen::Vector3d(0.02, 0, 0)};
    changed[1].velocity = {Eigen::Vector3d(0.52, 0, 0), Eigen::Vector3d(0.02, 0, 0), Eigen::Vector3d(0.2, 0, 0)};

    std::vector<ProbeRow> rows_base, rows_changed;
    for (const auto &r : replay_rows("cap/p/clock-free", 6, {{"ndt_indoor", 100.0, 0.001}, {"velocity_prior", 50.0, 0.002}, {"origin_fix", 0.0, 0.0}}))
        rows_base.push_back(r);
    for (const auto &r : replay_rows("cap/p/clock-free", 7, {{"ndt_indoor", 100.0, 0.001}, {"velocity_prior", 40.0, 0.002}, {"origin_fix", 0.0, 0.0}}))
        rows_base.push_back(r);
    for (const auto &r : replay_rows("cap/p/scale:velocity_prior=0.5", 6, {{"ndt_indoor", 100.0, 0.003}, {"velocity_prior", 25.0, 0.002}, {"origin_fix", 0.0, 0.0}}))
        rows_changed.push_back(r);
    for (const auto &r : replay_rows("cap/p/scale:velocity_prior=0.5", 7, {{"ndt_indoor", 100.0, 0.001}, {"velocity_prior", 4.0, 0.002}, {"origin_fix", 0.0, 0.0}}))
        rows_changed.push_back(r);

    const ReplayDiff d = diff_replays(base, changed, rows_base, rows_changed);
    REQUIRE(d.refused.empty());
    CHECK(d.change == "scale:velocity_prior=0.5");
    CHECK(d.base_change == "clock-free");
    CHECK(d.scale_source == "velocity_prior");
    REQUIRE(d.scale_k.has_value());
    CHECK(*d.scale_k == 0.5);
    REQUIRE(d.first_different == 6);
    // the ratio is the weights', per window: 0.5 where nothing came in, 0.1 where the carried prior compounded
    REQUIRE(d.scale_ratios.size() == 2);
    CHECK(*d.scale_ratios[0].ratio == doctest::Approx(0.5));
    CHECK(*d.scale_ratios[1].ratio == doctest::Approx(0.1));
    // the hand-off move on the base window's axes: travel along x
    // the fixture's window travels (1.5, 0.3) m from its first to its last node
    REQUIRE(d.windows[0].handoff_axes_m.has_value());
    const Eigen::Vector2d u = Eigen::Vector2d(1.5, 0.3).normalized();
    CHECK((*d.windows[0].handoff_axes_m)(0) == doctest::Approx(0.004 * u.x()));
    CHECK((*d.windows[0].handoff_axes_m)(1) == doctest::Approx(-0.004 * u.y()));
    CHECK((*d.windows[0].handoff_axes_m)(2) == doctest::Approx(0.001));
    CHECK(d.windows[0].handoff_axes_m->norm() == doctest::Approx(d.windows[0].handoff_m));
    // the velocities
    CHECK_FALSE(d.windows[0].velocity_left_open);
    CHECK(d.windows[1].velocity_left_open);
    CHECK(*d.windows[1].prior_change_mps == doctest::Approx(0.02));
    CHECK(*d.windows[1].handed_sigma_changed_mps == doctest::Approx(0.2));
    // the sources: origin_fix (nothing changed) left out, the weights carried
    bool origin = false, ndt6 = false;
    for (const ReplaySourceChange &c : d.sources)
    {
        origin = origin || c.source == "origin_fix";
        if (c.window == 6 && c.source == "ndt_indoor")
        {
            ndt6 = true;
            CHECK(*c.weight_base == 100.0);
            CHECK(*c.weight_changed == 100.0);
        }
    }
    CHECK_FALSE(origin);
    CHECK(ndt6);
    CHECK(d.sources_unchanged >= 2);

    // the text names the change, the ratios and the open velocity
    const ReplayLoader load = [&](const std::string &f, std::vector<ReplayWindowPoses> &p, std::vector<ProbeRow> &r, std::string &)
    {
        p = f == "base.csv" ? base : changed;
        r = f == "base.csv" ? rows_base : rows_changed;
        return true;
    };
    std::ostringstream out, err;
    REQUIRE(run_replay_diff_command({"diff", "base.csv", "changed.csv"}, load, out, err) == 0);
    const std::string text = out.str();
    CHECK(text.find("change: scale:velocity_prior=0.5; base: clock-free") != std::string::npos);
    CHECK(text.find("asked k = 0.500") != std::string::npos);
    CHECK(text.find("compounds") != std::string::npos);
    CHECK(text.find("LEFT OPEN") != std::string::npos);
    CHECK(text.find("origin_fix") == std::string::npos);
    out.str("");
    REQUIRE(run_replay_diff_command({"diff", "base.csv", "changed.csv", "--csv"}, load, out, err) == 0);
    CHECK(out.str().find("scale,7,along:velocity_prior:weight_ratio,,,0.1") != std::string::npos);
    CHECK(out.str().find("window,7,velocity_left_open,,,1") != std::string::npos);
}

TEST_CASE("replay velocities: read from a replay's window_features.csv by window, missing columns left empty")
{
    const fs::path file = fs::temp_directory_path() / "lidar_odometry_tests_replay_features.csv";
    {
        std::ofstream f(file, std::ios::binary);
        f << "window,time_s,prepared_velocity_prior_x_mps,prepared_velocity_prior_y_mps,prepared_velocity_prior_z_mps,"
             "prepared_velocity_prior_sigma_x_mps,prepared_velocity_prior_sigma_y_mps,prepared_velocity_prior_sigma_z_mps\r\n";
        f << "6,10.0,0.5,0.1,0,0.01,0.01,0.02\r\n";
        f << "7,10.4,,,,,,\r\n";
    }
    std::vector<ReplayWindowPoses> w{window(6, 10.0, 0.0), window(7, 10.4, 1.5)};
    std::string why;
    REQUIRE(read_replay_velocities(file, w, why));
    fs::remove(file);
    REQUIRE(w[0].velocity.prior.has_value());
    CHECK((*w[0].velocity.prior)(1) == 0.1);
    CHECK((*w[0].velocity.prior_sigma)(2) == 0.02);
    CHECK_FALSE(w[0].velocity.handed_sigma.has_value());
    CHECK_FALSE(w[1].velocity.prior.has_value());
    CHECK_FALSE(read_replay_velocities(fs::temp_directory_path() / "lidar_odometry_tests_no_features.csv", w, why));
}

TEST_CASE("replay diff: the heading is the turn about the vertical, also for a sensor mounted upright (master review 2026-12-13)")
{
    // the body x axis 89 degrees up: a 0.01 degree tilt about the world's horizontal x axis is no turn of the heading
    const Eigen::Matrix3d upright = Eigen::AngleAxisd(-89.0 * 3.14159265358979323846 / 180.0, Eigen::Vector3d::UnitY()).toRotationMatrix();
    std::vector<ReplayWindowPoses> base{window(6, 10.0, 0.0)};
    for (auto &p : base[0].poses)
        p.linear() = upright;
    std::vector<ReplayWindowPoses> changed = base;
    changed[0].poses.back().linear() = Eigen::AngleAxisd(0.01 * 3.14159265358979323846 / 180.0, Eigen::Vector3d::UnitX()).toRotationMatrix() * upright;
    ReplayDiff d = diff_replays(base, changed, {}, {});
    REQUIRE(d.windows.size() == 1);
    CHECK_FALSE(d.windows[0].identical);
    CHECK(d.windows[0].handoff_heading_deg < 1e-6);
    CHECK(d.windows[0].own_turn_deg < 1e-6);
    // and a turn about the vertical is read as one
    changed[0].poses.back().linear() = Eigen::AngleAxisd(0.5 * 3.14159265358979323846 / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix() * upright;
    d = diff_replays(base, changed, {}, {});
    CHECK(d.windows[0].handoff_heading_deg == doctest::Approx(0.5));
    CHECK(d.windows[0].own_turn_deg == doctest::Approx(0.5));
    CHECK(d.windows[0].start_heading_deg == 0.0);
}

TEST_CASE("replay diff: a source the change switched on or off is listed, first (master review 2026-12-13)")
{
    std::vector<ReplayWindowPoses> base{window(6, 10.0, 0.0)};
    std::vector<ReplayWindowPoses> changed = base;
    changed[0].poses.back().translation().x() += 0.001;
    const std::vector<ProbeRow> rows_base = replay_rows("cap/p/clock-free", 6, {{"ndt_indoor", 100.0, 0.001}, {"velocity_prior", 50.0, 0.002}});
    const std::vector<ProbeRow> rows_changed =
        replay_rows("cap/p/set:x=1", 6, {{"ndt_indoor", 100.0, 0.0012}, {"velocity_prior", 50.0, 0.002}, {"zero_velocity", 10.0, 0.0}});
    const ReplayDiff d = diff_replays(base, changed, rows_base, rows_changed);
    bool listed = false;
    for (const ReplaySourceChange &c : d.sources)
        if (c.source == "zero_velocity")
        {
            listed = true;
            CHECK(c.presence == "changed only");
            CHECK_FALSE(c.weight_base.has_value());
            CHECK(*c.weight_changed == 10.0);
        }
    CHECK(listed);
    // the other way: switched off
    const ReplayDiff off = diff_replays(base, changed, rows_changed, rows_base);
    bool off_listed = false;
    for (const ReplaySourceChange &c : off.sources)
        off_listed = off_listed || (c.source == "zero_velocity" && c.presence == "base only");
    CHECK(off_listed);
    // in the text it comes first
    const ReplayLoader load = [&](const std::string &f, std::vector<ReplayWindowPoses> &p, std::vector<ProbeRow> &r, std::string &)
    {
        p = f == "base.csv" ? base : changed;
        r = f == "base.csv" ? rows_base : rows_changed;
        return true;
    };
    std::ostringstream out, err;
    REQUIRE(run_replay_diff_command({"diff", "base.csv", "changed.csv"}, load, out, err) == 0);
    const std::string text = out.str();
    const auto first_row = text.find("  w6 ", text.find("contribution base -> changed"));
    REQUIRE(first_row != std::string::npos);
    CHECK(text.substr(first_row, text.find('\n', first_row) - first_row).find("zero_velocity") != std::string::npos);
    CHECK(text.find("the change switched it on") != std::string::npos);
}

TEST_CASE("replay: a window is undetermined only when none of its steps could be solved (master review 2026-12-13)")
{
    WindowOutcome o;
    o.last_iteration = 4; // five steps
    o.steps_not_applied = 0;
    CHECK_FALSE(window_undetermined(o));
    CHECK_FALSE(window_partly_unsolved(o));
    o.steps_not_applied = 2;
    CHECK_FALSE(window_undetermined(o));
    CHECK(window_partly_unsolved(o));
    o.steps_not_applied = 5;
    CHECK(window_undetermined(o));
    CHECK_FALSE(window_partly_unsolved(o));
    o.last_iteration = 0; // one step, failed
    o.steps_not_applied = 1;
    CHECK(window_undetermined(o));
}

TEST_CASE("replay: the solve snapshots name the replay's run, as its per-term rows do (master review 2026-12-13)")
{
    const std::filesystem::path folder = std::filesystem::temp_directory_path() / "dmapper_snapshot_run_name_test";
    std::filesystem::remove_all(folder);
    OdometryConfig config;
    WindowSolveSnapshotRecord record;
    record.window = 3;
    record.state = "guess";
    record.snapshot.failure = "no snapshot in this test"; // the header and one record without a body
    const std::string run = "capture_folder/livox4/scale:velocity_prior=0.5";
    {
        FolderSolveSnapshotSink named(folder, config, "livox4_scale-velocity_prior-0.5_", run);
        named.write(record);
        REQUIRE(named.ok());
        std::ifstream in(named.file(), std::ios::binary);
        const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        CHECK(bytes.find(run) != std::string::npos);
        CHECK(bytes.find("dmapper_snapshot_run_name_test/livox4_scale") == std::string::npos);
    }
    {
        // without a run name: the folder's name and the prefix, as before
        FolderSolveSnapshotSink plain(folder, config, "livox4_");
        plain.write(record);
        REQUIRE(plain.ok());
        std::ifstream in(plain.file(), std::ios::binary);
        const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        CHECK(bytes.find("dmapper_snapshot_run_name_test/livox4") != std::string::npos);
    }
    std::filesystem::remove_all(folder);
}
