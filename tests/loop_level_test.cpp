// The walk's level in the loop closure (src/application/loop_level.h, change loop-closure-level)

#include <doctest/doctest.h>

#include "angle_units.h"
#include "loop_closure.h"
#include "loop_level.h"
#include <transformations.h>

#include <cmath>
#include <functional>
#include <limits>
#include <numbers>

namespace
{
    constexpr double NODE_S = 0.02, WINDOW_S = 0.4;
    constexpr int NODES = 20;

    Eigen::Affine3d pose(const Eigen::Matrix3d &R, const Eigen::Vector3d &p)
    {
        Eigen::Affine3d t = Eigen::Affine3d::Identity();
        t.linear() = R;
        t.translation() = p;
        return t;
    }

    // a walk of `windows` windows at 1 m/s with a bob, a slow turn and the sensor held at an angle, going down 5 %: the truth
    // and what the accelerometer measures on it [g]
    std::vector<Window> true_walk(int windows)
    {
        const auto at = [](double t) { return Eigen::Vector3d(40.0 * std::sin(t / 40.0), 40.0 * (1.0 - std::cos(t / 40.0)), -0.05 * t + 0.02 * std::sin(9.0 * t)); };
        std::vector<Window> out(windows);
        for (int w = 0; w < windows; w++)
            for (int k = 0; k < NODES; k++)
            {
                const double t = w * WINDOW_S + k * NODE_S, h = 1e-3;
                const Eigen::Matrix3d R = (Eigen::AngleAxisd(t / 40.0, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY())).toRotationMatrix();
                const Eigen::Vector3d a = (at(t + h) - 2.0 * at(t) + at(t - h)) / (h * h);
                out[w].poses.push_back(pose(R, at(t)));
                out[w].timestamps.emplace_back(t, t);
                out[w].imu_acc.push_back(R.transpose() * (a + Eigen::Vector3d(0, 0, 9.80665)) / 9.80665);
            }
        for (Window &w : out)
            w.motion_model_poses = w.poses;
        return out;
    }

    // the walk as an odometry has it that loses the level: `lean_deg(u)` about x, u = 0..1 along the walk
    std::vector<Window> leaning(const std::vector<Window> &truth, const std::function<double(double)> &lean_deg)
    {
        std::vector<Window> out = truth;
        Eigen::Affine3d frame = Eigen::Affine3d::Identity();
        for (size_t w = 0; w < truth.size(); w++)
        {
            const Eigen::Vector3d here = truth[w].poses.front().translation();
            const double n = static_cast<double>(truth.size()), step_deg = lean_deg((w + 1) / n) - lean_deg(w / n);
            frame = frame * Eigen::Translation3d(here) * Eigen::AngleAxisd(step_deg * DEG_TO_RAD, Eigen::Vector3d::UnitX()) * Eigen::Translation3d(-here);
            for (Eigen::Affine3d &p : out[w].poses)
                p = frame * p;
            out[w].motion_model_poses = out[w].poses;
        }
        return out;
    }

    std::function<double(double)> steadily(double deg)
    {
        return [deg](double u) { return deg * u; };
    }

    // as in the forest: the walk leans and comes back upright, so its end is right and its middle is not
    double out_and_back(double u)
    {
        return 3.0 * std::pow(std::sin(std::numbers::pi * u), 2);
    }

    double largest_height_error(const std::vector<Window> &walk, const std::vector<Window> &truth)
    {
        double e = 0.0;
        for (size_t w = 0; w < walk.size(); w++)
            e = std::max(e, std::abs(walk[w].poses.front().translation().z() - truth[w].poses.front().translation().z()));
        return e;
    }

    struct QuietLogger : Logger
    {
        void write(LogLevel, std::string_view) override {}
    };

    // no registration is ever accepted: a walk without loops
    struct NoRegistrations : LoopClosureRegistrations
    {
        const LoopClosureTry *registration(int, int, bool) override { return nullptr; }
    };

    OdometryConfig settings(bool hold_level)
    {
        OdometryConfig c;
        c.loop_closure_hold_level = hold_level;
        return c;
    }
}

TEST_CASE("loop level: up is the vertical, whatever the walk does")
{
    const std::vector<Window> truth = true_walk(200);
    for (const auto &u : walk_up(truth, {0.0, 20.0, 45.0, 79.9}))
    {
        REQUIRE(u);
        CHECK(std::acos(std::min(1.0, u->z())) * RAD_TO_DEG < 0.05);
    }
    // a frame that leans as a whole: the up leans with it
    std::vector<Window> tilted = truth;
    const Eigen::AngleAxisd lean(3.0 * DEG_TO_RAD, Eigen::Vector3d::UnitX());
    for (Window &w : tilted)
        for (Eigen::Affine3d &p : w.poses)
            p = lean * p;
    const auto u = walk_up(tilted, {40.0});
    REQUIRE(u[0]);
    CHECK((*u[0] - lean * Eigen::Vector3d::UnitZ()).norm() < 1e-3);
}

TEST_CASE("loop level: no accelerometer samples or too short a walk: no up")
{
    std::vector<Window> walk = true_walk(200);
    for (Window &w : walk)
        w.imu_acc.clear();
    CHECK_FALSE(walk_up(walk, {40.0})[0]);
    CHECK_FALSE(walk_up(true_walk(5), {1.0})[0]);
    CHECK_FALSE(walk_level(walk, {{40.0, Eigen::Affine3d::Identity()}}, 4.0).readable());
}

TEST_CASE("loop level: an up is not read across a gap in the walk")
{
    // 12 windows (4.8 s) dropped, as where the LiDAR sees almost nothing, and a push measured only just before the gap and after it
    std::vector<Window> walk = true_walk(200);
    for (const int w : {94, 107})
        for (Eigen::Vector3d &a : walk[w].imu_acc)
            a.x() += 0.2;
    walk.erase(walk.begin() + 95, walk.begin() + 107);
    const double before = 94 * WINDOW_S, after = 108 * WINDOW_S;
    for (const auto &u : walk_up(walk, {before, before + 2.0, after, after + 5.0}))
    {
        REQUIRE(u);
        CHECK(std::acos(std::min(1.0, u->z())) * RAD_TO_DEG < 1.0); // the push itself: 0.4 s of 0.2 g in about 7 s
    }
    // far from the gap nothing changes
    const auto whole = walk_up(true_walk(200), {10.0}), cut = walk_up(walk, {10.0});
    CHECK((*whole[0] - *cut[0]).norm() < 1e-3);
}

TEST_CASE("loop level: a part between two gaps too short to read gets no up, the rest keeps its own")
{
    std::vector<Window> walk = true_walk(200);
    walk.erase(walk.begin() + 104, walk.begin() + 110);
    walk.erase(walk.begin() + 94, walk.begin() + 100); // windows 100-103 stand alone: 1.6 s
    const auto u = walk_up(walk, {20.0, 101 * WINDOW_S, 60.0});
    CHECK(u[0]);
    CHECK_FALSE(u[1]);
    CHECK(u[2]);
}

TEST_CASE("loop level: a walk with a gap every 2.5 s is not levelled, and the log names the gaps")
{
    struct Log : Logger
    {
        std::string text;
        void write(LogLevel, std::string_view message) override { text += std::string(message) + "\n"; }
    };
    const auto logged = [](int windows_between_gaps) {
        std::vector<Window> walk = leaning(true_walk(200), steadily(2.0));
        for (size_t w = walk.size(); w-- > 0;)
            if (w % windows_between_gaps == 0)
                walk.erase(walk.begin() + static_cast<std::ptrdiff_t>(w));
        const OdometryConfig c = settings(true);
        NoRegistrations none;
        Log log;
        LoopClosureReport report;
        close_loops(walk, loop_closure_segments(walk, c), none, c, log, &report);
        CHECK(report.held_level == (log.text.find("the walk is not levelled") == std::string::npos));
        return log.text;
    };
    CHECK(logged(static_cast<int>(2.5 / WINDOW_S)).find("no section of 3 s without a gap; the walk is not levelled") != std::string::npos);
    CHECK(logged(static_cast<int>(10.0 / WINDOW_S)).find("not levelled") == std::string::npos);
}

TEST_CASE("loop level: where the world's z axis points down the lean is taken out too, not doubled")
{
    const std::vector<Window> truth = true_walk(900);
    std::vector<Window> odometry = leaning(truth, steadily(4.5));
    const Eigen::Affine3d down(Eigen::AngleAxisd(std::numbers::pi, Eigen::Vector3d::UnitX())); // NED: the same walk, its world turned over
    std::vector<Window> truth_down = truth;
    for (std::vector<Window> *walk : {&odometry, &truth_down})
        for (Window &w : *walk)
        {
            for (Eigen::Affine3d &p : w.poses)
                p = down * p;
            w.motion_model_poses = w.poses;
        }
    REQUIRE(largest_height_error(odometry, truth_down) > 2.0);
    NoRegistrations none;
    QuietLogger log;
    close_loops(odometry, loop_closure_segments(odometry, settings(true)), none, settings(true), log);
    CHECK(largest_height_error(odometry, truth_down) < 0.25);
}

TEST_CASE("loop level: the equations are the cost's slope and a step lowers it")
{
    const std::vector<Window> walk = leaning(true_walk(200), steadily(4.0));
    const std::vector<LoopClosureSegment> segments = loop_closure_segments(walk, settings(true));
    std::vector<LoopLevelNode> starts;
    std::vector<TaitBryanPose> poses;
    for (const LoopClosureSegment &s : segments)
    {
        starts.push_back({s.t_begin, s.pose});
        poses.push_back(pose_tait_bryan_from_affine_matrix(s.pose));
    }
    const LoopLevel level = walk_level(walk, starts, 4.0);
    std::vector<Eigen::Triplet<double>> A;
    Eigen::VectorXd b = Eigen::VectorXd::Zero(6 * static_cast<int>(poses.size()) + LEVEL_UNKNOWNS);
    add_level_terms(level, poses, A, b);
    for (const size_t k : {size_t{3}, poses.size() / 2, poses.size() - 1})
        for (int c = 3; c < 6; c++)
        {
            const auto moved = [&](double h)
            {
                std::vector<TaitBryanPose> p = poses;
                (c == 3 ? p[k].om : c == 4 ? p[k].fi : p[k].ka) += h;
                return level_cost(level, p);
            };
            CHECK(-2.0 * b(6 * static_cast<int>(k) + c) == doctest::Approx((moved(1e-5) - moved(-1e-5)) / 2e-5).epsilon(1e-4));
        }
}

TEST_CASE("loop level: a walk that lost the level gets its heights back, also without a loop")
{
    const std::vector<Window> truth = true_walk(900); // 6 min
    const std::vector<Window> odometry = leaning(truth, steadily(4.5));
    REQUIRE(largest_height_error(odometry, truth) > 2.0);
    for (const bool hold : {false, true})
    {
        std::vector<Window> walk = odometry;
        const OdometryConfig c = settings(hold);
        NoRegistrations none;
        QuietLogger log;
        LoopClosureReport report;
        CHECK(close_loops(walk, loop_closure_segments(walk, c), none, c, log, &report) == 0);
        CHECK(report.outcome == "no_loops");
        CHECK(report.held_level == hold);
        if (hold)
            CHECK(largest_height_error(walk, truth) < 0.25);
        else
            for (size_t w = 0; w < walk.size(); w++)
                REQUIRE(walk[w].poses.back().matrix() == odometry[w].poses.back().matrix());
    }
}

namespace
{
    // one registration: the walk's last segments come back to its first ones and tell where they truly lie
    struct TrueReturn : LoopClosureRegistrations
    {
        std::vector<LoopClosureTry> tries;
        TrueReturn(const std::vector<LoopClosureSegment> &seen, const std::vector<LoopClosureSegment> &truth, const Eigen::Vector3d &wrong_by)
        {
            for (int j = static_cast<int>(seen.size()) - 4; j < static_cast<int>(seen.size()); j++)
                for (int i = 0; i < 6; i++)
                {
                    LoopClosureTry t;
                    t.i = i;
                    t.j = j;
                    t.registered = true;
                    t.overlap_before = 0.3;
                    t.overlap_after = 0.9;
                    t.correction = seen[i].pose * truth[i].pose.inverse() * truth[j].pose * seen[j].pose.inverse();
                    t.correction.pretranslate(wrong_by);
                    t.shift_m = (t.correction * seen[j].center - seen[j].center).norm();
                    t.centre = seen[j].center;
                    t.information = Eigen::Matrix<double, 6, 6>::Identity() * 1e6;
                    tries.push_back(t);
                }
        }
        const LoopClosureTry *registration(int i, int j, bool) override
        {
            for (const LoopClosureTry &t : tries)
                if (t.i == i && t.j == j)
                    return &t;
            return nullptr;
        }
    };

    // the synthetic walk is a circle of 40 m radius: 251 s around
    constexpr int ONCE_AROUND = 635;
}

TEST_CASE("loop level: with a loop, heights right in the middle too; the level's own move is no runaway correction")
{
    std::vector<Window> truth = true_walk(ONCE_AROUND);
    const std::vector<Window> odometry = leaning(truth, out_and_back);
    const OdometryConfig level = settings(true);
    const std::vector<LoopClosureSegment> segments = loop_closure_segments(odometry, level);
    for (const bool hold : {false, true})
    {
        OdometryConfig c = settings(hold);
        c.loop_closure_max_vertical_offset_m = 20.0; // the synthetic walk ends below its start
        c.loop_closure_max_correction_m = hold ? 1.5 : 6.0;
        std::vector<Window> walk = odometry;
        TrueReturn registrations(segments, loop_closure_segments(truth, level), Eigen::Vector3d::Zero());
        QuietLogger log;
        LoopClosureReport report;
        close_loops(walk, segments, registrations, c, log, &report);
        REQUIRE(report.outcome == "applied");
        CHECK(report.held_level == hold);
        if (hold)
            CHECK(largest_height_error(walk, truth) < 0.25);
        else
            CHECK(largest_height_error(walk, truth) > 1.5); // the loop finds the end in place and leaves the middle
    }
}

TEST_CASE("loop level: a discarded or emptied correction leaves the walk levelled, as without loops")
{
    const std::vector<Window> truth = true_walk(ONCE_AROUND);
    const std::vector<Window> odometry = leaning(truth, out_and_back);
    OdometryConfig c = settings(true);
    c.loop_closure_max_vertical_offset_m = 20.0;
    const std::vector<LoopClosureSegment> segments = loop_closure_segments(odometry, c);
    std::vector<Window> alone = odometry;
    NoRegistrations none;
    QuietLogger log;
    close_loops(alone, segments, none, c, log);
    c.loop_closure_max_correction_m = -100.0; // every correction is beyond it
    std::vector<Window> walk = odometry;
    TrueReturn registrations(segments, loop_closure_segments(truth, c), Eigen::Vector3d::Zero());
    LoopClosureReport report;
    CHECK(close_loops(walk, segments, registrations, c, log, &report) == 0);
    CHECK(report.held_level);
    CHECK(report.outcome != "applied");
    for (size_t w = 0; w < walk.size(); w++)
        REQUIRE(walk[w].poses.back().matrix() == alone[w].poses.back().matrix());
}

TEST_CASE("loop level: where the fine-time step can't run the walk is as the odometry left it, and not said to be level")
{
    const std::vector<Window> truth = true_walk(ONCE_AROUND);
    std::vector<Window> odometry = leaning(truth, out_and_back);
    for (Window &w : odometry) // every window held well
    {
        w.readings = WindowReadings{};
        w.readings->information_ratio = 1.0;
        w.readings->duration_s = WINDOW_S;
    }
    OdometryConfig c = settings(true);
    c.loop_closure_max_vertical_offset_m = 20.0;
    c.loop_closure_odometry_from_readings = true;
    for (const bool fine_time : {false, true})
    {
        c.loop_closure_fine_time_placement = fine_time; // no score curves are given: it can't run
        const std::vector<LoopClosureSegment> segments = loop_closure_segments(odometry, c);
        std::vector<Window> walk = odometry;
        TrueReturn registrations(segments, loop_closure_segments(truth, c), Eigen::Vector3d::Zero());
        QuietLogger log;
        LoopClosureReport report;
        close_loops(walk, segments, registrations, c, log, &report);
        CHECK(report.outcome == (fine_time ? "fine_time_curves_unavailable" : "applied"));
        CHECK(report.held_level == !fine_time);
        CHECK((walk[300].poses.back().matrix() == odometry[300].poses.back().matrix()) == fine_time);
    }
}

TEST_CASE("loop level: a sigma that is not above zero is refused")
{
    for (const double sigma : {0.0, -1.0, std::numeric_limits<double>::quiet_NaN()})
    {
        OdometryConfig c = settings(true);
        c.loop_closure_level_sigma_deg = sigma;
        REQUIRE(loop_level_refusal(c));
        CHECK(loop_level_refusal(c)->first == "level_bad_sigma");
        c.loop_closure_hold_level = false;
        CHECK_FALSE(loop_level_refusal(c));
    }
}

TEST_CASE("loop level: a level walk stays where it is")
{
    const std::vector<Window> truth = true_walk(300);
    std::vector<Window> walk = truth;
    NoRegistrations none;
    QuietLogger log;
    close_loops(walk, loop_closure_segments(walk, settings(true)), none, settings(true), log);
    CHECK(largest_height_error(walk, truth) < 0.05);
    CHECK((walk.back().poses.back().translation() - truth.back().poses.back().translation()).norm() < 0.05);
}

TEST_CASE("loop level: turning upright moves the walk as one piece about its start")
{
    const std::vector<Window> walk = leaning(true_walk(200), steadily(4.0));
    const std::vector<LoopClosureSegment> segments = loop_closure_segments(walk, settings(true));
    std::vector<LoopLevelNode> starts;
    std::vector<Eigen::Affine3d> poses;
    for (const LoopClosureSegment &s : segments)
    {
        starts.push_back({s.t_begin, s.pose});
        poses.push_back(s.pose);
    }
    const std::vector<Eigen::Affine3d> before = poses;
    CHECK(turn_upright(walk_level(walk, starts, 4.0), poses) > 0.5);
    CHECK((poses[0].translation() - before[0].translation()).norm() < 1e-12);
    for (size_t k = 1; k < poses.size(); k++)
        CHECK((poses[0].inverse() * poses[k]).isApprox(before[0].inverse() * before[k], 1e-9));
    CHECK(turn_upright(walk_level(walk, starts, 4.0), poses) < 0.02); // once is enough
}
