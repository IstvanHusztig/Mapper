#include <doctest/doctest.h>

#include "memory_point_store.h"
#include "passage_stage.h"
#include "serial_executor.h"

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

// The passage stage's own guards (change passage-fit-stage; code review R41): the clocks, as tools/passage_chain.py's
// clocks() refuses them.

namespace
{
    struct QuietLogger : Logger
    {
        std::vector<std::string> lines;
        void write(LogLevel, std::string_view message) override { lines.emplace_back(message); }
    };

    struct QuietProgress : ProgressReporter
    {
        void stage_started(RunStage) override {}
        void progress(std::size_t, std::size_t) override {}
        void checkpoint() override {}
    };

    // IMU samples every 5 ms over [t0, t0 + length]
    Imu imu_from(double t0, double length)
    {
        Imu imu;
        for (double t = 0.0; t <= length + 1e-9; t += 0.005)
            imu.push_back({{t0 + t, 1.7e9 + t0 + t}, Eigen::Vector3f::Zero(), Eigen::Vector3f(0.0f, 0.0f, 1.0f)});
        return imu;
    }

    // windows of 0.4 s whose nodes are the samples of the windows' clock from 0.6 s to `end`, each with readings
    std::vector<Window> walk_until(double end)
    {
        std::vector<Window> windows;
        for (double w0 = 0.6; w0 + 0.4 <= end + 1e-9; w0 += 0.4)
        {
            Window w;
            for (int k = 0; k < 80; k++)
            {
                const double t = w0 + 0.005 * k;
                Eigen::Affine3d pose = Eigen::Affine3d::Identity();
                pose.translation() = Eigen::Vector3d(0.5 * t, 0.0, 0.0);
                w.poses.push_back(pose);
                w.timestamps.push_back({t, 1.7e9 + t});
            }
            w.motion_model_poses = w.poses;
            w.readings = WindowReadings{};
            windows.push_back(w);
        }
        return windows;
    }

    bool same_poses(const std::vector<Window> &a, const std::vector<Window> &b)
    {
        if (a.size() != b.size())
            return false;
        for (std::size_t w = 0; w < a.size(); w++)
        {
            if (a[w].poses.size() != b[w].poses.size())
                return false;
            for (std::size_t k = 0; k < a[w].poses.size(); k++)
                if (a[w].poses[k].matrix() != b[w].poses[k].matrix())
                    return false;
        }
        return true;
    }

    // a state of one update as revisit_fit.py exports it (every array the update path reads, the Python's inputs too), on
    // the nodes of `windows` and the range 2-10 s
    RevisitStateFile update_state(const std::vector<Window> &windows)
    {
        using U = std::vector<std::uint64_t>;
        std::vector<double> t, pose;
        for (const Window &w : windows)
            for (std::size_t k = 0; k < w.poses.size(); k++)
            {
                t.push_back(w.timestamps[k].first);
                const Eigen::Matrix4d m = w.poses[k].matrix();
                for (int i = 0; i < 4; i++)
                    for (int j = 0; j < 4; j++)
                        pose.push_back(m(i, j));
            }
        const std::size_t N = t.size();
        const RevisitKnots knots = revisit_knots({{2.0, 10.0}}, 0.2);
        const std::size_t K = static_cast<std::size_t>(knots.K());
        RevisitStateFile st;
        st.put_int("level", {1}, {1});
        st.put_int("iteration", {1}, {1});
        st.put("t", {N}, t);
        st.put("base_pose", U{N, 4, 4}, pose);
        st.put_int("knot_ids", {K}, knots.ids);
        st.put("ranges", U{1, 2}, {2.0, 10.0});
        st.put("theta", U{K, 3}, std::vector<double>(3 * K, 0.0));
        st.put("u", U{K, 3}, std::vector<double>(3 * K, 0.0));
        st.put("bias", U{2, 3}, std::vector<double>(6, 0.0));
        st.put("offset", {3}, {0.0, 0.0, 0.0});
        st.put_int("gauge", {1}, {0});
        st.put("factor_before", {1}, {1.0});
        st.put("last_dir", {0}, {});
        st.put("local_cap_s", {1}, {0.0});
        st.put_int("reversal_damping", {1}, {0});
        st.put("gyro", U{N, 3}, std::vector<double>(3 * N, 0.0));
        st.put("acc", U{N, 3}, std::vector<double>(3 * N, 0.0));
        st.put("unit", {1}, {1.0});
        st.put("bias0", {3}, {0.0, 0.0, 0.0});
        st.put_int("force", {1}, {1});
        st.put("still", U{0, 2}, {});
        st.put("rests", U{0, 5}, {});
        st.put("along_t", {1}, {5.0});
        st.put("along_sigma", {1}, {0.1});
        st.put("along_all_t", {1}, {5.0});
        st.put("along_all_sigma", {1}, {0.1});
        st.put("along_view_direction", U{1, 3}, {1.0, 0.0, 0.0});
        st.put("along_direction", {3}, {1.0, 0.0, 0.0});
        st.put("stretches", U{1, 6}, {0.0, 2.0, 10.0, 1.0, 0.0, 0.0});
        return st;
    }

    void drop(RevisitStateFile &st, const std::string &name)
    {
        for (auto it = st.arrays.begin(); it != st.arrays.end(); ++it)
            if (it->first == name)
            {
                st.arrays.erase(it);
                return;
            }
    }

    void replace(RevisitStateFile &st, const std::string &name, RevisitStateArray a)
    {
        for (auto &[n, x] : st.arrays)
            if (n == name)
                x = std::move(a);
    }

    // the stage run with `state` for `update`: -> its summary; the windows must come back bit for bit
    PassageFitSummary with_state(const RevisitStateFile &state, const std::string &update)
    {
        std::vector<Window> windows = walk_until(20.0);
        const std::vector<Window> before = windows;
        MemoryPointStore points;
        QuietLogger logger;
        QuietProgress progress;
        OdometryConfig config;
        SerialExecutor serial;
        PassageStageOptions options;
        options.state = &state;
        options.state_file = "state.bin";
        options.update = update;
        const PassageFitSummary s = run_passage_stage(windows, config, points, imu_from(0.0, 20.0), serial, logger, progress, nullptr, options);
        CHECK(same_poses(windows, before));
        CHECK(s.portions.empty());
        return s;
    }
} // namespace

TEST_CASE("passage stage: a state checked before it is read (code review R47), each fault refused with its reason, the windows bit for bit")
{
    const RevisitStateFile good = update_state(walk_until(20.0));
    SUBCASE("a state without acc")
    {
        RevisitStateFile st = good;
        drop(st, "acc");
        const PassageFitSummary s = with_state(st, "1.1");
        CHECK(s.status == "failed");
        CHECK(s.error == "the state state.bin is refused: the state has no acc");
    }
    SUBCASE("level stored as float64")
    {
        RevisitStateFile st = good;
        RevisitStateArray a;
        a.type = 'd';
        a.shape = {1};
        a.f = {1.0};
        replace(st, "level", a);
        const PassageFitSummary s = with_state(st, "1.1");
        CHECK(s.status == "failed");
        CHECK(s.error == "the state state.bin is refused: the state's level is stored as float64, not as an integer");
    }
    SUBCASE("a base_pose too short, for one update and for the carry")
    {
        RevisitStateFile st = good;
        RevisitStateArray a = *st.find("base_pose");
        const std::size_t n = a.f.size();
        a.f.resize(n - 16);
        replace(st, "base_pose", a);
        for (const char *update : {"1.1", "carry"})
        {
            CAPTURE(update);
            const PassageFitSummary s = with_state(st, update);
            CHECK(s.status == "failed");
            CHECK(s.error == "the state state.bin is refused: the state's base_pose has " + std::to_string(n - 16) + " values, not " + std::to_string(n));
        }
    }
    SUBCASE("a last_dir of another length")
    {
        RevisitStateFile st = good;
        RevisitStateArray a = *st.find("last_dir");
        a.f = {0.1, 0.2, 0.3, 0.4, 0.5};
        a.shape = {5};
        replace(st, "last_dir", a);
        const std::size_t K = static_cast<std::size_t>(revisit_knots({{2.0, 10.0}}, 0.2).K());
        const PassageFitSummary s = with_state(st, "1.1");
        CHECK(s.status == "failed");
        CHECK(s.error == "the state state.bin is refused: the state's last_dir has 5 values, not 0 or " + std::to_string(6 * K));
    }
    SUBCASE("theta of another knot count")
    {
        RevisitStateFile st = good;
        RevisitStateArray a = *st.find("theta");
        a.f.resize(a.f.size() - 3);
        replace(st, "theta", a);
        const PassageFitSummary s = with_state(st, "1.1");
        CHECK(s.status == "failed");
        CHECK(s.error.find("the state's theta has ") != std::string::npos);
    }
}

TEST_CASE("passage stage: the clocks agree when the IMU starts at the clock's zero and spans the nodes")
{
    const Imu imu = imu_from(0.0014, 30.0);
    CHECK(passage_clock_refusal(imu, 0.63, 29.9).empty());
    // a node a little outside the IMU's span, within the limit
    CHECK(passage_clock_refusal(imu, 0.0, 30.05).empty());
}

TEST_CASE("passage stage: an IMU that starts away from the clock's zero is refused")
{
    const std::string why = passage_clock_refusal(imu_from(0.2, 30.0), 0.63, 29.9);
    CHECK(why.find("the IMU starts 0.2000 s from the windows' clock's zero") != std::string::npos);
}

TEST_CASE("passage stage: nodes outside the IMU's samples are refused")
{
    const Imu imu = imu_from(0.0, 30.0);
    CHECK(passage_clock_refusal(imu, 100.6, 129.9).find("lie outside the IMU's samples") != std::string::npos);
    CHECK(passage_clock_refusal(imu, -0.5, 29.9).find("lie outside the IMU's samples") != std::string::npos);
}

TEST_CASE("passage stage: IMU stamps 100 s off the node times stop the stage before the stations, the windows untouched")
{
    std::vector<Window> windows = walk_until(20.0);
    const std::vector<Window> before = windows;
    MemoryPointStore points;
    QuietLogger logger;
    QuietProgress progress;
    OdometryConfig config;
    SerialExecutor serial;
    const PassageFitSummary s = run_passage_stage(windows, config, points, imu_from(100.0, 30.0), serial, logger, progress, nullptr);
    CHECK(s.ran);
    CHECK(s.status == "failed");
    CHECK(s.error.find("the clocks: the IMU starts 100.0000 s") != std::string::npos);
    REQUIRE(windows.size() == before.size());
    for (std::size_t w = 0; w < windows.size(); w++)
        for (std::size_t k = 0; k < windows[w].poses.size(); k++)
            CHECK(windows[w].poses[k].matrix() == before[w].poses[k].matrix());
}
