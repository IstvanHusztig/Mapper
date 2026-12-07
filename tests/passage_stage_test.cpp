#include <doctest/doctest.h>

#include "memory_point_store.h"
#include "passage_stage.h"
#include "serial_executor.h"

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
} // namespace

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
