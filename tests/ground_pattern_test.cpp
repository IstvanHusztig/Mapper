// The floor's reflectivity pattern as a measurement (src/domain/ground_pattern.h, change ground-pattern-hold): the match
// on made-up floors with a known answer, and the term on its own equations.

#include <doctest/doctest.h>

#include "ground_pattern.h"
#include "window_noise_model.h"
#include "odometry_snapshot_file.h"
#include "window_capture_file.h"
#include "window_solver.h"

#include <cmath>
#include <cstdint>
#include <vector>

namespace
{
    // a platform-stable generator (the same numbers on every machine)
    struct Lcg
    {
        std::uint64_t state;
        double next() // [0, 1)
        {
            state = state * 6364136223846793005ULL + 1442695040888963407ULL;
            return double(state >> 11) / double(1ULL << 53);
        }
    };

    // a made-up value for a lattice node, the same on every machine
    double node_value(long long i, long long j)
    {
        std::uint64_t h = static_cast<std::uint64_t>(i) * 0x9E3779B97F4A7C15ULL ^ (static_cast<std::uint64_t>(j) + 0x7F4A7C15ULL) * 0xC2B2AE3D27D4EB4FULL;
        h ^= h >> 29;
        h *= 0xBF58476D1CE4E5B9ULL;
        h ^= h >> 32;
        return double(h >> 11) / double(1ULL << 53); // [0, 1)
    }

    // a floor whose reflectivity changes over a few decimetres without repeating, like patches of soil, grass and leaves:
    // made-up values on a lattice of 0.3 m, interpolated between its nodes
    double patterned(double x, double y)
    {
        const double step = 0.3, u = x / step, v = y / step;
        const long long i = static_cast<long long>(std::floor(u)), j = static_cast<long long>(std::floor(v));
        const double a = u - double(i), b = v - double(j);
        const double value = (1.0 - a) * (1.0 - b) * node_value(i, j) + a * (1.0 - b) * node_value(i + 1, j) + (1.0 - a) * b * node_value(i, j + 1) +
                             a * b * node_value(i + 1, j + 1);
        return 40.0 + 40.0 * value;
    }

    // floor points seen at random places within half_m of (cx, cy), stored moved by `off`
    template <typename Floor>
    std::vector<GroundPoint> seen(Floor floor, double cx, double cy, double half_m, int count, Eigen::Vector2d off, std::uint64_t seed, double noise)
    {
        Lcg rng{seed};
        std::vector<GroundPoint> out;
        for (int k = 0; k < count; k++)
        {
            const double x = cx + (2.0 * rng.next() - 1.0) * half_m, y = cy + (2.0 * rng.next() - 1.0) * half_m;
            const double value = floor(x, y) + noise * (rng.next() - 0.5);
            out.push_back({static_cast<float>(x + off.x()), static_cast<float>(y + off.y()), static_cast<float>(value)});
        }
        return out;
    }
}

TEST_CASE("ground pattern: a window placed off a patterned floor is measured back onto it")
{
    const GroundPatternOptions options;
    const std::vector<GroundPoint> reference = seen(patterned, 3.0, -2.0, 7.0, 160000, Eigen::Vector2d::Zero(), 1, 6.0);
    for (const Eigen::Vector2d off : {Eigen::Vector2d(0.30, 0.0), Eigen::Vector2d(-0.27, 0.42), Eigen::Vector2d(0.0, 0.0), Eigen::Vector2d(0.62, -0.55)})
    {
        const std::vector<GroundPoint> window = seen(patterned, 3.4, -1.7, 5.0, 20000, off, 2, 6.0);
        const GroundPatternMatch m = match_ground_pattern(window, reference, options);
        CAPTURE(off.transpose());
        CAPTURE(m.shift.transpose());
        CHECK(m.clear);
        // moving the window by the shift brings it back: the shift is minus the offset
        CHECK((m.shift + off).norm() < 0.03);
        CHECK(m.peak > 0.5);
        CHECK(m.common_cells >= ground_pattern_min_common_cells);
    }
}

TEST_CASE("ground pattern: a floor without a pattern gives no measurement")
{
    const GroundPatternOptions options;
    const auto uniform = [](double, double) { return 60.0; };
    const std::vector<GroundPoint> reference = seen(uniform, 0.0, 0.0, 7.0, 160000, Eigen::Vector2d::Zero(), 3, 20.0);
    const std::vector<GroundPoint> window = seen(uniform, 0.3, 0.2, 5.0, 20000, Eigen::Vector2d(0.3, 0.0), 4, 20.0);
    const GroundPatternMatch m = match_ground_pattern(window, reference, options);
    CHECK_FALSE(m.clear);
}

TEST_CASE("ground pattern: too few common cells, an offset beyond the search and empty input give no measurement")
{
    const GroundPatternOptions options;
    const std::vector<GroundPoint> reference = seen(patterned, 0.0, 0.0, 7.0, 160000, Eigen::Vector2d::Zero(), 5, 6.0);
    // a window of 2 m x 2 m has about 400 cells
    CHECK_FALSE(match_ground_pattern(seen(patterned, 0.0, 0.0, 1.0, 20000, Eigen::Vector2d(0.2, 0.0), 6, 6.0), reference, options).clear);
    // 2.5 m off: beyond the 1.5 m searched
    CHECK_FALSE(match_ground_pattern(seen(patterned, 0.0, 0.0, 4.0, 20000, Eigen::Vector2d(2.5, 0.0), 7, 6.0), reference, options).clear);
    // 1.07 m off: found, but further than the solver would move the window
    const GroundPatternMatch far = match_ground_pattern(seen(patterned, 3.4, -1.7, 5.0, 20000, Eigen::Vector2d(0.88, -0.61), 2, 6.0), reference, options);
    CHECK(far.peak > 0.5);
    CHECK((far.shift + Eigen::Vector2d(0.88, -0.61)).norm() < 0.03);
    CHECK_FALSE(far.clear);
    CHECK_FALSE(match_ground_pattern({}, reference, options).clear);
    CHECK_FALSE(match_ground_pattern(reference, {}, options).clear);
}

TEST_CASE("ground pattern: the floor points are those below the node and within range, placed with its pose")
{
    GroundPatternOptions options;
    std::vector<Eigen::Affine3d> poses(2, Eigen::Affine3d::Identity());
    poses[0].translation() = Eigen::Vector3d(10.0, 20.0, 1.2);
    poses[1].translation() = Eigen::Vector3d(11.0, 20.0, 1.2);
    const auto point = [](double x, double y, double z, int node, float value)
    {
        Point3Di p{};
        p.point = Eigen::Vector3d(x, y, z);
        p.index_pose = node;
        p.intensity = value;
        return p;
    };
    const std::vector<Point3Di> points = {point(2.0, 1.0, -1.2, 0, 40.0f),  // floor, node 0
                                          point(2.0, 1.0, -1.2, 1, 50.0f),  // floor, node 1
                                          point(2.0, 1.0, -0.3, 0, 60.0f),  // not far enough below the sensor
                                          point(12.0, 0.0, -1.2, 0, 70.0f), // too far
                                          point(1.0, 0.0, -1.2, 7, 80.0f)}; // no such node
    const std::vector<GroundPoint> g = ground_points(points, poses, options);
    REQUIRE(g.size() == 2);
    CHECK(g[0].x == doctest::Approx(12.0));
    CHECK(g[0].y == doctest::Approx(21.0));
    CHECK(g[0].value == doctest::Approx(40.0));
    CHECK(g[1].x == doctest::Approx(13.0));
    CHECK(g[1].value == doctest::Approx(50.0));
}

TEST_CASE("ground pattern: the term holds the measured node at its target with the model's weight, and nothing without a measurement")
{
    Window window;
    window.poses.assign(4, Eigen::Affine3d::Identity());
    window.poses[2].translation() = Eigen::Vector3d(1.0, 2.0, 0.5);
    WindowUnknowns u;
    u.n_nodes = 4;
    u.n_pose_params = 24;
    u.n_params = 24;
    WindowNoiseModel noise;
    noise.unknowns = u;
    {
        WindowEquations e(u);
        add_ground_pattern_hold(e, noise, window);
        CHECK(e.residuals == 0);
        CHECK(e.rhs.norm() == 0.0);
    }
    hold_ground_pattern(noise, 2, Eigen::Vector2d(1.3, 1.9), 0.05);
    CHECK(noise.ground_pattern_weight == doctest::Approx(400.0));
    WindowEquations e(u);
    add_ground_pattern_hold(e, noise, window);
    CHECK(e.residuals == 2);
    const Eigen::MatrixXd A = Eigen::MatrixXd(e.matrix.to_sparse());
    CHECK(A(12, 12) == doctest::Approx(400.0));
    CHECK(A(13, 13) == doctest::Approx(400.0));
    CHECK(A.sum() == doctest::Approx(800.0));
    // the step that solves it moves the node onto the target: x by +0.3, y by -0.1
    CHECK(e.rhs(12, 0) / A(12, 12) == doctest::Approx(0.3));
    CHECK(e.rhs(13, 0) / A(13, 13) == doctest::Approx(-0.1));
    CHECK(e.motion_cost == doctest::Approx(400.0 * (0.09 + 0.01)));
    // --term-scale reaches it
    CHECK(scale_window_noise(noise, "ground_pattern", 0.5));
    CHECK(noise.ground_pattern_weight == doctest::Approx(200.0));
}

TEST_CASE("ground pattern: a window capture's replay is refused with the setting on, and the refusal names --replay-from")
{
    OdometryConfig c;
    const WindowCapture capture;
    CHECK(capture_replay_refusal(capture, odometry_settings_hash(c), c).empty());
    c.use_ground_pattern = true;
    CHECK(capture_replay_refusal(capture, odometry_settings_hash(c), c).find("--replay-from") != std::string::npos);
    // the bias of the rests cannot be switched in a replay either
    OdometryConfig rests;
    rests.gyro_bias_from_rests = true;
    CHECK(capture_replay_refusal(capture, odometry_settings_hash(OdometryConfig{}), rests).find("gyro_bias_from_rests is on") != std::string::npos);
}
