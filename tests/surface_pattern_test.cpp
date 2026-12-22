// The reflectivity pattern of all surfaces as a measurement (src/domain/surface_pattern.h, change surface-pattern-hold):
// the scenes of tests/test_surface_pattern.py with known answers, the term on its own equations, and (skipped, it needs
// files) the comparison with the Python reference on recorded scans.

#include <doctest/doctest.h>

#include "odometry_snapshot_file.h"
#include "settings_refusals.h"
#include "surface_pattern.h"
#include "surface_pattern_step.h"
#include "window_capture_file.h"
#include "window_noise_model.h"
#include "window_solver.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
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
        double between(double a, double b) { return a + (b - a) * next(); }
    };

    double node_value(const std::array<long long, 3> &n)
    {
        std::uint64_t h = 0x7F4A7C15ULL;
        for (const long long i : n)
        {
            h = (h ^ static_cast<std::uint64_t>(i)) * 0x9E3779B97F4A7C15ULL;
            h ^= h >> 29;
            h *= 0xBF58476D1CE4E5B9ULL;
            h ^= h >> 32;
        }
        return double(h >> 11) / double(1ULL << 53);
    }

    // blobs of about 0.3 m that never repeat: made-up values on a lattice, interpolated between its nodes
    double blobs(const Eigen::Vector3d &p)
    {
        const Eigen::Vector3d u = p / 0.3;
        std::array<long long, 3> low{};
        for (int a = 0; a < 3; a++)
            low[std::size_t(a)] = static_cast<long long>(std::floor(u(a)));
        double sum = 0.0;
        for (int corner = 0; corner < 8; corner++)
        {
            std::array<long long, 3> n = low;
            double w = 1.0;
            for (int a = 0; a < 3; a++)
            {
                const double part = u(a) - double(low[std::size_t(a)]);
                const bool upper = corner >> a & 1;
                n[std::size_t(a)] += upper ? 1 : 0;
                w *= upper ? part : 1.0 - part;
            }
            sum += w * node_value(n);
        }
        return 40.0 + 60.0 * sum;
    }

    using Paint = std::function<double(const Eigen::Vector3d &)>;
    using Surface = std::function<Eigen::Vector3d(Lcg &)>; // a random point of it

    // points of a surface, 1 cm thick, off the cells' boundaries as a real one is
    Eigen::Vector3d on_floor(Lcg &r) { return {r.between(-3, 3), r.between(-3, 3), 0.04 + r.between(-0.015, 0.015)}; }
    Eigen::Vector3d on_wall(Lcg &r) { return {r.between(-3, 3), 3.03 + r.between(-0.015, 0.015), r.between(0, 3)}; }
    Eigen::Vector3d on_roof(Lcg &r) { return {r.between(-3, 3), r.between(-2, 2), 3.03 + r.between(-0.015, 0.015)}; }
    Eigen::Vector3d on_floor_and_wall(Lcg &r) { return r.next() < 0.5 ? on_floor(r) : on_wall(r); }

    // points seen on a surface, stored moved by `off`
    std::vector<SurfacePoint> seen(const Surface &surface, const Paint &paint, int count, const Eigen::Vector3d &off, std::uint64_t seed, double noise)
    {
        Lcg rng{seed};
        std::vector<SurfacePoint> out;
        for (int k = 0; k < count; k++)
        {
            const Eigen::Vector3d p = surface(rng);
            const float value = static_cast<float>(paint(p) + noise * (rng.next() - 0.5));
            out.push_back({p.x() + off.x(), p.y() + off.y(), p.z() + off.z(), value});
        }
        return out;
    }

    const Eigen::Vector3d middle(0.0, 0.0, 1.0);

    SurfacePatternMatch match(const Surface &surface, const Paint &paint, const Eigen::Vector3d &off, double noise)
    {
        const SurfacePatternOptions options;
        const std::vector<SurfacePoint> reference = seen(surface, paint, 120000, Eigen::Vector3d::Zero(), 1, noise);
        const std::vector<SurfacePoint> window = seen(surface, paint, 40000, off, 2, noise);
        return read_surface_pattern(search_surface_pattern(window, reference, middle, options), options);
    }

    const Eigen::Vector3d along = Eigen::Vector3d::UnitX();
}

TEST_CASE("surface pattern: a window placed off a patterned floor and wall is measured back onto them in all three directions")
{
    for (const Eigen::Vector3d off : {Eigen::Vector3d(0.23, -0.31, 0.17), Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(-0.55, 0.4, -0.08)})
    {
        const SurfacePatternMatch m = match(on_floor_and_wall, blobs, off, 6.0);
        CAPTURE(off.transpose());
        CAPTURE(m.shift.transpose());
        CHECK((m.shift + off).cwiseAbs().maxCoeff() < 0.03); // moving the window by the shift brings it back
        CHECK(m.reality > 0.99);
        CHECK(m.measured());
        for (int a = 0; a < 3; a++)
            CHECK(m.sigma_along(Eigen::Vector3d::Unit(a)) < 0.05);
    }
}

TEST_CASE("surface pattern: a slightly wrong speed, which smears the windows before, does not widen the claim")
{
    // 8 windows, each placed 0.10 m/s x 0.36 s further off: one wide peak. Its own flank between the cells is no rival
    // (counted as one, the claim along the walk was 13 cm; crosscheck of 2026-12-22).
    const Paint wide = [](const Eigen::Vector3d &p) { return blobs(p / 1.5); };
    std::vector<SurfacePoint> reference;
    for (int before = 1; before <= 8; before++)
    {
        const std::vector<SurfacePoint> one = seen(on_floor_and_wall, wide, 15000, -0.10 * 0.36 * before * along, 10 + std::uint64_t(before), 6.0);
        reference.insert(reference.end(), one.begin(), one.end());
    }
    const std::vector<SurfacePoint> window = seen(on_floor_and_wall, wide, 40000, Eigen::Vector3d::Zero(), 2, 6.0);
    const SurfacePatternOptions options;
    CHECK(read_surface_pattern(search_surface_pattern(window, reference, middle, options), options).sigma_along(along) < 0.05);
}

TEST_CASE("surface pattern: stripes along a wall hold nothing along them, but across them")
{
    const Paint stripes = [](const Eigen::Vector3d &p) { return blobs({0.0, 0.0, p.z()}); };
    const SurfacePatternMatch m = match(on_wall, stripes, Eigen::Vector3d(0.2, 0.0, 0.05), 4.0);
    CHECK(m.sigma_along(along) > 0.20);
    // a pattern of one direction: the places between the cells fit nearly alike, 8 cm claimed
    CHECK(m.sigma_along(Eigen::Vector3d::UnitZ()) < surface_pattern_measured_sigma_m);
    CHECK(std::abs(m.shift.z() + 0.05) < 0.03);
}

TEST_CASE("surface pattern: beams that repeat across the walk do not claim one beam's place for the next one's")
{
    // 0.75 m is no whole number of cells: at half the offsets the wrong beam fits the cells better than the true place
    const Paint beams = [](const Eigen::Vector3d &p) { return p.x() - 0.75 * std::floor(p.x() / 0.75) < 0.15 ? 15.0 : 70.0; };
    for (const double off : {0.10, 0.15, 0.35, -0.25, -0.45})
    {
        CAPTURE(off);
        CHECK(match(on_roof, beams, Eigen::Vector3d(off, 0.0, 0.05), 8.0).sigma_along(along) > 0.20);
    }
}

TEST_CASE("surface pattern: no pattern, an offset beyond the search and no points give no measurement")
{
    const Paint bare = [](const Eigen::Vector3d &) { return 50.0; };
    CHECK_FALSE(match(on_floor_and_wall, bare, Eigen::Vector3d(0.1, 0.1, 0.0), 20.0).measured());
    CHECK(match(on_floor_and_wall, blobs, Eigen::Vector3d(1.2, 0.1, 0.0), 6.0).sigma_along(along) > 0.5);
    const SurfacePatternOptions options;
    const std::vector<SurfacePoint> some = seen(on_floor, blobs, 1000, Eigen::Vector3d::Zero(), 3, 0.0);
    CHECK_FALSE(read_surface_pattern(search_surface_pattern({}, some, middle, options), options).measured());
    CHECK_FALSE(read_surface_pattern(search_surface_pattern(some, {}, middle, options), options).measured());
    CHECK_FALSE(read_surface_pattern(SurfaceScores{}, options).measured());
}

TEST_CASE("surface pattern: the search over the cores gives every shift the value of a sum on its own")
{
    // a box of one shift per axis more or less must not change the shifts both have: each is summed on its own
    SurfacePatternOptions options;
    const std::vector<SurfacePoint> reference = seen(on_floor_and_wall, blobs, 60000, Eigen::Vector3d::Zero(), 1, 6.0);
    const std::vector<SurfacePoint> window = seen(on_floor_and_wall, blobs, 20000, Eigen::Vector3d(0.2, 0.1, 0.0), 2, 6.0);
    const SurfaceScores wide = search_surface_pattern(window, reference, middle, options);
    options.search_m = 0.3;
    const SurfaceScores narrow = search_surface_pattern(window, reference, middle, options);
    REQUIRE(wide.at[0].common.size() == 4913);
    REQUIRE(narrow.at[0].common.size() == 343);
    bool equal = true;
    for (std::size_t k = 0; k < narrow.at[0].common.size(); k++)
    {
        const std::size_t w = wide.index(narrow.shift(k));
        REQUIRE(wide.shift(w) == narrow.shift(k));
        equal = equal && wide.at[0].common[w] == narrow.at[0].common[k] && wide.at[0].correlation[w] == narrow.at[0].correlation[k];
    }
    CHECK(equal);
}

TEST_CASE("surface pattern: the pictures of one search do not leave cells to one another")
{
    // the window moved by half a cell is the last of eight pictures in one search and the second one in a search of its own
    const SurfacePatternOptions options;
    const std::vector<SurfacePoint> reference = seen(on_floor_and_wall, blobs, 60000, Eigen::Vector3d::Zero(), 1, 4.0);
    const std::vector<SurfacePoint> window = seen(on_floor_and_wall, blobs, 20000, Eigen::Vector3d(0.23, -0.31, 0.17), 2, 4.0);
    std::vector<SurfacePoint> half_a_cell_on = window;
    const Eigen::Vector3d half = 0.5 * options.cell_m * Eigen::Vector3d::Ones(); // the last one's
    for (SurfacePoint &p : half_a_cell_on)
    {
        p.x += half.x();
        p.y += half.y();
        p.z += half.z();
    }
    const SurfaceScores together = search_surface_pattern(window, reference, middle, options);
    const SurfaceScores alone = search_surface_pattern(half_a_cell_on, reference, middle, options);
    int compared = 0;
    for (std::size_t k = 0; k < together.at[7].common.size(); k++)
        if (together.at[7].common[k] > 0) // only the possible places are looked at between the cells
        {
            compared++;
            CHECK(together.at[7].common[k] == alone.at[0].common[k]);
            CHECK(together.at[7].correlation[k] == alone.at[0].correlation[k]);
        }
    CHECK(compared > 0);
}

TEST_CASE("surface pattern: the points are those between the two ranges from their node, placed with its pose")
{
    const SurfacePatternOptions options;
    std::vector<Eigen::Affine3d> poses(2, Eigen::Affine3d::Identity());
    poses[1].translation() = Eigen::Vector3d(11.0, 20.0, 1.2);
    const auto point = [](double x, double y, double z, int node, float value)
    {
        Point3Di p{};
        p.point = Eigen::Vector3d(x, y, z);
        p.index_pose = node;
        p.intensity = value;
        return p;
    };
    const std::vector<SurfacePoint> s = surface_points({point(2.0, 1.0, 0.5, 1, 40.0f),   // kept
                                                        point(1.0, 1.0, -0.8, 0, 50.0f),  // 1.62 m: nearer than the sensor reads
                                                        point(9.0, 5.0, 0.0, 0, 60.0f),   // 10.3 m: too far
                                                        point(3.0, 0.0, 0.0, 7, 70.0f),   // no such node
                                                        point(0.0, 0.0, -1.7, 0, 80.0f)}, // kept: the limit itself
                                                       poses, options);
    REQUIRE(s.size() == 2);
    CHECK(s[0].x == doctest::Approx(13.0));
    CHECK(s[0].y == doctest::Approx(21.0));
    CHECK(s[0].z == doctest::Approx(1.7));
    CHECK(s[0].value == doctest::Approx(40.0));
    CHECK(s[1].value == doctest::Approx(80.0));
}

TEST_CASE("surface pattern: the step measures a moving window against the windows before it, and holds its middle node")
{
    // the scene seen from a node 2 m above its middle; the second window placed `off` its true place
    const SurfacePatternOptions defaults;
    SurfacePatternOptions options = defaults;
    options.enabled = true;
    const Eigen::Vector3d eye(0.0, 0.0, 2.0);
    const auto points_from_eye = [&](std::uint64_t seed)
    {
        std::vector<Point3Di> points;
        for (const SurfacePoint &s : seen(on_floor_and_wall, blobs, seed == 1 ? 120000 : 40000, Eigen::Vector3d::Zero(), seed, 6.0))
        {
            Point3Di p{};
            p.point = Eigen::Vector3d(s.x, s.y, s.z) - eye;
            p.index_pose = 1;
            p.intensity = s.value;
            points.push_back(p);
        }
        return points;
    };
    const auto window_at = [&](const Eigen::Vector3d &off)
    {
        Window w;
        w.poses.assign(3, Eigen::Affine3d::Identity());
        for (std::size_t k = 0; k < 3; k++)
            w.poses[k].translation() = eye + off + Eigen::Vector3d(0.3 * (static_cast<double>(k) - 1.0), 0.0, 0.0);
        return w;
    };
    const std::vector<Point3Di> before = points_from_eye(1), now = points_from_eye(2);
    WindowLoopCarry carry;
    WindowNoiseModel noise;
    CHECK_FALSE(measure_surface_pattern(options, before, window_at({0, 0, 0}), false, carry, noise)); // nothing to compare with
    keep_surface_reference(options, before, window_at({0, 0, 0}), carry);
    CHECK_FALSE(measure_surface_pattern(options, now, window_at({0, 0, 0}), true, carry, noise));  // at rest
    CHECK_FALSE(measure_surface_pattern(defaults, now, window_at({0, 0, 0}), false, carry, noise)); // off
    CHECK(carry.surface_pattern_windows == 0);

    const Eigen::Vector3d off(0.2, -0.1, 0.0);
    const auto match = measure_surface_pattern(options, now, window_at(off), false, carry, noise);
    REQUIRE(match);
    CHECK(match->measured());
    CHECK(noise.surface_pattern_node == 1);
    CHECK((noise.surface_pattern_target - eye).norm() < 0.05); // where the node truly was
    CHECK(carry.surface_pattern_windows == 1);
    CHECK(carry.surface_pattern_held == 1);
}

TEST_CASE("surface pattern: a claim's sigma along a direction, 1 m where nothing is claimed")
{
    SurfacePatternMatch m;
    CHECK_FALSE(m.measured());
    CHECK(m.sigma_along(along) == doctest::Approx(1.0)); // nothing claimed: the guess's 1 m
    m.information = Eigen::Vector3d(400.0, 100.0, 0.0).asDiagonal();
    CHECK(m.sigma_along(along) == doctest::Approx(0.05).epsilon(0.01));
    CHECK(m.sigma_along(Eigen::Vector3d(1.0, 1.0, 0.0).normalized()) == doctest::Approx(std::sqrt(0.5 * 0.0025 + 0.5 * 0.01)).epsilon(0.01));
    // a direction a hair off a free one keeps what is known about it
    CHECK(m.sigma_along(Eigen::Vector3d(1.0, 0.0, 0.01).normalized()) < 0.06);
    CHECK(m.sigma_along(Eigen::Vector3d::UnitZ()) == doctest::Approx(1.0));
    // what the loop closure reads as "measured": 10 cm along the weak axis
    CHECK(surface_pattern_measured(m, Eigen::Vector3d::UnitY()));
    CHECK_FALSE(surface_pattern_measured(m, Eigen::Vector3d::UnitZ()));
    CHECK_FALSE(surface_pattern_measured(std::nullopt, along));
}

TEST_CASE("surface pattern: the term holds the measured node at its target with the claim of each direction, and nothing without a measurement")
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
        add_surface_pattern_hold(e, noise, window);
        CHECK(e.residuals == 0);
        CHECK(e.rhs.norm() == 0.0);
    }
    Eigen::Matrix3d claim;
    claim << 400.0, 50.0, 0.0, 50.0, 100.0, -20.0, 0.0, -20.0, 900.0;
    const Eigen::Vector3d move(0.3, -0.1, 0.05);
    hold_surface_pattern(noise, 2, window.poses[2].translation() + move, claim);
    WindowEquations e(u);
    add_surface_pattern_hold(e, noise, window);
    CHECK(e.residuals == 3);
    const Eigen::MatrixXd A = Eigen::MatrixXd(e.matrix.to_sparse());
    CHECK((A.block<3, 3>(12, 12) - claim).norm() < 1e-12);
    CHECK(A.sum() == doctest::Approx(claim.sum()));
    const Eigen::Vector3d b = e.rhs.block<3, 1>(12, 0);
    CHECK((claim.inverse() * b - move).norm() < 1e-12); // the step that solves it moves the node onto the target
    CHECK(e.motion_cost == doctest::Approx(move.dot(claim * move)));
    CHECK(scale_window_noise(noise, "surface_pattern", 0.5)); // --term-scale reaches it
    CHECK((noise.surface_pattern_information - 0.5 * claim).norm() < 1e-12);
}

TEST_CASE("surface pattern: refused with values that make no picture, and in a window capture's replay")
{
    const auto refusals = [](const OdometryConfig &c) { return settings_refusals(c).size(); };
    OdometryConfig c;
    const std::size_t before = refusals(c);
    c.use_surface_pattern = true;
    CHECK(refusals(c) == before);
    CHECK(capture_replay_refusal(WindowCapture{}, odometry_settings_hash(c), c).find("--replay-from") != std::string::npos);
    OdometryConfig tiny = c;
    tiny.surface_pattern_cell_m = 0.001;
    CHECK(refusals(tiny) == before + 1);
    OdometryConfig ranges = c;
    ranges.surface_pattern_max_range_m = 1.0;
    CHECK(refusals(ranges) == before + 1);
}

// tools/surface_pattern.py export <result> ... writes the scans with the Python's answers (design D9): the shift within
// 1 mm and the information within 1 % of it. DMAPPER_SURFACE_PORT names the folder.
TEST_CASE("surface pattern: the same answers as the Python reference on recorded scans" * doctest::skip())
{
    const char *folder = std::getenv("DMAPPER_SURFACE_PORT");
    REQUIRE(folder);
    int scans = 0;
    double farthest_m = 0.0, most_share = 0.0;
    for (const auto &entry : std::filesystem::directory_iterator(folder))
    {
        if (entry.path().extension() != ".scan")
            continue;
        std::ifstream in(entry.path(), std::ios::binary);
        std::vector<double> d(std::filesystem::file_size(entry.path()) / sizeof(double));
        REQUIRE(in.read(reinterpret_cast<char *>(d.data()), static_cast<std::streamsize>(d.size() * sizeof(double))));
        std::size_t at = 0;
        const auto take = [&] { return d.at(at++); };
        const auto points = [&](std::size_t n)
        {
            std::vector<SurfacePoint> out(n);
            for (SurfacePoint &p : out)
            {
                p.x = take(), p.y = take(), p.z = take();
                p.value = static_cast<float>(take());
            }
            return out;
        };
        const std::size_t n_window = static_cast<std::size_t>(take()), n_reference = static_cast<std::size_t>(take());
        Eigen::Vector3d around, shift;
        for (int a = 0; a < 3; a++)
            around(a) = take();
        for (int a = 0; a < 3; a++)
            shift(a) = take();
        Eigen::Matrix3d information;
        for (int a = 0; a < 9; a++)
            information(a / 3, a % 3) = take();
        const std::vector<SurfacePoint> window = points(n_window), reference = points(n_reference);
        const SurfacePatternOptions options;
        const SurfacePatternMatch m = read_surface_pattern(search_surface_pattern(window, reference, around, options), options);
        CAPTURE(entry.path().filename().string());
        CHECK((m.shift - shift).norm() < 0.001);
        CHECK((m.information - information).norm() <= 0.01 * std::max(information.norm(), 1.0));
        farthest_m = std::max(farthest_m, (m.shift - shift).norm());
        most_share = std::max(most_share, (m.information - information).norm() / std::max(information.norm(), 1.0));
        scans++;
    }
    MESSAGE(scans << " scans, largest difference of the shift " << 1000.0 * farthest_m << " mm, of the information " << 100.0 * most_share << " %");
    CHECK(scans > 0);
}
