#include <doctest/doctest.h>

#include "holdout.h"
#include "map_points.h"
#include "memory_point_store.h"
#include "ndt_map.h"
#include "reference_map_step.h"
#include "window_loop.h"

#include <random>

// The points for a rebuild of the reference map, made again from the point store, against the way they were kept before:
// every placed point in one list, its newer half thinned by decimate().

namespace
{
    constexpr double cell_m = 0.1;

    std::vector<Point3Di> window_points(std::mt19937 &random, std::size_t n, std::size_t nodes, double t0)
    {
        std::uniform_real_distribution<double> along(-1.0, 1.0);
        std::vector<Point3Di> points(n);
        for (std::size_t k = 0; k < n; k++)
        {
            points[k].point = {along(random), along(random), 0.2 * along(random)};
            points[k].timestamp = t0 + double(k) / double(n);
            points[k].intensity = float(k);
            points[k].index_pose = static_cast<int>(k * nodes / n);
            points[k].lidarid = 0;
            points[k].index_point = static_cast<int>(k);
        }
        return points;
    }

    std::vector<Eigen::Affine3d> window_poses(std::size_t window, std::size_t nodes)
    {
        std::vector<Eigen::Affine3d> poses;
        for (std::size_t k = 0; k < nodes; k++)
            poses.push_back(Eigen::Translation3d(0.3 * double(window) + 0.01 * double(k), 0.0, 0.0) *
                            Eigen::AngleAxisd(0.1 * double(window) + 0.02 * double(k), Eigen::Vector3d::UnitZ()));
        return poses;
    }

    bool same(const std::vector<Point3Di> &a, const std::vector<Point3Di> &b)
    {
        if (a.size() != b.size())
            return false;
        for (std::size_t k = 0; k < a.size(); k++)
            if (a[k].point != b[k].point || a[k].timestamp != b[k].timestamp || a[k].intensity != b[k].intensity ||
                a[k].index_pose != b[k].index_pose || a[k].index_point != b[k].index_point)
                return false;
        return true;
    }

    // windows in the store, the same in `map`, and every placed point in `all` (kept_first: points left by a rebuild)
    struct Walk
    {
        MemoryPointStore store;
        MapPoints map;
        std::vector<Point3Di> all;

        Walk(std::size_t kept_first, double holdout_block_s)
        {
            std::mt19937 random(7);
            map.holdout_block_s = holdout_block_s;
            map.kept = window_points(random, kept_first, 1, 0.0);
            all = map.kept;
            for (std::size_t w = 0; w < 6; w++)
            {
                std::vector<Point3Di> points = window_points(random, 400 + 50 * w, 5, double(w));
                store.save(PointSet::WindowIntermediate, w, points);
                remove_held_out(points, holdout_block_s);
                map.windows.push_back({w, points.size(), window_poses(w, 5)});
                const std::vector<Point3Di> placed = placed_points(points, map.windows.back().poses);
                all.insert(all.end(), placed.begin(), placed.end());
            }
        }

        std::vector<Point3Di> newer_half_as_before(double cell) const
        {
            const std::vector<Point3Di> newer(all.begin() + all.size() / 2, all.end());
            return cell > 0.0 ? decimate(newer, cell, cell, cell) : newer;
        }
    };
}

TEST_CASE("map points: the newer half made again from the point store is the one of the points kept in memory, bit for bit")
{
    for (const std::size_t kept : {std::size_t(0), std::size_t(700), std::size_t(9000)}) // 9000: the half begins inside them
        for (const double holdout : {0.0, 0.25})
            for (const double cell : {0.0, cell_m})
            {
                CAPTURE(kept);
                CAPTURE(holdout);
                CAPTURE(cell);
                Walk walk(kept, holdout);
                REQUIRE(walk.map.size() == walk.all.size());
                std::vector<Point3Di> made;
                std::string why;
                REQUIRE(newer_half_of_map_points(walk.map, walk.store, cell, made, why));
                CHECK(same(made, walk.newer_half_as_before(cell)));
                REQUIRE(all_map_points(walk.map, walk.store, made, why));
                CHECK(same(made, walk.all));
            }
}

TEST_CASE("map points: a window that cannot be read again, or not as it went into the map, is named")
{
    std::vector<Point3Di> made;
    std::string why;
    Walk missing(0, 0.0);
    missing.map.windows.back().window = 99;
    CHECK_FALSE(newer_half_of_map_points(missing.map, missing.store, cell_m, made, why));
    CHECK(why.find("window 100") != std::string::npos);

    Walk other(0, 0.0);
    std::mt19937 random(1);
    other.store.save(PointSet::WindowIntermediate, 5, window_points(random, 10, 5, 5.0));
    CHECK_FALSE(newer_half_of_map_points(other.map, other.store, cell_m, made, why));
    CHECK(why.find("window 6") != std::string::npos);
}

TEST_CASE("map points: between two rebuilds no point stays in memory, and a rebuild leaves its thinned half")
{
    Walk walk(0, 0.0);
    OdometryConfig params;
    params.decimation = cell_m;
    params.sliding_window_trajectory_length_threshold = 200.0;
    OdometryState state;
    WindowLoopCarry carry;
    const auto add = [&](std::size_t w)
    {
        Window window;
        window.poses = walk.map.windows[w].poses;
        std::vector<Point3Di> points;
        walk.store.load(PointSet::WindowIntermediate, w, points);
        return add_window_to_map(points, window, w, carry, state, params, walk.store);
    };
    for (std::size_t w = 0; w < 5; w++)
        CHECK_FALSE(add(w).rebuilt);
    CHECK(carry.map_points.kept.empty());

    carry.acc_distance = 201.0;
    const MapUpdate update = add(5);
    CHECK(update.error.empty());
    CHECK(update.rebuilt);
    CHECK(carry.map_rebuilds == 1);
    CHECK(carry.map_points.windows.empty());
    CHECK(same(carry.map_points.kept, walk.newer_half_as_before(cell_m)));

    NDTBucketMapType expected; // the map of those points alone
    std::vector<Point3Di> half = walk.newer_half_as_before(cell_m);
    update_rgd(params.in_out_params_indoor, expected, half, walk.map.windows[5].poses[0].translation(), params.use_exact_ndt_bucket_statistics);
    REQUIRE(state.buckets_indoor.size() == expected.size());
    for (const auto &[key, cell] : expected)
    {
        REQUIRE(state.buckets_indoor.count(key) == 1);
        CHECK(state.buckets_indoor.at(key).mean == cell.mean);
        CHECK(state.buckets_indoor.at(key).cov == cell.cov);
    }
}
