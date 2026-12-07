#include <doctest/doctest.h>

#include "passage_faces.h"
#include "passage_stations.h"
#include "truth_statistics.h"

#include <cmath>
#include <vector>

// The faces across a blind stretch (passage_faces.h, task 4.1 of passage-fit-stage), on the made-up points of the Python
// cases in tests/test_passage_stations.py (class Faces; each case names its Python test), and numpy's arithmetic as the
// port uses it. The Python draws its points with numpy's generator; these draw the same shapes with the tests' own
// platform-stable generator, so the points differ and the expectations are the Python's.

namespace
{
    const Eigen::Vector3d D(1.0, 0.0, 0.0);

    double uniform(truth_stats::Rng &rng, double lo, double hi)
    {
        return lo + (hi - lo) * rng.uniform();
    }

    // the side walls and floor of a passage along x, seen from the origin (Faces.tube)
    std::vector<Eigen::Vector3d> tube(truth_stats::Rng &rng, int n = 6000, double half_w = 0.5, double length = 30.0)
    {
        std::vector<Eigen::Vector3d> out;
        for (int i = 0; i < n; i++)
        {
            const double x = uniform(rng, 0.3, length);
            const double y = rng.uniform() < 0.5 ? -half_w : half_w;
            const double z = uniform(rng, -1.2, 1.1);
            out.emplace_back(x, y, z);
        }
        return out;
    }

    // a wall across x at `at`, `n` points, the given scatter along x
    std::vector<Eigen::Vector3d> wall(truth_stats::Rng &rng, int n, double at, double scatter)
    {
        std::vector<Eigen::Vector3d> out;
        for (int i = 0; i < n; i++)
        {
            const double x = at + scatter * rng.normal();
            out.emplace_back(x, uniform(rng, -0.5, 0.5), uniform(rng, -1.2, 1.1));
        }
        return out;
    }
} // namespace

TEST_CASE("passage faces: an end wall far away is one far face (test_an_end_wall_far_away)")
{
    truth_stats::Rng rng(1);
    std::vector<Eigen::Vector3d> x = tube(rng, 6000, 0.5, 24.0);
    const std::vector<Eigen::Vector3d> w = wall(rng, 60, 25.0, 0.01);
    x.insert(x.end(), w.begin(), w.end());
    const std::vector<SliceFace> f = passage_far_faces(x, D, PassageRule{});
    REQUIRE(f.size() == 1);
    CHECK(std::abs(f[0].d - 25.0) <= 0.05);
}

TEST_CASE("passage faces: side walls cut at a range limit are not a face (test_side_walls_cut_at_a_range_limit_are_not_a_face)")
{
    truth_stats::Rng rng(2);
    std::vector<Eigen::Vector3d> x;
    for (const Eigen::Vector3d &p : tube(rng, 20000, 0.5, 60.0))
        if (passage_np::norm3(p) <= 40.0)
            x.push_back(p);
    CHECK(passage_far_faces(x, D, PassageRule{}).empty());
}

TEST_CASE("passage faces: a wall close by is found by its normal (test_a_wall_close_by_is_found_by_its_normal)")
{
    truth_stats::Rng rng(3);
    const std::vector<Eigen::Vector3d> w = wall(rng, 4000, 2.5, 0.003);
    const std::vector<Eigen::Vector3d> side = tube(rng, 4000, 0.5, 2.5);
    std::vector<Eigen::Vector3d> x = side;
    x.insert(x.end(), w.begin(), w.end());
    const std::vector<SliceFace> f = passage_near_faces(x, D, PassageRule{});
    REQUIRE(f.size() == 1);
    CHECK(std::abs(f[0].d - 2.5) <= 0.05);
    CHECK(passage_near_faces(side, D, PassageRule{}).empty());
}

TEST_CASE("passage faces: the rays that cross the middle and end off to the side are seen through "
          "(test_rays_that_cross_the_middle_and_end_off_to_the_side_are_seen_through)")
{
    // a face 4 m ahead in a 2 m wide passage; 40 rays end 12 m away and 1.5 m to the side, crossing the face's plane 0.5 m
    // from the middle; 21 rays end at the face
    truth_stats::Rng rng(3);
    std::vector<Eigen::Vector3d> at_face, x;
    for (int i = 0; i < 21; i++)
        at_face.emplace_back(4.0, uniform(rng, -0.3, 0.3), uniform(rng, -0.3, 0.3));
    x = at_face;
    for (int i = 0; i < 40; i++)
        x.emplace_back(12.0, 1.5, uniform(rng, -0.3, 0.3));
    const PassageSection section{2.0, 2.6};
    const MiddleStats m = passage_middle_stats(x, D, 1.0, 4.0, at_face, &section, PassageRule{});
    CHECK(m.stop == 21);
    CHECK(m.beyond == 40);
    CHECK(passage_seen_through(m, PassageRule{}));
}

TEST_CASE("passage faces: numpy's arithmetic as the port uses it")
{
    // np.percentile (linear): [1, 2, 3, 4] at 90 -> 3.7, at 10 -> 1.3; the median of an even count is the middle pair's mean
    CHECK(passage_np::percentile({4.0, 1.0, 3.0, 2.0}, 90) == doctest::Approx(3.7).epsilon(1e-15));
    CHECK(passage_np::percentile({4.0, 1.0, 3.0, 2.0}, 10) == doctest::Approx(1.3).epsilon(1e-15));
    CHECK(passage_np::median({3.0, 1.0, 2.0, 10.0}) == 2.5);
    // Python's round(x, 2): 2.675 is 2.67499999... in binary, so 2.67; 0.125 is a tie, kept even
    CHECK(passage_np::round2(2.675) == 2.67);
    CHECK(passage_np::round2(0.125) == 0.12);
    CHECK(passage_np::round2(-1.006) == -1.01);
    // np.arange(0, 1, 0.1): ceil(1 / 0.1) values, start + i (start + step - start)
    const std::vector<double> g = passage_np::arange(0.0, 1.0, 0.1);
    CHECK(g.size() == 10);
    CHECK(g[3] == 0.0 + 3 * ((0.0 + 0.1) - 0.0));
    // np.interp: at a knot its value, beyond the ends left and right
    const std::vector<double> xp{0.0, 1.0, 3.0}, fp{0.0, 10.0, 30.0};
    CHECK(passage_np::interp(1.0, xp, fp) == 10.0);
    CHECK(passage_np::interp(2.0, xp, fp) == 20.0);
    CHECK(passage_np::interp(-1.0, xp, fp, 7.0, 9.0) == 7.0);
    CHECK(passage_np::interp(4.0, xp, fp, 7.0, 9.0) == 9.0);
    // np.sum's pairwise order over 9 values differs from a running sum only in rounding; on integers they agree
    const std::vector<double> nine{1, 2, 3, 4, 5, 6, 7, 8, 9};
    CHECK(passage_np::sum(nine) == 45.0);
}

TEST_CASE("passage faces: the local planes of a wall face the axis and those of the floor do not")
{
    // a wall across x and a floor: with the axis along x only the wall's points are patches
    std::vector<Eigen::Vector3d> x;
    for (int i = 0; i < 40; i++)
        for (int j = 0; j < 40; j++)
        {
            x.emplace_back(3.0, -1.0 + 0.05 * i, -1.0 + 0.05 * j);
            x.emplace_back(1.0 + 0.05 * i, -1.0 + 0.05 * j, -1.3);
        }
    const std::vector<std::size_t> idx = plane_patches(x, D, 0.05);
    REQUIRE(!idx.empty());
    for (const std::size_t i : idx)
        CHECK(x[i].x() == 3.0);
}
