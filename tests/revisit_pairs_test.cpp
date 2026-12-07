#include <doctest/doctest.h>

#include "revisit_pairs.h"
#include "revisit_patches.h"

#include <cmath>
#include <random>
#include <thread>
#include <vector>

// The revisit fit's patches and pairs (change passage-fit-stage, task 5.1) on made-up surfaces. Each case names the
// case of tests/test_revisit_fit.py it carries over, or says that the Python has none for that rule. The scenes are
// drawn with this file's own random numbers, so the counts the Python asserts hold, not its exact values.

namespace
{
    // the Python tests' RULE: the made-up scenes are thinner than a recording, 0.2 m voxels
    RevisitRule test_rule()
    {
        RevisitRule r;
        r.voxel_m = 0.2;
        r.max_iterations = 3;
        return r;
    }

    struct Scene
    {
        std::vector<Eigen::Vector3d> X;
        std::vector<double> t;
        Eigen::Vector3d sensor{1.0, 0.5, 1.2};

        // n points on z ~ N(z, sd) over [x0, x1] x [y0, y1] at time `at`
        void plane(std::mt19937_64 &rng, std::size_t n, double x0, double x1, double y0, double y1, double z, double sd, double at)
        {
            std::uniform_real_distribution<double> ux(x0, x1), uy(y0, y1);
            std::normal_distribution<double> nz(z, sd);
            for (std::size_t i = 0; i < n; i++)
            {
                X.emplace_back(ux(rng), uy(rng), nz(rng));
                t.push_back(at);
            }
        }

        RevisitPlacedPoints placed() const
        {
            RevisitPlacedPoints p;
            p.X = X;
            p.node.assign(X.size(), 0);
            p.sensor = {sensor};
            p.t = &t;
            return p;
        }
    };

    std::size_t patches_of(const RevisitPatches &P)
    {
        std::size_t n = 0;
        for (const std::uint8_t ok : P.ok)
            n += ok;
        return n;
    }

    // a ParallelFor on threads: indices handed out from the end, so the order differs from the serial one
    RevisitParallelFor threads()
    {
        return [](std::size_t n, const std::function<void(std::size_t)> &body)
        {
            std::vector<std::thread> pool;
            const std::size_t T = 4;
            for (std::size_t k = 0; k < T; k++)
                pool.emplace_back([&, k]
                                  {
                                      for (std::size_t i = n; i-- > 0;)
                                          if (i % T == k)
                                              body(i);
                                  });
            for (std::thread &th : pool)
                th.join();
        };
    }
} // namespace

TEST_CASE("revisit patches: a plane gives one patch per voxel with its normal toward the sensor (Patches.test_a_plane_gives_one_patch_per_voxel_"
          "with_its_normal_toward_the_sensor)")
{
    std::mt19937_64 rng(1);
    Scene s;
    s.plane(rng, 20000, 0.0, 2.0, 0.0, 1.0, 0.07, 0.003, 0.05);
    const RevisitPatches P = revisit_form_patches(s.placed(), test_rule(), 0.2);
    CHECK(patches_of(P) == 50); // 10 x 5 voxels of 0.2 m, one block
    for (std::size_t g = 0; g < P.size(); g++)
        if (P.ok[g])
        {
            CHECK(P.n[g].z() > 0.99);
            CHECK(std::abs(P.c[g].z() - 0.07) < 0.003);
        }
}

TEST_CASE("revisit patches: a voxel with two surfaces gives no patch (Patches.test_a_voxel_with_two_surfaces_gives_no_patch)")
{
    std::mt19937_64 rng(2);
    Scene s;
    s.plane(rng, 10000, 0.0, 2.0, 0.0, 1.0, 0.03, 0.003, 0.05);
    s.plane(rng, 10000, 0.0, 2.0, 0.0, 1.0, 0.15, 0.003, 0.05);
    CHECK(patches_of(revisit_form_patches(s.placed(), test_rule(), 0.2)) == 0);
}

TEST_CASE("revisit pairs: a patch is never compared within the gap (Patches.test_a_patch_is_never_compared_within_the_gap, on the fit's raw pairs)")
{
    const RevisitRule rule = test_rule();
    for (const double later : {0.3, 1.3})
    {
        std::mt19937_64 rng(3);
        Scene s;
        s.plane(rng, 20000, 0.0, 2.0, 0.0, 1.0, 0.07, 0.003, 0.1);
        s.plane(rng, 20000, 0.0, 2.0, 0.0, 1.0, 0.07, 0.003, later);
        const RevisitPatches P = revisit_form_patches(s.placed(), rule, 0.2);
        const RevisitRawPairs pr = revisit_find_pairs(P, rule, 1.5, revisit_serial());
        if (later < 1.0)
            CHECK(pr.size() == 0); // two blocks 0.2 s apart
        else
        {
            CHECK(pr.size() == 50); // 1.2 s apart
            for (std::size_t i = 0; i < pr.size(); i++)
                CHECK(pr.dt[i] == doctest::Approx(1.2));
        }
    }
}

TEST_CASE("revisit pairs: a pair does not confirm its plane with its own time (PairSearch.test_a_pair_does_not_confirm_its_plane_with_its_own_time)")
{
    const RevisitRule rule = test_rule();
    const auto confirmed_first_last = [&](const std::vector<double> &times)
    {
        Scene s;
        s.sensor = Eigen::Vector3d(0.2, 0.1, 1.5);
        for (std::size_t i = 0; i < times.size(); i++)
        {
            std::mt19937_64 rng(i);
            s.plane(rng, 400, 0.02, 0.18, 0.02, 0.18, 0.07, 0.0005, times[i]);
        }
        const RevisitPatches P = revisit_form_patches(s.placed(), rule, 0.2);
        CHECK(patches_of(P) == times.size());
        const RevisitRawPairs pr = revisit_find_pairs(P, rule, 0.1, revisit_serial());
        std::size_t first = 0, last = 0;
        for (std::size_t g = 0; g < P.size(); g++)
        {
            first = P.tm[g] < P.tm[first] ? g : first;
            last = P.tm[g] > P.tm[last] ? g : last;
        }
        const RevisitNormals nm = revisit_jacobian_normals(P, pr, rule);
        int found = 0;
        bool confirmed = false;
        for (std::size_t i = 0; i < pr.size(); i++)
            if (pr.a[i] == static_cast<std::int64_t>(first) && pr.b[i] == static_cast<std::int64_t>(last))
            {
                found++;
                confirmed = nm.confirmed[i] != 0;
            }
        CHECK(found == 1);
        return confirmed;
    };
    // one voxel seen at 0.1 s (the pair's earlier patch), by two other blocks at 0.61 and 0.81 s, then at 20.1 s: the
    // other views span 0.2 s, less than the 2.5 knot steps that confirm a plane
    CHECK_FALSE(confirmed_first_last({0.1, 0.61, 0.81, 20.1}));
    // a fourth view at 1.21 s: the others span 0.6 s
    CHECK(confirmed_first_last({0.1, 0.61, 0.81, 20.1, 1.21}));
}

TEST_CASE("revisit pairs: the class comes from the normal given and the separation (the class_counts of Fit.test_a_pairs_class_is_taken_from_its_"
          "confirmed_normal)")
{
    const RevisitRule rule;
    const Eigen::Vector3d travel(1.0, 0.0, 0.0);
    CHECK(revisit_axis_of(Eigen::Vector3d(0.0, 0.0, 1.0), travel, rule) == 0);
    CHECK(revisit_axis_of(Eigen::Vector3d(-1.0, 0.0, 0.0), travel, rule) == 1);
    CHECK(revisit_axis_of(Eigen::Vector3d(0.0, 1.0, 0.0), travel, rule) == 2);
    // 45 degrees between two axes: within class_deg (35) of neither
    CHECK(revisit_axis_of(Eigen::Vector3d(0.0, std::sqrt(0.5), std::sqrt(0.5)), travel, rule) == -1);
    // the same normal is along for one travel and sideways for the other
    CHECK(revisit_axis_of(Eigen::Vector3d(1.0, 0.0, 0.0), Eigen::Vector3d(0.0, 1.0, 0.0), rule) == 2);
}

namespace
{
    // a floor seen six times 0.6 s apart: every view of a voxel pairs with every later one; the views that are not the
    // pair's confirm its plane
    Scene six_views(double later_lift = 0.0)
    {
        Scene s;
        s.sensor = Eigen::Vector3d(0.5, 0.3, 1.5);
        for (int v = 0; v < 6; v++)
        {
            std::mt19937_64 rng(10 + v);
            s.plane(rng, 4000, 0.0, 1.0, 0.0, 0.6, 0.07 + (v == 5 ? later_lift : 0.0), 0.002, 0.1 + 0.6 * v);
        }
        return s;
    }
} // namespace

TEST_CASE("revisit pairs: the weight caps a patch at one over its pairs and the kernel follows the gate (no Python case; the weights of fit())")
{
    const RevisitRule rule = test_rule();
    const Scene s = six_views(0.05);
    const RevisitPatches P = revisit_form_patches(s.placed(), rule, 0.2);
    REQUIRE(patches_of(P) == 6 * 15);
    std::vector<double> times;
    for (double t = 0.0; t < 4.0; t += 0.01)
        times.push_back(t);
    std::vector<Eigen::Vector3d> where(times.size(), s.sensor);
    for (std::size_t k = 0; k < times.size(); k++)
        where[k].x() += 0.5 * times[k];
    const RevisitTravel travel = revisit_travel(times, where);
    const double gate = 0.3;
    const RevisitPairs pr = revisit_level_pairs(P, travel, gate, rule, revisit_serial());
    CHECK(pr.size() == 15 * 15); // 15 voxels, 6 views: 15 pairs each
    CHECK(pr.regated == 0);
    std::vector<int> uses(P.size(), 0);
    for (std::size_t i = 0; i < pr.size(); i++)
    {
        uses[static_cast<std::size_t>(pr.a[i])]++;
        uses[static_cast<std::size_t>(pr.b[i])]++;
    }
    const double width = std::max(gate / 3.0, 3.0 * rule.pair_sigma_m);
    int lifted = 0;
    for (std::size_t i = 0; i < pr.size(); i++)
    {
        const std::size_t a = static_cast<std::size_t>(pr.a[i]), b = static_cast<std::size_t>(pr.b[i]);
        CHECK(uses[a] == 5);
        const double var = P.sn[a] * P.sn[a] / P.cnt[a] + P.sn[b] * P.sn[b] / P.cnt[b] + rule.pair_sigma_m * rule.pair_sigma_m;
        const double robust = 1.0 / std::pow(1.0 + std::pow(pr.d[i] / width, 2), 2);
        CHECK(pr.weight[i] == doctest::Approx(robust / (5.0 * var)).epsilon(1e-12));
        CHECK(pr.cls[i] == RevisitPairClass::within_pass); // 0.6 to 3 s apart
        CHECK(pr.axis[i] == 0);
        if (P.tm[b] > 3.0)
        {
            lifted++;
            CHECK(pr.d[i] == doctest::Approx(0.05).epsilon(0.05)); // the last view lies 5 cm higher
            CHECK(robust == doctest::Approx(1.0 / (1.25 * 1.25)).epsilon(0.05));
        }
    }
    CHECK(lifted == 5 * 15);
}

TEST_CASE("revisit pairs: a floor holds the height and the tilts, not the place along it or the heading (no Python case; held_directions)")
{
    const RevisitRule rule = test_rule();
    const Scene s = six_views();
    const RevisitPatches P = revisit_form_patches(s.placed(), rule, 0.2);
    std::vector<double> times{0.0, 4.0};
    const RevisitTravel travel = revisit_travel(times, {Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(2.0, 0.0, 0.0)});
    const RevisitPairs pr = revisit_level_pairs(P, travel, 0.3, rule, revisit_serial());
    const RevisitKnots knots = revisit_knots({{0.0, 3.6}}, rule.knot_s);
    const RevisitHeld held = revisit_held_directions(P, pr, knots, rule);
    int seen = 0;
    for (int q = 0; q < knots.K(); q++)
    {
        const Eigen::Matrix3d &T = held.translation[static_cast<std::size_t>(q)], &R = held.rotation[static_cast<std::size_t>(q)];
        if (T.isZero())
            continue; // no patch at this knot
        seen++;
        CHECK((T - Eigen::Vector3d::UnitZ() * Eigen::Vector3d::UnitZ().transpose()).norm() < 1e-2);
        CHECK((R - Eigen::Vector3d(1.0, 1.0, 0.0).asDiagonal().toDenseMatrix()).norm() < 1e-2);
    }
    CHECK(seen >= 6);
}

TEST_CASE("revisit pairs: of two surfaces about as near in one later block neither is taken (no Python case; find_pairs' clear_ratio)")
{
    const RevisitRule rule = test_rule();
    Scene s;
    std::mt19937_64 rng(5);
    // the earlier view at 0.19 m; the later block sees a surface at 0.09 m and one at 0.29 m, each in its own voxel
    s.plane(rng, 400, 0.02, 0.18, 0.02, 0.18, 0.19, 0.0005, 0.1);
    s.plane(rng, 400, 0.02, 0.18, 0.02, 0.18, 0.09, 0.0005, 1.3);
    s.plane(rng, 400, 0.02, 0.18, 0.02, 0.18, 0.29, 0.0005, 1.3);
    s.sensor = Eigen::Vector3d(0.1, 0.1, 1.5);
    const RevisitPatches P = revisit_form_patches(s.placed(), rule, 0.2);
    REQUIRE(patches_of(P) == 3);
    CHECK(revisit_find_pairs(P, rule, 0.3, revisit_serial()).size() == 0);
    // with the far one 0.25 m off instead of 0.10 the near one is clear
    Scene s2;
    std::mt19937_64 rng2(5);
    s2.sensor = s.sensor;
    s2.plane(rng2, 400, 0.02, 0.18, 0.02, 0.18, 0.19, 0.0005, 0.1);
    s2.plane(rng2, 400, 0.02, 0.18, 0.02, 0.18, 0.21, 0.0005, 1.3);
    s2.plane(rng2, 400, 0.02, 0.18, 0.02, 0.18, 0.46, 0.0005, 1.3);
    const RevisitRawPairs pr = revisit_find_pairs(revisit_form_patches(s2.placed(), rule, 0.2), rule, 0.3, revisit_serial());
    REQUIRE(pr.size() == 1);
    CHECK(pr.d[0] == doctest::Approx(0.02).epsilon(0.1));
}

TEST_CASE("revisit pairs: one thread and many give the same pairs bit for bit (design D4)")
{
    const RevisitRule rule = test_rule();
    const Scene s = six_views(0.03);
    const RevisitPatches P = revisit_form_patches(s.placed(), rule, 0.2);
    const RevisitRawPairs one = revisit_find_pairs(P, rule, 1.0, revisit_serial());
    const RevisitRawPairs many = revisit_find_pairs(P, rule, 1.0, threads());
    REQUIRE(one.size() == many.size());
    CHECK(one.size() > 0);
    for (std::size_t i = 0; i < one.size(); i++)
    {
        CHECK(one.a[i] == many.a[i]);
        CHECK(one.b[i] == many.b[i]);
        CHECK(one.d[i] == many.d[i]);
        CHECK(one.n[i] == many.n[i]);
    }
}
