// Placing one cloud in another's map from two pairs of marked spots (cloud_merge.h) against a known move.

#include <doctest/doctest.h>

#include "cloud_merge.h"

#include <cmath>
#include <random>
#include <utility>
#include <vector>

using namespace cloud_merge;

namespace
{
    constexpr double DEG = 3.14159265358979323846 / 180.0;

    struct Random
    {
        std::mt19937 engine;
        double uniform(double from, double to) { return from + (to - from) * (engine() / 4294967296.0); }
        double noise() { return 0.01 * (uniform(-1, 1) + uniform(-1, 1) + uniform(-1, 1)); } // sigma 1 cm
        Eigen::Vector3d within(double r)
        {
            for (;;)
                if (const Eigen::Vector3d v(uniform(-r, r), uniform(-r, r), uniform(-r, r)); v.norm() <= r)
                    return v;
        }
    };

    const Eigen::Vector3d rock_a(-6.0, 0.9, -1.2), rock_b(6.0, -0.8, -1.2);

    enum class Shape
    {
        Rectangular,
        Round // about its axis nothing holds it either
    };

    // a passage along x, 2 * half_m long, 3 m wide, 2.4 m high (round: 3 m), with a round and a box-shaped rock 12 m apart
    std::vector<Eigen::Vector3d> passage(const Eigen::Vector3d &centre, bool rocks, unsigned seed, double half_m, Shape shape)
    {
        Random random{std::mt19937(seed)};
        std::vector<Eigen::Vector3d> out;
        const auto add = [&](const Eigen::Vector3d &p) { out.push_back(centre + p); };
        for (int k = 0; k < 40000 * half_m / 15; k++)
        {
            if (shape == Shape::Round)
            {
                for (int twice = 0; twice < 2; twice++)
                {
                    const double turn = random.uniform(0, 360 * DEG), r = 1.5 + random.noise();
                    add({random.uniform(-half_m, half_m), r * std::cos(turn), 0.3 + r * std::sin(turn)});
                }
                continue;
            }
            add({random.uniform(-half_m, half_m), random.uniform(-1.5, 1.5), (k % 2 ? 1.2 : -1.2) + random.noise()});
            add({random.uniform(-half_m, half_m), (k % 2 ? 1.5 : -1.5) + random.noise(), random.uniform(-1.2, 1.2)});
        }
        for (int k = 0; rocks && k < 3000; k++)
        {
            const double turn = random.uniform(0, 360 * DEG), up = random.uniform(0, 1), r = 0.5 + random.noise(), flat = std::sqrt(1 - up * up);
            add(rock_a + r * Eigen::Vector3d(flat * std::cos(turn), flat * std::sin(turn), up));
            const double side = random.uniform(-0.5, 0.5), face = (k % 2 ? 0.5 : -0.5) + random.noise(), high = random.uniform(0, 0.7);
            add(rock_b + (k % 4 < 2 ? Eigen::Vector3d(side, face * 0.6, high) : Eigen::Vector3d(face, side * 0.6, high)));
        }
        return out;
    }

    struct Scene
    {
        Pieces pieces;
        SpotPairs pairs;
        Eigen::Affine3d truth;
    };

    void take_balls(const std::vector<Eigen::Vector3d> &cloud, const Eigen::Affine3d &to_map, const Eigen::Vector3d &a, const Eigen::Vector3d &b, double radius,
                    std::vector<Eigen::Vector3d> &out)
    {
        for (const Eigen::Vector3d &p : cloud)
            if (const Eigen::Vector3d q = to_map * p; (q - a).norm() < radius || (q - b).norm() < radius)
                out.push_back(q);
    }

    // both clouds sampled apart; the second one's map turned by 140 deg and shifted, each click up to 0.3 m off. Two scans
    // do not end at the same place: a passage no longer than the surroundings compared would hold the fit by its ends.
    Scene scene_at(const Eigen::Vector3d &centre, bool rocks, unsigned seed, double half_m = 15.0, Shape shape = Shape::Rectangular)
    {
        Random random{std::mt19937(seed + 100)};
        Scene s;
        s.truth = Eigen::Translation3d(centre) * Eigen::AngleAxisd(140 * DEG, Eigen::Vector3d::UnitZ()) * Eigen::Translation3d(-31.0, 12.0, 4.0);
        const Eigen::Affine3d to_second = s.truth.inverse();
        s.pairs[0] = {centre + rock_a + random.within(0.3), to_second * (centre + rock_a) + random.within(0.3)};
        s.pairs[1] = {centre + rock_b + random.within(0.3), to_second * (centre + rock_b) + random.within(0.3)};
        const std::vector<Eigen::Vector3d> first = passage(centre, rocks, seed, half_m, shape), second = passage(centre, rocks, seed + 50, half_m, shape);
        take_balls(first, Eigen::Affine3d::Identity(), s.pairs[0].first, s.pairs[1].first, spot_radius_m + click_error_m, s.pieces.spots_first);
        take_balls(second, to_second, s.pairs[0].second, s.pairs[1].second, spot_radius_m, s.pieces.spots_second);
        take_balls(first, Eigen::Affine3d::Identity(), s.pairs[0].first, s.pairs[1].first, shared_radius_m, s.pieces.shared_first);
        take_balls(second, to_second, s.pairs[0].second, s.pairs[1].second, shared_radius_m, s.pieces.shared_second);
        return s;
    }

    // what is left between the fit and the truth, at the middle of the spots
    struct Left
    {
        double along_m, across_m, turn_deg;
    };
    Left left_of(const Scene &s, const Eigen::Affine3d &T)
    {
        const Eigen::Vector3d middle = 0.5 * (s.pairs[0].second + s.pairs[1].second), d = T * middle - s.truth * middle;
        return {std::abs(d.x()), std::hypot(d.y(), d.z()), Eigen::AngleAxisd(T.rotation() * s.truth.rotation().transpose()).angle() / DEG};
    }
}

TEST_CASE("cloud merge: two rocks marked up to 0.3 m off place the second cloud on the first, near and far from the origin")
{
    for (const Eigen::Vector3d &centre : {Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(300, -200, 40)})
        for (unsigned seed = 1; seed <= 20; seed++)
        {
            CAPTURE(centre.x());
            CAPTURE(seed);
            const Scene s = scene_at(centre, true, seed);
            const MergeFit fit = fit_clouds(s.pieces, s.pairs);
            const Left start = left_of(s, start_of(s.pairs)), left = left_of(s, fit.second_in_first);
            MESSAGE("start ", start.along_m, " ", start.across_m, " m ", start.turn_deg, " deg; left ", left.along_m, " ", left.across_m, " m ", left.turn_deg,
                    " deg; share ", fit.share_at_start, " -> ", fit.share, ", median ", fit.median_distance_m, " m, fixed to ", fit.held_to_m, " m");
            CHECK(left.along_m < 0.02);
            CHECK(left.across_m < 0.02);
            CHECK(left.turn_deg < 0.2);
            CHECK(fit.share > fit.share_at_start);
            CHECK(state_of(fit) == FitState::Good);
        }
}

TEST_CASE("cloud merge: spots marked in the opposite order in the second cloud are paired the right way round")
{
    for (unsigned seed = 1; seed <= 5; seed++)
        for (const Shape shape : {Shape::Rectangular, Shape::Round})
        {
            CAPTURE(seed);
            Scene s = scene_at(Eigen::Vector3d(50, 20, 0), true, seed, 20.0, shape);
            const PairedFit right = fit_either_way(s.pieces, s.pairs);
            CHECK(right.pairing == Pairing::AsMarked);
            std::swap(s.pairs[0].second, s.pairs[1].second);
            const PairedFit turned = fit_either_way(s.pieces, s.pairs);
            CHECK(turned.pairing == Pairing::Swapped);
            CHECK(turned.pairs[0].second == right.pairs[0].second);
            CHECK(turned.fit.second_in_first.isApprox(right.fit.second_in_first));
        }
}

TEST_CASE("cloud merge: with nothing at the spots to tell them apart the pairs stay as marked, and it is said")
{
    for (unsigned seed = 1; seed <= 3; seed++)
    {
        CAPTURE(seed);
        const Scene s = scene_at(Eigen::Vector3d(50, 20, 0), false, seed, 20.0);
        const PairedFit found = fit_either_way(s.pieces, s.pairs);
        CHECK(found.pairing == Pairing::Unclear);
        CHECK(found.pairs[0].second == s.pairs[0].second);
    }
}

TEST_CASE("cloud merge: the pairs are swapped only for a fit that lies on the first cloud and clearly better at the spots")
{
    MergeFit good, wrong; // wrong: no common surface
    good.share = 0.8;
    good.median_distance_m = 0.01;
    good.share_at_spots = wrong.share_at_spots = 0.2;
    CHECK(pairing_of(wrong, good) == Pairing::Unclear); // two different things marked: not turned round on the walls alone
    good.share_at_spots = 0.5;
    CHECK(pairing_of(wrong, good) == Pairing::Swapped);
    CHECK(pairing_of(good, wrong) == Pairing::AsMarked);
    wrong.share_at_spots = 0.9;
    CHECK(pairing_of(good, wrong) != Pairing::Swapped);
}

TEST_CASE("cloud merge: spots marked in the wrong order give a poor share")
{
    Scene s = scene_at(Eigen::Vector3d(0, 0, 0), true, 1);
    const double right = fit_clouds(s.pieces, s.pairs).share;
    std::swap(s.pairs[0].second, s.pairs[1].second);
    REQUIRE(check_pairs(s.pairs).usable()); // the distances cannot tell
    const double wrong = fit_clouds(s.pieces, s.pairs).share;
    MESSAGE("share: right ", right, ", in the wrong order ", wrong);
    CHECK(right > 0.8);
    CHECK(wrong < 0.75);
}

TEST_CASE("cloud merge: a smooth passage is reported as not held along, whatever the scan's noise looks like")
{
    for (unsigned seed = 1; seed <= 20; seed++) // with rocks the same limit says Good for every seed (above)
    {
        CAPTURE(seed);
        const Scene smooth = scene_at(Eigen::Vector3d(50, 20, 0), false, seed, 20.0);
        const MergeFit fit = fit_clouds(smooth.pieces, smooth.pairs);
        CAPTURE(fit.held_to_m);
        CHECK(std::abs(fit.weakest_direction.x()) > 0.99);
        CHECK(state_of(fit) == FitState::NotHeld);
        CHECK(left_of(smooth, fit.second_in_first).across_m < 0.02);
    }
    for (unsigned seed = 1; seed <= 10; seed++)
    {
        CAPTURE(seed);
        const Scene tube = scene_at(Eigen::Vector3d(50, 20, 0), false, seed, 20.0, Shape::Round);
        CHECK(state_of(fit_clouds(tube.pieces, tube.pairs)) == FitState::NotHeld);
    }
}

TEST_CASE("cloud merge: clouds of two places are said not to lie on each other")
{
    Scene s = scene_at(Eigen::Vector3d(0, 0, 0), true, 1);
    Random random{std::mt19937(9)};
    for (std::vector<Eigen::Vector3d> *cloud : {&s.pieces.spots_second, &s.pieces.shared_second}) // no surface at all
        for (Eigen::Vector3d &p : *cloud)
            p += random.within(1.0);
    CHECK(state_of(fit_clouds(s.pieces, s.pairs)) == FitState::Wrong);
    CHECK(state_of(MergeFit{}) == FitState::Wrong);
}

TEST_CASE("cloud merge: the first cloud's balls are larger by the click's error; the surroundings reach 10 m, thinned")
{
    SpotPairs pairs;
    pairs[0] = {{0, 0, 0}, {100, 0, 0}};
    pairs[1] = {{30, 0, 0}, {130, 0, 0}};
    std::vector<Eigen::Vector3d> line; // from the first spot upwards, every 10 cm, each point twice
    for (int k = 0; k < 150; k++)
        line.insert(line.end(), 2, Eigen::Vector3d(0, 0, 0.1 * k + 0.05));
    Pieces pieces;
    add_points(pieces, line, pairs, Cloud::First);
    CHECK(pieces.spots_first.size() == 2 * 23);
    CHECK(pieces.shared_first.size() == 100);
    CHECK(pieces.spots_second.empty());
    for (Eigen::Vector3d &p : line)
        p.x() += 130; // the second pair's, in the other map
    add_points(pieces, line, pairs, Cloud::Second);
    CHECK(pieces.spots_second.size() == 2 * 15);
    CHECK(pieces.shared_second.size() == 100);
}

TEST_CASE("cloud merge: pairs that cannot be the same things are named")
{
    SpotPairs pairs;
    pairs[0] = {{0, 0, 0}, {5, 5, 0}};
    pairs[1] = {{12, 0, 0}, {5, 17.6, 0}};
    CHECK(check_pairs(pairs).state == PairsState::Good);
    CHECK(check_pairs(pairs).usable());
    CHECK(check_pairs(pairs).second_m == doctest::Approx(12.6));
    pairs[1].second.y() = 18.5;
    CHECK(check_pairs(pairs).state == PairsState::NotTheSame);
    CHECK_FALSE(check_pairs(pairs).usable());
    pairs[1] = {{3, 0, 0}, {5, 8, 0}};
    CHECK(check_pairs(pairs).state == PairsState::Close);
    CHECK(check_pairs(pairs).usable());
    pairs[1] = {{0.5, 0, 8}, {5, 5.5, 8}}; // one above the other in a shaft
    CHECK(check_pairs(pairs).state == PairsState::TooClose);
    CHECK_FALSE(check_pairs(pairs).usable());
}
