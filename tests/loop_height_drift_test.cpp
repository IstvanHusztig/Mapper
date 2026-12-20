// Revisits the walk's drift lifted apart (src/application/loop_height_drift.h, change loop-height-drift)

#include <doctest/doctest.h>

#include "loop_height_drift.h"

#include <deque>

namespace
{
    LoopClosureTry refused(int i, int j, Eigen::Vector3d move, double before = 0.14, double after = 0.6)
    {
        LoopClosureTry t;
        t.i = i;
        t.j = j;
        t.cross_floor = t.registered = true;
        t.overlap_before = before;
        t.overlap_after = after;
        t.correction = Eigen::Translation3d(move) * Eigen::Affine3d::Identity();
        t.centre = Eigen::Vector3d(-20.0, -127.0, 9.6);
        t.shift_m = move.norm();
        t.angle_deg = 1.0;
        t.information = Eigen::Matrix<double, 6, 6>::Identity() * 1e6;
        return t;
    }

    OdometryConfig on()
    {
        OdometryConfig c;
        c.loop_closure_height_drift_max_m = 3.0;
        return c;
    }

    std::vector<LoopHeightDriftCandidate> candidates_of(const std::deque<LoopClosureTry> &tries)
    {
        std::vector<LoopHeightDriftCandidate> out;
        for (const LoopClosureTry &t : tries)
            out.push_back(make_loop_height_drift_candidate(t));
        return out;
    }

    const Eigen::Vector3d drift(0.77, -0.05, -1.90); // the forest's, 2026-12-20
}

TEST_CASE("loop height drift: which refused registrations are candidates")
{
    const OdometryConfig c = on();
    const LoopHeightDriftRule rule = loop_height_drift_rule(c);
    const LoopClosureTry good = refused(86, 269, drift);
    CHECK_FALSE(loop_try_accepted(good, c)); // the acceptance rule refuses it: above 1 m
    CHECK(loop_height_drift_candidate(good, 387.0, c, rule));
    CHECK_FALSE(loop_height_drift_candidate(good, 387.0, c, loop_height_drift_rule(OdometryConfig{}))); // off by default
    CHECK_FALSE(loop_height_drift_candidate(good, 50.0, c, rule));                                      // more than 1 % of the path
    CHECK_FALSE(loop_height_drift_candidate(refused(1, 9, Eigen::Vector3d(0, 0, 3.2)), 900.0, c, rule)); // above the setting
    CHECK_FALSE(loop_height_drift_candidate(refused(1, 9, Eigen::Vector3d(0, 0, 0.9)), 900.0, c, rule)); // the acceptance rule's
    CHECK_FALSE(loop_height_drift_candidate(refused(1, 9, drift, 0.45, 0.6), 900.0, c, rule));           // nothing gained
    CHECK_FALSE(loop_height_drift_candidate(refused(1, 9, drift, 0.0, 0.25), 900.0, c, rule));           // too little overlap
    LoopClosureTry same_floor = good;
    same_floor.cross_floor = false;
    CHECK_FALSE(loop_height_drift_candidate(same_floor, 387.0, c, rule));
}

TEST_CASE("loop height drift: only moves many later segments agree on are used, one registration per segment")
{
    const LoopHeightDriftRule rule = loop_height_drift_rule(on());
    std::deque<LoopClosureTry> tries;
    for (int k = 0; k < 4; k++)
        tries.push_back(refused(86, 266 + k, drift + Eigen::Vector3d(0.02 * k, 0.0, -0.02 * k)));
    tries.push_back(refused(87, 269, drift, 0.1, 0.7));                     // segment 269 again, a better overlap
    tries.push_back(refused(40, 150, Eigen::Vector3d(-2.0, 1.0, 1.0)));     // agrees with none
    CHECK(agreeing_height_drifts(candidates_of(tries), rule).empty());      // four later segments are too few
    tries.push_back(refused(86, 270, drift + Eigen::Vector3d(0, 0.1, 0)));
    const std::vector<LoopHeightDriftCandidate> a = agreeing_height_drifts(candidates_of(tries), rule);
    REQUIRE(a.size() == 5);
    for (std::size_t k = 0; k < a.size(); k++)
        CHECK(a[k].registration->j == 266 + static_cast<int>(k));
    CHECK(a[3].registration->i == 87);
}

TEST_CASE("loop height drift: a segment in two groups follows the larger one, whatever the overlaps")
{
    const LoopHeightDriftRule rule = loop_height_drift_rule(on());
    const Eigen::Vector3d other(0.0, 0.0, 2.0);
    std::deque<LoopClosureTry> tries;
    for (int k = 0; k < 5; k++)
        tries.push_back(refused(20, 104 + k, other, 0.1, 0.9)); // five segments, 104 to 108
    for (int k = 0; k < 7; k++)
        tries.push_back(refused(10, 100 + k, drift)); // seven, 100 to 106
    const std::vector<LoopHeightDriftCandidate> a = agreeing_height_drifts(candidates_of(tries), rule);
    REQUIRE(a.size() == 9);
    for (std::size_t k = 0; k < a.size(); k++)
        CHECK(a[k].registration->i == (k < 7 ? 10 : 20));
}

TEST_CASE("loop height drift: the edge holds the height, which a cross-floor edge leaves free")
{
    std::vector<LoopClosureSegment> segments(2);
    segments[1].pose.translation() = Eigen::Vector3d(1.0, 0.5, 2.0);
    const LoopClosureTry t = refused(0, 1, drift);
    const std::optional<LoopClosureEdge> e = loop_height_drift_edge(make_loop_height_drift_candidate(t), segments, on());
    REQUIRE(e);
    CHECK(e->omega(2, 2) > 0.5 * e->omega(0, 0));
    bool ok = false;
    const auto free_height = loop_edge_information(segments[0].pose, segments[1].pose, t.correction, t.information, true, 0.05, ok);
    REQUIRE(ok);
    CHECK(free_height(2, 2) < 1e-6 * free_height(0, 0));
    LoopClosureTry unusable = t;
    unusable.information.setZero();
    CHECK_FALSE(loop_height_drift_edge(make_loop_height_drift_candidate(unusable), segments, on()));
}
