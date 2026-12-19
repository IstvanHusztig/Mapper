// When a window's iterations have settled, and the table of every iteration (change window-stop-rule).

#include <doctest/doctest.h>

#include "settled_steps.h"

TEST_CASE("settled steps: two small steps in a row, each of move, turn and velocity holding the window")
{
    const double duration_s = 0.4;
    const NodeStep small{5e-6, 5e-7, 1e-5};
    const NodeStep moved{2e-5, 5e-7, 1e-5}, turned{5e-6, 2e-6, 1e-5}, sped_up{5e-6, 5e-7, 5e-5}, not_applied{};
    for (const NodeStep &large : {moved, turned, sped_up, not_applied})
    {
        SettledSteps s(1e-5, duration_s);
        s.add(small);
        CHECK_FALSE(s.settled());
        s.add(large); // starts the count again
        CHECK_FALSE(s.settled());
        s.add(small);
        CHECK_FALSE(s.settled());
        s.add(small);
        CHECK(s.settled());
        s.add(large);
        CHECK_FALSE(s.settled());
    }
    SettledSteps taken_back(1e-5, duration_s);
    taken_back.add(small);
    taken_back.start_again();
    taken_back.add(small);
    CHECK_FALSE(taken_back.settled());
}

TEST_CASE("settled steps: off at 0")
{
    for (SettledSteps s : {SettledSteps(), SettledSteps(0.0, 0.4)})
    {
        for (int k = 0; k < 3; k++)
            s.add(NodeStep{0.0, 0.0, 0.0});
        CHECK_FALSE(s.settled());
    }
}

TEST_CASE("settled steps: the largest move and turn of any node, down to a millionth of a degree")
{
    std::vector<Eigen::Affine3d> before(3, Eigen::Affine3d::Identity());
    before[1].rotate(Eigen::AngleAxisd(0.7, Eigen::Vector3d(1.0, 2.0, 3.0).normalized()));
    before[1].pretranslate(Eigen::Vector3d(100.0, -50.0, 3.0));
    std::vector<Eigen::Affine3d> after = before;
    after[1].rotate(Eigen::AngleAxisd(2e-8, Eigen::Vector3d::UnitY()));
    after[2].pretranslate(Eigen::Vector3d(0.0, 3e-6, 4e-6));
    const NodeStep step = largest_node_step(before, after);
    CHECK(step.m == doctest::Approx(5e-6));
    CHECK(step.rad == doctest::Approx(2e-8).epsilon(1e-3));
    CHECK(largest_node_step(before, before).m == 0.0);
}

TEST_CASE("settled steps: the iteration table holds each step and the way to go, with its sign along the travel")
{
    const auto at = [](double x, double v) {
        IterationState s;
        s.poses.assign(2, Eigen::Affine3d::Identity());
        s.poses[1].translation() = Eigen::Vector3d(x, 0.1, 0.0);
        s.velocity_end = Eigen::Vector3d(v, 0.0, 0.0);
        s.step = {0.01, 0.0, 0.2};
        s.lm_factor = 5.0;
        return s;
    };
    const std::vector<WindowIteration> rows = window_iterations(12, 0.4, {at(1.0, 0.5), at(1.3, 0.8), at(1.2, 0.7)}, Eigen::Vector3d::UnitX());
    REQUIRE(rows.size() == 3);
    CHECK(rows[0].window == 12);
    CHECK(rows[2].iteration == 3);
    CHECK(rows[0].step.mps == 0.2);
    CHECK(rows[0].to_go.m == doctest::Approx(0.2));
    CHECK(rows[0].to_go.mps == doctest::Approx(0.2));
    CHECK(rows[0].to_go_along_m == doctest::Approx(0.2));
    CHECK(rows[1].to_go_along_m == doctest::Approx(-0.1));
    CHECK(rows[2].to_go.m == 0.0);
    CHECK(rows[2].to_go.rad == 0.0);
    CHECK(rows[2].to_go.mps == 0.0);
    CHECK(window_iterations(1, 0.4, {}, Eigen::Vector3d::UnitX()).empty());
}
