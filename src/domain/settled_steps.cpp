#include "settled_steps.h"

#include <algorithm>
#include <cmath>

NodeStep largest_node_step(const std::vector<Eigen::Affine3d> &before, const std::vector<Eigen::Affine3d> &after)
{
    NodeStep step{0.0, 0.0, 0.0};
    for (std::size_t i = 0; i < before.size() && i < after.size(); i++)
    {
        step.m = std::max(step.m, (after[i].translation() - before[i].translation()).norm());
        // from the skew part: a small angle's cosine is 1 to the last digit
        const Eigen::Matrix3d turn = before[i].linear().transpose() * after[i].linear();
        const Eigen::Vector3d axis(turn(2, 1) - turn(1, 2), turn(0, 2) - turn(2, 0), turn(1, 0) - turn(0, 1));
        step.rad = std::max(step.rad, std::atan2(0.5 * axis.norm(), 0.5 * (turn.trace() - 1.0)));
    }
    return step;
}

double step_length_m(const NodeStep &step, double window_duration_s)
{
    constexpr double turn_arm_m = 10.0; // a scale to compare a turn with a move, not a claim about the surroundings
    if (!std::isfinite(step.m)) // not applied
        return step.m;
    return std::max({step.m, step.rad * turn_arm_m, step.mps * window_duration_s});
}

std::vector<WindowIteration> window_iterations(int window, double duration_s, const std::vector<IterationState> &after, const Eigen::Vector3d &along)
{
    std::vector<WindowIteration> rows;
    for (const IterationState &s : after)
    {
        const IterationState &last = after.back();
        WindowIteration row;
        row.window = window;
        row.iteration = static_cast<int>(rows.size()) + 1;
        row.duration_s = duration_s;
        row.step = s.step;
        row.to_go = largest_node_step(s.poses, last.poses);
        row.to_go.mps = (last.velocity_end - s.velocity_end).norm();
        if (!s.poses.empty())
            row.to_go_along_m = (last.poses.back().translation() - s.poses.back().translation()).dot(along);
        row.lm_factor = s.lm_factor;
        row.delta = s.delta;
        rows.push_back(row);
    }
    return rows;
}
