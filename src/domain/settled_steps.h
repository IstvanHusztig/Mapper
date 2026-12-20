#pragma once

// When a window's iterations have settled (change window-stop-rule): two applied steps in a row were small. Once is not
// enough: a step can be small by chance while the points still change their cells. And the record of every iteration the
// limit is chosen from (log_iteration_convergence).

#include <Eigen/Geometry>

#include <limits>
#include <vector>

// what one solver step changed: the largest move and turn of a node, and the window's end velocity; infinite when the
// step was not applied
struct NodeStep
{
    double m = std::numeric_limits<double>::infinity();
    double rad = std::numeric_limits<double>::infinity();
    double mps = std::numeric_limits<double>::infinity();
};

// the largest move and turn between the nodes' poses before and after a step (as many of each); mps 0
NodeStep largest_node_step(const std::vector<Eigen::Affine3d> &before, const std::vector<Eigen::Affine3d> &after);

// a step as one length: the largest of the move, the turn's arc at 10 m and the velocity's change over the window's duration
double step_length_m(const NodeStep &step, double window_duration_s);

class SettledSteps
{
public:
    SettledSteps() = default; // off: never settled
    // limit_m: for step_length_m; 0: off
    SettledSteps(double limit_m, double window_duration_s) : limit_m_(limit_m), duration_s_(window_duration_s) {}
    void add(const NodeStep &step) { small_ = step_length_m(step, duration_s_) < limit_m_ ? small_ + 1 : 0; }
    void start_again() { small_ = 0; }
    bool settled() const { return small_ >= 2; }

private:
    double limit_m_ = 0.0, duration_s_ = 0.0;
    int small_ = 0;
};

// a window after one iteration
struct IterationState
{
    std::vector<Eigen::Affine3d> poses;
    Eigen::Vector3d velocity_end = Eigen::Vector3d::Zero(); // [m/s]
    NodeStep step;                                          // that led there
    double lm_factor = 0.0;                                 // its damping
    double delta = 0.0;                                     // its update as lm_solve sums it
};

// one row of the iteration table: the step, and how far the window still is from its final result
struct WindowIteration
{
    int window = 0, iteration = 0; // both from 1
    double duration_s = 0.0;       // the window's
    NodeStep step, to_go;
    double to_go_along_m = 0.0; // the last node's way still to go along the travel direction, with its sign
    double lm_factor = 0.0, delta = 0.0;
};

// the rows of a window from its states after each iteration, the last being its result; along: its travel direction
std::vector<WindowIteration> window_iterations(int window, double duration_s, const std::vector<IterationState> &after, const Eigen::Vector3d &along);
