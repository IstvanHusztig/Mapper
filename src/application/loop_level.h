#pragma once

// The walk's level in the loop closure (loop_closure_hold_level, change loop-closure-level). The odometry matches every
// window to its own map, so a small tilt of one window is handed on to the next and the whole frame slowly leans: on a long
// walk by degrees, and the heights are then wrong by metres, although every pass agrees with the others (they lean
// together). The accelerometer knows the vertical. Per segment it gives "up", the mean specific force over 15 s less the
// walk's own change of velocity, and the pose graph keeps the ups of all segments along one common direction; after the
// solve the whole walk is turned about its start so that this direction is the vertical.

#include "window.h"
#include <structures.h>

#include <Eigen/Dense>
#include <Eigen/Sparse>

#include <optional>
#include <vector>

// where a segment begins: its first node's time and pose
struct LoopLevelNode
{
    double t = 0.0;
    Eigen::Affine3d pose = Eigen::Affine3d::Identity();
};

struct LoopLevel
{
    std::vector<std::optional<Eigen::Vector3d>> up; // per segment, in the axes of its first node; none where it can't be read
    double sigma_rad = 0.0;                         // how far a segment's up may lie from the common direction
    double up_z = 1.0;                              // the world's z of up: 1, or -1 where its z axis points down (fusionConventionNed)
    bool readable() const;                          // at least one segment has an up
};

// up (a unit vector in the odometry's world frame) at the given times. None where the windows have no accelerometer samples
// (one per node) or the walk is too short around that time. Across a gap in the walk (windows dropped for too few points)
// nothing is known of the force and the speed, so an up is read from the samples on its own side only.
std::vector<std::optional<Eigen::Vector3d>> walk_up(const std::vector<Window> &windows, const std::vector<double> &times);

// the level of a walk with these segments
LoopLevel walk_level(const std::vector<Window> &windows, const std::vector<LoopLevelNode> &segments, double sigma_deg);

// The level's share of the pose graph's cost: the squared distances, in sigmas, of the segments' ups from their mean (which
// is the best common direction for these poses)
double level_cost(const LoopLevel &level, const std::vector<TaitBryanPose> &poses);

// The level terms' equations at these poses. The common direction is two more unknowns, in the columns from 6 * poses.size() on.
constexpr int LEVEL_UNKNOWNS = 2;
void add_level_terms(const LoopLevel &level, const std::vector<TaitBryanPose> &poses, std::vector<Eigen::Triplet<double>> &A, Eigen::VectorXd &b);

// All poses turned about the first one's position so that the common direction is the vertical, by the smallest turn (the
// heading stays). Returns its angle [deg].
double turn_upright(const LoopLevel &level, std::vector<Eigen::Affine3d> &poses);

// The largest angle between a segment's up and the vertical [deg]
double largest_lean_deg(const LoopLevel &level, const std::vector<Eigen::Affine3d> &poses);
