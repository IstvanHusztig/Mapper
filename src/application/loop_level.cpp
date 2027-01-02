#include "loop_level.h"
#include "accelerometer_term.h"
#include "angle_units.h"
#include <transformations.h>

#include <algorithm>
#include <cmath>

namespace
{
    constexpr double GRAVITY_MPS2 = 9.80665;
    constexpr double HALF_MEAN_S = 7.5;     // up is the mean over this time on both sides
    constexpr double HALF_VELOCITY_S = 0.5; // the velocity at either end of it is the mean over this time on both sides
    constexpr double SHORTEST_MEAN_S = 2.0;
    constexpr double GAP_S = 0.2; // nodes further apart than this: windows are missing between them (usual are milliseconds)

    // the nodes of all windows with accelerometer samples in one row: times, positions, and the running integral of the
    // specific force in the world frame [accelerometer units * s]; in parts where windows are missing
    struct WalkForce
    {
        std::vector<double> t;
        std::vector<Eigen::Vector3d> position, integral;
        std::vector<size_t> part_begin; // the first node of each part without a gap

        explicit WalkForce(const std::vector<Window> &windows)
        {
            Eigen::Vector3d sum = Eigen::Vector3d::Zero(), last = Eigen::Vector3d::Zero();
            for (const Window &w : windows)
            {
                if (w.imu_acc.size() != w.poses.size() || w.timestamps.size() != w.poses.size())
                    continue;
                for (size_t k = 0; k < w.poses.size(); k++)
                {
                    const double time = w.timestamps[k].first;
                    if (!t.empty() && time <= t.back())
                        continue;
                    const Eigen::Vector3d force = w.poses[k].linear() * w.imu_acc[k];
                    if (t.empty() || time - t.back() > GAP_S)
                        part_begin.push_back(t.size());
                    else
                        sum += 0.5 * (force + last) * (time - t.back());
                    last = force;
                    t.push_back(time);
                    position.push_back(w.poses[k].translation());
                    integral.push_back(sum);
                }
            }
        }

        struct Part
        {
            size_t first = 0, last = 0; // its nodes
        };

        Part part(size_t p) const { return {part_begin[p], p + 1 < part_begin.size() ? part_begin[p + 1] - 1 : t.size() - 1}; }

        double duration(const Part &p) const { return t[p.last] - t[p.first]; }

        // the part the time lies in; in a gap, the one before it
        Part part_at(double time) const
        {
            size_t p = 0;
            while (p + 1 < part_begin.size() && t[part_begin[p + 1]] <= time)
                p++;
            return part(p);
        }

        Part longest_part() const
        {
            Part longest = part(0);
            for (size_t p = 1; p < part_begin.size(); p++)
                if (duration(part(p)) > duration(longest))
                    longest = part(p);
            return longest;
        }

        size_t node_at(double time) const
        {
            const auto it = std::lower_bound(t.begin(), t.end(), time);
            return std::min<size_t>(static_cast<size_t>(it - t.begin()), t.size() - 1);
        }

        Eigen::Vector3d mean_force(size_t a, size_t b) const { return (integral[b] - integral[a]) / (t[b] - t[a]); }

        Eigen::Vector3d velocity(double time) const
        {
            const size_t a = node_at(time - HALF_VELOCITY_S), b = node_at(time + HALF_VELOCITY_S);
            return b > a ? Eigen::Vector3d((position[b] - position[a]) / (t[b] - t[a])) : Eigen::Vector3d::Zero();
        }
    };

    Eigen::Vector2d lean_of(const TaitBryanPose &pose, const Eigen::Vector3d &up)
    {
        return (affine_matrix_from_pose_tait_bryan(pose).linear() * up).head<2>();
    }

    // the mean of the segments' ups (their level parts) at these poses
    Eigen::Vector2d common_lean(const LoopLevel &level, const std::vector<TaitBryanPose> &poses)
    {
        Eigen::Vector2d sum = Eigen::Vector2d::Zero();
        int n = 0;
        for (size_t k = 0; k < poses.size(); k++)
            if (level.up[k])
            {
                sum += lean_of(poses[k], *level.up[k]);
                n++;
            }
        return n > 0 ? Eigen::Vector2d(sum / n) : sum;
    }
} // namespace

bool LoopLevel::readable() const
{
    return std::any_of(up.begin(), up.end(), [](const std::optional<Eigen::Vector3d> &u) { return u.has_value(); });
}

std::vector<std::optional<Eigen::Vector3d>> walk_up(const std::vector<Window> &windows, const std::vector<double> &times)
{
    std::vector<std::optional<Eigen::Vector3d>> up(times.size());
    const WalkForce walk(windows);
    if (walk.t.size() < 2)
        return up;
    const WalkForce::Part longest = walk.longest_part();
    if (longest.last == longest.first)
        return up;
    const double size = walk.mean_force(longest.first, longest.last).norm(); // gravity in the accelerometer's units
    if (!(size > 0.0))
        return up;
    for (size_t k = 0; k < times.size(); k++)
    {
        const WalkForce::Part part = walk.part_at(times[k]);
        const double first = walk.t[part.first] + HALF_VELOCITY_S, last = walk.t[part.last] - HALF_VELOCITY_S;
        const double from = std::max(times[k] - HALF_MEAN_S, first), to = std::min(times[k] + HALF_MEAN_S, last);
        if (to - from < SHORTEST_MEAN_S)
            continue;
        const Eigen::Vector3d acceleration = (walk.velocity(to) - walk.velocity(from)) / (to - from);
        const Eigen::Vector3d u = walk.mean_force(walk.node_at(from), walk.node_at(to)) - acceleration * (size / GRAVITY_MPS2);
        if (u.allFinite() && u.norm() > 0.0)
            up[k] = u.normalized();
    }
    return up;
}

LoopLevel walk_level(const std::vector<Window> &windows, const std::vector<LoopLevelNode> &segments, double sigma_deg)
{
    std::vector<double> times;
    for (const LoopLevelNode &s : segments)
        times.push_back(s.t);
    LoopLevel level{walk_up(windows, times), sigma_deg * DEG_TO_RAD};
    double z = 0.0;
    for (size_t k = 0; k < segments.size(); k++)
        if (level.up[k])
        {
            z += level.up[k]->z();
            level.up[k] = segments[k].pose.linear().transpose() * *level.up[k];
        }
    level.up_z = z < 0.0 ? -1.0 : 1.0;
    return level;
}

double level_cost(const LoopLevel &level, const std::vector<TaitBryanPose> &poses)
{
    const Eigen::Vector2d common = common_lean(level, poses);
    double cost = 0.0;
    for (size_t k = 0; k < poses.size(); k++)
        if (level.up[k])
            cost += (lean_of(poses[k], *level.up[k]) - common).squaredNorm();
    return cost / (level.sigma_rad * level.sigma_rad);
}

void add_level_terms(const LoopLevel &level, const std::vector<TaitBryanPose> &poses, std::vector<Eigen::Triplet<double>> &A, Eigen::VectorXd &b)
{
    const double weight = 1.0 / (level.sigma_rad * level.sigma_rad);
    const Eigen::Vector2d common = common_lean(level, poses);
    const int common_column = 6 * static_cast<int>(poses.size());
    for (size_t k = 0; k < poses.size(); k++)
    {
        if (!level.up[k])
            continue;
        const Eigen::Affine3d pose = affine_matrix_from_pose_tait_bryan(poses[k]);
        const Eigen::Vector3d u = pose.linear() * *level.up[k];
        Eigen::Matrix<double, 2, 3> level_part; // of the turn of u by a rotation vector: rotation x u
        level_part << 0.0, u.z(), -u.y(), -u.z(), 0.0, u.x();
        Eigen::Matrix<double, 2, 5> J; // the pose's three angles, then the common direction
        J << level_part * tait_bryan_rotation_jacobian(pose), -Eigen::Matrix2d::Identity();
        const Eigen::Vector2d r = u.head<2>() - common;
        const auto column = [&](int c) { return c < 3 ? 6 * static_cast<int>(k) + 3 + c : common_column + c - 3; };
        const Eigen::Matrix<double, 5, 5> H = weight * J.transpose() * J;
        const Eigen::Matrix<double, 5, 1> g = weight * J.transpose() * r;
        for (int p = 0; p < 5; p++)
        {
            b(column(p)) -= g(p);
            for (int q = 0; q < 5; q++)
                A.emplace_back(column(p), column(q), H(p, q));
        }
    }
}

double turn_upright(const LoopLevel &level, std::vector<Eigen::Affine3d> &poses)
{
    std::vector<TaitBryanPose> tait_bryan;
    for (const Eigen::Affine3d &p : poses)
        tait_bryan.push_back(pose_tait_bryan_from_affine_matrix(p));
    const Eigen::Vector2d lean = common_lean(level, tait_bryan);
    const Eigen::Vector3d common(lean.x(), lean.y(), level.up_z * std::sqrt(std::max(0.0, 1.0 - lean.squaredNorm())));
    const Eigen::Quaterniond turn = Eigen::Quaterniond::FromTwoVectors(common, level.up_z * Eigen::Vector3d::UnitZ());
    const Eigen::Vector3d start = poses.front().translation();
    for (Eigen::Affine3d &p : poses)
        p = Eigen::Translation3d(start) * turn * Eigen::Translation3d(-start) * p;
    return Eigen::AngleAxisd(turn).angle() * RAD_TO_DEG;
}

double largest_lean_deg(const LoopLevel &level, const std::vector<Eigen::Affine3d> &poses)
{
    double largest = 0.0;
    for (size_t k = 0; k < poses.size(); k++)
        if (level.up[k])
        {
            const Eigen::Vector3d u = poses[k].linear() * *level.up[k];
            largest = std::max(largest, std::atan2(u.head<2>().norm(), level.up_z * u.z()) * RAD_TO_DEG);
        }
    return largest;
}
