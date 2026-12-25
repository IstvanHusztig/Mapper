#include "cloud_registration.h"

#include "ndt_map.h"

#include <transformations.h>
#include <python-scripts/point-to-point-metrics/point_to_point_source_to_target_tait_bryan_wc_jacobian_simplified.h>

#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace cloud_registration
{

namespace
{
    constexpr double DEG = M_PI / 180.0;

    // rotation about the world vertical through c, then translation
    Eigen::Affine3d yaw_about(const Eigen::Vector3d &c, double yaw, const Eigen::Vector3d &t)
    {
        Eigen::Affine3d T = Eigen::Affine3d::Identity();
        T.translate(c + t);
        T.rotate(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()));
        T.translate(-c);
        return T;
    }

    // How a step of T's parameters (translation, Tait-Bryan angles) follows from the move of the moved point c and the
    // same turn: the translation is the origin's move, which for a place far from the origin is mostly the turn's lever.
    Eigen::Matrix<double, 6, 6> step_from_move_at(const Eigen::Vector3d &c, const Eigen::Affine3d &T, const TaitBryanPose &pose)
    {
        const Eigen::Vector3d arm = T.linear() * c;
        const Eigen::Vector3d axis_om = Eigen::Vector3d::UnitX(), axis_fi(0.0, std::cos(pose.om), std::sin(pose.om)), axis_ka = T.linear().col(2);
        Eigen::Matrix<double, 6, 6> step = Eigen::Matrix<double, 6, 6>::Identity();
        step.block<3, 1>(0, 3) = -axis_om.cross(arm);
        step.block<3, 1>(0, 4) = -axis_fi.cross(arm);
        step.block<3, 1>(0, 5) = -axis_ka.cross(arm);
        return step;
    }

    // the normal equations of one pass over the source at a pose
    struct FitEquations
    {
        Eigen::Matrix<double, 6, 6> AtPA = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> AtPB = Eigen::Matrix<double, 6, 1>::Zero();
        int used = 0;                          // points in a usable cell of the target
        std::vector<Eigen::Matrix3d> per_slot; // the translation block summed per slot
    };

    // source_slot: one slot per source point, below slots; null: per_slot stays empty
    FitEquations fit_equations(const std::vector<Eigen::Vector3d> &source, NDTBucketMapType &buckets, double resolution, const Eigen::Affine3d &T,
                               const TaitBryanPose &pose, const std::vector<int> *source_slot, std::size_t slots)
    {
        FitEquations e;
        e.per_slot.assign(slots, Eigen::Matrix3d::Zero());
        const Eigen::Vector3d b(resolution, resolution, resolution);
        for (size_t k = 0; k < source.size(); k++)
        {
            const Eigen::Vector3d &p = source[k];
            const auto it = buckets.find(ndt_cell_index(T * p, b));
            if (it == buckets.end() || it->second.number_of_points < 3)
                continue;
            const Eigen::Matrix3d infm = it->second.cov.inverse();
            if (!infm.allFinite() || (infm.array().abs() > 100000.0).any())
                continue;
            Eigen::Matrix<double, 6, 6, Eigen::RowMajor> a;
            point_to_point_source_to_target_tait_bryan_wc_AtPA_simplified(
                a, pose.px, pose.py, pose.pz, pose.om, pose.fi, pose.ka, p.x(), p.y(), p.z(),
                infm(0, 0), infm(0, 1), infm(0, 2), infm(1, 0), infm(1, 1), infm(1, 2), infm(2, 0), infm(2, 1), infm(2, 2));
            Eigen::Matrix<double, 6, 1> v;
            point_to_point_source_to_target_tait_bryan_wc_AtPB_simplified(
                v, pose.px, pose.py, pose.pz, pose.om, pose.fi, pose.ka, p.x(), p.y(), p.z(),
                infm(0, 0), infm(0, 1), infm(0, 2), infm(1, 0), infm(1, 1), infm(1, 2), infm(2, 0), infm(2, 1), infm(2, 2),
                it->second.mean.x(), it->second.mean.y(), it->second.mean.z());
            e.AtPA += a;
            e.AtPB -= v;
            if (source_slot)
                e.per_slot[(*source_slot)[k]] += a.topLeftCorner<3, 3>();
            e.used++;
        }
        return e;
    }
}

uint64_t voxel_key(const Eigen::Vector3d &p, double r)
{
    const auto c = [r](double v) { return static_cast<uint64_t>(static_cast<int64_t>(std::floor(v / r)) + (1 << 20)) & 0x1FFFFF; };
    return (c(p.x()) << 42) | (c(p.y()) << 21) | c(p.z());
}

std::vector<Eigen::Vector3d> voxel_decimate(const std::vector<Eigen::Vector3d> &points, double r)
{
    std::unordered_set<uint64_t> seen;
    std::vector<Eigen::Vector3d> out;
    for (const auto &p : points)
        if (seen.insert(voxel_key(p, r)).second)
            out.push_back(p);
    return out;
}

std::unordered_set<uint64_t> voxel_set(const std::vector<Eigen::Vector3d> &points, double r)
{
    std::unordered_set<uint64_t> s;
    for (const auto &p : points)
        s.insert(voxel_key(p, r));
    return s;
}

std::vector<size_t> shared_footprint(const std::vector<Eigen::Vector3d> &points, const std::vector<Eigen::Vector3d> &other, double cell)
{
    const auto key = [cell](double x, double y)
    {
        return (static_cast<uint64_t>(static_cast<uint32_t>(static_cast<int32_t>(std::floor(x / cell)))) << 32) |
               static_cast<uint32_t>(static_cast<int32_t>(std::floor(y / cell)));
    };
    std::unordered_set<uint64_t> footprint;
    for (const auto &p : other)
        for (int dx = -1; dx <= 1; dx++)
            for (int dy = -1; dy <= 1; dy++)
                footprint.insert(key(p.x() + dx * cell, p.y() + dy * cell));
    std::vector<size_t> out;
    for (size_t k = 0; k < points.size(); k++)
        if (footprint.count(key(points[k].x(), points[k].y())))
            out.push_back(k);
    return out;
}

std::vector<Eigen::Vector3d> crop_to_shared_footprint(const std::vector<Eigen::Vector3d> &points, const std::vector<Eigen::Vector3d> &other,
                                                     double cell)
{
    return take(points, shared_footprint(points, other, cell));
}

double information_ratio(const std::vector<Eigen::Vector3d> &points, double cell)
{
    std::unordered_map<uint64_t, std::vector<Eigen::Vector3d>> cells;
    for (const auto &p : points)
        cells[voxel_key(p, cell)].push_back(p);
    Eigen::Matrix3d info = Eigen::Matrix3d::Zero();
    for (const auto &[key, ps] : cells)
    {
        if (ps.size() < 8)
            continue;
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (const auto &p : ps)
            mean += p;
        mean /= double(ps.size());
        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (const auto &p : ps)
            cov += (p - mean) * (p - mean).transpose();
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
        if (eig.eigenvalues()(0) < 0.2 * eig.eigenvalues()(1))
        {
            const Eigen::Vector3d n = eig.eigenvectors().col(0);
            info += n * n.transpose();
        }
    }
    const Eigen::Vector3d ev = Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d>(info).eigenvalues();
    return ev(2) > 0.0 ? ev(0) / ev(2) : 0.0;
}

double overlap(const std::vector<Eigen::Vector3d> &source, const Eigen::Affine3d &T, const std::unordered_set<uint64_t> &target, double r)
{
    if (source.empty())
        return 0.0;
    int hits = 0;
    for (const auto &p : source)
        hits += target.count(voxel_key(T * p, r)) ? 1 : 0;
    return double(hits) / double(source.size());
}

Eigen::Affine3d coarse_search(const std::vector<Eigen::Vector3d> &source, const std::vector<Eigen::Vector3d> &target, double range_m)
{
    Eigen::Vector3d c = Eigen::Vector3d::Zero();
    for (const auto &p : source)
        c += p;
    c /= double(std::max<size_t>(source.size(), 1));

    // level 1: 0.5 m voxels, yaw +-10 deg, horizontal +-range, no vertical shift
    const double r1 = 0.5;
    const auto s1 = voxel_decimate(source, r1);
    const auto t1 = voxel_set(target, r1);
    double best = -1.0;
    double best_yaw = 0.0;
    Eigen::Vector3d best_t = Eigen::Vector3d::Zero();
    const int n_xy = static_cast<int>(std::ceil(range_m / r1));
    for (int iy = -4; iy <= 4; iy++)
    {
        const double yaw = iy * 2.5 * DEG;
        for (int ix = -n_xy; ix <= n_xy; ix++)
            for (int jy = -n_xy; jy <= n_xy; jy++)
            {
                const Eigen::Vector3d t(ix * r1, jy * r1, 0.0);
                const double o = overlap(s1, yaw_about(c, yaw, t), t1, r1);
                if (o > best)
                {
                    best = o;
                    best_yaw = yaw;
                    best_t = t;
                }
            }
    }

    // level 2: 0.2 m voxels around the best candidate, including the vertical
    const double r2 = 0.2;
    const auto s2 = voxel_decimate(source, r2);
    const auto t2 = voxel_set(target, r2);
    best = -1.0;
    const double yaw0 = best_yaw;
    const Eigen::Vector3d tr0 = best_t;
    for (int iy = -3; iy <= 3; iy++)
        for (int ix = -3; ix <= 3; ix++)
            for (int jy = -3; jy <= 3; jy++)
                for (int iz = -5; iz <= 5; iz++)
                {
                    const double yaw = yaw0 + iy * 0.75 * DEG;
                    const Eigen::Vector3d t = tr0 + Eigen::Vector3d(ix * 0.1, jy * 0.1, iz * 0.2);
                    const double o = overlap(s2, yaw_about(c, yaw, t), t2, r2);
                    if (o > best)
                    {
                        best = o;
                        best_yaw = yaw;
                        best_t = t;
                    }
                }
    return yaw_about(c, best_yaw, best_t);
}

Eigen::Affine3d ndt_refine(const std::vector<Eigen::Vector3d> &source, const std::vector<Eigen::Vector3d> &target, Eigen::Affine3d T,
                           bool exact_ndt_statistics, Eigen::Matrix<double, 6, 6> *information,
                           const std::vector<int> *source_slot, std::vector<Eigen::Matrix3d> *window_information)
{
    const std::size_t slots = window_information ? window_information->size() : 0;
    std::vector<Point3Di> target_points(target.size());
    Eigen::Vector3d viewport = Eigen::Vector3d::Zero();
    for (size_t k = 0; k < target.size(); k++)
    {
        target_points[k].point = target[k];
        target_points[k].index_pose = 0;
        viewport += target[k];
    }
    viewport /= double(std::max<size_t>(target.size(), 1));
    Eigen::Vector3d centre = Eigen::Vector3d::Zero();
    for (const Eigen::Vector3d &p : source)
        centre += p;
    centre /= double(std::max<size_t>(source.size(), 1));

    for (double resolution : {0.5, 0.25})
    {
        NdtGridParameters rgd_params;
        rgd_params.resolution_X = rgd_params.resolution_Y = rgd_params.resolution_Z = resolution;
        NDTBucketMapType buckets;
        update_rgd(rgd_params, buckets, target_points, viewport, exact_ndt_statistics);

        for (int iter = 0; iter < 15; iter++)
        {
            const TaitBryanPose pose = pose_tait_bryan_from_affine_matrix(T);
            const FitEquations e = fit_equations(source, buckets, resolution, T, pose, window_information ? source_slot : nullptr, slots);
            if (e.used < 100)
                break;
            if (information)
                *information = e.AtPA;
            if (window_information)
                *window_information = e.per_slot;
            // damped as a move of the source's middle and a turn about it. Over T's own parameters the damping grew with the
            // square of the distance to the origin and held the turn back: at 60 m a heading error stayed as it was
            const Eigen::Matrix<double, 6, 6> to_step = step_from_move_at(centre, T, pose);
            Eigen::Matrix<double, 6, 6> A = to_step.transpose() * e.AtPA * to_step;
            A += Eigen::Matrix<double, 6, 6>::Identity() * (1e-3 * A.trace() / 6.0);
            const Eigen::Matrix<double, 6, 1> move = A.ldlt().solve(to_step.transpose() * e.AtPB);
            if (!move.allFinite())
                break;
            const Eigen::Matrix<double, 6, 1> dx = to_step * move;
            TaitBryanPose updated = pose;
            updated.px += dx(0);
            updated.py += dx(1);
            updated.pz += dx(2);
            updated.om += dx(3);
            updated.fi += dx(4);
            updated.ka += dx(5);
            T = affine_matrix_from_pose_tait_bryan(updated);
            if (move.head<3>().norm() < 1e-4 && move.tail<3>().norm() < 1e-5)
                break;
        }
    }
    return T;
}

}
