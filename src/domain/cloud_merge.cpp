#include "cloud_merge.h"

#include "cloud_registration.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <utility>

namespace cloud_merge
{

namespace
{
    constexpr double thin_m = 0.10;  // the points fitted, as the loop closure's segments
    constexpr double plane_m = 0.50; // the cells a plane is looked for in
    using Points = std::vector<Eigen::Vector3d>;

    double horizontal(const Eigen::Vector3d &v) { return std::hypot(v.x(), v.y()); }

    // the points moved by T, relative to `middle`: the fit works near its origin, wherever the map's is
    Points around(const Points &points, const Eigen::Affine3d &T, const Eigen::Vector3d &middle)
    {
        Points out;
        out.reserve(points.size());
        for (const Eigen::Vector3d &p : points)
            out.push_back(T * p - middle);
        return out;
    }

    struct Plane
    {
        Eigen::Vector3d mean, normal;
    };

    // the planes of a cloud, by cell: at least 8 points, the smallest spread under a fifth of the next (as
    // cloud_registration::information_ratio)
    std::unordered_map<std::uint64_t, Plane> planes_of(const Points &points)
    {
        std::unordered_map<std::uint64_t, Points> cells;
        for (const Eigen::Vector3d &p : points)
            cells[cloud_registration::voxel_key(p, plane_m)].push_back(p);
        std::unordered_map<std::uint64_t, Plane> planes;
        for (const auto &[key, in_cell] : cells)
        {
            if (in_cell.size() < 8)
                continue;
            Eigen::Vector3d mean = Eigen::Vector3d::Zero();
            for (const Eigen::Vector3d &p : in_cell)
                mean += p;
            mean /= double(in_cell.size());
            Eigen::Matrix3d spread = Eigen::Matrix3d::Zero();
            for (const Eigen::Vector3d &p : in_cell)
                spread += (p - mean) * (p - mean).transpose();
            const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(spread);
            if (eigen.eigenvalues()(0) < 0.2 * eigen.eigenvalues()(1))
                planes[key] = {mean, eigen.eigenvectors().col(0)};
        }
        return planes;
    }

    // what the planes both clouds share say: the distance left, and which direction they hold least once the turn is
    // free too
    void read_planes(const Points &first, const Points &second, MergeFit &fit)
    {
        const auto planes = planes_of(first);
        std::vector<double> distances;
        Eigen::Matrix<double, 6, 6> held = Eigen::Matrix<double, 6, 6>::Zero();
        for (const Eigen::Vector3d &p : second)
        {
            const auto it = planes.find(cloud_registration::voxel_key(p, plane_m));
            if (it == planes.end())
                continue;
            const Eigen::Vector3d &n = it->second.normal;
            distances.push_back(std::abs(n.dot(p - it->second.mean)));
            Eigen::Matrix<double, 6, 1> row;
            row << n, p.cross(n);
            held += row * row.transpose();
        }
        fit.median_distance_m = std::numeric_limits<double>::quiet_NaN();
        if (distances.empty())
            return;
        std::nth_element(distances.begin(), distances.begin() + distances.size() / 2, distances.end());
        fit.median_distance_m = distances[distances.size() / 2];
        held /= double(distances.size());
        const Eigen::Matrix3d turn = held.bottomRightCorner<3, 3>() + 1e-9 * Eigen::Matrix3d::Identity();
        const Eigen::Matrix3d place = held.topLeftCorner<3, 3>() - held.topRightCorner<3, 3>() * turn.ldlt().solve(held.bottomLeftCorner<3, 3>());
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(place);
        fit.weakest_hold = std::max(0.0, eigen.eigenvalues()(0));
        fit.weakest_direction = eigen.eigenvectors().col(0);
    }
}

namespace
{
    // The starts worth fitting, best first: the second cloud's points shifted by up to 0.6 m (two clicks 0.3 m off) and
    // turned so far that each spot moves by as much, in steps of 0.2 m, ranked by the share on the first one's surfaces.
    // Several, apart from each other, because the best one on a grid is not always the one the fit ends best from.
    std::vector<Eigen::Affine3d> starts_of(const Points &source, const Points &target, double apart_m)
    {
        constexpr int steps = 3;
        constexpr double step_m = 0.2;
        constexpr std::size_t kept = 12;
        struct Start
        {
            double share;
            Eigen::Vector4i at; // turn, x, y, z in steps
        };
        const Points thinned = cloud_registration::voxel_decimate(source, step_m);
        const auto surfaces = cloud_registration::voxel_set(target, step_m);
        const double turn_step = step_m / (0.5 * std::max(apart_m, min_apart_m));
        const auto placed = [&](const Eigen::Vector4i &at) -> Eigen::Affine3d {
            return Eigen::Translation3d(at.tail<3>().cast<double>() * step_m) * Eigen::AngleAxisd(at(0) * turn_step, Eigen::Vector3d::UnitZ()) * Eigen::Affine3d::Identity();
        };
        std::vector<Start> ranked;
        for (int turn = -steps; turn <= steps; turn++)
            for (int x = -steps; x <= steps; x++)
                for (int y = -steps; y <= steps; y++)
                    for (int z = -steps; z <= steps; z++)
                    {
                        const Eigen::Vector4i at(turn, x, y, z);
                        ranked.push_back({cloud_registration::overlap(thinned, placed(at), surfaces, step_m), at});
                    }
        std::stable_sort(ranked.begin(), ranked.end(), [](const Start &a, const Start &b) { return a.share > b.share; });
        std::vector<Eigen::Vector4i> taken;
        for (const Start &start : ranked)
        {
            const bool beside_one = std::any_of(taken.begin(), taken.end(), [&](const Eigen::Vector4i &at) { return (at - start.at).cwiseAbs().maxCoeff() <= 1; });
            if (!beside_one)
                taken.push_back(start.at);
            if (taken.size() == kept)
                break;
        }
        std::vector<Eigen::Affine3d> starts;
        for (const Eigen::Vector4i &at : taken)
            starts.push_back(placed(at));
        return starts;
    }
}

PairsCheck check_pairs(const SpotPairs &pairs)
{
    const Eigen::Vector3d first = pairs[1].first - pairs[0].first, second = pairs[1].second - pairs[0].second;
    PairsCheck check;
    check.first_m = first.norm();
    check.second_m = second.norm();
    const double apart = std::min(horizontal(first), horizontal(second));
    if (std::abs(check.first_m - check.second_m) > max_difference_m)
        check.state = PairsState::NotTheSame;
    else if (apart < min_apart_m)
        check.state = PairsState::TooClose;
    else if (apart < close_spots_m)
        check.state = PairsState::Close;
    return check;
}

Eigen::Affine3d start_of(const SpotPairs &pairs)
{
    const Eigen::Vector3d first = pairs[1].first - pairs[0].first, second = pairs[1].second - pairs[0].second;
    const double heading = std::atan2(first.y(), first.x()) - std::atan2(second.y(), second.x());
    Eigen::Affine3d T = Eigen::Affine3d::Identity();
    T.translate(0.5 * (pairs[0].first + pairs[1].first));
    T.rotate(Eigen::AngleAxisd(heading, Eigen::Vector3d::UnitZ()));
    T.translate(-0.5 * (pairs[0].second + pairs[1].second));
    return T;
}

MergeFit fit_spots(const std::vector<Eigen::Vector3d> &first, const std::vector<Eigen::Vector3d> &second, const SpotPairs &pairs)
{
    namespace reg = cloud_registration;
    const Eigen::Vector3d middle = 0.5 * (pairs[0].first + pairs[1].first);
    const Eigen::Affine3d start = start_of(pairs);
    const Points target = reg::voxel_decimate(around(first, Eigen::Affine3d::Identity(), middle), thin_m);
    const Points source = reg::voxel_decimate(around(second, start, middle), thin_m);
    const auto surfaces = reg::voxel_set(target, thin_m);

    MergeFit fit;
    fit.share_at_start = reg::overlap(source, Eigen::Affine3d::Identity(), surfaces, thin_m);
    Eigen::Affine3d move = Eigen::Affine3d::Identity();
    fit.share = -1.0;
    for (const Eigen::Affine3d &from : starts_of(source, target, horizontal(pairs[1].first - pairs[0].first)))
    {
        const Eigen::Affine3d fitted = reg::ndt_refine(source, target, from, true);
        if (const double share = reg::overlap(source, fitted, surfaces, thin_m); share > fit.share)
        {
            fit.share = share;
            move = fitted;
        }
    }
    fit.moved_m = move.translation().norm();
    fit.turned_deg = Eigen::AngleAxisd(move.rotation()).angle() * 180.0 / 3.14159265358979323846;
    fit.second_in_first = Eigen::Translation3d(middle) * move * Eigen::Translation3d(-middle) * start;
    read_planes(target, around(source, move, Eigen::Vector3d::Zero()), fit);
    return fit;
}

}
