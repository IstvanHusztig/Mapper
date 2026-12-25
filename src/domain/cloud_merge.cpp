#include "cloud_merge.h"

#include "cloud_registration.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace cloud_merge
{

namespace
{
    constexpr double fine_m = 0.05;  // the cells the things marked are compared on
    constexpr double thin_m = 0.10;  // the points fitted, as the loop closure's segments
    constexpr double plane_m = 0.50; // the cells a plane is looked for in
    constexpr double edge_m = 1.0;   // the shared surroundings' rim, left out of what holds the fit: a cut looks like a wall
    constexpr double same_plane = 0.9; // both clouds see the same plane in a cell: their normals within 26 degrees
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
    using Planes = std::unordered_map<std::uint64_t, Plane>; // by cell

    // the planes of a cloud, by cell: at least 8 points, the smallest spread under a fifth of the next (as
    // cloud_registration::information_ratio)
    Planes planes_of(const Points &points)
    {
        std::unordered_map<std::uint64_t, Points> cells;
        for (const Eigen::Vector3d &p : points)
            cells[cloud_registration::voxel_key(p, plane_m)].push_back(p);
        Planes planes;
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

    // what a plane with this normal, seen at p, holds: the position, then the turn
    Eigen::Matrix<double, 6, 1> held_by(const Eigen::Vector3d &normal, const Eigen::Vector3d &p)
    {
        Eigen::Matrix<double, 6, 1> row;
        row << normal, p.cross(normal);
        return row;
    }

    // How exactly the planes both clouds see fix the position in the direction they fix it least, once the turn is free too.
    // Each cell counts once. Its plane's direction is taken once from each cloud: the noise of one direction, squared,
    // looks like a hold, but the two clouds' noise is not the same and averages out in their product; what is left of it
    // there (3 sigma) is taken off. spots: in the same frame as the planes.
    void read_hold(const Planes &first, const Planes &second, const std::array<Eigen::Vector3d, 2> &spots, MergeFit &fit)
    {
        Eigen::Matrix<double, 6, 6> held = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix3d differ = Eigen::Matrix3d::Zero(); // the two clouds' directions of the same plane
        double cells = 0.0;
        const auto inside = [&](const Eigen::Vector3d &p) { return std::min((p - spots[0]).norm(), (p - spots[1]).norm()) < shared_radius_m - edge_m; };
        for (const auto &[cell, plane] : second)
        {
            const auto it = first.find(cell);
            if (it == first.end() || !inside(plane.mean) || std::abs(it->second.normal.dot(plane.normal)) < same_plane)
                continue;
            const Eigen::Vector3d normal = it->second.normal.dot(plane.normal) < 0 ? Eigen::Vector3d(-plane.normal) : plane.normal;
            held += held_by(it->second.normal, plane.mean) * held_by(normal, plane.mean).transpose();
            differ += (normal - it->second.normal) * (normal - it->second.normal).transpose();
            cells += 1.0;
        }
        if (cells == 0.0)
            return;
        held = (0.5 * (held + held.transpose())).eval();
        const Eigen::Matrix3d turn = held.bottomRightCorner<3, 3>() + 1e-9 * Eigen::Matrix3d::Identity();
        const Eigen::Matrix3d place = held.topLeftCorner<3, 3>() - held.topRightCorner<3, 3>() * turn.ldlt().solve(held.bottomLeftCorner<3, 3>());
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(place);
        fit.weakest_direction = eigen.eigenvectors().col(0);
        const double noise = 0.5 * fit.weakest_direction.dot(differ * fit.weakest_direction) / cells; // of one direction, squared
        const double sure = eigen.eigenvalues()(0) - 3.0 * noise * std::sqrt(cells);
        if (sure > 0.0)
            fit.held_to_m = fit.median_distance_m / std::sqrt(sure);
    }

    // what the planes both clouds share say: the distance left, and what they hold
    void read_planes(const Points &first, const Points &second, const std::array<Eigen::Vector3d, 2> &spots, MergeFit &fit)
    {
        const auto planes = planes_of(first);
        std::vector<double> distances;
        for (const Eigen::Vector3d &p : second)
            if (const auto it = planes.find(cloud_registration::voxel_key(p, plane_m)); it != planes.end())
                distances.push_back(std::abs(it->second.normal.dot(p - it->second.mean)));
        fit.median_distance_m = std::numeric_limits<double>::quiet_NaN();
        if (distances.empty())
            return;
        std::nth_element(distances.begin(), distances.begin() + distances.size() / 2, distances.end());
        fit.median_distance_m = distances[distances.size() / 2];
        read_hold(planes, planes_of(second), spots, fit);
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

void add_points(Pieces &pieces, const std::vector<Eigen::Vector3d> &points, const SpotPairs &pairs, Cloud cloud)
{
    constexpr double kept_every_m = 0.02;
    const bool first = cloud == Cloud::First;
    const Eigen::Vector3d &a = first ? pairs[0].first : pairs[0].second, &b = first ? pairs[1].first : pairs[1].second;
    const double spot_m = first ? spot_radius_m + click_error_m : spot_radius_m;
    std::vector<Eigen::Vector3d> &spots = first ? pieces.spots_first : pieces.spots_second, &shared = first ? pieces.shared_first : pieces.shared_second;
    std::vector<Eigen::Vector3d> near;
    for (const Eigen::Vector3d &p : points)
    {
        const double d = std::min((p - a).norm(), (p - b).norm());
        if (d <= spot_m)
            spots.push_back(p);
        if (d <= shared_radius_m)
            near.push_back(p);
    }
    near = cloud_registration::voxel_decimate(near, kept_every_m);
    shared.insert(shared.end(), near.begin(), near.end());
}

FitState state_of(const MergeFit &fit)
{
    if (!(fit.share >= least_share && fit.median_distance_m <= most_distance_m)) // no plane: not a number
        return FitState::Wrong;
    return fit.held_to_m > most_held_to_m ? FitState::NotHeld : FitState::Good;
}

namespace
{
    constexpr double beside_m = 0.5; // a point in the same cell of this size as the other cloud's is beside its surfaces

    // a cloud to fit onto, and the cells its surfaces lie in
    struct Target
    {
        Points points;
        std::unordered_set<std::uint64_t> surfaces;
        explicit Target(Points all) : points(cloud_registration::voxel_decimate(all, thin_m)), surfaces(cloud_registration::voxel_set(points, thin_m)) {}
    };

    double on(const Target &target, const Points &source, const Eigen::Affine3d &move) { return cloud_registration::overlap(source, move, target.surfaces, thin_m); }

    // the fits of the spots alone from every start worth it, the best share first
    std::vector<Eigen::Affine3d> spot_fits(const Points &source, const Target &target, double apart_m)
    {
        std::vector<std::pair<double, Eigen::Affine3d>> fits;
        for (const Eigen::Affine3d &from : starts_of(source, target.points, apart_m))
        {
            const Eigen::Affine3d fitted = cloud_registration::ndt_refine(source, target.points, from, true);
            fits.emplace_back(on(target, source, fitted), fitted);
        }
        std::stable_sort(fits.begin(), fits.end(), [](const auto &a, const auto &b) { return a.first > b.first; });
        std::vector<Eigen::Affine3d> moves;
        for (const auto &[share, move] : fits)
            moves.push_back(move);
        return moves;
    }

    // whether a move takes the points around the spots (within apart_m / 2 + spot_radius_m of the origin) to the same place
    bool same_place(const Eigen::Affine3d &a, const Eigen::Affine3d &b, double apart_m)
    {
        const double turn = Eigen::AngleAxisd(a.rotation() * b.rotation().transpose()).angle();
        return (a.translation() - b.translation()).norm() + turn * (0.5 * apart_m + spot_radius_m) < 0.05;
    }

    struct Shared
    {
        Points source; // moved to where its fit began, only what is beside the target
        Eigen::Affine3d move = Eigen::Affine3d::Identity(); // the whole move, from the start
        double hits = -1.0, share = 0.0;
    };

    Shared fit_shared(const Points &all, const Target &target, const std::unordered_set<std::uint64_t> &beside, const Eigen::Affine3d &from)
    {
        Shared fit;
        for (const Eigen::Vector3d &p : all)
            if (const Eigen::Vector3d q = from * p; beside.count(cloud_registration::voxel_key(q, beside_m)))
                fit.source.push_back(q);
        const Eigen::Affine3d move = cloud_registration::ndt_refine(fit.source, target.points, Eigen::Affine3d::Identity(), true);
        fit.share = on(target, fit.source, move);
        fit.hits = fit.share * double(fit.source.size());
        fit.move = move * from;
        fit.source = around(fit.source, move, Eigen::Vector3d::Zero());
        return fit;
    }
}

MergeFit fit_clouds(const Pieces &pieces, const SpotPairs &pairs)
{
    constexpr std::size_t tried = 4; // fits of the spots taken on to all the shared surfaces
    const Eigen::Vector3d middle = 0.5 * (pairs[0].first + pairs[1].first);
    const double apart_m = horizontal(pairs[1].first - pairs[0].first);
    const Eigen::Affine3d start = start_of(pairs), as_it_is = Eigen::Affine3d::Identity();
    const Target spots(around(pieces.spots_first, as_it_is, middle)), shared(around(pieces.shared_first, as_it_is, middle));
    const auto beside = cloud_registration::voxel_set(shared.points, beside_m);
    const Points spots_second = cloud_registration::voxel_decimate(around(pieces.spots_second, start, middle), thin_m);
    const Points shared_second = cloud_registration::voxel_decimate(around(pieces.shared_second, start, middle), thin_m);

    std::vector<Eigen::Affine3d> from;
    for (const Eigen::Affine3d &move : spot_fits(spots_second, spots, apart_m))
        if (from.size() < tried && std::none_of(from.begin(), from.end(), [&](const Eigen::Affine3d &other) { return same_place(move, other, apart_m); }))
            from.push_back(move);
    Shared best;
    for (const Eigen::Affine3d &move : from)
        if (Shared fitted = fit_shared(shared_second, shared, beside, move); fitted.hits > best.hits)
            best = std::move(fitted);

    MergeFit fit;
    fit.share_at_start = on(shared, around(best.source, best.move.inverse(), Eigen::Vector3d::Zero()), as_it_is);
    fit.share = best.share;
    fit.moved_m = best.move.translation().norm();
    fit.turned_deg = Eigen::AngleAxisd(best.move.rotation()).angle() * 180.0 / 3.14159265358979323846;
    fit.second_in_first = Eigen::Translation3d(middle) * best.move * Eigen::Translation3d(-middle) * start;
    fit.share_at_spots = cloud_registration::overlap(cloud_registration::voxel_decimate(pieces.spots_second, fine_m), fit.second_in_first,
                                                     cloud_registration::voxel_set(pieces.spots_first, fine_m), fine_m);
    read_planes(shared.points, best.source, {pairs[0].first - middle, pairs[1].first - middle}, fit);
    return fit;
}

// Of the points at the spots, the share on the other cloud (2026-12-25): the right pairing had 4.3 times the swapped one's
// and more for 11 pairs of a real recording cut in two, 1.3 times and more in 59 of 60 made-up passages with two rocks (1.07
// in one); without rocks 0.94 to 1.03.
constexpr double clearly_better = 1.25;

Pairing pairing_of(const MergeFit &as_marked, const MergeFit &swapped)
{
    if (state_of(swapped) != FitState::Wrong && swapped.share_at_spots > clearly_better * as_marked.share_at_spots)
        return Pairing::Swapped;
    return as_marked.share_at_spots > clearly_better * swapped.share_at_spots ? Pairing::AsMarked : Pairing::Unclear;
}

PairedFit fit_either_way(const Pieces &pieces, const SpotPairs &pairs)
{
    SpotPairs swapped = pairs;
    std::swap(swapped[0].second, swapped[1].second);
    const MergeFit as_marked = fit_clouds(pieces, pairs), other = fit_clouds(pieces, swapped);
    const Pairing pairing = pairing_of(as_marked, other);
    return pairing == Pairing::Swapped ? PairedFit{swapped, other, pairing} : PairedFit{pairs, as_marked, pairing};
}

}
