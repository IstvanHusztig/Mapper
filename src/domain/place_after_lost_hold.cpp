#include "place_after_lost_hold.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <execution>
#include <numeric>
#include <tuple>
#include <unordered_map>

namespace
{
    using Points = std::vector<Eigen::Vector3d>;
    using Cell = std::array<std::int64_t, 3>;

    Cell cell_of(const Eigen::Vector3d &p, double cell_m)
    {
        return {static_cast<std::int64_t>(std::floor(p.x() / cell_m)), static_cast<std::int64_t>(std::floor(p.y() / cell_m)),
                static_cast<std::int64_t>(std::floor(p.z() / cell_m))};
    }

    struct CellHash
    {
        std::size_t operator()(const Cell &c) const
        {
            const auto u = [](std::int64_t v) { return static_cast<std::uint64_t>(v); };
            return static_cast<std::size_t>((u(c[0]) * 73856093u) ^ (u(c[1]) * 19349663u) ^ (u(c[2]) * 83492791u));
        }
    };

    // the first point of every cell, in the cells' order
    Points thin(const Points &points, double cell_m)
    {
        std::vector<std::pair<Cell, std::size_t>> cells(points.size());
        for (std::size_t i = 0; i < points.size(); i++)
            cells[i] = {cell_of(points[i], cell_m), i};
        std::sort(cells.begin(), cells.end());
        Points out;
        for (std::size_t i = 0; i < cells.size(); i++)
            if (i == 0 || cells[i].first != cells[i - 1].first)
                out.push_back(points[cells[i].second]);
        return out;
    }

    // whether a point has another one of a set nearer than the reach: each cell of that size lists the points in and
    // around it, so a question looks into one cell
    class Neighbours
    {
    public:
        Neighbours(const Points &points, double reach_m) : reach_m_(reach_m)
        {
            for (const Eigen::Vector3d &p : points)
            {
                const Cell c = cell_of(p, reach_m);
                for (int i = 0; i < 27; i++)
                    around_[{c[0] + i / 9 - 1, c[1] + i / 3 % 3 - 1, c[2] + i % 3 - 1}].push_back(p);
            }
        }
        bool any_near(const Eigen::Vector3d &p) const
        {
            const auto found = around_.find(cell_of(p, reach_m_));
            return found != around_.end() && std::any_of(found->second.begin(), found->second.end(), [&](const Eigen::Vector3d &q)
                                                         { return (q - p).squaredNorm() < reach_m_ * reach_m_; });
        }

    private:
        double reach_m_;
        std::unordered_map<Cell, Points, CellHash> around_;
    };

    // the window's thinned points that could reach a point from before within the search, at most place_max_new of them
    Points points_to_place(const Points &before, const Points &window)
    {
        const Neighbours reachable(before, (place_reach_steps + 1) * place_step_m);
        Points near;
        std::copy_if(window.begin(), window.end(), std::back_inserter(near), [&](const Eigen::Vector3d &p) { return reachable.any_near(p); });
        if (near.size() <= static_cast<std::size_t>(place_max_new))
            return near;
        Points out(place_max_new);
        const double step = double(near.size() - 1) / double(place_max_new - 1);
        for (std::size_t i = 0; i + 1 < out.size(); i++)
            out[i] = near[static_cast<std::size_t>(double(i) * step)];
        out.back() = near.back();
        return out;
    }

    struct Place
    {
        Eigen::Vector2d shift;
        double fits = 0.0;
    };

    bool worse(const Place &a, const Place &b)
    {
        return std::make_tuple(a.fits, a.shift.x(), a.shift.y()) < std::make_tuple(b.fits, b.shift.x(), b.shift.y());
    }

    double fit_at(const Neighbours &before, const Points &window, const Eigen::Vector2d &shift)
    {
        const Eigen::Vector3d move(shift.x(), shift.y(), 0.0);
        return double(std::count_if(window.begin(), window.end(), [&](const Eigen::Vector3d &p) { return before.any_near(p + move); })) / double(window.size());
    }

    // the places (2 reach + 1)^2 steps around a centre, each with its fit
    std::vector<Place> search(const Neighbours &before, const Points &window, const Eigen::Vector2d &centre, int reach, double step_m)
    {
        std::vector<Place> places;
        for (int i = -reach; i <= reach; i++)
            for (int j = -reach; j <= reach; j++)
                places.push_back({centre + step_m * Eigen::Vector2d(i, j)});
        std::for_each(std::execution::par, places.begin(), places.end(), [&](Place &p) { p.fits = fit_at(before, window, p.shift); });
        return places;
    }

    PlaceVerdict judge(const PlaceAnswer &a)
    {
        if (a.shift.cwiseAbs().maxCoeff() > (place_reach_steps - 0.6) * place_step_m)
            return PlaceVerdict::at_the_edge;
        if (a.shift.norm() <= place_min_shift_m)
            return PlaceVerdict::stands_right;
        if (a.fits - a.stays < place_better_by)
            return PlaceVerdict::not_better;
        return a.fits < place_next_best * a.next_place ? PlaceVerdict::not_the_only : PlaceVerdict::counts;
    }
}

std::string place_verdict_text(PlaceVerdict verdict)
{
    switch (verdict)
    {
    case PlaceVerdict::counts: return "counts";
    case PlaceVerdict::too_few_points: return "too few points above the ground";
    case PlaceVerdict::at_the_edge: return "the best place lies at the edge of the search";
    case PlaceVerdict::stands_right: return "the path stands right";
    case PlaceVerdict::not_better: return "no place fits clearly better than where the path stands";
    case PlaceVerdict::not_the_only: return "another place fits nearly as well";
    }
    return "";
}

std::vector<Eigen::Vector3d> points_above_ground(const std::vector<Point3Di> &points, const std::vector<Eigen::Affine3d> &poses)
{
    Points out;
    for (const Point3Di &p : points)
    {
        const double range = p.point.norm();
        if (p.index_pose < 0 || static_cast<std::size_t>(p.index_pose) >= poses.size() || !(range > place_min_range_m && range < place_max_range_m))
            continue;
        const Eigen::Affine3d &pose = poses[static_cast<std::size_t>(p.index_pose)];
        const Eigen::Vector3d world = pose * p.point;
        if (world.z() > pose.translation().z() - place_under_sensor_m)
            out.push_back(world);
    }
    return out;
}

PlaceAnswer compare_places(const std::vector<Eigen::Vector3d> &before, const std::vector<Eigen::Vector3d> &window)
{
    const Points old = thin(before, place_old_cell_m);
    Points placed = thin(window, place_new_cell_m);
    PlaceAnswer a;
    a.points = static_cast<int>(placed.size());
    if (a.points < place_min_new || old.size() < static_cast<std::size_t>(place_min_old))
        return a;
    placed = points_to_place(old, placed);
    a.points = static_cast<int>(placed.size());
    if (a.points < place_min_new)
        return a;

    const Neighbours near(old, place_fits_within_m);
    const std::vector<Place> coarse = search(near, placed, Eigen::Vector2d::Zero(), place_reach_steps, place_step_m);
    // of equal places the first
    const Place start = *std::max_element(coarse.begin(), coarse.end(), [](const Place &p, const Place &q) { return p.fits < q.fits; });
    const std::vector<Place> fine = search(near, placed, start.shift, 2, place_step_m / 4.0);
    const Place best = *std::max_element(fine.begin(), fine.end(), worse);
    a.shift = best.shift;
    a.fits = best.fits;
    a.stays = fit_at(near, placed, Eigen::Vector2d::Zero());
    for (const Place &p : coarse)
        if ((p.shift - best.shift).norm() > place_next_apart_m)
            a.next_place = std::max(a.next_place, p.fits);
    a.verdict = judge(a);
    return a;
}

double moved_share(const PlaceMove &move, const std::vector<Window> &windows, double time_s)
{
    const double from = windows[move.first_lost].timestamps.front().first, to = windows[move.first_found].timestamps.front().first;
    return to > from ? std::clamp((time_s - from) / (to - from), 0.0, 1.0) : 1.0;
}

void apply_place_move(std::vector<Window> &windows, const PlaceMove &move)
{
    for (std::size_t w = move.first_lost; w <= move.last && w < windows.size(); w++)
    {
        for (std::size_t k = 0; k < windows[w].poses.size(); k++)
            windows[w].poses[k].translation().head<2>() += moved_share(move, windows, windows[w].timestamps[k].first) * move.shift;
        if (windows[w].readings)
            windows[w].readings->place_found_again = true;
    }
}
