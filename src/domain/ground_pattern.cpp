#include "ground_pattern.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

std::vector<GroundPoint> ground_points(const std::vector<Point3Di> &points, const std::vector<Eigen::Affine3d> &poses,
                                       const GroundPatternOptions &options)
{
    std::vector<GroundPoint> out;
    out.reserve(points.size());
    const double max_range2 = options.max_range_m * options.max_range_m;
    for (const Point3Di &p : points)
    {
        if (p.index_pose < 0 || static_cast<size_t>(p.index_pose) >= poses.size() || !(p.point.squaredNorm() <= max_range2))
            continue;
        const Eigen::Affine3d &pose = poses[static_cast<size_t>(p.index_pose)];
        const Eigen::Vector3d world = pose * p.point;
        if (world.z() > pose.translation().z() - options.min_drop_m)
            continue;
        out.push_back({static_cast<float>(world.x()), static_cast<float>(world.y()), p.intensity});
    }
    return out;
}

namespace
{
    constexpr int picture_cells = 256; // the picture's side; the cells beyond it are left out
    constexpr int local_mean_cells = 7; // the side of the square whose mean is taken off each cell

    // a floor picture on the world's lattice of cells, cut around an origin cell: the value of each occupied cell with
    // the mean of the occupied cells around it taken off
    struct Picture
    {
        std::vector<double> value = std::vector<double>(size_t(picture_cells) * picture_cells, 0.0);
        std::vector<unsigned char> occupied = std::vector<unsigned char>(size_t(picture_cells) * picture_cells, 0);
        static size_t at(int i, int j)
        {
            return size_t(i) * picture_cells + size_t(j);
        }
    };

    std::array<long long, 2> cell_of(const GroundPoint &p, double cell_m)
    {
        return {static_cast<long long>(std::floor(double(p.x) / cell_m)), static_cast<long long>(std::floor(double(p.y) / cell_m))};
    }

    // sums of a field over the square around each cell, by a summed-area table
    std::vector<double> square_sums(const std::vector<double> &field)
    {
        const int n = picture_cells, h = local_mean_cells / 2;
        std::vector<double> table(size_t(n + 1) * (n + 1), 0.0);
        const auto t = [&](int i, int j) -> double & { return table[size_t(i) * (n + 1) + size_t(j)]; };
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
                t(i + 1, j + 1) = field[Picture::at(i, j)] + t(i, j + 1) + t(i + 1, j) - t(i, j);
        std::vector<double> sums(field.size(), 0.0);
        for (int i = 0; i < n; i++)
            for (int j = 0; j < n; j++)
            {
                const int i0 = std::max(i - h, 0), i1 = std::min(i + h + 1, n), j0 = std::max(j - h, 0), j1 = std::min(j + h + 1, n);
                sums[Picture::at(i, j)] = t(i1, j1) - t(i0, j1) - t(i1, j0) + t(i0, j0);
            }
        return sums;
    }

    Picture make_picture(const std::vector<GroundPoint> &points, const std::array<long long, 2> &origin, double cell_m)
    {
        Picture p;
        std::vector<double> sum(p.value.size(), 0.0), count(p.value.size(), 0.0);
        for (const GroundPoint &g : points)
        {
            const std::array<long long, 2> c = cell_of(g, cell_m);
            const long long i = c[0] - origin[0] + picture_cells / 2, j = c[1] - origin[1] + picture_cells / 2;
            if (i < 0 || j < 0 || i >= picture_cells || j >= picture_cells)
                continue;
            sum[Picture::at(int(i), int(j))] += double(g.value);
            count[Picture::at(int(i), int(j))] += 1.0;
        }
        std::vector<double> mean(p.value.size(), 0.0), mask(p.value.size(), 0.0);
        for (size_t k = 0; k < mean.size(); k++)
            if (count[k] > 0.0)
            {
                mean[k] = sum[k] / count[k];
                mask[k] = 1.0;
            }
        const std::vector<double> around = square_sums(mean), cells_around = square_sums(mask);
        for (size_t k = 0; k < mean.size(); k++)
            if (mask[k] > 0.0)
            {
                p.value[k] = mean[k] - around[k] / cells_around[k];
                p.occupied[k] = 1;
            }
        return p;
    }

    struct OccupiedCell
    {
        int i = 0, j = 0;
        double value = 0.0;
    };

    struct Fit
    {
        double correlation = -1.0; // -1: too few common cells
        int common_cells = 0;
    };

    // the correlation of the window's cells, moved by (di, dj), with the reference's, over the cells both have
    Fit fit_at(const std::vector<OccupiedCell> &window, const Picture &reference, int di, int dj)
    {
        double n = 0.0, sa = 0.0, sb = 0.0, sab = 0.0, saa = 0.0, sbb = 0.0;
        for (const OccupiedCell &c : window)
        {
            const int i = c.i + di, j = c.j + dj;
            if (i < 0 || j < 0 || i >= picture_cells || j >= picture_cells || !reference.occupied[Picture::at(i, j)])
                continue;
            const double b = reference.value[Picture::at(i, j)];
            n += 1.0;
            sa += c.value;
            sb += b;
            sab += c.value * b;
            saa += c.value * c.value;
            sbb += b * b;
        }
        Fit f;
        f.common_cells = static_cast<int>(n);
        if (f.common_cells < ground_pattern_min_common_cells)
            return f;
        const double va = saa - sa * sa / n, vb = sbb - sb * sb / n;
        if (!(va > 0.0) || !(vb > 0.0))
            return f;
        f.correlation = (sab - sa * sb / n) / std::sqrt(va * vb);
        return f;
    }

    // the fits of every shift of the window's cells within the search range, and the best of them
    struct ShiftSearch
    {
        static constexpr int reach = ground_pattern_search_cells;
        static constexpr int side = 2 * reach + 1;
        std::vector<Fit> fits = std::vector<Fit>(size_t(side) * side);
        int best_i = 0, best_j = 0;

        const Fit &at(int di, int dj) const { return fits[size_t(di + reach) * side + size_t(dj + reach)]; }
        double best() const { return at(best_i, best_j).correlation; }
        bool at_edge() const { return std::abs(best_i) == reach || std::abs(best_j) == reach; }
    };

    ShiftSearch search_shifts(const std::vector<OccupiedCell> &cells, const Picture &reference)
    {
        ShiftSearch s;
        double best = -1.0;
        for (int di = -s.reach; di <= s.reach; di++)
            for (int dj = -s.reach; dj <= s.reach; dj++)
            {
                const Fit f = fit_at(cells, reference, di, dj);
                s.fits[size_t(di + s.reach) * s.side + size_t(dj + s.reach)] = f;
                if (f.correlation > best)
                {
                    best = f.correlation;
                    s.best_i = di;
                    s.best_j = dj;
                }
            }
        return s;
    }

    // the best fit more than three cells away from the best one, at least 0
    double second_best(const ShiftSearch &s)
    {
        double second = 0.0;
        for (int di = -s.reach; di <= s.reach; di++)
            for (int dj = -s.reach; dj <= s.reach; dj++)
                if (std::max(std::abs(di - s.best_i), std::abs(dj - s.best_j)) > 3)
                    second = std::max(second, s.at(di, dj).correlation);
        return second;
    }

    // where a parabola through three equally spaced values peaks, from the middle one, within half a step
    double parabola_peak(double before, double at, double after)
    {
        const double curvature = before - 2.0 * at + after;
        if (!(curvature < 0.0))
            return 0.0;
        return std::clamp(0.5 * (before - after) / curvature, -0.5, 0.5);
    }

    // the best shift to a part of a cell, in cells; a neighbour without enough common cells counts as the best itself
    Eigen::Vector2d refined_shift(const ShiftSearch &s)
    {
        const Eigen::Vector2d whole(s.best_i, s.best_j);
        if (s.at_edge())
            return whole;
        const auto value = [&](int di, int dj) { return s.at(di, dj).correlation > -1.0 ? s.at(di, dj).correlation : s.best(); };
        return whole + Eigen::Vector2d(parabola_peak(value(s.best_i - 1, s.best_j), s.best(), value(s.best_i + 1, s.best_j)),
                                       parabola_peak(value(s.best_i, s.best_j - 1), s.best(), value(s.best_i, s.best_j + 1)));
    }

    GroundPoint middle_of(const std::vector<GroundPoint> &points)
    {
        double mx = 0.0, my = 0.0;
        for (const GroundPoint &g : points)
        {
            mx += double(g.x);
            my += double(g.y);
        }
        return {static_cast<float>(mx / double(points.size())), static_cast<float>(my / double(points.size())), 0.0f};
    }

    std::vector<OccupiedCell> occupied_cells(const Picture &p)
    {
        std::vector<OccupiedCell> cells;
        for (int i = 0; i < picture_cells; i++)
            for (int j = 0; j < picture_cells; j++)
                if (p.occupied[Picture::at(i, j)])
                    cells.push_back({i, j, p.value[Picture::at(i, j)]});
        return cells;
    }
}

GroundPatternMatch match_ground_pattern(const std::vector<GroundPoint> &window, const std::vector<GroundPoint> &reference,
                                        const GroundPatternOptions &options)
{
    GroundPatternMatch match;
    if (window.empty() || reference.empty() || !(options.cell_m > 0.0))
        return match;
    // both pictures on the world's lattice, cut around the window's middle
    const std::array<long long, 2> origin = cell_of(middle_of(window), options.cell_m);
    const ShiftSearch search =
        search_shifts(occupied_cells(make_picture(window, origin, options.cell_m)), make_picture(reference, origin, options.cell_m));
    if (!(search.best() > -1.0))
        return match;
    match.peak = search.best();
    match.second = second_best(search);
    match.common_cells = search.at(search.best_i, search.best_j).common_cells;
    match.shift = refined_shift(search) * options.cell_m;
    match.clear = !search.at_edge() && match.peak >= ground_pattern_min_peak && match.peak >= ground_pattern_clear_ratio * match.second &&
                  match.shift.norm() < ground_pattern_max_shift_m;
    return match;
}
