#include "overview_thinning.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <stdexcept>
#include <unordered_map>
#include <unordered_set>

namespace
{
    constexpr double pi = 3.14159265358979323846;

    void check_cancel(const std::atomic<bool> *cancel)
    {
        if (cancel && cancel->load())
            throw std::runtime_error("reading the result was cancelled");
    }

    std::int64_t cell_of(double v, double grid_m) { return static_cast<std::int64_t>(std::floor(v / grid_m)); }

    // the cells' integer coordinates, their points grouped by cell (counting sort), and a lookup by key
    struct CellIndex
    {
        std::vector<std::array<std::int64_t, 3>> coords;
        std::vector<std::uint32_t> start; // into members, one more than there are cells
        std::vector<std::uint32_t> members;
        std::unordered_map<std::uint64_t, std::uint32_t> of_key;

        std::int64_t find(std::int64_t x, std::int64_t y, std::int64_t z) const
        {
            const auto it = of_key.find(voxel_key(x, y, z));
            return it == of_key.end() ? -1 : static_cast<std::int64_t>(it->second);
        }
    };

    CellIndex index_cells(const std::vector<SavedPoint> &fine, double cell_m, OverviewCells &cells)
    {
        CellIndex index;
        cells.cell_of_point.resize(fine.size());
        for (std::size_t i = 0; i < fine.size(); i++)
        {
            const Eigen::Vector3f &p = fine[i].position;
            const std::int64_t x = cell_of(p.x(), cell_m), y = cell_of(p.y(), cell_m), z = cell_of(p.z(), cell_m);
            const std::uint64_t key = voxel_key(x, y, z);
            const auto [it, added] = index.of_key.emplace(key, static_cast<std::uint32_t>(index.coords.size()));
            if (added)
            {
                index.coords.push_back({x, y, z});
                cells.keys.push_back(key);
            }
            cells.cell_of_point[i] = it->second;
        }
        const std::size_t n = index.coords.size();
        index.start.assign(n + 1, 0);
        for (const std::uint32_t c : cells.cell_of_point)
            index.start[c + 1]++;
        for (std::size_t c = 0; c < n; c++)
            index.start[c + 1] += index.start[c];
        index.members.resize(fine.size());
        std::vector<std::uint32_t> next(index.start.begin(), index.start.end() - 1);
        for (std::size_t i = 0; i < fine.size(); i++)
            index.members[next[cells.cell_of_point[i]]++] = static_cast<std::uint32_t>(i);
        return index;
    }

    // a cell's ball: its own points' centroid, the fine points within the radius of it, and what they measure
    CellShape measure_cell(std::size_t c, const std::vector<SavedPoint> &fine, const CellIndex &index, double cell_m, double radius_m,
                           const OverviewShapeRule &rule, Eigen::Vector3d &normal)
    {
        Eigen::Vector3d centre = Eigen::Vector3d::Zero();
        for (std::uint32_t k = index.start[c]; k < index.start[c + 1]; k++)
            centre += fine[index.members[k]].position.cast<double>();
        centre /= static_cast<double>(index.start[c + 1] - index.start[c]);

        std::vector<Eigen::Vector3d> ball;
        const double r2 = radius_m * radius_m;
        const std::int64_t x0 = cell_of(centre.x() - radius_m, cell_m), x1 = cell_of(centre.x() + radius_m, cell_m);
        const std::int64_t y0 = cell_of(centre.y() - radius_m, cell_m), y1 = cell_of(centre.y() + radius_m, cell_m);
        const std::int64_t z0 = cell_of(centre.z() - radius_m, cell_m), z1 = cell_of(centre.z() + radius_m, cell_m);
        for (std::int64_t x = x0; x <= x1; x++)
            for (std::int64_t y = y0; y <= y1; y++)
                for (std::int64_t z = z0; z <= z1; z++)
                {
                    const std::int64_t other = index.find(x, y, z);
                    if (other < 0)
                        continue;
                    for (std::uint32_t k = index.start[other]; k < index.start[other + 1]; k++)
                    {
                        const Eigen::Vector3d p = fine[index.members[k]].position.cast<double>();
                        if ((p - centre).squaredNorm() <= r2)
                            ball.push_back(p);
                    }
                }

        CellShape shape;
        shape.points = ball.size();
        normal = Eigen::Vector3d::UnitZ();
        if (ball.size() < 3)
            return shape;
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (const Eigen::Vector3d &p : ball)
            mean += p;
        mean /= static_cast<double>(ball.size());
        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (const Eigen::Vector3d &p : ball)
            cov += (p - mean) * (p - mean).transpose();
        cov /= static_cast<double>(ball.size());
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
        const Eigen::Vector3d values = eig.eigenvalues(); // ascending
        normal = eig.eigenvectors().col(0);
        shape.thickness_m = std::sqrt(std::max(values(0), 0.0));
        shape.spread = std::sqrt(std::max(values(1), 0.0)) / radius_m;
        const Eigen::Vector3d d = mean - centre;
        shape.offset = (d - normal.dot(d) * normal).norm() / radius_m;
        // a cell of outliers off a rough face: its ball sees the thin tail of the scatter, but lies off its plane
        shape.lift_m = std::abs(normal.dot(d));
        std::size_t off = 0;
        for (const Eigen::Vector3d &p : ball)
            if (std::abs(normal.dot(p - mean)) > 2.0 * rule.flat_limit_m)
                off++;
        shape.off_plane = static_cast<double>(off) / static_cast<double>(ball.size());
        const bool filled = shape.points >= rule.min_points && shape.spread >= rule.min_spread && shape.offset <= rule.max_offset;
        shape.has_plane = filled && shape.thickness_m <= 2.0 * rule.flat_limit_m;
        return shape;
    }

    // one point per voxel of each kind's grid, in the fine cloud's order; kinds on the same grid share its voxels
    std::vector<SavedPoint> thin_on(const std::vector<SavedPoint> &fine, const OverviewCells &cells, const std::array<double, 3> &grids,
                                    std::array<std::size_t, 3> &kept)
    {
        std::map<double, std::unordered_set<std::uint64_t>> voxels;
        kept = {};
        std::vector<SavedPoint> out;
        for (std::size_t i = 0; i < fine.size(); i++)
        {
            const int kind = static_cast<int>(cells.shapes[cells.cell_of_point[i]].kind);
            const double grid = grids[kind];
            if (voxels[grid].insert(voxel_key(fine[i].position, grid)).second)
            {
                out.push_back(fine[i]);
                kept[kind]++;
            }
        }
        return out;
    }
}

OverviewCells judge_cells(const std::vector<SavedPoint> &fine, const OverviewGrids &grids, const OverviewShapeRule &rule,
                          ParallelExecutor &parallel, const std::atomic<bool> *cancel)
{
    OverviewCells cells;
    const double cell_m = grids.coarsest_m;
    const double radius_m = std::max(rule.ball_cells * grids.coarsest_m, rule.ball_finest * grids.finest_m);
    const CellIndex index = index_cells(fine, cell_m, cells);
    const std::size_t n = index.coords.size();
    cells.shapes.resize(n);
    std::vector<Eigen::Vector3d> normals(n, Eigen::Vector3d::UnitZ());
    check_cancel(cancel);

    // each cell on its own, in blocks
    constexpr std::size_t block = 4096;
    const std::size_t blocks = (n + block - 1) / block;
    parallel.for_each_index(blocks, [&](std::size_t b) {
        check_cancel(cancel);
        for (std::size_t c = b * block; c < std::min(n, (b + 1) * block); c++)
            cells.shapes[c] = measure_cell(c, fine, index, cell_m, radius_m, rule, normals[c]);
    });
    check_cancel(cancel);

    // the bend against the neighbours that have a plane, then the kind
    const double straight = std::cos(rule.max_bend_deg * pi / 180.0);
    parallel.for_each_index(blocks, [&](std::size_t b) {
        for (std::size_t c = b * block; c < std::min(n, (b + 1) * block); c++)
        {
            CellShape &shape = cells.shapes[c];
            double least_cos = 1.0;
            if (shape.has_plane)
            {
                const auto &[x, y, z] = index.coords[c];
                for (std::int64_t dx = -1; dx <= 1; dx++)
                    for (std::int64_t dy = -1; dy <= 1; dy++)
                        for (std::int64_t dz = -1; dz <= 1; dz++)
                        {
                            if (dx == 0 && dy == 0 && dz == 0)
                                continue;
                            const std::int64_t other = index.find(x + dx, y + dy, z + dz);
                            if (other >= 0 && cells.shapes[other].has_plane)
                                least_cos = std::min(least_cos, std::abs(normals[c].dot(normals[other])));
                        }
            }
            shape.bend_deg = std::acos(std::min(1.0, least_cos)) * 180.0 / pi;
            const bool filled = shape.points >= rule.min_points && shape.spread >= rule.min_spread && shape.offset <= rule.max_offset;
            const bool straight_cell = least_cos >= straight;
            if (filled && straight_cell && shape.lift_m <= 2.0 * rule.flat_limit_m && shape.thickness_m <= rule.flat_limit_m &&
                shape.off_plane <= rule.off_plane_flat)
                shape.kind = CellKind::Flat;
            else if (filled && straight_cell && shape.thickness_m <= 2.0 * rule.flat_limit_m &&
                     shape.off_plane <= rule.off_plane_rough)
                shape.kind = CellKind::Rough;
            else
                shape.kind = CellKind::Detail;
        }
    });
    return cells;
}

OverviewThinned thin_by_shape(const std::vector<SavedPoint> &fine, const OverviewGrids &grids, std::size_t max_points,
                              ParallelExecutor &parallel, const std::atomic<bool> *cancel, const OverviewShapeRule &rule)
{
    if (!(grids.finest_m > 0.0) || !(grids.coarsest_m >= grids.finest_m))
        throw std::invalid_argument("the overview's grids: the finest must be positive and not coarser than the coarsest");
    OverviewThinned result;
    if (fine.empty() || max_points == 0)
        return result;
    OverviewCells cells;
    if (grids.finest_m == grids.coarsest_m)
    {
        // one even grid: nothing to judge (the loader's time of before)
        result.judged = false;
        cells.shapes.assign(1, CellShape{});
        cells.shapes[0].kind = CellKind::Flat;
        cells.cell_of_point.assign(fine.size(), 0);
    }
    else
    {
        cells = judge_cells(fine, grids, rule, parallel, cancel);
        for (const CellShape &s : cells.shapes)
        {
            result.cells[static_cast<int>(s.kind)]++;
            const bool filled = s.points >= rule.min_points && s.spread >= rule.min_spread && s.offset <= rule.max_offset;
            if (filled)
                result.thickness_mm[std::min<std::size_t>(100, static_cast<std::size_t>(s.thickness_m * 1000.0))]++;
            if (s.kind == CellKind::Detail)
            {
                const int why = s.points < rule.min_points       ? 0
                                : s.spread < rule.min_spread     ? 1
                                : s.offset > rule.max_offset     ? 2
                                : s.bend_deg > rule.max_bend_deg ? 3
                                : s.thickness_m > 2.0 * rule.flat_limit_m ? 4
                                                                          : 5;
                result.detail_because[why]++;
            }
            else if (s.kind == CellKind::Rough)
                result.rough_because[s.thickness_m > rule.flat_limit_m ? 0 : s.lift_m > 2.0 * rule.flat_limit_m ? 1 : 2]++;
        }
    }

    std::array<double, 3> g{};
    g[static_cast<int>(CellKind::Flat)] = grids.coarsest_m;
    g[static_cast<int>(CellKind::Rough)] = std::sqrt(grids.finest_m * grids.coarsest_m);
    g[static_cast<int>(CellKind::Detail)] = grids.finest_m;
    if (grids.finest_m == grids.coarsest_m)
        g.fill(grids.finest_m); // the uniform grid exactly, not a rounded halfway
    result.points = thin_on(fine, cells, g, result.kept);

    // over the cap: the finest grid in use grows by 1.25 a step, taking a kind along once it reaches that kind's grid;
    // beyond the coarsest, all of them
    while (result.points.size() > max_points)
    {
        check_cancel(cancel);
        const double least = *std::min_element(g.begin(), g.end());
        double next = std::numeric_limits<double>::infinity();
        for (const double v : g)
            if (v > least)
                next = std::min(next, v);
        const double raised = std::min(least * 1.25, next);
        for (double &v : g)
            if (v == least)
                v = raised;
        result.raised = true;
        result.points = thin_on(fine, cells, g, result.kept);
    }
    result.grids_m = g;
    return result;
}

std::string describe_overview(const OverviewThinned &t)
{
    std::string s;
    for (int k = 0; k < 3; k++)
        s += std::string(k ? ", " : "") + cell_kind_name(static_cast<CellKind>(k)) + " " + std::to_string(t.cells[k]) + " cells " +
             std::to_string(t.kept[k]) + " points";
    if (!t.judged)
        return s + " (equal grids: not judged)";
    const char *detail[] = {"few points", "not spread", "off centre", "bent", "thick", "off the plane"};
    s += "; detail for";
    for (int i = 0; i < 6; i++)
        s += std::string(i ? "," : "") + " " + detail[i] + " " + std::to_string(t.detail_because[i]);
    const char *rough[] = {"thick", "lifted", "off the plane"};
    s += "; rough for";
    for (int i = 0; i < 3; i++)
        s += std::string(i ? "," : "") + " " + rough[i] + " " + std::to_string(t.rough_because[i]);
    std::size_t total = 0;
    for (const std::size_t n : t.thickness_mm)
        total += n;
    s += "; thickness of the filled balls (mm) at";
    for (const double q : {0.1, 0.25, 0.5, 0.75, 0.9})
    {
        std::size_t seen = 0, mm = 0;
        while (mm < 100 && seen + t.thickness_mm[mm] < q * static_cast<double>(total))
            seen += t.thickness_mm[mm++];
        s += " " + std::to_string(static_cast<int>(q * 100)) + "% " + std::to_string(mm);
    }
    return s;
}

const char *cell_kind_name(CellKind kind)
{
    switch (kind)
    {
    case CellKind::Flat:
        return "flat";
    case CellKind::Rough:
        return "rough";
    case CellKind::Detail:
        return "detail";
    }
    return "?";
}

std::vector<double> overview_rule_values(const OverviewShapeRule &r)
{
    return {r.flat_limit_m,   r.ball_cells,      r.ball_finest,     static_cast<double>(r.min_points), r.min_spread,
            r.max_offset,     r.off_plane_flat,  r.off_plane_rough, r.max_bend_deg};
}

double coarser_grid_m(double finest_m, int level)
{
    return finest_m * std::pow(1.5, level);
}

std::vector<std::uint8_t> coarser_levels(const std::vector<SavedPoint> &points, double finest_m, const std::atomic<bool> *cancel)
{
    std::vector<std::uint8_t> level(points.size(), 0);
    std::vector<std::uint32_t> kept(points.size());
    for (std::size_t i = 0; i < points.size(); i++)
        kept[i] = static_cast<std::uint32_t>(i);
    for (int l = 1; l <= coarser_grid_levels && !kept.empty(); l++)
    {
        const double grid = coarser_grid_m(finest_m, l);
        std::unordered_set<std::uint64_t> voxels;
        voxels.reserve(kept.size());
        std::vector<std::uint32_t> next;
        next.reserve(kept.size());
        for (std::size_t k = 0; k < kept.size(); k++)
        {
            if (k % 65536 == 0)
                check_cancel(cancel);
            const std::uint32_t i = kept[k];
            if (voxels.insert(voxel_key(points[i].position, grid)).second)
            {
                level[i] = static_cast<std::uint8_t>(l);
                next.push_back(i);
            }
        }
        kept.swap(next);
    }
    return level;
}
