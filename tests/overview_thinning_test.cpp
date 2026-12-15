// The overview thinned by shape (per-term-probes design D28, task 10.2a): design D28's known answers on made-up
// clouds, each of which can fail. Every surface is sampled densely with 1 cm of noise unless it says otherwise and
// reduced to one point per voxel of the finest grid, as the loader does.

#include <doctest/doctest.h>

#include "overview_thinning.h"
#include "serial_executor.h"
#include "tbb_executor.h"
#include "truth_statistics.h"

#include <Eigen/Geometry>

#include <algorithm>
#include <cmath>
#include <functional>
#include <vector>

namespace
{
    constexpr double pi = 3.14159265358979323846;
    const OverviewGrids grids{0.025, 0.10};

    struct Scene
    {
        std::vector<SavedPoint> points; // one per finest voxel
        std::vector<int> part;          // which surface each point came from
    };

    // the fine cloud: samples in time order, the first of each finest voxel kept
    struct Sampler
    {
        truth_stats::Rng rng{20261215};
        std::vector<SavedPoint> raw;
        std::vector<int> raw_part;
        double t = 0.0;

        void add(const Eigen::Vector3d &p, int part)
        {
            SavedPoint s;
            s.position = p.cast<float>();
            s.time_s = t;
            t += 1e-4;
            raw.push_back(s);
            raw_part.push_back(part);
        }

        // a rectangle of size a x b on the plane through `origin` spanned by u and v (unit, orthogonal), sampled every
        // `step`, with `noise` along the normal
        void plane(const Eigen::Vector3d &origin, const Eigen::Vector3d &u, const Eigen::Vector3d &v, double a, double b, int part,
                   double noise = 0.01, double step = 0.01)
        {
            const Eigen::Vector3d n = u.cross(v).normalized();
            for (double x = 0.0; x <= a; x += step)
                for (double y = 0.0; y <= b; y += step)
                    add(origin + (x + step * (rng.uniform() - 0.5)) * u + (y + step * (rng.uniform() - 0.5)) * v + noise * rng.normal() * n,
                        part);
        }

        Scene fine() const
        {
            Scene scene;
            VoxelThinning thin(grids.finest_m, raw.size() + 1);
            for (std::size_t i = 0; i < raw.size(); i++)
                if (thin.add(raw[i], scene.points))
                    scene.part.push_back(raw_part[i]);
            return scene;
        }
    };

    // an orthonormal pair spanning the plane with normal n
    std::pair<Eigen::Vector3d, Eigen::Vector3d> span(const Eigen::Vector3d &n)
    {
        const Eigen::Vector3d a = std::abs(n.x()) < 0.9 ? Eigen::Vector3d::UnitX() : Eigen::Vector3d::UnitY();
        const Eigen::Vector3d u = n.cross(a).normalized();
        return {u, n.cross(u).normalized()};
    }

    // the centroid of each cell's own points
    std::vector<Eigen::Vector3d> centroids(const Scene &scene, const OverviewCells &cells)
    {
        std::vector<Eigen::Vector3d> sum(cells.shapes.size(), Eigen::Vector3d::Zero());
        std::vector<double> count(cells.shapes.size(), 0.0);
        for (std::size_t i = 0; i < scene.points.size(); i++)
        {
            sum[cells.cell_of_point[i]] += scene.points[i].position.cast<double>();
            count[cells.cell_of_point[i]] += 1.0;
        }
        for (std::size_t c = 0; c < sum.size(); c++)
            sum[c] /= count[c];
        return sum;
    }

    // the cells whose own points all come from one part
    std::vector<int> part_of_cells(const Scene &scene, const OverviewCells &cells)
    {
        std::vector<int> part(cells.shapes.size(), -2);
        for (std::size_t i = 0; i < scene.points.size(); i++)
        {
            int &p = part[cells.cell_of_point[i]];
            p = p == -2 ? scene.part[i] : (p == scene.part[i] ? p : -1);
        }
        return part;
    }

    OverviewCells judge(const Scene &scene)
    {
        SerialExecutor serial;
        return judge_cells(scene.points, grids, OverviewShapeRule{}, serial);
    }

    Eigen::Vector3d direction(truth_stats::Rng &rng)
    {
        Eigen::Vector3d d(rng.normal(), rng.normal(), rng.normal());
        return d.normalized();
    }
}

TEST_CASE("overview thinning: a wall in 50 directions and at many places against the lattice is flat inside, one point a cell")
{
    truth_stats::Rng rng(7);
    std::vector<Eigen::Vector3d> normals = {Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitZ(), Eigen::Vector3d(1, 1, 0).normalized(),
                                            Eigen::Vector3d(1, 1, 1).normalized()};
    while (normals.size() < 50)
        normals.push_back(direction(rng));
    std::size_t walls = 0;
    for (std::size_t k = 0; k < normals.size(); k++)
    {
        // the first four also through a cell centre, on a cell boundary and through a corner of the lattice
        std::vector<Eigen::Vector3d> places = {Eigen::Vector3d(rng.uniform(), rng.uniform(), rng.uniform()) * 0.1};
        if (k < 4)
            places.insert(places.end(), {Eigen::Vector3d(0.05, 0.05, 0.05), Eigen::Vector3d(0.1, 0.1, 0.1), Eigen::Vector3d(0.0, 0.05, 0.1)});
        for (const Eigen::Vector3d &place : places)
        {
            const auto [u, v] = span(normals[k]);
            Sampler s;
            const double size = 2.0;
            s.plane(place - 0.5 * size * (u + v), u, v, size, size, 0);
            const Scene scene = s.fine();
            const OverviewCells cells = judge(scene);
            const std::vector<Eigen::Vector3d> at = centroids(scene, cells);
            std::size_t inside = 0, flat = 0;
            for (std::size_t c = 0; c < cells.shapes.size(); c++)
            {
                const Eigen::Vector3d d = at[c] - place;
                if (std::max(std::abs(d.dot(u)), std::abs(d.dot(v))) > 0.5 * size - 0.4)
                    continue; // the rim, more than its band
                inside++;
                flat += cells.shapes[c].kind == CellKind::Flat;
                const CellShape &sh = cells.shapes[c];
                if (sh.kind != CellKind::Flat && k < 6)
                    MESSAGE("wall cell: points " << sh.points << " thick " << sh.thickness_m << " spread " << sh.spread << " offset " << sh.offset
                                                 << " off " << sh.off_plane << " bend " << sh.bend_deg << " lift " << sh.lift_m << " kind "
                                                 << cell_kind_name(sh.kind));
            }
            INFO("normal " << normals[k].transpose() << ", place " << place.transpose());
            CHECK(inside > 100);
            CHECK(flat == inside);
            // one point a flat cell: the kept points inside are the cells inside
            SerialExecutor serial;
            const OverviewThinned thinned = thin_by_shape(scene.points, grids, 10000000, serial);
            CHECK(thinned.kept[static_cast<int>(CellKind::Flat)] == thinned.cells[static_cast<int>(CellKind::Flat)]);
            walls++;
        }
    }
    CHECK(walls == 50 + 12);
}

TEST_CASE("overview thinning: a plate is coarse inside and fine along its border")
{
    truth_stats::Rng rng(11);
    for (int k = 0; k < 6; k++)
    {
        const Eigen::Vector3d n = k == 0 ? Eigen::Vector3d::UnitZ() : direction(rng);
        const auto [u, v] = span(n);
        const Eigen::Vector3d corner = Eigen::Vector3d(rng.uniform(), rng.uniform(), rng.uniform()) * 0.1;
        Sampler s;
        s.plane(corner, u, v, 2.0, 2.0, 0);
        const Scene scene = s.fine();
        const OverviewCells cells = judge(scene);
        const std::vector<Eigen::Vector3d> at = centroids(scene, cells);
        std::size_t border = 0, border_detail = 0, deep = 0, deep_flat = 0;
        for (std::size_t c = 0; c < cells.shapes.size(); c++)
        {
            const Eigen::Vector3d d = at[c] - corner;
            const double x = d.dot(u), y = d.dot(v);
            const double inside = std::min({x, y, 2.0 - x, 2.0 - y}); // the centroid's depth inside the border
            if (inside < 0.03)
            {
                border++;
                border_detail += cells.shapes[c].kind == CellKind::Detail;
                const CellShape &sh = cells.shapes[c];
                if (sh.kind != CellKind::Detail)
                    MESSAGE("border cell depth " << inside << " x " << x << " y " << y << ": points " << sh.points << " thick " << sh.thickness_m
                                                 << " spread " << sh.spread << " offset " << sh.offset << " off " << sh.off_plane << " bend " << sh.bend_deg << " lift " << sh.lift_m);
            }
            else if (inside > 0.2)
            {
                deep++;
                deep_flat += cells.shapes[c].kind == CellKind::Flat;
            }
        }
        INFO("normal " << n.transpose());
        CHECK(border > 50);
        CHECK(border_detail == border); // the band reaches at least to here
        CHECK(deep_flat == deep);       // and no further than two cells
    }
}

TEST_CASE("overview thinning: a rail in front of a wall stays fine")
{
    for (const double gap : {0.3, 0.1})
    {
        Sampler s;
        s.plane(Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitZ(), 2.0, 2.0, 0);
        // a rail 3 cm thick along x, at 1 m height, `gap` in front of the wall (y)
        for (double x = 0.0; x <= 2.0; x += 0.005)
            for (int a = 0; a < 12; a++)
            {
                const double angle = 2.0 * pi * a / 12.0 + s.rng.uniform();
                s.add(Eigen::Vector3d(x, -gap + 0.015 * std::cos(angle), 1.0 + 0.015 * std::sin(angle)), 1);
            }
        const Scene scene = s.fine();
        const OverviewCells cells = judge(scene);
        const std::vector<int> part = part_of_cells(scene, cells);
        const std::vector<Eigen::Vector3d> at = centroids(scene, cells);
        std::size_t rail = 0, rail_detail = 0, rail_flat = 0, wall = 0, wall_flat = 0;
        for (std::size_t c = 0; c < cells.shapes.size(); c++)
        {
            if (part[c] == 1)
            {
                rail++;
                rail_detail += cells.shapes[c].kind == CellKind::Detail;
                rail_flat += cells.shapes[c].kind == CellKind::Flat;
            }
            else if (part[c] == 0 && std::min({at[c].x(), at[c].z(), 2.0 - at[c].x(), 2.0 - at[c].z()}) > 0.4)
            {
                wall++;
                wall_flat += cells.shapes[c].kind == CellKind::Flat;
            }
        }
        INFO("rail " << gap << " m in front");
        CHECK(rail > 10);
        CHECK(rail_flat == 0);
        if (gap == 0.3)
        {
            CHECK(rail_detail == rail);
            CHECK(wall_flat == wall); // the ball behind it does not reach the rail
        }
    }
}

TEST_CASE("overview thinning: a crease is fine on it and beside it, coarse from four cells away")
{
    truth_stats::Rng rng(13);
    for (const double fold_deg : {90.0, 135.0})
        for (int k = 0; k < 4; k++)
        {
            // two plates meeting along the line through `at` in direction `along`; the second turned by the fold's
            // complement about it
            const Eigen::Matrix3d turn = k == 0 ? Eigen::Matrix3d::Identity()
                                                : Eigen::AngleAxisd(rng.uniform() * pi, direction(rng)).toRotationMatrix();
            const Eigen::Vector3d along = turn * Eigen::Vector3d::UnitX();
            const Eigen::Vector3d away1 = turn * Eigen::Vector3d::UnitY();
            const double bend = (180.0 - fold_deg) * pi / 180.0;
            const Eigen::Vector3d away2 = Eigen::AngleAxisd(pi - bend, along).toRotationMatrix() * away1;
            const Eigen::Vector3d at = Eigen::Vector3d(rng.uniform(), rng.uniform(), rng.uniform()) * 0.1;
            Sampler s;
            s.plane(at, along, away1, 2.0, 1.2, 0);
            s.plane(at, along, away2, 2.0, 1.2, 1);
            const Scene scene = s.fine();
            const OverviewCells cells = judge(scene);
            const std::vector<Eigen::Vector3d> c_at = centroids(scene, cells);
            std::size_t near = 0, near_detail = 0, far = 0, far_flat = 0;
            for (std::size_t c = 0; c < cells.shapes.size(); c++)
            {
                const Eigen::Vector3d d = c_at[c] - at;
                const double x = d.dot(along);
                if (x < 0.4 || x > 1.6)
                    continue; // the plates' ends
                const double from_crease = (d - x * along).norm();
                if (from_crease <= 0.1)
                {
                    near++;
                    near_detail += cells.shapes[c].kind == CellKind::Detail;
                }
                else if (from_crease > 0.4 && from_crease < 0.8)
                {
                    far++;
                    far_flat += cells.shapes[c].kind == CellKind::Flat;
                }
            }
            INFO("fold " << fold_deg << " deg, placement " << k);
            CHECK(near > 10);
            CHECK(near_detail == near);
            CHECK(far_flat == far);
        }
}

TEST_CASE("overview thinning: noise, roughness, a doubled wall and curved faces")
{
    const auto wall_kinds = [](double noise, double gap, const Eigen::Vector3d &n)
    {
        const auto [u, v] = span(n);
        Sampler s;
        s.plane(Eigen::Vector3d(0.013, 0.027, 0.041), u, v, 2.0, 2.0, 0, noise);
        if (gap > 0.0)
            s.plane(Eigen::Vector3d(0.013, 0.027, 0.041) + gap * n, u, v, 2.0, 2.0, 1, noise);
        const Scene scene = s.fine();
        const OverviewCells cells = judge(scene);
        const std::vector<Eigen::Vector3d> at = centroids(scene, cells);
        std::array<std::size_t, 3> kinds{};
        for (std::size_t c = 0; c < cells.shapes.size(); c++)
        {
            const Eigen::Vector3d d = at[c] - Eigen::Vector3d(0.013, 0.027, 0.041);
            if (std::min({d.dot(u), d.dot(v), 2.0 - d.dot(u), 2.0 - d.dot(v)}) > 0.4)
            {
                kinds[static_cast<int>(cells.shapes[c].kind)]++;
                const CellShape &sh = cells.shapes[c];
                if (noise >= 0.05 && sh.kind == CellKind::Flat)
                    MESSAGE("rough flat cell: height " << d.dot(n) << " points " << sh.points << " thick " << sh.thickness_m << " spread "
                                                       << sh.spread << " offset " << sh.offset << " off " << sh.off_plane << " lift " << sh.lift_m);
            }
        }
        return kinds;
    };
    const Eigen::Vector3d oblique = Eigen::Vector3d(0.3, 0.5, 0.81).normalized();
    // 2 cm of noise: rough at most, never taken for a crease
    const auto noisy = wall_kinds(0.02, 0.0, oblique);
    CHECK(noisy[static_cast<int>(CellKind::Detail)] == 0);
    // a face with 5 cm of roughness: not on the coarsest
    CHECK(wall_kinds(0.05, 0.0, oblique)[static_cast<int>(CellKind::Flat)] == 0);
    // a doubled wall 8 cm apart, along the lattice and oblique: not on the coarsest
    for (const Eigen::Vector3d &n : {Eigen::Vector3d(Eigen::Vector3d::UnitY()), oblique})
    {
        const auto doubled = wall_kinds(0.01, 0.08, n);
        INFO("normal " << n.transpose());
        CHECK(doubled[static_cast<int>(CellKind::Flat)] == 0);
        CHECK(doubled[static_cast<int>(CellKind::Rough)] > 0);
    }
    // the limit, stated in D28: a gap of 3 cm reads as one wall
    const auto close = wall_kinds(0.01, 0.03, oblique);
    CHECK(close[static_cast<int>(CellKind::Flat)] > close[static_cast<int>(CellKind::Rough)] + close[static_cast<int>(CellKind::Detail)]);

    // a column of 0.3 m radius: mostly fine; a wall curved at 2 m: coarse inside
    for (const double radius : {0.3, 2.0})
    {
        Sampler s;
        const double arc = radius == 0.3 ? 2.0 * pi : 1.0;
        for (double a = 0.0; a < arc; a += 0.01 / radius)
            for (double z = 0.0; z <= 1.5; z += 0.01)
            {
                const double r = radius + 0.01 * s.rng.normal();
                s.add(Eigen::Vector3d(r * std::cos(a), r * std::sin(a), z + 0.01 * (s.rng.uniform() - 0.5)), 0);
            }
        const Scene scene = s.fine();
        const OverviewCells cells = judge(scene);
        const std::vector<Eigen::Vector3d> at = centroids(scene, cells);
        std::size_t inside = 0, flat = 0, detail = 0;
        for (std::size_t c = 0; c < cells.shapes.size(); c++)
        {
            const double a = std::atan2(at[c].y(), at[c].x());
            if (at[c].z() < 0.4 || at[c].z() > 1.1 || (radius == 2.0 && (a * radius < 0.4 || (arc - a) * radius < 0.4)))
                continue;
            inside++;
            flat += cells.shapes[c].kind == CellKind::Flat;
            detail += cells.shapes[c].kind == CellKind::Detail;
        }
        INFO("radius " << radius);
        REQUIRE(inside > 10);
        if (radius == 0.3)
            CHECK(2 * detail > inside);
        else
            CHECK(flat == inside);
    }
}

TEST_CASE("overview thinning: equal grids give the uniform thinning, point for point")
{
    Sampler s;
    s.plane(Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(), 1.0, 1.0, 0);
    s.plane(Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitZ(), 1.0, 1.0, 1);
    const Scene scene = s.fine();
    for (const double grid : {0.025, 0.05, 0.10})
    {
        std::vector<SavedPoint> uniform;
        VoxelThinning thin(grid, scene.points.size() + 1);
        for (const SavedPoint &p : scene.points)
            thin.add(p, uniform);
        SerialExecutor serial;
        const OverviewThinned by_shape = thin_by_shape(scene.points, OverviewGrids{grid, grid}, 10000000, serial);
        REQUIRE(by_shape.points.size() == uniform.size());
        for (std::size_t i = 0; i < uniform.size(); i++)
            CHECK(by_shape.points[i].time_s == uniform[i].time_s);
        CHECK_FALSE(by_shape.raised);
    }
}

TEST_CASE("overview thinning: over the cap the grids rise from the fine end, over the whole walk")
{
    // a floor and a rail above it, walked twice: the second visit's points come later
    Sampler s;
    for (int visit = 0; visit < 2; visit++)
    {
        s.plane(Eigen::Vector3d(visit * 3.0, 0.0, 0.0), Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(), 2.0, 2.0, 0);
        for (double x = 0.0; x <= 2.0; x += 0.005)
            s.add(Eigen::Vector3d(visit * 3.0 + x, 1.0, 1.0 + 0.01 * s.rng.normal()), 1);
    }
    const Scene scene = s.fine();
    SerialExecutor serial;
    const OverviewThinned free = thin_by_shape(scene.points, grids, 10000000, serial);
    CHECK_FALSE(free.raised);
    CHECK(free.grids_m == std::array<double, 3>{0.10, std::sqrt(0.025 * 0.10), 0.025});
    const std::size_t total = free.points.size();

    // a little over: only the finest grid rises
    const OverviewThinned little = thin_by_shape(scene.points, grids, total - 5, serial);
    CHECK(little.raised);
    CHECK(little.points.size() <= total - 5);
    CHECK(little.grids_m[static_cast<int>(CellKind::Detail)] > 0.025);
    CHECK(little.grids_m[static_cast<int>(CellKind::Flat)] == 0.10);

    // far over: every grid beyond the coarsest, and both visits keep points
    const OverviewThinned far = thin_by_shape(scene.points, grids, total / 20, serial);
    CHECK(far.points.size() <= total / 20);
    CHECK(far.points.size() > 0);
    CHECK(far.grids_m[0] == far.grids_m[2]);
    CHECK(far.grids_m[0] > 0.10);
    const double middle = scene.points.back().time_s / 2.0;
    CHECK(far.points.front().time_s < middle);
    CHECK(far.points.back().time_s > middle);
    for (std::size_t i = 1; i < far.points.size(); i++)
        CHECK(far.points[i].time_s > far.points[i - 1].time_s);

    CHECK(thin_by_shape(scene.points, grids, 0, serial).points.empty());
    const std::atomic<bool> cancel{true};
    CHECK_THROWS_WITH(thin_by_shape(scene.points, grids, 10, serial, &cancel), "reading the result was cancelled");
    CHECK_THROWS(thin_by_shape(scene.points, OverviewGrids{0.10, 0.05}, 10, serial));
}

TEST_CASE("overview thinning: the serial executor and the parallel one give the same points")
{
    // more than eight blocks of cells (judge_cells works in blocks of 4096; master review): a 30 x 10 m floor and
    // four oblique plates above it
    Sampler s;
    truth_stats::Rng rng(17);
    s.plane(Eigen::Vector3d::Zero(), Eigen::Vector3d::UnitX(), Eigen::Vector3d::UnitY(), 30.0, 10.0, 0, 0.01, 0.025);
    for (int k = 0; k < 4; k++)
    {
        const auto [u, v] = span(direction(rng));
        s.plane(Eigen::Vector3d(k * 3.0, 2.0, 1.0), u, v, 1.5, 1.5, k + 1);
    }
    const Scene scene = s.fine();
    REQUIRE(scene.points.size() > 8 * 4096);
    SerialExecutor serial;
    TbbExecutor parallel;
    const OverviewThinned a = thin_by_shape(scene.points, grids, 10000000, serial);
    const OverviewThinned b = thin_by_shape(scene.points, grids, 10000000, parallel);
    REQUIRE(a.points.size() == b.points.size());
    for (std::size_t i = 0; i < a.points.size(); i++)
        CHECK(a.points[i].time_s == b.points[i].time_s);
    CHECK(a.cells == b.cells);
    CHECK(a.cells[0] + a.cells[1] + a.cells[2] > 8 * 4096); // more than eight blocks
}
