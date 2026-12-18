// Which points of a cloud stand on a surface (per-term-probes 10.6l): the points that get a disc, the surface's
// direction and the spacing the disc's size comes from, on made-up walls, rails and scatter.

#include "cloud_surfaces.h"
#include "serial_executor.h"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <random>
#include <vector>

namespace
{
    const float pi = 3.14159265f;

    // the same on every platform
    struct Draw
    {
        std::mt19937 engine{7};
        float uniform() { return static_cast<float>(engine() / 4294967296.0); }
        float normal() { return std::sqrt(-2.0f * std::log(std::max(uniform(), 1e-7f))) * std::cos(2.0f * pi * uniform()); }
    };

    // a flat piece: from its corner along two directions at right angles
    struct Piece
    {
        Eigen::Vector3f corner, u, v;
        float side_u, side_v;
        Eigen::Vector3f normal() const { return u.cross(v); }
        // how far a place of it lies from its nearest end
        float from_end(float a, float b) const { return std::min({a, side_u - a, b, side_v - b}); }
    };

    Piece tilted(float side, const Eigen::Vector3f &corner = Eigen::Vector3f(3.1f, -2.2f, 0.7f))
    {
        const Eigen::Vector3f n = Eigen::Vector3f(0.6f, 0.64f, 0.48f).normalized();
        const Eigen::Vector3f u = n.cross(Eigen::Vector3f::UnitZ()).normalized();
        return {corner, u, n.cross(u), side, side};
    }

    struct Placed
    {
        Eigen::Vector3f position;
        float from_end;
    };

    // on a grid of this spacing
    std::vector<Placed> grid_points(const Piece &piece, float spacing)
    {
        std::vector<Placed> points;
        for (float a = spacing / 2; a < piece.side_u; a += spacing)
            for (float b = spacing / 2; b < piece.side_v; b += spacing)
                points.push_back({piece.corner + a * piece.u + b * piece.v, piece.from_end(a, b)});
        return points;
    }

    // anywhere on it, this many per square metre, scattered across it (1 sigma)
    std::vector<Placed> scattered_points(const Piece &piece, float per_m2, float across_m, Draw &draw)
    {
        std::vector<Placed> points;
        const int n = static_cast<int>(per_m2 * piece.side_u * piece.side_v);
        for (int k = 0; k < n; k++)
        {
            const float a = piece.side_u * draw.uniform(), b = piece.side_v * draw.uniform();
            points.push_back({piece.corner + a * piece.u + b * piece.v + across_m * draw.normal() * piece.normal(), piece.from_end(a, b)});
        }
        return points;
    }

    CloudSurfaces judged(const std::vector<std::vector<Placed>> &clouds, ParallelExecutor &executor)
    {
        CloudSurfaces surfaces;
        for (const std::vector<Placed> &cloud : clouds)
            for (const Placed &p : cloud)
                surfaces.add(p.position);
        surfaces.judge(executor);
        return surfaces;
    }

    CloudSurfaces judged(const std::vector<std::vector<Placed>> &clouds)
    {
        SerialExecutor serial;
        return judged(clouds, serial);
    }

    float angle_deg(const Eigen::Vector3f &a, const Eigen::Vector3f &b) { return std::acos(std::min(1.0f, std::abs(a.normalized().dot(b.normalized())))) * 180.0f / pi; }

    // what the points at least / less than this far from an end got
    struct Found
    {
        int points = 0, discs = 0;
        float worst_angle_deg = 0.0f, least_spacing_m = 1e9f, most_spacing_m = 0.0f;
        double share() const { return points ? static_cast<double>(discs) / points : 0.0; }
    };

    const float share = 0.71f; // of the spacing: the disc's size

    Found found(const CloudSurfaces &surfaces, const std::vector<Placed> &points, const Eigen::Vector3f &normal, float from, float to)
    {
        Found f;
        for (const Placed &p : points)
        {
            if (p.from_end < from || p.from_end >= to)
                continue;
            f.points++;
            const SurfacePoint s = surfaces.of(p.position);
            if (!has_disc(s, share))
                continue;
            f.discs++;
            f.worst_angle_deg = std::max(f.worst_angle_deg, angle_deg(surface_normal(s), normal));
            f.least_spacing_m = std::min(f.least_spacing_m, surface_spacing_m(s.spacing));
            f.most_spacing_m = std::max(f.most_spacing_m, surface_spacing_m(s.spacing));
        }
        return f;
    }

    // the indices in the opposite order
    struct BackwardExecutor : ParallelExecutor
    {
        void for_each_index(std::size_t n, const std::function<void(std::size_t)> &body) override
        {
            for (std::size_t i = n; i-- > 0;)
                body(i);
        }
    };
}

TEST_CASE("cloud surfaces: a direction in two bytes and a spacing in one come back")
{
    Draw draw;
    float worst = 0.0f;
    for (int k = 0; k < 2000; k++)
    {
        const Eigen::Vector3f n = Eigen::Vector3f(draw.normal(), draw.normal(), draw.normal()).normalized();
        SurfacePoint p;
        p.normal = octahedral(n);
        worst = std::max(worst, std::acos(std::min(1.0f, surface_normal(p).dot(n))) * 180.0f / pi);
    }
    CHECK(worst < 1.5f);
    for (const Eigen::Vector3f &axis : {Eigen::Vector3f(1, 0, 0), Eigen::Vector3f(0, -1, 0), Eigen::Vector3f(0, 0, 1), Eigen::Vector3f(0, 0, -1)})
    {
        SurfacePoint p;
        p.normal = octahedral(axis);
        CHECK(surface_normal(p).dot(axis) > 0.999f);
    }
    for (const double spacing : {0.002, 0.0138, 0.0345, 0.138, 1.0})
        CHECK(surface_spacing_m(surface_spacing_code(spacing)) == doctest::Approx(spacing).epsilon(0.02));
    CHECK(surface_spacing_code(0.0) == 0);
    CHECK(surface_spacing_m(0) == 0.0f);
    CHECK(surface_spacing_code(1e-9) == 1); // never "no surface" for one that has a spacing
    // the numbers the cloud's disc shader reads the codes with (renderer.cpp): 0.001 * exp2((code - 1) / 20), 0.002, 255
    CHECK(surface_spacing_m(1) == doctest::Approx(0.001));
    CHECK(surface_spacing_m(21) == doctest::Approx(0.002));
    CHECK(surface_spacing_m(255) == doctest::Approx(0.001 * std::exp2(254.0 / 20.0)));
    CHECK(surface_end_step_m == 0.002f);
    CHECK(surface_no_end == 255);

    // a disc only on a surface, and only where it does not reach beyond the surface's end
    SurfacePoint p;
    CHECK_FALSE(has_disc(p, 0.71f));
    p.spacing = surface_spacing_code(0.0345);
    p.end = surface_no_end;
    CHECK(has_disc(p, 0.71f));
    p.end = 10; // 2 cm to the end, a disc of 2.4 cm
    CHECK_FALSE(has_disc(p, 0.71f));
    CHECK(has_disc(p, 0.5f)); // one of 1.7 cm
}

TEST_CASE("cloud surfaces: a wall's points get discs in the wall, sized by their spacing, and none where it ends")
{
    const Piece wall = tilted(1.0f);
    const std::vector<Placed> points = grid_points(wall, 0.025f);
    const CloudSurfaces surfaces = judged({points});
    const Found inside = found(surfaces, points, wall.normal(), 0.06f, 1e9f);
    CHECK(inside.points > 1000);
    CHECK(inside.share() == 1.0);
    CHECK(inside.worst_angle_deg < 2.0f);
    // 1600 points per square metre: 1.38 / 40 = 3.45 cm
    CHECK(inside.least_spacing_m > 0.0345f * 0.85f);
    CHECK(inside.most_spacing_m < 0.0345f * 1.15f);
    // a disc of 0.71 of the spacing (2.4 cm) at a point nearer to the end than that would reach beyond it
    CHECK(found(surfaces, points, wall.normal(), 0.0f, 0.0125f).share() < 0.05);
    CHECK(surfaces.counts()[0].margin > 0);
    CHECK(surfaces.counts()[0].surface > surfaces.counts()[0].margin);
}

TEST_CASE("cloud surfaces: a wall as a recording gives it, a centimetre thick and unevenly filled")
{
    Draw draw;
    const Piece wall = tilted(1.2f);
    const std::vector<Placed> points = scattered_points(wall, 3000.0f, 0.01f, draw);
    const CloudSurfaces surfaces = judged({points});
    const Found inside = found(surfaces, points, wall.normal(), 0.10f, 1e9f);
    CHECK(inside.share() > 0.98);
    CHECK(inside.worst_angle_deg < 12.0f);
    // 1.38 / sqrt(3000) = 2.5 cm
    CHECK(inside.least_spacing_m > 0.0252f * 0.7f);
    CHECK(inside.most_spacing_m < 0.0252f * 1.4f);
}

TEST_CASE("cloud surfaces: scatter, a rail and a narrow strip stay points")
{
    Draw draw;
    std::vector<Placed> scatter; // leaves: anywhere in a cubic metre
    for (int k = 0; k < 20000; k++)
        scatter.push_back({Eigen::Vector3f(10.0f + draw.uniform(), draw.uniform(), draw.uniform()), 1.0f});
    std::vector<Placed> rail; // along a line, a centimetre thick
    for (float x = 0.0f; x < 2.0f; x += 0.01f)
        rail.push_back({Eigen::Vector3f(x, 5.0f + 0.005f * draw.normal(), 1.0f + 0.005f * draw.normal()), 1.0f});
    const std::vector<Placed> strip = grid_points({Eigen::Vector3f(0.0f, 8.0f, 0.0f), Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitZ(), 2.0f, 0.04f}, 0.01f);
    const CloudSurfaces surfaces = judged({scatter, rail, strip});
    CHECK(found(surfaces, scatter, Eigen::Vector3f::UnitZ(), 0.0f, 1e9f).share() < 0.01);
    CHECK(found(surfaces, rail, Eigen::Vector3f::UnitZ(), 0.0f, 1e9f).discs == 0);
    CHECK(found(surfaces, strip, Eigen::Vector3f::UnitY(), 0.0f, 1e9f).discs == 0);
}

TEST_CASE("cloud surfaces: a flat wall thinned to 10 cm is told from the larger cells")
{
    const Piece wall = tilted(4.0f);
    const std::vector<Placed> points = grid_points(wall, 0.10f);
    const CloudSurfaces surfaces = judged({points});
    CHECK(surfaces.counts()[0].judged == 0); // a block of 15 cm holds too few of them
    const Found inside = found(surfaces, points, wall.normal(), 0.5f, 1e9f);
    CHECK(inside.points > 500);
    CHECK(inside.share() == 1.0);
    CHECK(inside.worst_angle_deg < 2.0f);
    CHECK(inside.least_spacing_m > 0.138f * 0.85f);
    CHECK(inside.most_spacing_m < 0.138f * 1.15f);
}

TEST_CASE("cloud surfaces: two walls 3 cm apart both get discs along them, a corner's walls each their own")
{
    Piece front = tilted(1.0f);
    Piece behind = front;
    behind.corner += 0.03f * front.normal() + 0.011f * front.u + 0.007f * front.v;
    const std::vector<Placed> a = grid_points(front, 0.025f), b = grid_points(behind, 0.025f);
    const CloudSurfaces doubled = judged({a, b});
    for (const std::vector<Placed> *layer : {&a, &b})
    {
        const Found inside = found(doubled, *layer, front.normal(), 0.10f, 1e9f);
        CHECK(inside.share() == 1.0); // every point of either layer, where it stands
        CHECK(inside.worst_angle_deg < 6.0f);
    }

    const Piece floor{Eigen::Vector3f(20.0f, 0.0f, 0.0f), Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitY(), 1.0f, 1.0f};
    const Piece side{Eigen::Vector3f(20.0f, 0.0f, 0.0f), Eigen::Vector3f::UnitX(), Eigen::Vector3f::UnitZ(), 1.0f, 1.0f};
    const std::vector<Placed> on_floor = grid_points(floor, 0.025f), on_side = grid_points(side, 0.025f);
    const CloudSurfaces corner = judged({on_floor, on_side});
    const Found f = found(corner, on_floor, Eigen::Vector3f::UnitZ(), 0.12f, 1e9f), s = found(corner, on_side, Eigen::Vector3f::UnitY(), 0.12f, 1e9f);
    CHECK(f.share() == 1.0);
    CHECK(s.share() == 1.0);
    CHECK(f.worst_angle_deg < 3.0f);
    CHECK(s.worst_angle_deg < 3.0f);
}

TEST_CASE("cloud surfaces: a cloud judged from one point in four gives the whole cloud's spacing")
{
    const Piece wall = tilted(1.0f);
    const std::vector<Placed> points = grid_points(wall, 0.0125f);
    Draw draw;
    CloudSurfaces surfaces(CloudSurfaceRule(), 4.0);
    for (const Placed &p : points)
        if (draw.uniform() < 0.25f)
            surfaces.add(p.position);
    SerialExecutor serial;
    surfaces.judge(serial);
    const Found inside = found(surfaces, points, wall.normal(), 0.10f, 1e9f);
    CHECK(inside.share() > 0.98);
    // 6400 points per square metre: 1.38 / 80 = 1.7 cm
    CHECK(inside.least_spacing_m > 0.01725f * 0.7f);
    CHECK(inside.most_spacing_m < 0.01725f * 1.4f);
    CHECK(surfaces.bytes() > 0);
}

TEST_CASE("cloud surfaces: the same whatever order the cells are judged in")
{
    Draw draw;
    const std::vector<Placed> points = scattered_points(tilted(1.0f), 3000.0f, 0.01f, draw);
    BackwardExecutor backward;
    const CloudSurfaces one = judged({points}), other = judged({points}, backward);
    int different = 0;
    for (const Placed &p : points)
        different += one.of(p.position) == other.of(p.position) ? 0 : 1;
    CHECK(different == 0);
}
