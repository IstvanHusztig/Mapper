// The cloud cut into cubes (per-term-probes 10.6g, design D37): the order of the points, which cubes a view sees and
// how many of a cube's points it draws.

#include "camera.h"
#include "cloud_cubes.h"
#include "picking.h"
#include "scene.h"
#include "serial_executor.h"

#include <doctest/doctest.h>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <random>
#include <set>

namespace
{
    constexpr float width = 1600.0f, height = 900.0f;
    constexpr double finest = 0.025;

    // a wall of points, this far apart, at x, from -half to half in y and z
    std::vector<Eigen::Vector3f> wall(float x, float half, float spacing)
    {
        std::vector<Eigen::Vector3f> points;
        for (float y = -half + spacing / 2; y < half; y += spacing)
            for (float z = -half + spacing / 2; z < half; z += spacing)
                points.emplace_back(x, y, z);
        return points;
    }

    // the levels of a wall's points as the overview has them: a coarser grid keeps fewer
    std::vector<std::uint8_t> wall_levels(const std::vector<Eigen::Vector3f> &points)
    {
        std::vector<SavedPoint> saved;
        for (const Eigen::Vector3f &p : points)
            saved.push_back({p, 0, 0, 0.0});
        return coarser_levels(saved, finest);
    }

    // a camera at the eye looking along x, z up
    Eigen::Matrix4f looking_along_x(const Eigen::Vector3f &eye)
    {
        Eigen::Matrix4f view = Eigen::Matrix4f::Identity();
        view.row(0) << 0, -1, 0, eye.y();
        view.row(1) << 0, 0, 1, -eye.z();
        view.row(2) << -1, 0, 0, eye.x();
        return Camera().projection(width, height) * view;
    }

    bool in_picture(const Eigen::Vector3f &p, const Eigen::Matrix4f &m)
    {
        const Eigen::Vector4f q = m * p.homogeneous();
        return q.w() > 0 && std::abs(q.x()) <= q.w() && std::abs(q.y()) <= q.w();
    }

    std::size_t points_of(const std::vector<PointRun> &runs)
    {
        return std::accumulate(runs.begin(), runs.end(), std::size_t{0}, [](std::size_t n, const PointRun &r) { return n + r.count; });
    }
}

TEST_CASE("cloud cubes: the passes hold every number once, and any first part of them is spread evenly")
{
    for (const std::uint32_t n : {0u, 1u, 2u, 15u, 16u, 17u, 255u, 256u, 257u, 5000u})
    {
        CAPTURE(n);
        std::vector<std::uint32_t> order = even_passes(n);
        REQUIRE(order.size() == n);
        std::sort(order.begin(), order.end());
        for (std::uint32_t k = 0; k < n; k++)
            REQUIRE(order[k] == k);
    }
    const std::vector<std::uint32_t> order = even_passes(5000);
    for (const std::size_t part : {20u, 100u, 700u, 3000u})
    {
        CAPTURE(part);
        std::vector<std::uint32_t> first(order.begin(), order.begin() + static_cast<std::ptrdiff_t>(part));
        std::sort(first.begin(), first.end());
        std::uint32_t widest = 5000 - first.back();
        for (std::size_t k = 1; k < first.size(); k++)
            widest = std::max(widest, first[k] - first[k - 1]);
        CHECK(widest <= 4.0 * 5000.0 / static_cast<double>(part)); // no hole: at most four times the mean step
    }
}

TEST_CASE("cloud cubes: every point stands once, in its cube, the points kept on the coarsest grids first")
{
    std::vector<Eigen::Vector3f> points;
    std::vector<std::uint8_t> levels;
    std::mt19937 rng(7);
    std::uniform_real_distribution<float> at(-9.0f, 9.0f);
    for (int i = 0; i < 20000; i++)
    {
        points.emplace_back(at(rng), at(rng), 0.2f * at(rng));
        levels.push_back(static_cast<std::uint8_t>(i % 10 == 9 ? 255 : i % 10)); // 255: on every grid
    }
    const CutCloud cut = cut_into_cubes(points, levels);
    REQUIRE(cut.order.size() == points.size());
    CHECK(std::set<std::uint32_t>(cut.order.begin(), cut.order.end()).size() == points.size());
    std::size_t next = 0;
    for (const CloudCube &cube : cut.cubes)
    {
        REQUIRE(cube.first == next); // one after the other
        next += cube.at[0];
        const std::uint64_t key = cloud_cube_key(points[cut.order[cube.first]]);
        for (std::uint32_t k = 0; k < cube.at[0]; k++)
        {
            const std::uint32_t p = cut.order[cube.first + k];
            REQUIRE(cloud_cube_key(points[p]) == key);
            REQUIRE(cube.box.contains(points[p]));
            const int level = std::min<int>(levels[p], coarser_grid_levels);
            REQUIRE(k < cube.at[static_cast<std::size_t>(level)]); // within the first points of its level,
            if (level < coarser_grid_levels)
                REQUIRE(k >= cube.at[static_cast<std::size_t>(level) + 1]); // after all of the coarser ones
        }
    }
    CHECK(next == points.size());
}

TEST_CASE("cloud cubes: a cube with a point in the picture is never left out, one behind or beside the view is")
{
    const Eigen::Vector3f eye(1.0f, 2.0f, 3.0f);
    const Eigen::Matrix4f m = looking_along_x(eye);
    const CubeView view(m, height, 1.0f);
    std::mt19937 rng(11);
    std::uniform_real_distribution<float> at(-40.0f, 40.0f), size(0.0f, 5.0f);
    std::size_t seen = 0, left_out = 0;
    for (int i = 0; i < 3000; i++)
    {
        const Eigen::Vector3f low = eye + Eigen::Vector3f(at(rng), at(rng), at(rng));
        const Eigen::AlignedBox3f box(low, Eigen::Vector3f(low + Eigen::Vector3f(size(rng), size(rng), size(rng))));
        bool inside = false;
        for (int k = 0; k < 60 && !inside; k++)
            inside = in_picture(box.sample(), m);
        if (inside)
            REQUIRE(view.sees(box));
        seen += view.sees(box) ? 1 : 0;
        left_out += view.sees(box) ? 0 : 1;
    }
    CHECK(seen > 100);
    CHECK(left_out > 1500);
    CHECK_FALSE(view.sees(Eigen::AlignedBox3f(eye - Eigen::Vector3f(9, 1, 1), eye - Eigen::Vector3f(5, -1, -1)))); // behind
    CHECK(view.sees(Eigen::AlignedBox3f(eye - Eigen::Vector3f(1, 1, 1), eye + Eigen::Vector3f(1, 1, 1))));          // around the camera
}

TEST_CASE("cloud cubes: two points at the wanted spacing are at most that many pixels apart anywhere in the picture")
{
    const Eigen::Vector3f eye(0.0f, 0.0f, 0.0f);
    const Eigen::Matrix4f m = looking_along_x(eye);
    const CubeView view(m, height, 1.5f);
    std::mt19937 rng(5);
    std::uniform_real_distribution<float> depth(5.0f, 80.0f), aside(-1.0f, 1.0f);
    for (int i = 0; i < 500; i++)
    {
        const float x = depth(rng);
        const Eigen::Vector3f low(x, aside(rng) * x, aside(rng) * 0.5f * x);
        const Eigen::AlignedBox3f box(low, Eigen::Vector3f(low + Eigen::Vector3f::Constant(4.0f)));
        const float spacing = static_cast<float>(view.spacing_m(box));
        REQUIRE(spacing > 0.0f);
        for (int k = 0; k < 20; k++)
        {
            const Eigen::Vector3f p = box.sample();
            if (!in_picture(p, m))
                continue;
            const auto a = pixel_of(p, m, width, height), b = pixel_of(p + Eigen::Vector3f(0, spacing, 0), m, width, height);
            REQUIRE(a);
            REQUIRE(b);
            CHECK((*b - *a).norm() <= 1.51f);
        }
    }
}

TEST_CASE("cloud cubes: the points drawn of a cube fall smoothly with the distance, all of them near the camera")
{
    const std::vector<Eigen::Vector3f> points = wall(1.0f, 1.9f, 0.025f);
    const CutCloud cut = cut_into_cubes(points, wall_levels(points), 8.0f);
    REQUIRE(!cut.cubes.empty());
    const CloudCube &cube = cut.cubes.front();
    CHECK(points_at_spacing(cube, finest, 0.0) == cube.at[0]);
    CHECK(points_at_spacing(cube, finest, finest) == cube.at[0]);
    CHECK(points_at_spacing(cube, finest, coarser_grid_m(finest, 3)) == doctest::Approx(cube.at[3]).epsilon(0.01));
    std::uint32_t before = cube.at[0];
    for (double spacing = finest; spacing < 3.0; spacing *= 1.02)
    {
        const std::uint32_t now = points_at_spacing(cube, finest, spacing);
        REQUIRE(now >= 1); // never gone
        REQUIRE(now <= before);
        CHECK(static_cast<double>(before - now) <= 0.1 * before + 1.0); // no jump
        before = now;
    }
    CHECK(before < cube.at[coarser_grid_levels]); // beyond the coarsest grid it goes on
}

TEST_CASE("cloud cubes: a chunk of the scene is drawn whole until it is cut, then by its distance; a change cuts it anew")
{
    SerialExecutor serial;
    Session session;
    const std::vector<Eigen::Vector3f> points = wall(0.0f, 3.0f, 0.025f);
    const std::vector<std::uint8_t> levels = wall_levels(points);
    for (std::size_t i = 0; i < points.size(); i++)
        session.add_point({points[i], 1.0f, 0.0f, 0.0f, levels[i]});
    REQUIRE(session.cloud().size() == 1);
    const auto drawn_from = [&](float x) {
        std::vector<PointRun> runs;
        drawn_runs(session.cloud()[0], CubeView(looking_along_x({x, 0.0f, 0.0f}), height, 1.0f), session.cloud_finest_m, runs);
        return points_of(runs);
    };
    CHECK(drawn_from(-100.0f) == points.size());
    const std::uint64_t revision = session.cloud()[0].revision;
    session.cut_cloud(serial);
    CHECK(session.cloud()[0].is_cut());
    CHECK(session.cloud()[0].revision == revision);
    CHECK(session.cloud()[0].points.size() == points.size());
    CHECK(drawn_from(-8.0f) == points.size()); // 0.025 m apart are more than a pixel there
    // at 100 m a pixel is 0.128 m: about one point of the wall per pixel
    const double pixels = std::pow(6.0 / (2.0 * 100.0 * std::tan(0.5236) / height), 2.0);
    CHECK(static_cast<double>(drawn_from(-100.0f)) > 0.7 * pixels);
    CHECK(static_cast<double>(drawn_from(-100.0f)) < 2.5 * pixels);
    CHECK(drawn_from(5.0f) == 0); // behind the camera
    session.add_point({Eigen::Vector3f::Zero(), 1.0f, 0.0f, 0.0f});
    CHECK_FALSE(session.cloud()[0].is_cut());
}

TEST_CASE("cloud cubes: an evenly thinned cloud keeps its own grid until the distance needs less")
{
    Session session;
    session.set_even_grid(0.10);
    CHECK(coarser_grid_m(session.cloud_finest_m, coarser_grid_levels) == doctest::Approx(0.10));
    const std::vector<Eigen::Vector3f> points = wall(0.0f, 1.9f, 0.10f);
    const CutCloud cut = cut_into_cubes(points, std::vector<std::uint8_t>(points.size(), 255), 8.0f);
    const CloudCube &cube = cut.cubes.front();
    CHECK(points_at_spacing(cube, session.cloud_finest_m, 0.099) == cube.at[0]);
    CHECK(points_at_spacing(cube, session.cloud_finest_m, 0.20) == doctest::Approx(0.25 * cube.at[0]).epsilon(0.05));
}

TEST_CASE("cloud cubes: a section's saved points are laid in cubes, none lost, and drawn by their distance beside the cloud")
{
    std::vector<SavedPoint> points;
    for (int y = 0; y < 300; y++)
        for (int z = 0; z < 300; z++) // a wall 3 m square, a point every 1 cm
        {
            const int number = 300 * y + z; // of the point, in its two 16-bit values
            points.push_back({{20.0f, 0.01f * static_cast<float>(y) - 1.5f, 0.01f * static_cast<float>(z) - 1.5f},
                              static_cast<std::uint16_t>(number & 0xFFFF), static_cast<std::uint16_t>(number >> 16), 1.0});
        }
    SectionCloud section;
    section.id = 7;
    section.to_s = 2.0f;
    std::vector<CloudCube> cubes = lay_in_cubes(points, section_finest_m);
    std::vector<bool> seen(90000, false);
    for (const SavedPoint &p : points)
    {
        seen[static_cast<std::size_t>(p.reflectivity) + (static_cast<std::size_t>(p.normalized) << 16)] = true;
        section.points.push_back({p.position, 0.0f, 1.0f});
    }
    CHECK(std::all_of(seen.begin(), seen.end(), [](bool s) { return s; }));
    section.set_cubes(std::move(cubes));
    Scene scene;
    scene.sessions.resize(1);
    scene.sessions[0].add_section(section);
    const auto drawn_from = [&](float x, bool cloud_shown) {
        std::size_t n = 0;
        for_each_drawn_run(scene, DrawnCloud{0, cloud_shown, 1.0f}, looking_along_x({x, 0.0f, 0.0f}), height, [&](const DrawnPart &part) {
            CHECK(part.section != nullptr);
            for (const PointRun &run : part.runs)
                n += run.count;
        });
        return n;
    };
    CHECK(drawn_from(18.0f, true) == 90000);  // 2 m away: every point
    CHECK(drawn_from(18.0f, false) == 90000); // the main cloud hidden: the section alone
    const std::size_t far = drawn_from(-60.0f, true);
    CHECK(far > 0);
    CHECK(far < 45000); // 80 m away
    CHECK(drawn_from(30.0f, true) == 0); // behind the camera
}

TEST_CASE("cloud cubes: while the view moves the spacing widens at once when the card is late, and comes back slowly")
{
    MovingSpacing s;
    s.measured(20.0, 1.0f); // in time: as at rest
    CHECK(s.px() == cloud_spacing_px);
    s.measured(132.0, 1.0f); // four times too slow: twice the spacing, but one late frame moves it by half at most
    CHECK(s.px() == doctest::Approx(1.5f));
    s.measured(132.0, 1.0f); // a frame drawn before the change says nothing new
    CHECK(s.px() == doctest::Approx(1.5f));
    s.measured(132.0 / 2.25, 1.5f); // the next one, still late: now the rest
    CHECK(s.px() == doctest::Approx(2.0f));
    s.measured(30.0, 2.0f); // just in time: kept
    CHECK(s.px() == doctest::Approx(2.0f));
    s.measured(15.0, 2.0f); // time left: a little back
    CHECK(s.px() < 2.0f);
    CHECK(s.px() > 1.9f);
    for (int k = 0; k < 100; k++)
        s.measured(5.0, s.px());
    CHECK(s.px() == cloud_spacing_px); // never denser than at rest
    for (int k = 0; k < 10; k++)
        s.measured(1000.0, s.px()); // a time that more spacing does not help: it ends at the widest
    CHECK(s.px() == MovingSpacing::widest_px);
    s.measured(0.0, 1.0f); // no time: nothing
    CHECK(s.px() == MovingSpacing::widest_px);
}
