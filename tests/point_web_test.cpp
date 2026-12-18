// The web between neighbouring points (per-term-probes 10.6l, a test round): which points the Gabriel rule joins.

#include "point_web.h"
#include "serial_executor.h"

#include <doctest/doctest.h>

#include <algorithm>
#include <set>
#include <utility>
#include <vector>

namespace
{
    std::set<std::pair<std::uint32_t, std::uint32_t>> lines_of(const std::vector<Eigen::Vector3f> &points, double grid_m)
    {
        SerialExecutor serial;
        const std::vector<std::uint32_t> web = gabriel_web(points, grid_m, serial);
        REQUIRE(web.size() % 2 == 0);
        std::set<std::pair<std::uint32_t, std::uint32_t>> lines;
        for (std::size_t k = 0; k < web.size(); k += 2)
            lines.insert({std::min(web[k], web[k + 1]), std::max(web[k], web[k + 1])});
        CHECK(lines.size() == web.size() / 2); // none twice
        return lines;
    }
}

TEST_CASE("point web: neighbours are joined, not across a point between them or a gap wider than two steps")
{
    const std::vector<Eigen::Vector3f> row = {{0.0f, 0.0f, 0.0f}, {0.02f, 0.0f, 0.0f}, {0.04f, 0.001f, 0.0f}, {0.12f, 0.0f, 0.0f}};
    const auto lines = lines_of(row, 0.025);
    CHECK(lines.contains({0, 1}));
    CHECK(lines.contains({1, 2}));
    CHECK_FALSE(lines.contains({0, 2})); // 1 lies between them
    CHECK(lines.size() == 2);            // 3 stands 8 cm off: alone
}

TEST_CASE("point web: a surface's points get a mesh of their nearest neighbours")
{
    // a slanted lattice on a tilted plane: steps a and b, their short diagonal b - a, never the long one a + b
    const float step = 0.025f;
    const Eigen::Vector3f a = Eigen::Vector3f(1.0f, 0.0f, 0.2f).normalized() * step, b = (Eigen::Vector3f(0.3f, 1.0f, 0.1f).normalized() * step);
    const int n = 12;
    std::vector<Eigen::Vector3f> points;
    for (int i = 0; i < n; i++)
        for (int j = 0; j < n; j++)
            points.push_back(Eigen::Vector3f(1.0f, -2.0f, 0.5f) + static_cast<float>(i) * a + static_cast<float>(j) * b);
    const auto at = [&](int i, int j) { return static_cast<std::uint32_t>(i * n + j); };
    const auto lines = lines_of(points, 0.025);
    const auto joined = [&](std::uint32_t p, std::uint32_t q) { return lines.contains({std::min(p, q), std::max(p, q)}); };
    for (int i = 1; i + 1 < n; i++)
        for (int j = 1; j + 1 < n; j++)
        {
            CHECK(joined(at(i, j), at(i + 1, j)));
            CHECK(joined(at(i, j), at(i, j + 1)));
            CHECK(joined(at(i, j), at(i - 1, j + 1)));
            CHECK_FALSE(joined(at(i, j), at(i + 1, j + 1)));
        }
    CHECK(lines.size() == static_cast<std::size_t>(2 * n * (n - 1) + (n - 1) * (n - 1))); // three a point inside, no more
    for (const auto &[p, q] : lines)
        CHECK((points[p] - points[q]).norm() <= 0.05f);
}

TEST_CASE("point web: stopped, it gives no lines")
{
    SerialExecutor serial;
    std::vector<Eigen::Vector3f> points;
    for (int i = 0; i < 100; i++)
        points.push_back(Eigen::Vector3f(0.02f * static_cast<float>(i), 0.0f, 0.0f));
    CHECK(gabriel_web(points, 0.025, serial).size() == 2 * 99);
    CHECK(gabriel_web(points, 0.025, serial, [] { return true; }).empty());
}

TEST_CASE("point web: the lines up to a length, in their order")
{
    const std::vector<Eigen::Vector3f> points = {{0.0f, 0.0f, 0.0f}, {0.037f, 0.0f, 0.0f}, {0.037f, 0.0125f, 0.0f}, {0.0f, 0.025f, 0.0f}};
    const std::vector<std::uint32_t> lines = {0, 1, 1, 2, 0, 3}; // 1.48, 0.5 and 1 grid steps
    const std::vector<std::uint8_t> lengths = web_line_lengths(points, lines, 0.025);
    CHECK(lengths == std::vector<std::uint8_t>{148, 50, 100});
    CHECK(web_lines_up_to(lines, lengths, 2.0) == lines);
    CHECK(web_lines_up_to(lines, lengths, 1.0) == std::vector<std::uint32_t>{1, 2, 0, 3});
    CHECK(web_lines_up_to(lines, lengths, 0.5) == std::vector<std::uint32_t>{1, 2});
    CHECK(web_lines_up_to(lines, lengths, 0.4).empty());
}

TEST_CASE("point web: the points in the grid's order, each once, near ones near each other")
{
    std::vector<Eigen::Vector3f> points;
    for (int k = 0; k < 8; k++) // two far groups, given in turns
        points.push_back(Eigen::Vector3f((k % 2 == 0 ? -5.0f : 5.0f) + 0.025f * static_cast<float>(k / 2) + 0.01f, 0.01f, 0.01f));
    const std::vector<std::uint32_t> order = web_point_order(points, 0.025);
    std::vector<std::uint32_t> sorted = order;
    std::sort(sorted.begin(), sorted.end());
    CHECK(sorted == std::vector<std::uint32_t>{0, 1, 2, 3, 4, 5, 6, 7});
    for (std::size_t k = 0; k < 4; k++)
    {
        CHECK(order[k] % 2 == 0); // the group at -5 m first, then the other
        CHECK(order[k + 4] % 2 == 1);
    }
}
