#include "point_web.h"

#include "service_ports.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <utility>

namespace
{
    constexpr std::uint32_t none = std::numeric_limits<std::uint32_t>::max();

    // the points by the grid's cell they stand in
    class GridPoints
    {
    public:
        GridPoints(const std::vector<Eigen::Vector3f> &points, double grid_m) : points_(points), grid_m_(grid_m), next_(points.size(), none)
        {
            first_.reserve(points.size());
            for (std::uint32_t i = 0; i < points.size(); i++)
            {
                const auto [at, added] = first_.try_emplace(key_of(cell_of(points[i])), i);
                if (added)
                    continue;
                next_[i] = at->second;
                at->second = i;
            }
        }

        // the other points within two cells of this one's
        void around(std::uint32_t point, std::vector<std::uint32_t> &others) const
        {
            others.clear();
            const Eigen::Vector3i cell = cell_of(points_[point]);
            for (int dx = -2; dx <= 2; dx++)
                for (int dy = -2; dy <= 2; dy++)
                    for (int dz = -2; dz <= 2; dz++)
                        add_cell(key_of(cell + Eigen::Vector3i(dx, dy, dz)), point, others);
        }

    private:
        Eigen::Vector3i cell_of(const Eigen::Vector3f &p) const { return (p.cast<double>() / grid_m_).array().floor().cast<int>(); }
        static std::uint64_t key_of(const Eigen::Vector3i &cell)
        {
            const auto part = [](int v) { return static_cast<std::uint64_t>(v + (1 << 20)) & 0x1fffff; };
            return (part(cell.x()) << 42) | (part(cell.y()) << 21) | part(cell.z());
        }
        void add_cell(std::uint64_t key, std::uint32_t but, std::vector<std::uint32_t> &others) const
        {
            const auto found = first_.find(key);
            for (std::uint32_t k = found == first_.end() ? none : found->second; k != none; k = next_[k])
                if (k != but)
                    others.push_back(k);
        }

        const std::vector<Eigen::Vector3f> &points_;
        double grid_m_;
        std::unordered_map<std::uint64_t, std::uint32_t> first_; // of a cell's points
        std::vector<std::uint32_t> next_;                        // in the same cell
    };

    // the lines from a point to the later ones of its neighbours
    void add_lines(const std::vector<Eigen::Vector3f> &points, std::uint32_t point, const std::vector<std::uint32_t> &around, float reach_m, std::vector<std::uint32_t> &lines)
    {
        const Eigen::Vector3f &p = points[point];
        for (const std::uint32_t other : around)
        {
            const Eigen::Vector3f &q = points[other];
            if (other < point || (q - p).squaredNorm() > reach_m * reach_m)
                continue;
            const bool between = std::any_of(around.begin(), around.end(), [&](std::uint32_t r) { return r != other && (points[r] - p).dot(points[r] - q) < 0.0f; });
            if (between)
                continue;
            lines.push_back(point);
            lines.push_back(other);
        }
    }
}

std::vector<std::uint32_t> gabriel_web(const std::vector<Eigen::Vector3f> &points, double grid_m, ParallelExecutor &parallel, const std::function<bool()> &stopped)
{
    if (points.size() >= none)
        throw std::length_error("more points than a web can be made of");
    const GridPoints grid(points, grid_m);
    constexpr std::size_t batch = 8192;
    const std::size_t batches = (points.size() + batch - 1) / batch;
    const auto stop = [&] { return stopped && stopped(); };
    std::vector<std::vector<std::uint32_t>> parts(batches);
    parallel.for_each_index(batches, [&](std::size_t b) {
        if (stop())
            return;
        std::vector<std::uint32_t> around;
        for (std::size_t i = b * batch; i < std::min(points.size(), (b + 1) * batch); i++)
        {
            grid.around(static_cast<std::uint32_t>(i), around);
            add_lines(points, static_cast<std::uint32_t>(i), around, 2.0f * static_cast<float>(grid_m), parts[b]);
        }
    });
    std::vector<std::uint32_t> lines;
    if (stop())
        return lines;
    for (const std::vector<std::uint32_t> &part : parts)
        lines.insert(lines.end(), part.begin(), part.end());
    return lines;
}

std::vector<std::uint32_t> web_point_order(const std::vector<Eigen::Vector3f> &points, double grid_m, double cell_m)
{
    const bool thin = cell_m > 0.0;
    const double step_m = thin ? cell_m : grid_m;
    // the bits of the three cell indices interleaved: cells near each other get keys near each other
    const auto spread = [](int v) {
        std::uint64_t bits = static_cast<std::uint64_t>(v + (1 << 20)) & 0x1fffff, out = 0;
        for (int k = 0; k < 21; k++)
            out |= ((bits >> k) & 1) << (3 * k);
        return out;
    };
    std::vector<std::pair<std::uint64_t, std::uint32_t>> at(points.size());
    for (std::size_t k = 0; k < points.size(); k++)
    {
        const Eigen::Vector3i cell = (points[k].cast<double>() / step_m).array().floor().cast<int>();
        at[k] = {(spread(cell.x()) << 2) | (spread(cell.y()) << 1) | spread(cell.z()), static_cast<std::uint32_t>(k)};
    }
    std::sort(at.begin(), at.end());
    std::vector<std::uint32_t> order;
    order.reserve(points.size());
    for (std::size_t k = 0; k < at.size(); k++)
        if (!thin || k == 0 || at[k].first != at[k - 1].first)
            order.push_back(at[k].second);
    return order;
}

std::vector<std::uint8_t> web_line_lengths(const std::vector<Eigen::Vector3f> &points, const std::vector<std::uint32_t> &lines, double grid_m)
{
    std::vector<std::uint8_t> lengths(lines.size() / 2);
    for (std::size_t k = 0; k < lengths.size(); k++)
    {
        const double steps = (points[lines[2 * k]] - points[lines[2 * k + 1]]).cast<double>().norm() / grid_m;
        lengths[k] = static_cast<std::uint8_t>(std::min(255.0, std::ceil(100.0 * steps - 1e-3)));
    }
    return lengths;
}

std::vector<std::uint32_t> web_lines_up_to(const std::vector<std::uint32_t> &lines, const std::vector<std::uint8_t> &lengths, double grid_steps)
{
    const double most = 100.0 * grid_steps + 1e-3;
    std::vector<std::uint32_t> kept;
    kept.reserve(lines.size());
    for (std::size_t k = 0; k < lengths.size(); k++)
        if (lengths[k] <= most)
        {
            kept.push_back(lines[2 * k]);
            kept.push_back(lines[2 * k + 1]);
        }
    return kept;
}
