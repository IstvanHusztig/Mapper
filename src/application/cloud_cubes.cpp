#include "cloud_cubes.h"

#include <Eigen/LU>

#include <algorithm>
#include <cmath>

namespace
{
    // the lowest 21 bits, two empty ones after each
    std::uint64_t spread_bits(std::uint64_t v)
    {
        v &= 0x1fffff;
        v = (v | v << 32) & 0x1f00000000ffffull;
        v = (v | v << 16) & 0x1f0000ff0000ffull;
        v = (v | v << 8) & 0x100f00f00f00f00full;
        v = (v | v << 4) & 0x10c30c30c30c30c3ull;
        return (v | v << 2) & 0x1249249249249249ull;
    }

    std::uint64_t morton(const Eigen::Vector3f &cell)
    {
        constexpr float middle = 1 << 20;
        const auto bits = [](float v) { return spread_bits(static_cast<std::uint64_t>(std::clamp(v + middle, 0.0f, 2.0f * middle - 1.0f))); };
        return bits(std::floor(cell.x())) | bits(std::floor(cell.y())) << 1 | bits(std::floor(cell.z())) << 2;
    }

    struct Placed
    {
        std::uint64_t cube;
        std::uint32_t in_cube; // the level, the coarsest first, then the place in the cube
        std::uint32_t point;
    };

    constexpr std::uint32_t places_in_cube = 1u << 24; // 256 to a side

    std::vector<Placed> placed_points(const std::vector<Eigen::Vector3f> &positions, const std::vector<std::uint8_t> &levels, float side_m)
    {
        std::vector<Placed> placed(positions.size());
        for (std::size_t i = 0; i < positions.size(); i++)
        {
            const int level = std::min<int>(levels[i], coarser_grid_levels);
            const std::uint32_t place = static_cast<std::uint32_t>(morton(positions[i] * (256.0f / side_m)) % places_in_cube);
            placed[i] = {cloud_cube_key(positions[i], side_m), static_cast<std::uint32_t>(coarser_grid_levels - level) * places_in_cube + place,
                         static_cast<std::uint32_t>(i)};
        }
        std::sort(placed.begin(), placed.end(), [](const Placed &a, const Placed &b) {
            if (a.cube != b.cube)
                return a.cube < b.cube;
            return a.in_cube != b.in_cube ? a.in_cube < b.in_cube : a.point < b.point;
        });
        return placed;
    }
}

std::uint64_t cloud_cube_key(const Eigen::Vector3f &position, float side_m)
{
    return morton(position / side_m);
}

std::vector<std::uint32_t> even_passes(std::uint32_t n)
{
    constexpr std::uint64_t steps = 16;
    constexpr std::uint64_t in_turn[steps - 1] = {8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15}; // each between the earlier ones
    std::vector<std::uint32_t> order;
    if (n == 0)
        return order;
    order.reserve(n);
    order.push_back(0);
    std::uint64_t widest = 1;
    while (widest * steps < n)
        widest *= steps;
    for (std::uint64_t step = widest; step > 0; step /= steps)
        for (const std::uint64_t turn : in_turn)
            for (std::uint64_t i = turn * step; i < n; i += steps * step)
                order.push_back(static_cast<std::uint32_t>(i));
    return order;
}

CutCloud cut_into_cubes(const std::vector<Eigen::Vector3f> &positions, const std::vector<std::uint8_t> &levels, float side_m)
{
    const std::vector<Placed> placed = placed_points(positions, levels, side_m);
    CutCloud cut;
    cut.order.reserve(placed.size());
    for (std::size_t from = 0; from < placed.size();)
    {
        const std::uint32_t level = placed[from].in_cube / places_in_cube;
        std::size_t to = from;
        while (to < placed.size() && placed[to].cube == placed[from].cube && placed[to].in_cube / places_in_cube == level)
            to++;
        if (from == 0 || placed[from].cube != placed[from - 1].cube)
        {
            cut.cubes.emplace_back();
            cut.cubes.back().first = static_cast<std::uint32_t>(from);
        }
        CloudCube &cube = cut.cubes.back();
        for (const std::uint32_t k : even_passes(static_cast<std::uint32_t>(to - from)))
        {
            cut.order.push_back(placed[from + k].point);
            cube.box.extend(positions[placed[from + k].point]);
        }
        for (std::uint32_t l = 0; l + level <= static_cast<std::uint32_t>(coarser_grid_levels); l++)
            cube.at[l] += static_cast<std::uint32_t>(to - from);
        from = to;
    }
    return cut;
}

CubeView::CubeView(const Eigen::Matrix4f &to_clip, float height, float spacing_px)
{
    sides_.row(0) = to_clip.row(3) + to_clip.row(0);
    sides_.row(1) = to_clip.row(3) - to_clip.row(0);
    sides_.row(2) = to_clip.row(3) + to_clip.row(1);
    sides_.row(3) = to_clip.row(3) - to_clip.row(1);
    sides_.row(4) = to_clip.row(3); // in front of the camera
    reach_ = sides_.leftCols<3>().cwiseAbs();
    depth_ = to_clip.row(3).transpose();
    perspective_ = depth_.head<3>().norm() > 1e-6f;
    const Eigen::Vector2f scale(to_clip.row(0).head<3>().norm(), to_clip.row(1).head<3>().norm());
    spacing_per_m_ = 2.0 * spacing_px / (static_cast<double>(scale.y()) * height);
    if (!perspective_)
        return;
    corner_cosine_ = 1.0f / std::sqrt(1.0f + 1.0f / (scale.x() * scale.x()) + 1.0f / (scale.y() * scale.y()));
    Eigen::Matrix3f axes;
    axes << to_clip.row(0).head<3>(), to_clip.row(1).head<3>(), to_clip.row(3).head<3>();
    eye_ = -axes.inverse() * Eigen::Vector3f(to_clip(0, 3), to_clip(1, 3), to_clip(3, 3));
}

bool CubeView::sees(const Eigen::AlignedBox3f &box) const
{
    if (box.isEmpty())
        return false;
    const Eigen::Vector3f middle = box.center(), half = 0.5f * box.sizes();
    // the box's corner farthest to the inside of each side
    return ((sides_.leftCols<3>() * middle + sides_.col(3) + reach_ * half).array() >= 0.0f).all();
}

double CubeView::spacing_m(const Eigen::AlignedBox3f &box) const
{
    if (!perspective_)
        return spacing_per_m_;
    // two lower bounds of the depth of its places in view: its corners', and its nearest place's seen in the view's corner
    const Eigen::Vector3f half = 0.5f * box.sizes();
    const float corners = depth_.head<3>().dot(box.center()) + depth_.w() - depth_.head<3>().cwiseAbs().dot(half);
    return spacing_per_m_ * std::max(corners, box.exteriorDistance(eye_) * corner_cosine_);
}

std::uint32_t CubeView::points_of(const CloudCube &cube, double finest_m) const
{
    return sees(cube.box) ? points_at_spacing(cube, finest_m, spacing_m(cube.box)) : 0;
}

std::uint32_t points_at_spacing(const CloudCube &cube, double finest_m, double spacing_m)
{
    if (spacing_m <= finest_m)
        return cube.at[0];
    const double level = std::log(spacing_m / finest_m) / std::log(coarser_grid_m(finest_m, 1) / finest_m);
    const int below = static_cast<int>(std::min<double>(level, coarser_grid_levels));
    if (below >= coarser_grid_levels) // beyond the coarsest grid: a part of it, by the surface each point stands for
        return static_cast<std::uint32_t>(std::ceil(cube.at.back() * std::pow(coarser_grid_m(finest_m, coarser_grid_levels) / spacing_m, 2.0)));
    const double fine = cube.at[static_cast<std::size_t>(below)], coarse = cube.at[static_cast<std::size_t>(below) + 1];
    return fine == 0.0 ? 0u : static_cast<std::uint32_t>(std::ceil(fine * std::pow(std::max(coarse, 1.0) / fine, level - below)));
}

std::vector<CloudCube> lay_in_cubes(std::vector<SavedPoint> &points, double finest_m)
{
    std::vector<Eigen::Vector3f> positions;
    positions.reserve(points.size());
    for (const SavedPoint &p : points)
        positions.push_back(p.position);
    CutCloud cut = cut_into_cubes(positions, coarser_levels(points, finest_m));
    std::vector<SavedPoint> laid;
    laid.reserve(points.size());
    for (const std::uint32_t k : cut.order)
        laid.push_back(points[k]);
    points.swap(laid);
    return std::move(cut.cubes);
}

void MovingSpacing::measured(double ms, float spacing_px)
{
    if (!(ms > 0.0) || !(spacing_px > 0.0f))
        return;
    // the points drawn, and with them the time, go with one over the spacing squared
    const float needed = spacing_px * static_cast<float>(std::sqrt(ms / frame_ms));
    if (ms > frame_ms)
        px_ = std::clamp(std::max(px_, std::min(needed, most_at_once * spacing_px)), cloud_spacing_px, widest_px);
    else if (needed < 0.9f * px_) // a margin, so that it does not swing around the limit
        px_ = std::max(cloud_spacing_px, 0.97f * px_);
}
