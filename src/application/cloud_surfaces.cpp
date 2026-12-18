#include "cloud_surfaces.h"

#include "service_ports.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>
#include <vector>

namespace
{
    constexpr int key_bits = 21;
    constexpr std::int64_t key_half = std::int64_t{1} << (key_bits - 1);
    constexpr double spacing_first_m = 0.001; // code 1
    constexpr double spacing_steps = 20.0;    // codes per doubling
    constexpr double area_of_moments = 12.3;  // a filled flat shape's area over the root of its two variances' product: 12 (a rectangle) to 12.57 (an ellipse)
    constexpr double spacing_of_density = 1.38;

    Eigen::Vector3i cell_of(const Eigen::Vector3f &position, double cell_m)
    {
        return (position.cast<double>() / cell_m).array().floor().cast<int>();
    }

    std::uint64_t key_of(const Eigen::Vector3i &cell)
    {
        const auto part = [](int v) { return static_cast<std::uint64_t>(std::clamp<std::int64_t>(v + key_half, 0, 2 * key_half - 1)); };
        return (part(cell.x()) << (2 * key_bits)) | (part(cell.y()) << key_bits) | part(cell.z());
    }

    Eigen::Vector3i cell_of_key(std::uint64_t key)
    {
        const auto part = [&](int shift) { return static_cast<int>(static_cast<std::int64_t>((key >> shift) & (2 * key_half - 1)) - key_half); };
        return {part(2 * key_bits), part(key_bits), part(0)};
    }

    // a block's points: how many, their centre from the block's centre, and their covariance
    struct Moments
    {
        double points = 0.0;
        Eigen::Vector3d sum = Eigen::Vector3d::Zero();
        Eigen::Matrix3d outer = Eigen::Matrix3d::Zero();
    };
}

std::array<std::int8_t, 2> octahedral(const Eigen::Vector3f &unit)
{
    const float l1 = std::abs(unit.x()) + std::abs(unit.y()) + std::abs(unit.z());
    if (!(l1 > 0.0f))
        return {0, 0};
    float x = unit.x() / l1, y = unit.y() / l1;
    if (unit.z() < 0.0f) // the lower half folded over the square's corners
    {
        const float fx = (1.0f - std::abs(y)) * (x >= 0.0f ? 1.0f : -1.0f), fy = (1.0f - std::abs(x)) * (y >= 0.0f ? 1.0f : -1.0f);
        x = fx;
        y = fy;
    }
    const auto byte = [](float v) { return static_cast<std::int8_t>(std::lround(std::clamp(v, -1.0f, 1.0f) * 127.0f)); };
    return {byte(x), byte(y)};
}

Eigen::Vector3f surface_normal(const SurfacePoint &point)
{
    const float x = static_cast<float>(point.normal[0]) / 127.0f, y = static_cast<float>(point.normal[1]) / 127.0f;
    Eigen::Vector3f v(x, y, 1.0f - std::abs(x) - std::abs(y));
    const float t = std::max(-v.z(), 0.0f);
    v.x() += v.x() >= 0.0f ? -t : t;
    v.y() += v.y() >= 0.0f ? -t : t;
    return v.normalized();
}

std::uint8_t surface_spacing_code(double spacing_m)
{
    if (!(spacing_m > 0.0))
        return 0;
    const double code = 1.0 + spacing_steps * std::log2(spacing_m / spacing_first_m);
    return static_cast<std::uint8_t>(std::clamp<long>(std::lround(code), 1, 255));
}

float surface_spacing_m(std::uint8_t code)
{
    return code == 0 ? 0.0f : static_cast<float>(spacing_first_m * std::exp2((code - 1.0) / spacing_steps));
}

bool has_disc(const SurfacePoint &point, float share)
{
    return point.spacing != 0 && (point.end == surface_no_end || surface_end_m(point) >= share * surface_spacing_m(point.spacing));
}

CloudSurfaces::CloudSurfaces(const CloudSurfaceRule &rule, double each_stands_for) : rule_(rule), each_stands_for_(each_stands_for) {}

void CloudSurfaces::add(const Eigen::Vector3f &position)
{
    for (int level = 0; level < CloudSurfaceRule::levels; level++)
    {
        const double cell_m = rule_.cell_m * (1 << level);
        const Eigen::Vector3i at = cell_of(position, cell_m);
        Cell &cell = cells_[level][key_of(at)];
        const Eigen::Vector3d d = position.cast<double>() - (at.cast<double>().array() + 0.5).matrix() * cell_m;
        cell.points++;
        cell.sum += d;
        const double products[6] = {d.x() * d.x(), d.x() * d.y(), d.x() * d.z(), d.y() * d.y(), d.y() * d.z(), d.z() * d.z()};
        for (int k = 0; k < 6; k++)
            cell.outer[k] += products[k];
    }
}

CloudSurfaces::Judged CloudSurfaces::judge_cell(int level, std::uint64_t key) const
{
    const double cell_m = rule_.cell_m * (1 << level);
    const Eigen::Vector3i at = cell_of_key(key);
    Moments block; // about this cell's centre
    for (int dx = -1; dx <= 1; dx++)
        for (int dy = -1; dy <= 1; dy++)
            for (int dz = -1; dz <= 1; dz++)
            {
                const auto found = cells_[level].find(key_of(at + Eigen::Vector3i(dx, dy, dz)));
                if (found == cells_[level].end())
                    continue;
                const Cell &c = found->second;
                const Eigen::Vector3d shift = Eigen::Vector3d(dx, dy, dz) * cell_m;
                Eigen::Matrix3d outer;
                outer << c.outer[0], c.outer[1], c.outer[2], c.outer[1], c.outer[3], c.outer[4], c.outer[2], c.outer[4], c.outer[5];
                block.points += c.points;
                block.sum += c.sum + c.points * shift;
                block.outer += outer + c.sum * shift.transpose() + shift * c.sum.transpose() + c.points * shift * shift.transpose();
            }
    Judged judged;
    judged.cell = key;
    judged.enough = block.points >= static_cast<double>(rule_.min_points);
    if (!judged.enough)
        return judged;
    const Eigen::Vector3d mean = block.sum / block.points;
    const Eigen::Matrix3d covariance = block.outer / block.points - mean * mean.transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver;
    solver.computeDirect(covariance);
    const Eigen::Vector3d values = solver.eigenvalues().cwiseMax(0.0); // ascending
    if (!(std::sqrt(values[1]) >= rule_.min_width * cell_m) || !(std::sqrt(values[0]) <= rule_.max_thickness * std::sqrt(values[1])))
        return judged;
    const Eigen::Vector3d normal = solver.eigenvectors().col(0);
    const double per_m2 = each_stands_for_ * block.points / (area_of_moments * std::sqrt(values[1] * values[2]));
    judged.surface.normal = octahedral(normal.cast<float>());
    judged.surface.spacing = surface_spacing_code(spacing_of_density / std::sqrt(per_m2));
    judged.surface.end = surface_no_end;
    // A block filled only up to the surface's end has its centre of points halfway between its far side and that end.
    // (A surface oblique to the cells reaches farther in its block than 1.5 cells: its end is then taken nearer than it is.)
    const Eigen::Vector3d within = mean - mean.dot(normal) * normal;
    const double offset = within.norm(), scatter = rule_.min_offset_sigmas * std::sqrt(values[2] / block.points);
    judged.ends = offset > std::max(rule_.min_offset * cell_m, scatter);
    if (judged.ends)
    {
        judged.end_along = octahedral((-within / offset).cast<float>());
        judged.end_at = static_cast<float>(1.5 * cell_m - 2.0 * offset);
    }
    return judged;
}

void CloudSurfaces::judge(ParallelExecutor &parallel)
{
    constexpr std::size_t batch = 4096;
    for (int level = 0; level < CloudSurfaceRule::levels; level++)
    {
        std::vector<Judged> &all = judged_[level];
        all.clear();
        all.reserve(cells_[level].size());
        for (const auto &entry : cells_[level])
            all.push_back(Judged{entry.first});
        std::sort(all.begin(), all.end(), [](const Judged &a, const Judged &b) { return a.cell < b.cell; });
        // every cell reads its neighbours' sums and writes its own verdict: the same in any order
        parallel.for_each_index((all.size() + batch - 1) / batch, [&](std::size_t b) {
            for (std::size_t k = b * batch; k < std::min(all.size(), (b + 1) * batch); k++)
                all[k] = judge_cell(level, all[k].cell);
        });
        Counts &counts = counts_[level];
        counts = Counts{all.size(), 0, 0, 0};
        for (const Judged &one : all)
        {
            counts.judged += one.enough ? 1 : 0;
            counts.surface += one.surface.spacing != 0 ? 1 : 0;
            counts.margin += one.ends ? 1 : 0;
        }
    }
    for (Cells &cells : cells_)
        Cells().swap(cells);
}

std::size_t CloudSurfaces::bytes() const
{
    std::size_t bytes = 0;
    for (const std::vector<Judged> &level : judged_)
        bytes += level.capacity() * sizeof(Judged);
    return bytes;
}

SurfacePoint CloudSurfaces::of(const Eigen::Vector3f &position) const
{
    for (int level = 0; level < CloudSurfaceRule::levels; level++)
    {
        const double cell_m = rule_.cell_m * (1 << level);
        const Eigen::Vector3i at = cell_of(position, cell_m);
        const std::uint64_t key = key_of(at);
        const std::vector<Judged> &all = judged_[level];
        const auto found = std::lower_bound(all.begin(), all.end(), key, [](const Judged &a, std::uint64_t k) { return a.cell < k; });
        // none of the points judged from in its cell (a cloud judged from a part of it), or too few around it to tell:
        // the larger cells are asked
        if (found == all.end() || found->cell != key || !found->enough)
            continue;
        SurfacePoint point = found->surface;
        if (point.spacing != 0 && found->ends)
        {
            SurfacePoint along;
            along.normal = found->end_along;
            const Eigen::Vector3d from_centre = position.cast<double>() - (at.cast<double>().array() + 0.5).matrix() * cell_m;
            const double to_end = found->end_at - from_centre.dot(surface_normal(along).cast<double>());
            point.end = static_cast<std::uint8_t>(std::clamp<long>(std::lround(to_end / surface_end_step_m), 0, surface_no_end - 1));
        }
        return point;
    }
    return SurfacePoint();
}
