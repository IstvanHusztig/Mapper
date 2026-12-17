#include "surface_reference.h"

#include <Eigen/Eigenvalues>

#include <algorithm>
#include <cmath>

float SightReference::off_m(const Eigen::Vector3f &answer) const
{
    const Eigen::Vector3f d = answer - position;
    return normal ? std::abs(normal->dot(d)) : d.norm();
}

namespace
{
    struct Along
    {
        float along;
        Eigen::Vector3f position;
        bool on_line;
    };

    std::optional<Eigen::Vector3f> normal_at(const std::vector<Along> &points, const Eigen::Vector3f &centre, float radius)
    {
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        std::vector<Eigen::Vector3d> near_points;
        for (const Along &p : points)
            if ((p.position - centre).squaredNorm() <= radius * radius)
            {
                near_points.push_back(p.position.cast<double>());
                mean += near_points.back();
            }
        if (near_points.size() < 10)
            return std::nullopt;
        mean /= static_cast<double>(near_points.size());
        Eigen::Matrix3d c = Eigen::Matrix3d::Zero();
        for (const Eigen::Vector3d &p : near_points)
            c += (p - mean) * (p - mean).transpose();
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(c);
        const Eigen::Vector3d spread = solver.eigenvalues().cwiseMax(0.0).cwiseSqrt();
        if (spread[0] > 0.3 * spread[1])
            return std::nullopt;
        return solver.eigenvectors().col(0).cast<float>();
    }

    // `points`: those near the line, by their place along it
    SightReference judge(const std::vector<Along> &points, const ReferenceRule &rule)
    {
        SightReference r;
        std::vector<const Along *> on;
        for (const Along &p : points)
            if (p.on_line)
                on.push_back(&p);
        for (std::size_t i = 0; i + rule.enough <= on.size(); i++)
        {
            if (on[i + rule.enough - 1]->along - on[i]->along > rule.within_m)
                continue;
            const auto in_front = std::count_if(on.begin(), on.begin() + static_cast<std::ptrdiff_t>(i),
                                                [&](const Along *p) { return p->along < on[i]->along - rule.in_front_m; });
            if (static_cast<std::size_t>(in_front) >= rule.scattered)
                return r;
            r.decided = true;
            r.position = on[i + rule.enough / 2]->position;
            r.normal = normal_at(points, r.position, rule.normal_radius_m);
            return r;
        }
        return r;
    }
}

std::vector<SightReference> first_surfaces(const std::vector<Eigen::Vector3f> &raw, const std::vector<SightLine> &lines, ParallelExecutor &parallel,
                                           const ReferenceRule &rule)
{
    constexpr std::size_t piece_points = 1000000;
    const std::size_t pieces = (raw.size() + piece_points - 1) / piece_points;
    const float tube = rule.normal_radius_m + rule.line_m;
    std::vector<std::vector<std::vector<Along>>> found(pieces, std::vector<std::vector<Along>>(lines.size()));
    parallel.for_each_index(pieces, [&](std::size_t n) {
        for (std::size_t i = n * piece_points; i < std::min(raw.size(), (n + 1) * piece_points); i++)
            for (std::size_t l = 0; l < lines.size(); l++)
            {
                const Eigen::Vector3f d = raw[i] - lines[l].origin;
                const float along = d.dot(lines[l].direction), away2 = d.squaredNorm() - along * along;
                if (along > 0.0f && away2 <= tube * tube * 1.01f)
                {
                    const float away = (d - along * lines[l].direction).norm(); // exact: far away the difference above is not
                    if (away <= tube)
                        found[n][l].push_back({along, raw[i], away <= rule.line_m});
                }
            }
    });
    std::vector<SightReference> references(lines.size());
    parallel.for_each_index(lines.size(), [&](std::size_t l) {
        std::vector<Along> points;
        for (const auto &piece : found)
            points.insert(points.end(), piece[l].begin(), piece[l].end());
        std::sort(points.begin(), points.end(), [](const Along &a, const Along &b) { return a.along < b.along; });
        references[l] = judge(points, rule);
    });
    return references;
}

std::vector<RawAt> raw_at(const std::vector<Eigen::Vector3f> &raw, const std::vector<SightLine> &lines, const std::vector<float> &along, ParallelExecutor &parallel)
{
    constexpr std::size_t piece_points = 1000000;
    std::vector<std::vector<RawAt>> found((raw.size() + piece_points - 1) / piece_points, std::vector<RawAt>(lines.size()));
    parallel.for_each_index(found.size(), [&](std::size_t n) {
        for (std::size_t i = n * piece_points; i < std::min(raw.size(), (n + 1) * piece_points); i++)
            for (std::size_t l = 0; l < lines.size(); l++)
            {
                const Eigen::Vector3f d = raw[i] - lines[l].origin;
                const float at = d.dot(lines[l].direction);
                if (std::abs(at - along[l]) > 0.15f)
                    continue;
                const float away = (d - at * lines[l].direction).norm();
                found[n][l].nearest_m = std::min(found[n][l].nearest_m, away);
                found[n][l].on_line += away <= ReferenceRule{}.line_m;
            }
    });
    std::vector<RawAt> all(lines.size());
    for (const auto &piece : found)
        for (std::size_t l = 0; l < lines.size(); l++)
        {
            all[l].on_line += piece[l].on_line;
            all[l].nearest_m = std::min(all[l].nearest_m, piece[l].nearest_m);
        }
    return all;
}
