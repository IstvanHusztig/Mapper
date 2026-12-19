#include "picking.h"

#include <algorithm>
#include <cmath>
#include <map>
#include <utility>

namespace
{
    // x and y in pixels, z the depth
    std::optional<Eigen::Vector3f> project(const Eigen::Vector3f &point, const Eigen::Matrix4f &map_to_clip, float width, float height)
    {
        return clip_to_pixel(map_to_clip * Eigen::Vector4f(point.x(), point.y(), point.z(), 1.0f), width, height);
    }
}

std::optional<Eigen::Vector2f> pixel_of(const Eigen::Vector3f &point, const Eigen::Matrix4f &map_to_clip, float width, float height)
{
    const auto p = project(point, map_to_clip, width, height);
    if (!p)
        return std::nullopt;
    return Eigen::Vector2f(p->x(), p->y());
}

std::vector<NodePick> nodes_near(const Scene &scene, const Eigen::Matrix4f &map_to_clip, float width, float height, const Eigen::Vector2f &cursor, float radius_px)
{
    using Rank = std::pair<long, float>; // whole pixels from the cursor, then the depth
    std::map<std::pair<long, long>, std::pair<Rank, NodePick>> by_pixel;
    for (std::size_t s = 0; s < scene.sessions.size(); s++)
    {
        const Session &session = scene.sessions[s];
        if (!session.shown)
            continue;
        for (std::size_t n = 0; n < session.nodes().size(); n++)
        {
            const auto p = project(session.placement * session.nodes()[n].position, map_to_clip, width, height);
            if (!p)
                continue;
            const float distance = (p->head<2>() - cursor).norm();
            if (distance > radius_px)
                continue;
            const std::pair<Rank, NodePick> here{{std::lround(distance), p->z()}, {s, n}};
            const auto [kept, added] = by_pixel.try_emplace({std::lround(p->x()), std::lround(p->y())}, here);
            if (!added && here.first < kept->second.first)
                kept->second = here;
        }
    }
    std::vector<std::pair<Rank, NodePick>> ranked;
    for (const auto &[pixel, node] : by_pixel)
        ranked.push_back(node);
    std::stable_sort(ranked.begin(), ranked.end(), [](const auto &a, const auto &b) { return a.first < b.first; });
    std::vector<NodePick> nodes;
    for (const auto &[rank, node] : ranked)
        nodes.push_back(node);
    return nodes;
}

std::optional<NodePick> pick_node(const Scene &scene, const Eigen::Matrix4f &map_to_clip, float width, float height, const Eigen::Vector2f &cursor, float radius_px)
{
    const std::vector<NodePick> nodes = nodes_near(scene, map_to_clip, width, height, cursor, radius_px);
    return nodes.empty() ? std::nullopt : std::optional<NodePick>(nodes.front());
}

void drawn_runs(const CubedPoints &points, const CubeView &view, double finest_m, std::vector<PointRun> &runs)
{
    runs.clear();
    if (!points.is_cut())
    {
        if (!points.points.empty())
            runs.push_back({0, static_cast<std::uint32_t>(points.points.size())});
        return;
    }
    if (!view.sees(points.box))
        return;
    for (const CloudCube &cube : points.cubes)
        if (const std::uint32_t n = view.points_of(cube, finest_m))
            runs.push_back({cube.first, n});
}

void for_each_drawn_run(const Scene &scene, const DrawnCloud &drawn, const Eigen::Matrix4f &map_to_clip, float height,
                        const std::function<void(const DrawnPart &part)> &visit)
{
    std::vector<PointRun> runs;
    for (std::size_t s = 0; s < scene.sessions.size(); s++)
    {
        const Session &session = scene.sessions[s];
        if (!session.shown)
            continue;
        const CubeView view(map_to_clip * session.placement.matrix(), height, drawn.spacing_px);
        const auto part = [&](const CubedPoints &points, double finest_m, std::size_t chunk, const SectionCloud *section) {
            if (drawn.spacing_px > 0.0f)
                drawn_runs(points, view, finest_m, runs);
            else
                runs.assign(points.points.empty() ? 0 : 1, {0, static_cast<std::uint32_t>(points.points.size())});
            if (!runs.empty())
                visit(DrawnPart{s, chunk, section, points, runs});
        };
        for (std::size_t k = 0; drawn.shown && k < session.cloud().size(); k++)
            part(session.cloud()[k], session.cloud_finest_m, k, nullptr);
        for (const SectionCloud &section : session.sections())
            if (section.shown)
                part(section, section_finest_m, 0, &section);
    }
}
