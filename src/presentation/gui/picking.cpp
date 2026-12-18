#include "picking.h"

#include <cmath>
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

std::optional<NodePick> pick_node(const Scene &scene, const Eigen::Matrix4f &map_to_clip, float width, float height, const Eigen::Vector2f &cursor, float radius_px)
{
    std::optional<NodePick> nearest;
    std::pair<long, float> best; // whole pixels from the cursor, then the depth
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
            const std::pair<long, float> here(std::lround(distance), p->z());
            if (distance <= radius_px && (!nearest || here < best))
            {
                nearest = NodePick{s, n};
                best = here;
            }
        }
    }
    return nearest;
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
