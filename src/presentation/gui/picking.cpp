#include "picking.h"

#include <cmath>
#include <utility>

namespace
{
    // x and y in pixels, z the depth
    std::optional<Eigen::Vector3f> project(const Eigen::Vector3f &point, const Eigen::Matrix4f &map_to_clip, float width, float height)
    {
        const Eigen::Vector4f clip = map_to_clip * Eigen::Vector4f(point.x(), point.y(), point.z(), 1.0f);
        if (clip.w() <= 0.0f || std::abs(clip.z()) > clip.w())
            return std::nullopt;
        const Eigen::Vector3f p = clip.head<3>() / clip.w();
        return Eigen::Vector3f((p.x() + 1.0f) * 0.5f * width, (1.0f - p.y()) * 0.5f * height, p.z());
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

namespace
{
    // the nearest hit so far: its depth, then its distance from the cursor
    struct Hit
    {
        std::optional<PointPick> pick;
        float depth = 0.0f, distance = 0.0f;
    };

    // one session's view of the click: m is map_to_clip with the session's placement folded in
    struct PointQuery
    {
        std::size_t session = 0;
        Eigen::Matrix4f m;
        Eigen::Affine3f placement;
        float width = 0.0f, height = 0.0f;
        Eigen::Vector2f cursor;
        float radius2 = 0.0f; // the radius in pixels, squared
    };

    // one cloud's points of the level drawn
    void hit_points(const std::vector<CloudPoint> &points, std::size_t level, const PointQuery &q, Hit &hit)
    {
        for (const CloudPoint &point : points)
        {
            if (point.coarser < level)
                continue;
            const Eigen::Vector4f clip = q.m * Eigen::Vector4f(point.position.x(), point.position.y(), point.position.z(), 1.0f);
            if (clip.w() <= 0.0f || std::abs(clip.z()) > clip.w())
                continue;
            const float x = (clip.x() / clip.w() + 1.0f) * 0.5f * q.width - q.cursor.x();
            const float y = (1.0f - clip.y() / clip.w()) * 0.5f * q.height - q.cursor.y();
            const float distance2 = x * x + y * y;
            if (distance2 > q.radius2)
                continue;
            const float depth = clip.z() / clip.w();
            if (hit.pick && (depth > hit.depth || (depth == hit.depth && distance2 >= hit.distance)))
                continue;
            hit.pick = PointPick{q.session, q.placement * point.position, point.time_s};
            hit.depth = depth;
            hit.distance = distance2;
        }
    }
}

std::optional<PointPick> pick_point(const Scene &scene, const DrawnCloud &drawn, const Eigen::Matrix4f &map_to_clip, float width, float height,
                                    const Eigen::Vector2f &cursor, float radius_px)
{
    Hit hit;
    if (!drawn.shown)
        return std::nullopt;
    for (std::size_t s = 0; s < scene.sessions.size(); s++)
    {
        const Session &session = scene.sessions[s];
        if (!session.shown)
            continue;
        const PointQuery q{s, map_to_clip * session.placement.matrix(), session.placement, width, height, cursor, radius_px * radius_px};
        for (const CloudChunk &chunk : session.cloud())
            hit_points(chunk.points, drawn.overview_level, q, hit);
        for (const SectionCloud &section : session.sections())
            hit_points(section.points, 0, q, hit);
    }
    return hit.pick;
}
