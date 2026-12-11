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
