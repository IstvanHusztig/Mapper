#include "hidden_marks.h"

#include "picking.h"

#include <algorithm>
#include <cmath>
#include <optional>

Eigen::Vector3f towards_eye(const Eigen::Vector3f &place, const Eigen::Matrix4f &view, bool orthographic, float metres)
{
    const Eigen::Matrix3f to_map = view.topLeftCorner<3, 3>().transpose();
    if (orthographic)
        return place + metres * to_map.col(2); // the camera looks along its -z
    const Eigen::Vector3f to_eye = -to_map * view.topRightCorner<3, 1>() - place;
    const float distance = to_eye.norm();
    return distance > 2.0f * metres ? Eigen::Vector3f(place + metres / distance * to_eye) : place;
}

std::vector<Eigen::Vector3f> section_line(const Session &session, const ScenePlace &section, const Eigen::Matrix4f &map_to_clip, float width, float height, float step_px)
{
    constexpr int most_between = 200; // two nodes far apart on the screen: one is at the eye
    const std::vector<TrajectoryNode> &nodes = session.nodes();
    std::vector<Eigen::Vector3f> points;
    std::optional<Eigen::Vector2f> before;
    for (std::size_t n = section.first_node; n <= section.last_node && n < nodes.size(); n++)
    {
        const Eigen::Vector3f here = session.placement * nodes[n].position;
        const std::optional<Eigen::Vector2f> at = pixel_of(here, map_to_clip, width, height);
        if (at && before)
        {
            const Eigen::Vector3f last = points.back();
            const int parts = static_cast<int>(std::min(std::ceil((*at - *before).norm() / step_px), static_cast<float>(most_between)));
            for (int k = 1; k < parts; k++)
                points.push_back(last + static_cast<float>(k) / static_cast<float>(parts) * (here - last));
        }
        if (at)
            points.push_back(here);
        before = at;
    }
    return points;
}

std::vector<bool> hidden_places(const Session &session, const std::function<bool(const Eigen::Vector3f &)> &covered)
{
    std::vector<bool> hidden;
    for (const ScenePlace &place : session.places)
        hidden.push_back(place.located && covered(session.placement * place.centre));
    return hidden;
}
