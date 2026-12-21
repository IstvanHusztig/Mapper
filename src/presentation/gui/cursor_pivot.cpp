#include "cursor_pivot.h"

#include <Eigen/LU>

#include <algorithm>
#include <cmath>
#include <limits>

namespace
{
    constexpr float nothing_drawn = 1.0f;

    // the nearest thing drawn within under_px of the cursor's pixel (a square, as Renderer::depth_at)
    std::optional<float> depth_under(const DepthBlock &block, int cx, int cy, int under_px)
    {
        float nearest = nothing_drawn;
        for (int y = std::max(cy - under_px, 0); y <= std::min(cy + under_px, block.height - 1); y++)
            for (int x = std::max(cx - under_px, 0); x <= std::min(cx + under_px, block.width - 1); x++)
                nearest = std::min(nearest, block.at(x, y));
        return nearest < nothing_drawn ? std::optional(nearest) : std::nullopt;
    }

    // the drawn pixel nearest to the cursor on the screen
    std::optional<float> depth_nearest_on_screen(const DepthBlock &block, const Eigen::Vector2f &cursor)
    {
        float best_d2 = std::numeric_limits<float>::infinity(), best = nothing_drawn;
        for (int y = 0; y < block.height; y++)
            for (int x = 0; x < block.width; x++)
            {
                const float depth = block.at(x, y);
                if (depth >= nothing_drawn)
                    continue;
                const float dx = static_cast<float>(block.left + x) + 0.5f - cursor.x(), dy = static_cast<float>(block.top + y) + 0.5f - cursor.y();
                const float d2 = dx * dx + dy * dy;
                if (d2 < best_d2 || (d2 == best_d2 && depth < best))
                {
                    best_d2 = d2;
                    best = depth;
                }
            }
        return best < nothing_drawn ? std::optional(best) : std::nullopt;
    }
}

std::optional<float> cursor_depth(const DepthBlock &block, const Eigen::Vector2f &cursor, int under_px)
{
    if (block.width <= 0 || block.height <= 0)
        return std::nullopt;
    const int cx = static_cast<int>(std::floor(cursor.x())) - block.left, cy = static_cast<int>(std::floor(cursor.y())) - block.top;
    if (const auto under = depth_under(block, cx, cy, under_px))
        return under;
    return depth_nearest_on_screen(block, cursor);
}

Eigen::Vector3f unproject(const Eigen::Matrix4f &map_to_clip, const Eigen::Vector2f &at, float depth, float width, float height)
{
    const Eigen::Vector4d ndc(2.0 * at.x() / width - 1.0, 1.0 - 2.0 * at.y() / height, 2.0 * depth - 1.0, 1.0);
    const Eigen::Vector4d map = map_to_clip.cast<double>().inverse() * ndc;
    return (map.head<3>() / map.w()).cast<float>();
}

std::optional<Eigen::Vector3f> cursor_pivot(const CursorPivotFrame &frame, const std::function<DepthBlock(int reach_px)> &read, const CursorPivotRule &rule)
{
    if (!frame.live || frame.held || frame.orthographic || !frame.cursor || frame.width <= 0.0f || frame.height <= 0.0f)
        return std::nullopt;
    std::vector<int> reaches = rule.reaches_px;
    reaches.push_back(static_cast<int>(std::ceil(std::max(frame.width, frame.height)))); // the whole view
    for (const int reach : reaches)
        if (const auto depth = cursor_depth(read(reach), *frame.cursor, rule.under_px))
            return unproject(frame.map_to_clip, *frame.cursor, *depth, frame.width, frame.height);
    return std::nullopt;
}
