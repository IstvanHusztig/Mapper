#include "live_pivot.h"

std::optional<Eigen::Vector3f> live_pivot(const LivePivotFrame &frame)
{
    if (!frame.live || frame.held || !frame.red_cross || *frame.red_cross == frame.rotation_center)
        return std::nullopt;
    return frame.red_cross;
}
