#pragma once

// The rotation point in the live preview (presentation layer; per-term-probes 10.6r, the user 2026-12-21): while a run is
// shown live, the view turns about the red cross, the run's last finished pose, and the point moves with it. Without
// ImGui, GLFW or OpenGL.

#include <Eigen/Core>

#include <optional>

struct LivePivotFrame
{
    bool live = false;                           // a run's preview is shown (only there: the result view stays as it is)
    bool held = false;                           // a turn or a shift goes on, or the camera moves on its own: the point stays
    std::optional<Eigen::Vector3f> red_cross;    // the run's last finished pose, in the map; none before the first window
    Eigen::Vector3f rotation_center = Eigen::Vector3f::Zero();
};

// The rotation point for this frame, for Camera::pivot_at (which keeps the picture still): the red cross, when it is not
// already the rotation point; none where the point stays.
std::optional<Eigen::Vector3f> live_pivot(const LivePivotFrame &frame);
