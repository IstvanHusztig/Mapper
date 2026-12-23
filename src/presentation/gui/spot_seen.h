#pragma once
// Which passes of the walk measured a marked spot (per-term-probes 10.5, design D39), from its points loaded in the
// session. Without ImGui, GLFW or OpenGL.

#include "scene.h"

#include <spot_passes.h>

#include <array>
#include <cstdint>
#include <map>
#include <string>
#include <vector>

struct SpotSeen
{
    bool complete = false;  // every range near the spot is loaded; otherwise only the trajectory's list is known
    float radius_m = 0.0f;  // as far around the spot as was looked: its own radius, or less where its points are not loaded so far
    SpotPasses passes;      // times on the recording's clock
    std::vector<std::array<double, 2>> near_only; // the walk was near and measured nothing there
    std::vector<std::array<double, 2>> no_cloud;  // near, but the result has no cloud of that time
};

SpotSeen spot_seen(const Session &session, const ScenePlace &spot);

// the same, computed again only when the spot's loaded ranges or its radius are others
class SpotSeenBook
{
public:
    const SpotSeen &of(const Session &session, const ScenePlace &spot);
    void clear() { kept_.clear(); }

private:
    struct Kept
    {
        float radius_m = 0.0f;
        std::vector<std::uint64_t> loaded;
        SpotSeen seen;
    };
    std::map<std::string, Kept> kept_; // by the place's id
};
