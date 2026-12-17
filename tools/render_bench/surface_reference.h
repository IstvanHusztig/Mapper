#pragma once

// Which surface a line of sight meets first, from a result's raw points (per-term-probes 10.4b, design D36): the
// yardstick of `render_bench <result> --surface`, with nothing of the rule it judges (surface_pick): a 3 cm thin line
// through points that were never thinned.

#include <service_ports.h>

#include <Eigen/Core>

#include <optional>
#include <vector>

struct SightLine
{
    Eigen::Vector3f origin, direction; // the direction a unit vector
};

struct ReferenceRule
{
    float line_m = 0.03f;        // a point this near to the line is on it
    std::size_t enough = 5;      // points on the line make a surface,
    float within_m = 0.15f;      // along this much of it
    std::size_t scattered = 3;   // points in front of it, by more than in_front_m: the line is undecided
    float in_front_m = 0.30f;
    float normal_radius_m = 0.20f; // of the raw points the surface's normal is fitted to
};

struct SightReference
{
    bool decided = false;
    Eigen::Vector3f position = Eigen::Vector3f::Zero();
    std::optional<Eigen::Vector3f> normal; // none where the surface is not flat
    // how far an answer is off: across the surface where it is flat, else straight
    float off_m(const Eigen::Vector3f &answer) const;
};

// how many raw points lie on each line within half a step (0.15 m) of these places along it, and the nearest raw point
// to the line there [m]: what the raw points say where an answer differs
struct RawAt
{
    std::size_t on_line = 0;
    float nearest_m = 1.0f;
};
std::vector<RawAt> raw_at(const std::vector<Eigen::Vector3f> &raw, const std::vector<SightLine> &lines, const std::vector<float> &along, ParallelExecutor &parallel);

std::vector<SightReference> first_surfaces(const std::vector<Eigen::Vector3f> &raw, const std::vector<SightLine> &lines, ParallelExecutor &parallel,
                                           const ReferenceRule &rule = ReferenceRule{});
