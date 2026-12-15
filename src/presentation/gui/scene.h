#pragma once

// What the view draws (presentation layer), apart from any run and without ImGui, GLFW or OpenGL: a list of sessions,
// each a recording's point cloud and trajectory. Today there is one, the current run's (RunView fills it).

#include "colour.h"

#include <window_verdict.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

struct CloudPoint
{
    Eigen::Vector3f position;
    float reflectivity; // as recorded
    float time_s;       // since the recording's start
    float distance_m = 0.0f; // from the sensor when it was measured
};

// a part of a cloud that goes to the graphics card as one
struct CloudChunk
{
    std::vector<CloudPoint> points;
    std::uint64_t revision = 0; // another one after every change, never the same twice in a session
};

struct TrajectoryNode
{
    Eigen::Vector3f position;
    std::size_t window;  // from 0
    float time_s = 0.0f; // since the recording's start
};

// whether the LiDAR held a window's travel
enum class LidarHold
{
    NotMeasured,
    Held,
    NotHeld,
    AtRest
};

// what the run found about one of its windows
struct SessionWindow
{
    std::optional<WindowVerdict> verdict; // empty: not judged
    LidarHold lidar = LidarHold::NotMeasured;
};

// what its part of the trajectory is coloured by
enum class WindowState
{
    NotJudged,
    Good,    // no flag
    Warning, // a flag, or the LiDAR did not hold the travel
    Bad      // bent severely
};
WindowState window_state(const SessionWindow &window);

class Session
{
public:
    static constexpr std::size_t chunk_points = 100000;

    std::string name;
    Colour colour; // among other sessions
    bool shown = true;
    Eigen::Affine3f placement = Eigen::Affine3f::Identity(); // of everything in it, in the scene
    std::vector<SessionWindow> windows;                      // by TrajectoryNode::window; empty until a run has ended

    void add_point(const CloudPoint &point);
    void clear_cloud();
    // keeps one point per voxel of this grid, the first in the cloud's order (the live preview at its limit, the user
    // 2026-12-15: a coarser grid instead of stopping)
    void thin_cloud(float grid_m);
    const std::vector<CloudChunk> &cloud() const { return chunks_; }
    std::size_t points() const { return points_; }
    // the ends of a mode's ramp: the time from the lowest to the highest, all others without the lowest and the
    // highest 2 % of the points (a few stray ones would take most of the colours); a place is the one in the scene
    ValueRange range(ColourMode mode) const;

    // one that was not judged where there is none
    SessionWindow window(std::size_t number) const { return number < windows.size() ? windows[number] : SessionWindow(); }

    void add_node(const TrajectoryNode &node);
    void clear_nodes();
    const std::vector<TrajectoryNode> &nodes() const { return nodes_; }
    std::uint64_t nodes_revision() const { return nodes_revision_; }

private:
    std::vector<CloudChunk> chunks_;
    std::uint64_t revision_ = 0;
    std::size_t points_ = 0;
    ValueRange times_;
    std::vector<std::uint32_t> reflectivities_; // points by reflectivity
    std::vector<std::uint32_t> places_[3];      // points by x, y and z (place_step_m in scene.cpp)
    std::vector<std::uint32_t> distances_;      // points by distance, per 0.1 m
    std::vector<TrajectoryNode> nodes_;
    std::uint64_t nodes_revision_ = 0;
};

struct NodePick
{
    std::size_t session, node;
};

struct Scene
{
    std::vector<Session> sessions;
    std::optional<NodePick> pick; // the node the user clicked on

    // the picked node's session; nullptr: none is picked, or it is gone or hidden
    const Session *picked_session() const;
    // of it; only if there is one
    const TrajectoryNode &picked_node() const { return sessions[pick->session].nodes()[pick->node]; }

    // of the shown sessions
    std::size_t points() const;
    ValueRange range(ColourMode mode) const;
    // where they are in the scene
    std::vector<Eigen::Vector3f> shown_points() const;
    std::vector<Eigen::Vector3f> shown_nodes() const;
};
