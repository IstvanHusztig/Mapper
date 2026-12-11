#pragma once

// What the view draws (presentation layer), apart from any run and without ImGui, GLFW or OpenGL: a list of sessions,
// each a recording's point cloud and trajectory. Today there is one, the current run's (RunView fills it).

#include "colour.h"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

struct CloudPoint
{
    Eigen::Vector3f position;
    float reflectivity; // as recorded
    float time_s;       // since the recording's start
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
    std::size_t window;
};

class Session
{
public:
    static constexpr std::size_t chunk_points = 100000;

    std::string name;
    Colour colour; // among other sessions
    bool shown = true;
    Eigen::Affine3f placement = Eigen::Affine3f::Identity(); // of everything in it, in the scene

    void add_point(const CloudPoint &point);
    void clear_cloud();
    const std::vector<CloudChunk> &cloud() const { return chunks_; }
    std::size_t points() const { return points_; }
    // the ends of a mode's ramp: height (in the scene) and time from the lowest to the highest, reflectivity without the
    // lowest and the highest 2 % of the points
    ValueRange range(ColourMode mode) const;

    void add_node(const TrajectoryNode &node);
    void clear_nodes();
    const std::vector<TrajectoryNode> &nodes() const { return nodes_; }
    std::uint64_t nodes_revision() const { return nodes_revision_; }

private:
    std::vector<CloudChunk> chunks_;
    std::uint64_t revision_ = 0;
    std::size_t points_ = 0;
    Eigen::AlignedBox3f box_;
    ValueRange times_;
    std::vector<std::uint32_t> reflectivities_; // points by reflectivity
    std::vector<TrajectoryNode> nodes_;
    std::uint64_t nodes_revision_ = 0;
};

struct Scene
{
    std::vector<Session> sessions;

    // of the shown sessions
    std::size_t points() const;
    ValueRange range(ColourMode mode) const;
    // where they are in the scene
    std::vector<Eigen::Vector3f> shown_points() const;
    std::vector<Eigen::Vector3f> shown_nodes() const;
};
