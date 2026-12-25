#pragma once

// The surfaces of the point cloud under the mouse (presentation layer; per-term-probes 10.4b, design D36), without
// ImGui, GLFW or OpenGL. A point cloud has no surfaces: a place on the line of sight is on one when enough measured
// points lie around it, judged in metres, so the answer does not depend on the distance or the zoom.

#include "picking.h"
#include "scene.h"

#include <service_ports.h>

#include <Eigen/Core>

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

// The rule's constants (design D36).
struct SurfaceRule
{
    // of the points on flat surfaces as drawn now (the overview's grid at its level); never less than this: a patch of a
    // few centimetres is the sensor's noise and not the surface (the user, 2026-12-25, at full density)
    double spacing_m = 0.10;
    std::size_t neighbours = 16;  // the patch reaches to this one,
    double min_radius_m = 0.15;   // and at least this far
    double max_spacings = 3.0;    // a patch larger than this many spacings is stray points
    double hole = 0.5;            // of the patch's radius: the nearest point is within it (or within one spacing)
    double edge = 0.42;           // of the patch's radius: the points' centroid is within it, or else
    double around_spacings = 1.5; // the points within this many spacings (or the patch) stand around the place,
    double widest_gap_deg = 150;  // with no wider gap between two directions: a wall's points beside a denser object
    double flat = 0.3;            // the patch's thickness at most this part of its middle spread: tilted with it
    std::size_t fitted = 200;     // at most this many of a patch's points are fitted, evenly taken (full density)
    double max_pixels = 400.0;    // points farther from the cursor on the screen are not read
    double spacing_per_m = 0.0;   // the overview thinned by its distance (design D37): the spacing grows by this per metre
    double spacing_at(double distance_m) const { return std::max(spacing_m, spacing_per_m * distance_m); }
    double max_radius_at(double distance_m) const { return max_spacings * spacing_at(distance_m); }
};

struct SurfaceHit
{
    Eigen::Vector3f position = Eigen::Vector3f::Zero(); // in the map, on the line of sight
    Eigen::Vector3f normal = Eigen::Vector3f::UnitZ();  // of the patch, towards the viewer; along the line when not flat
    bool flat = false;
    float distance_m = 0.0f; // along the line of sight (from the eye; in orthographic projection from the near plane)
    float radius_m = 0.0f;   // the patch's
    std::size_t session = 0; // of the measured point nearest to the position,
    float time_s = 0.0f;     // and its time (CloudPoint::time_s)
};

// The points drawn now, sorted into tiles of the screen for one camera. Holds pointers into the scene: built again
// whenever the camera, the view's size or what is drawn changes.
class SurfacePicker
{
public:
    // map_to_clip: the camera's projection times its view
    void build(const Scene &scene, const DrawnCloud &drawn, const Eigen::Matrix4f &map_to_clip, float width, float height, ParallelExecutor &parallel);
    void clear();
    std::size_t points() const { return count_; } // in view

    // the surfaces along the line of sight through this pixel, nearest first, at most max_surfaces of them
    std::vector<SurfaceHit> surfaces_at(const Eigen::Vector2f &cursor, const SurfaceRule &rule, std::size_t max_surfaces) const;

private:
    static constexpr int tile_px = 8;
    struct Source
    {
        const std::vector<CloudPoint> *points = nullptr;
        std::size_t session = 0;
        std::uint32_t first = 0; // the number of its first point among all sources'
        std::vector<PointRun> runs; // the points drawn
    };
    struct Entry
    {
        Eigen::Vector3f position; // in the map; kept here, as a lookup reads the points of a tile one after the other
        float depth;              // along the camera's axis
        std::uint32_t point;      // among all sources'
    };
    struct Ray
    {
        Eigen::Vector3d origin, direction;
    };
    struct Near; // a point near the line of sight
    struct Patch;
    struct Piece;
    class Search;

    void take_sources(const Scene &scene, const DrawnCloud &drawn, const Eigen::Matrix4f &map_to_clip);
    void project_run(Piece &piece, const Source &source, const Eigen::Matrix4f &to_clip, float depth_scale, std::size_t from, std::size_t to) const;
    void project(Piece &piece, const Eigen::Matrix4f &map_to_clip, std::size_t tiles) const;
    void place(std::vector<Piece> &pieces, std::size_t tiles, ParallelExecutor &parallel);
    void sort_tiles(std::size_t tiles, ParallelExecutor &parallel);

    Ray ray_through(const Eigen::Vector2f &cursor) const;
    // only the points no deeper than `farthest`
    std::vector<Near> near_line(const Eigen::Vector2f &cursor, const Ray &ray, const SurfaceRule &rule, double farthest) const;
    std::vector<SurfaceHit> surfaces_within(const Eigen::Vector2f &cursor, const SurfaceRule &rule, std::size_t max_surfaces, double farthest) const;
    const Source &source_of(std::uint32_t point) const;

    std::vector<Source> sources_;
    std::vector<Eigen::Affine3f> placements_; // by session
    std::vector<std::uint32_t> tile_start_;   // per tile, and the end
    std::vector<float> tile_nearest_;         // the depth of its nearest point; infinite without one
    float deepest_ = 0.0f;                    // of all points
    // not a vector: hundreds of megabytes that a vector would first fill with zeros on one thread; kept between two builds
    std::unique_ptr<Entry[]> entries_;
    std::size_t count_ = 0, room_ = 0;
    int columns_ = 0, rows_ = 0;
    float width_ = 0.0f, height_ = 0.0f;
    bool perspective_ = true;
    double pixels_ = 1.0; // per metre at depth 1 (perspective), or at any depth
    Eigen::Matrix4d clip_to_map_ = Eigen::Matrix4d::Identity();
};
