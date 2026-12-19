#pragma once

// Which points of a cloud stand on a surface, how the surface lies there and how far apart its points stand
// (per-term-probes 10.6l): what a view needs to draw such a point as a small disc lying in the surface, so that a wall
// looks closed. Points of trees, rails, edges and anything without a clear surface get nothing and stay points, as do
// the points on a surface's margin (the user, 2026-12-18). The points are never moved: a disc stands where its point
// does. Without OpenGL.
//
// The rule works on cells: the points' moments are collected per cell, and a cell is judged from its block (itself and
// its 26 neighbours). A surface: the block's points are spread wide in two directions and thin in the third (a strip
// narrower than about two cells is a rail, not a surface). Where a block
// holds too few points to tell (a flat wall thinned to 10 cm), the cells twice and four times as large are asked.
// A margin: the block's points lie to one side of the cell, which says where the surface ends; every point is told how
// far it stands from that end, and one nearer to it than its disc is large gets none (has_disc), so no disc reaches
// beyond the surface.

#include <Eigen/Core>

#include <array>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

class ParallelExecutor;

// what a point's disc needs, as it goes to the graphics card
struct SurfacePoint
{
    std::array<std::int8_t, 2> normal{}; // of the surface, octahedral (surface_normal)
    std::uint8_t spacing = 0;            // 0: no surface there, the point stays a point; else surface_spacing_m
    std::uint8_t end = 0;                // how far the surface's end is (surface_end_m); surface_no_end: none near
    bool operator==(const SurfacePoint &) const = default;
};
static_assert(sizeof(SurfacePoint) == 4);
constexpr std::uint8_t surface_no_end = 255;
constexpr float surface_end_step_m = 0.002f;
inline float surface_end_m(const SurfacePoint &point) { return static_cast<float>(point.end) * surface_end_step_m; }

// a unit vector in two bytes and back (within about 1.5 degrees)
std::array<std::int8_t, 2> octahedral(const Eigen::Vector3f &unit);
Eigen::Vector3f surface_normal(const SurfacePoint &point);
// How far apart the surface's points stand [m], in steps of 3.5 %: 1.38 over the root of the points per square metre
// seen from the front. A disc of 0.71 of it around every point lays three discs over each place, which closes the
// surface however unevenly the points stand (measured on a 2.5 cm overview: 98 %; half of it 84 %).
std::uint8_t surface_spacing_code(double spacing_m);
float surface_spacing_m(std::uint8_t code);
// The spacing over the distance from a point to its neighbour (one over the root of the points per square metre).
constexpr float surface_spacing_per_neighbour = 1.38f;
// a disc's radius as a share of the spacing, from its radius as a share of the distance to the neighbour (0.5: the
// discs of two neighbours just touch; the user, 2026-12-18)
inline float disc_share(float of_neighbour_distance) { return of_neighbour_distance / surface_spacing_per_neighbour; }
// whether a point is drawn as a disc of this share of its spacing: on a surface, and no nearer to its end than the
// disc is large (the cloud's shader has the same rule)
bool has_disc(const SurfacePoint &point, float share);

struct CloudSurfaceRule
{
    static constexpr int levels = 3;
    double cell_m = 0.05;        // the finest cells; each further level twice as large
    std::size_t min_points = 12; // in a block, to judge it; fewer: the next level is asked
    double min_width = 0.5;      // of a cell: the root of the middle eigenvalue at least (a block filled across has 0.87)
    double max_thickness = 0.45; // the root of the smallest eigenvalue over the root of the middle one
    // the surface ends near: the block's centre of points lies this far from the cell's centre within the surface, as a
    // share of the cell and as a multiple of what the points' number lets it lie off by chance
    double min_offset = 0.1, min_offset_sigmas = 3.0;
};

class CloudSurfaces
{
public:
    // each_stands_for: the points given are one in this many of the cloud's (a large cloud judged from a part of it)
    explicit CloudSurfaces(const CloudSurfaceRule &rule = CloudSurfaceRule(), double each_stands_for = 1.0);
    void add(const Eigen::Vector3f &position);
    // after the last point, once; the same result with any executor. The points' sums go, the verdicts stay.
    void judge(ParallelExecutor &parallel);
    // of a point of the cloud, after judge(); also of one that was not among the points given
    SurfacePoint of(const Eigen::Vector3f &position) const;
    // the memory the verdicts take
    std::size_t bytes() const;

    struct Counts
    {
        std::size_t cells = 0, judged = 0, surface = 0, margin = 0; // judged: enough points in the block; margin: a surface that ends near
    };
    std::array<Counts, CloudSurfaceRule::levels> counts() const { return counts_; }

private:
    // a cell's points, until they are judged
    struct Cell
    {
        std::uint32_t points = 0;
        Eigen::Vector3d sum = Eigen::Vector3d::Zero(); // of the points, from the cell's centre
        std::array<double, 6> outer{};                 // xx, xy, xz, yy, yz, zz of the same
    };
    using Cells = std::unordered_map<std::uint64_t, Cell>;
    struct Judged
    {
        std::uint64_t cell = 0;
        SurfacePoint surface;     // its end: none
        bool enough = false;      // points in its block
        bool ends = false;        // the surface ends near:
        std::array<std::int8_t, 2> end_along{}; // in this direction (octahedral, within the surface),
        float end_at = 0.0f;                    // this far from the cell's centre
    };
    Judged judge_cell(int level, std::uint64_t key) const;

    CloudSurfaceRule rule_;
    double each_stands_for_ = 1.0;
    std::array<Cells, CloudSurfaceRule::levels> cells_;
    std::array<std::vector<Judged>, CloudSurfaceRule::levels> judged_; // by cell
    std::array<Counts, CloudSurfaceRule::levels> counts_{};
};
