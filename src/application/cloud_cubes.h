#pragma once

// A point cloud cut into cubes (per-term-probes 10.6g, design D37), each drawn only as densely as its distance can
// show and not at all outside the view: what a frame costs then follows the window's pixels, not the cloud's size.
// The order of the points and what a view needs of them, without OpenGL.

#include "overview_thinning.h"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

constexpr float cloud_cube_m = 3.0f; // a side (measured, design D37)
constexpr float cloud_spacing_px = 1.0f; // between two points on the screen, at a cube's nearest place

// Cubes near to each other have keys near to each other (Morton order), so points sorted by it lie together in memory.
std::uint64_t cloud_cube_key(const Eigen::Vector3f &position, float side_m = cloud_cube_m);

// one cube's points: a run of the cut cloud, the points kept on the coarsest grids first
struct CloudCube
{
    Eigen::AlignedBox3f box;
    std::uint32_t first = 0;
    std::array<std::uint32_t, coarser_grid_levels + 1> at{}; // at[l]: how many are kept on coarser level l; at[0]: all
};

struct CutCloud
{
    std::vector<std::uint32_t> order; // the point that stands at each place
    std::vector<CloudCube> cubes;
};

// Cuts the points into cubes. levels: for each point on how many coarser grids it is kept (coarser_levels; more than
// coarser_grid_levels: on all). Within a level the points are laid so that any first part of them is spread evenly over
// the cube and neighbours still stand near each other in memory (even_passes).
CutCloud cut_into_cubes(const std::vector<Eigen::Vector3f> &positions, const std::vector<std::uint8_t> &levels, float side_m = cloud_cube_m);

// The grid the coarser levels of a section at full density start from: its points stand about so far apart.
constexpr double section_finest_m = 0.004;
// the same for saved points: they are laid in the order of their cubes, the levels counted from this grid
std::vector<CloudCube> lay_in_cubes(std::vector<SavedPoint> &points, double finest_m);

// The numbers 0 to n-1 in passes: each pass goes through all of them in wide steps, the next ones fill the gaps. With
// the points in the order of their place, any first part of the passes is an even, thinner picture of them.
std::vector<std::uint32_t> even_passes(std::uint32_t n);

// What one view needs of each cube. to_clip: the camera's projection times its view times the cloud's placement; height:
// the view's, in (square) pixels.
class CubeView
{
public:
    // one point every spacing_px pixels at a cube's nearest place
    CubeView(const Eigen::Matrix4f &to_clip, float height, float spacing_px);

    bool perspective() const { return perspective_; }
    // the wanted distance between two points at depth 1 m (perspective), or everywhere [m]
    double spacing_per_m() const { return spacing_per_m_; }
    bool sees(const Eigen::AlignedBox3f &box) const;
    // the distance between two points that gives spacing_px pixels at the box's nearest place in view [m]; 0 where the
    // camera is in it
    double spacing_m(const Eigen::AlignedBox3f &box) const;
    // how many of the cube's points to draw, the first ones: 0 out of view; between two grids in proportion, so that
    // nothing jumps while the view moves. finest_m: the grid the levels start from.
    std::uint32_t points_of(const CloudCube &cube, double finest_m) const;

private:
    Eigen::Matrix<float, 5, 4> sides_;    // a point is in view where each is positive
    Eigen::Matrix<float, 5, 3> reach_;    // their directions, absolute
    Eigen::Vector4f depth_;               // along the camera's axis (perspective)
    Eigen::Vector3f eye_ = Eigen::Vector3f::Zero();
    bool perspective_ = true;
    float corner_cosine_ = 1.0f;          // of the angle between the camera's axis and the view's corner
    double spacing_per_m_ = 0.0;          // at depth 1 (perspective), or anywhere
};

// the first points of the cube that stand this far apart
std::uint32_t points_at_spacing(const CloudCube &cube, double finest_m, double spacing_m);

// The spacing of the points while the view moves (the user, 2026-12-18: full detail at rest, a frame in time while
// moving): as at rest while the graphics card keeps a frame's time; over it wider at once, as much as it is over; back
// slowly. At rest every frame is drawn at cloud_spacing_px, whatever its time.
class MovingSpacing
{
public:
    static constexpr double frame_ms = 33.0;
    static constexpr float widest_px = 8.0f;
    static constexpr float most_at_once = 1.5f; // a single late frame must not thin the view for seconds
    // the card's time [ms] for a frame drawn at this spacing, a full one at rest too
    void measured(double ms, float spacing_px);
    float px() const { return px_; }

private:
    float px_ = cloud_spacing_px;
};
