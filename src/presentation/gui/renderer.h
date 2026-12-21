#pragma once

// Draws points and lines with OpenGL 3.3 (presentation layer). Everything here needs a current OpenGL context.

#include "colour.h"
#include "cursor_pivot.h"
#include "scene.h"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

struct Vertex
{
    Eigen::Vector3f position;
    Eigen::Vector3f colour;
};

// vertices in the graphics card's memory
class VertexBuffer
{
public:
    VertexBuffer();
    ~VertexBuffer();
    VertexBuffer(const VertexBuffer &) = delete;
    VertexBuffer &operator=(const VertexBuffer &) = delete;

    // replaces what is there
    void set(const std::vector<Vertex> &vertices);

private:
    friend class Renderer;
    unsigned int array_ = 0;
    unsigned int buffer_ = 0;
    int size_ = 0;
};

// a cloud's points in the graphics card's memory, with what they can be coloured by
class CloudBuffer
{
public:
    CloudBuffer();
    ~CloudBuffer();
    CloudBuffer(const CloudBuffer &) = delete;
    CloudBuffer &operator=(const CloudBuffer &) = delete;

    // false: the graphics card has no memory for them; the buffer is then empty and draws nothing
    bool set(const std::vector<CloudPoint> &points);

private:
    friend class Renderer;
    unsigned int array_ = 0;
    unsigned int buffer_ = 0;
    int size_ = 0;
};

// Points behind a surface not drawn (per-term-probes 10.6m, 10.6n). A surface is at a place of the picture where points
// stand all around it (no half turn free of them) with no empty circle between them wider than gap_m at their distance
// (on the screen: at least twice least_reach_px): the nearest such layer of points, margin_m thick. A point more than
// margin_m behind it is left out, and it covers what is drawn afterwards (the trajectory). fill: its empty pixels take
// the colour of its points around them, so a wall looks closed; a surface's rim, a rail and a branch have a side free
// and stay the points they are. Nothing is computed beforehand, and no point is moved or added to the cloud.
struct CloudHiding
{
    bool on = false;
    float gap_m = 0.06f, margin_m = 0.10f;
    float least_reach_px = 2.5f;
    bool fill = false;
};

// runs of a cloud's points: where each starts, and how many points
struct CloudRuns
{
    std::vector<int> first, count;
    void clear()
    {
        first.clear();
        count.clear();
    }
    void add(std::uint32_t from, std::uint32_t points)
    {
        first.push_back(static_cast<int>(from));
        count.push_back(static_cast<int>(points));
    }
};

class Renderer
{
public:
    // throws std::runtime_error if the driver doesn't accept the shaders
    Renderer();
    ~Renderer();
    Renderer(const Renderer &) = delete;
    Renderer &operator=(const Renderer &) = delete;

    // clears the window and draws from here on into the part of it from (x, y), its lower left corner, of this many
    // pixels; placed by view and projection
    void begin(int x, int y, int width, int height, const Eigen::Vector3f &background, const Eigen::Matrix4f &view, const Eigen::Matrix4f &projection);

    // The point cloud: draw_cloud between these two, always as a pair (a timer query runs between them). edge_shading, 0 (none) to 1: darkens the pixels that lie behind their
    // neighbours (eye-dome lighting), so it comes before everything else that is drawn.
    void begin_cloud(ColourMode mode, const ValueRange &range, float edge_shading, const CloudHiding &hiding = {});
    // the first `count` points only (all: -1)
    void draw_cloud(const CloudBuffer &points, const Eigen::Affine3f &placement, float size_px, int count = -1);
    // only these runs of its points
    void draw_cloud(const CloudBuffer &points, const Eigen::Affine3f &placement, float size_px, const CloudRuns &runs);
    // spacing_px: what the cloud was drawn at, given back with the frame's time
    void end_cloud(float spacing_px = 0.0f);
    // The depth (0 to 1) of the nearest thing drawn within a few pixels of this place of the view (from its upper left
    // corner); none where nothing is. Within the frame, after end_cloud: waits for the card, so only on a click.
    std::optional<float> depth_at(const Eigen::Vector2f &at) const;
    // The depths of the pixels within `reach` of this place of the view (a square, cut at the view's edges), as drawn so
    // far in the frame: the live preview's rotation point (10.6r). Waits for the card, as depth_at.
    DepthBlock depths_around(const Eigen::Vector2f &at, int reach) const;
    // Whether something drawn in this frame lies before this place of the map, or it is outside the view: a trajectory
    // node behind a surface (CloudHiding). Within the frame, after end_cloud and before the trajectory's own points are
    // drawn, which would cover each other; waits for the card, so for a click and the few places' numbers only.
    bool covered(const Eigen::Vector3f &place) const;
    // the graphics card's time for the clouds of a frame drawn earlier (between begin_cloud and the edge shading, read
    // without waiting) and the spacing it was drawn at; none while no earlier frame's time is ready
    struct CloudTiming
    {
        float spacing_px = 0.0f;
        double ms = 0.0;
    };
    std::optional<CloudTiming> take_cloud_timing();

    void draw_points(const VertexBuffer &vertices, float size_px, const Eigen::Affine3f &placement = Eigen::Affine3f::Identity());
    // points that read as a line of two colours, the inner on the outer, both hidden by what is drawn before; what is
    // drawn after them at the same places (the trajectory) does not show. raised: the same points a little nearer.
    void draw_outlined(const VertexBuffer &outer, float outer_px, const VertexBuffer &inner, float inner_px, const VertexBuffer &raised);
    // every two vertices are a line; on_top: whatever lies before it
    void draw_lines(const VertexBuffer &vertices, bool on_top = false);

private:
    // the off-screen picture, of the view's size
    void prepare_target();
    // the program a buffer's points are drawn with, its uniforms set; the buffer bound
    void prepare_cloud(const CloudBuffer &points, const Eigen::Affine3f &placement, float size_px);
    // the off-screen picture's nearest points per block of 2, 4, 8 ... pixels, for the hiding
    void find_nearest();
    // the surfaces of the off-screen picture (one for 2 x 2 pixels), then what each pixel shows with the points
    // behind them hidden and the surface's depth there, each into a picture of its own
    void find_surfaces();
    void size_surfaces();

    unsigned int program_ = 0;       // placed vertices with a colour each
    unsigned int cloud_program_ = 0; // placed points, coloured through the ramp
    unsigned int edge_program_ = 0;  // the off-screen picture, its edges darkened
    unsigned int no_vertices_ = 0;   // the array for edge_program_, which needs none

    unsigned int ramp_ = 0; // a texture
    std::optional<ColourMode> ramp_mode_;

    unsigned int target_ = 0, target_colour_ = 0, target_depth_ = 0;
    int target_width_ = 0, target_height_ = 0;

    int x_ = 0, y_ = 0, width_ = 0, height_ = 0;
    Eigen::Vector3f background_ = Eigen::Vector3f::Zero();
    Eigen::Matrix4f projection_ = Eigen::Matrix4f::Identity(), map_to_clip_ = Eigen::Matrix4f::Identity();
    float edge_shading_ = 0.0f;
    CloudHiding hiding_;
    bool off_screen_ = false; // the clouds are drawn into the off-screen picture: the edge shading or the hiding is on
    unsigned int nearest_program_ = 0, nearest_ = 0, nearest_target_ = 0; // nearest_: a texture, a level per block size
    int nearest_levels_ = 0;
    unsigned int surface_program_ = 0, surface_target_ = 0, surface_colour_ = 0, surface_depths_ = 0;
    unsigned int shown_program_ = 0, shown_target_ = 0, shown_colour_ = 0, shown_depths_ = 0;
    bool surfaces_sized_ = false; // their textures are of the view's size

    // a few frames' timer queries in turn: one is read once the card has its answer
    static constexpr int timings = 4;
    unsigned int queries_[timings] = {};
    float query_spacing_[timings] = {};
    bool query_pending_[timings] = {};
    int next_query_ = 0;
    bool timing_ = false; // a query is running in this frame
};
