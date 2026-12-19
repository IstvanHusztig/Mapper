#pragma once

// Draws points and lines with OpenGL 3.3 (presentation layer). Everything here needs a current OpenGL context.

#include "cloud_surfaces.h"
#include "colour.h"
#include "scene.h"

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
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

    // false: the graphics card has no memory for them; the buffer is then empty and draws nothing. The points'
    // surfaces go: they were the old points'.
    bool set(const std::vector<CloudPoint> &points);
    // The surface each of its points stands on, for the discs (per-term-probes 10.6l): one per point, in the points'
    // order. false, and none kept: another number of them than points, or no memory on the graphics card.
    bool set_surfaces(const std::vector<SurfacePoint> &surfaces);
    void clear_surfaces();
    bool has_surfaces() const { return surface_buffer_ != 0; }

private:
    friend class Renderer;
    unsigned int array_ = 0;
    unsigned int buffer_ = 0;
    unsigned int surface_buffer_ = 0; // 0: none
    int size_ = 0;
};

// A web of lines between a cloud's points (10.6l, a test round; point_web.h): the cloud's points once more, in the
// order the lines count them, and two of them a line.
class CloudWeb
{
public:
    CloudWeb() = default;
    ~CloudWeb();
    CloudWeb(const CloudWeb &) = delete;
    CloudWeb &operator=(const CloudWeb &) = delete;

    // false: the graphics card has no memory for it; it is then empty and draws nothing
    bool set(const std::vector<CloudPoint> &points, const std::vector<std::uint32_t> &lines);
    // other lines between the same points
    bool set_lines(const std::vector<std::uint32_t> &lines);
    void clear();
    // false: nothing on the card (not set, cleared, or it had no memory): set() is needed, not set_lines()
    bool loaded() const { return lines_ != 0; }

private:
    friend class Renderer;
    CloudBuffer points_;
    unsigned int lines_ = 0; // the element buffer; 0: none
    int indices_ = 0;
};

// The points on a surface drawn as discs lying in it (10.6l). share: the disc's radius as a share of the points' spacing
// on the surface (0: no discs, every point as it is without them); spacing_px: the spacing the cloud is drawn at
// (CubeView), which the discs of a cloud drawn thinner than it is grow to.
struct CloudDiscs
{
    float share = 0.0f;
    float spacing_px = 1.0f;
};

// Points behind a surface not drawn (per-term-probes 10.6m): a point is left out when points at least margin_m nearer to
// the eye stand all around it on the screen, across a gap of at most gap_m at their distance (and at least least_gap_px).
// Nothing is computed beforehand. A larger opening, and what is open to one side, is looked through as before.
struct CloudHiding
{
    bool on = false;
    float gap_m = 0.04f, margin_m = 0.10f;
    float least_gap_px = 3.5f;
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
    // With discs, a buffer that has its points' surfaces draws those on a surface as discs: a disc is never smaller
    // than the point itself (size_px), and a point without a surface, or nearer to the surface's end than its disc is
    // large, is the point it is without them.
    void begin_cloud(ColourMode mode, const ValueRange &range, float edge_shading, const CloudDiscs &discs = {}, const CloudHiding &hiding = {});
    // the first `count` points only (all: -1)
    void draw_cloud(const CloudBuffer &points, const Eigen::Affine3f &placement, float size_px, int count = -1);
    // only these runs of its points
    void draw_cloud(const CloudBuffer &points, const Eigen::Affine3f &placement, float size_px, const CloudRuns &runs);
    // the web's lines, coloured as its points are; between begin_cloud and end_cloud
    // width_px: over 1, each line is a strip; runs: which lines (first and count, in lines)
    void draw_cloud_web(const CloudWeb &web, const Eigen::Affine3f &placement, float width_px, const std::vector<std::pair<std::uint32_t, std::uint32_t>> &runs);
    // spacing_px: what the cloud was drawn at, given back with the frame's time
    void end_cloud(float spacing_px = 0.0f);
    // The depth (0 to 1) of the nearest thing drawn within a few pixels of this place of the view (from its upper left
    // corner); none where nothing is. Within the frame, after end_cloud: waits for the card, so only on a click.
    std::optional<float> depth_at(const Eigen::Vector2f &at) const;
    // the graphics card's time for the clouds of a frame drawn earlier (between begin_cloud and the edge shading, read
    // without waiting) and the spacing it was drawn at; none while no earlier frame's time is ready
    struct CloudTiming
    {
        float spacing_px = 0.0f;
        double ms = 0.0;
    };
    std::optional<CloudTiming> take_cloud_timing();

    void draw_points(const VertexBuffer &vertices, float size_px, const Eigen::Affine3f &placement = Eigen::Affine3f::Identity());
    // every two vertices are a line
    void draw_lines(const VertexBuffer &vertices);

private:
    // the off-screen picture, of the view's size
    void prepare_target();
    // the program a buffer's points are drawn with, its uniforms set; the buffer bound
    void prepare_cloud(const CloudBuffer &points, const Eigen::Affine3f &placement, float size_px);
    void set_disc_uniforms();
    // the off-screen picture's nearest points per block of 2, 4, 8 ... pixels, for the hiding
    void find_nearest();
    void set_hiding_uniforms();

    unsigned int program_ = 0;       // placed vertices with a colour each
    unsigned int cloud_program_ = 0; // placed points, coloured through the ramp
    unsigned int disc_program_ = 0;  // the same, those on a surface as discs
    unsigned int web_program_ = 0;   // lines between placed points as strips of a width
    CloudDiscs discs_;
    float most_point_px_ = 64.0f; // the largest point the graphics card draws
    unsigned int edge_program_ = 0;  // the off-screen picture, its edges darkened
    unsigned int no_vertices_ = 0;   // the array for edge_program_, which needs none

    unsigned int ramp_ = 0; // a texture
    std::optional<ColourMode> ramp_mode_;

    unsigned int target_ = 0, target_colour_ = 0, target_depth_ = 0;
    int target_width_ = 0, target_height_ = 0;

    int x_ = 0, y_ = 0, width_ = 0, height_ = 0;
    Eigen::Vector3f background_ = Eigen::Vector3f::Zero();
    Eigen::Matrix4f view_ = Eigen::Matrix4f::Identity(), projection_ = Eigen::Matrix4f::Identity(), map_to_clip_ = Eigen::Matrix4f::Identity();
    float edge_shading_ = 0.0f;
    CloudHiding hiding_;
    bool off_screen_ = false; // the clouds are drawn into the off-screen picture: the edge shading or the hiding is on
    unsigned int nearest_program_ = 0, nearest_ = 0, nearest_target_ = 0; // nearest_: a texture, a level per block size
    int nearest_levels_ = 0;

    // a few frames' timer queries in turn: one is read once the card has its answer
    static constexpr int timings = 4;
    unsigned int queries_[timings] = {};
    float query_spacing_[timings] = {};
    bool query_pending_[timings] = {};
    int next_query_ = 0;
    bool timing_ = false; // a query is running in this frame
};
