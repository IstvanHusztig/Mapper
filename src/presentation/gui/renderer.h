#pragma once

// Draws points and lines with OpenGL 3.3 (presentation layer). Everything here needs a current OpenGL context.

#include <Eigen/Core>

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

class Renderer
{
public:
    // throws std::runtime_error if the driver doesn't accept the shader
    Renderer();
    ~Renderer();
    Renderer(const Renderer &) = delete;
    Renderer &operator=(const Renderer &) = delete;

    // clears the window and draws from here on into the part of it from (x, y), its lower left corner, of this many
    // pixels; map_to_clip places what is drawn
    void begin(int x, int y, int width, int height, const Eigen::Vector3f &background, const Eigen::Matrix4f &map_to_clip);
    void draw_points(const VertexBuffer &vertices, float size_px);
    // every two vertices are a line
    void draw_lines(const VertexBuffer &vertices);

private:
    unsigned int program_ = 0; // for points and lines alike: placed vertices with a colour each
    int map_to_clip_location_ = -1;
};
