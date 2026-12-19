#include "renderer.h"

#include <glad/gl.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>

namespace
{
    const char *const vertex_shader = R"(#version 330 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 colour;
uniform mat4 map_to_clip;
out vec3 vertex_colour;
void main()
{
    gl_Position = map_to_clip * vec4(position, 1.0);
    vertex_colour = colour;
}
)";

    const char *const fragment_shader = R"(#version 330 core
in vec3 vertex_colour;
out vec4 pixel_colour;
void main()
{
    pixel_colour = vec4(vertex_colour, 1.0);
}
)";

    // the quantity, in ColourMode's order: the height, x or y where the point is placed, or one of the point's own four
    const char *const cloud_vertex_shader = R"(#version 330 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 reflectivity_time_distance;
layout(location = 2) in float normalized_reflectivity;
uniform mat4 placement;
uniform int mode;
uniform vec2 range;
uniform sampler2D ramp;
vec3 colour_of(vec4 placed)
{
    float value = mode == 0 ? placed.z : mode == 1 ? placed.x : mode == 2 ? placed.y :
                  mode == 3 ? reflectivity_time_distance.x : mode == 4 ? reflectivity_time_distance.y :
                  mode == 5 ? reflectivity_time_distance.z : normalized_reflectivity;
    float at = clamp((value - range.x) / (range.y - range.x), 0.0, 1.0);
    return textureLod(ramp, vec2((at * 255.0 + 0.5) / 256.0, 0.5), 0.0).rgb;
}
uniform mat4 map_to_clip;
out vec3 vertex_colour;
void main()
{
    vec4 placed = placement * vec4(position, 1.0);
    gl_Position = map_to_clip * placed;
    vertex_colour = colour_of(placed);
}
)";

    // a triangle over the whole view
    const char *const edge_vertex_shader = R"(#version 330 core
void main()
{
    gl_Position = vec4(gl_VertexID == 1 ? 3.0 : -1.0, gl_VertexID == 2 ? 3.0 : -1.0, 0.0, 1.0);
}
)";

    // A block's nearest point, from the four blocks (at an odd end: up to nine) of half its side: its depth, and the
    // pixel it is at as y * width + x (exact in a float up to 16 million pixels). Level 0 is the depth picture itself.
    const char *const nearest_fragment_shader = R"(#version 330 core
uniform sampler2D depths;
uniform sampler2D finer; // only its level `level - 1` is read, over the first
uniform int level;
out vec2 nearest;
void main()
{
    ivec2 at = ivec2(gl_FragCoord.xy);
    ivec2 size = level == 1 ? textureSize(depths, 0) : textureSize(finer, level - 1);
    ivec2 low = 2 * at, high = low + 1;
    ivec2 last = max(size / 2, ivec2(1)) - 1;
    if (at.x == last.x)
        high.x = size.x - 1;
    if (at.y == last.y)
        high.y = size.y - 1;
    nearest = vec2(1.0, 0.0);
    for (int y = low.y; y <= high.y; y++)
        for (int x = low.x; x <= high.x; x++)
        {
            vec2 other = level == 1 ? vec2(texelFetch(depths, ivec2(x, y), 0).r, float(y * size.x + x)) : texelFetch(finer, ivec2(x, y), level - 1).rg;
            if (other.x < nearest.x)
                nearest = other;
        }
}
)";

    // Eye-dome lighting (Boucheny and Ribes, 2011): the mean of how far the pixel lies behind each of its eight
    // neighbours, relative to its distance (perspective: log2 of it) or to the view's width (orthographic).
    // Before it the hiding (CloudHiding): the pixels around, then the blocks of 2, 4, 8 ... pixels around, each by its
    // nearest point, so that a wall's points are found however far apart they stand on the screen. The directions of
    // those in front are kept in 16 sectors; with no half turn free of them the pixel's point is hidden.
    const char *const edge_fragment_shader = R"(#version 330 core
uniform sampler2D colours;
uniform sampler2D depths;
uniform mat4 projection;
uniform vec2 corner; // the view's, in the window
uniform float strength;
uniform sampler2D nearest;
uniform int levels;          // of nearest; 0: nothing is hidden
uniform float margin_m;
uniform float gap_at_1m_px;  // the gap on the screen at 1 m; orthographic: at every distance
uniform float least_gap_px;
out vec4 pixel_colour;
float distance_of(float depth)
{
    float z = 2.0 * depth - 1.0;
    if (projection[3][3] > 0.5)
        return -z / projection[2][2] * projection[0][0];
    return log2(projection[3][2] / (z + projection[2][2]));
}
float metres_of(float depth)
{
    float z = 2.0 * depth - 1.0;
    return projection[3][3] > 0.5 ? (z - projection[3][2]) / -projection[2][2] : projection[3][2] / (z + projection[2][2]);
}
// the sector of a point in front, as a bit; 0 for one that is not in front, or too far away on the screen
uint sector_of(vec2 off, float depth, float own_m)
{
    if (depth >= 1.0 || off == vec2(0.0))
        return 0u;
    float m = metres_of(depth);
    if (m > own_m - margin_m)
        return 0u;
    float reach = max(projection[3][3] > 0.5 ? gap_at_1m_px : gap_at_1m_px / m, least_gap_px) * 0.71; // from the middle of a square of points
    if (dot(off, off) > reach * reach)
        return 0u;
    return 1u << uint(clamp(int((atan(off.y, off.x) / 6.2831853 + 0.5) * 16.0), 0, 15));
}
bool surrounded(uint sectors)
{
    uint free = ~(sectors | (sectors << 16)); // the circle twice, for a run across its start
    free &= free >> 1;
    free &= free >> 2;
    free &= free >> 3; // bits left: seven free sectors in a row
    return free == 0u;
}
bool hidden(ivec2 at, float depth)
{
    float own_m = metres_of(depth);
    ivec2 size = textureSize(depths, 0);
    uint sectors = 0u;
    for (int level = 0; level <= levels; level++)
    {
        ivec2 block = level == 0 ? at : min(at >> level, textureSize(nearest, level) - 1);
        ivec2 blocks = level == 0 ? size : textureSize(nearest, level);
        for (int dy = -1; dy <= 1; dy++)
            for (int dx = -1; dx <= 1; dx++)
            {
                ivec2 b = block + ivec2(dx, dy);
                if (any(lessThan(b, ivec2(0))) || any(greaterThanEqual(b, blocks)))
                    continue;
                if (level == 0)
                    sectors |= sector_of(vec2(dx, dy), texelFetch(depths, b, 0).r, own_m);
                else
                {
                    vec2 found = texelFetch(nearest, b, level).rg;
                    int pixel = int(found.y);
                    sectors |= sector_of(vec2(ivec2(pixel % size.x, pixel / size.x) - at), found.x, own_m);
                }
            }
        if (surrounded(sectors))
            return true;
    }
    return false;
}
void main()
{
    ivec2 at = ivec2(gl_FragCoord.xy - corner);
    float depth = texelFetch(depths, at, 0).r;
    if (depth >= 1.0)
        discard; // no point there
    if (levels > 0 && hidden(at, depth))
        discard;
    float own = distance_of(depth), behind = 0.0;
    ivec2 last = textureSize(depths, 0) - 1;
    for (int dx = -1; dx <= 1; dx++)
        for (int dy = -1; dy <= 1; dy++)
        {
            float other = texelFetch(depths, clamp(at + 2 * ivec2(dx, dy), ivec2(0), last), 0).r;
            if (other < 1.0)
                behind += max(0.0, own - distance_of(other));
        }
    pixel_colour = vec4(texelFetch(colours, at, 0).rgb * exp(-behind / 8.0 * 100.0 * strength), 1.0);
    gl_FragDepth = depth;
}
)";

    GLuint compile(GLenum type, const char *source)
    {
        const GLuint shader = glCreateShader(type);
        glShaderSource(shader, 1, &source, nullptr);
        glCompileShader(shader);
        GLint ok = GL_FALSE;
        glGetShaderiv(shader, GL_COMPILE_STATUS, &ok);
        if (!ok)
        {
            char log[1024] = "";
            glGetShaderInfoLog(shader, sizeof(log), nullptr, log);
            throw std::runtime_error(std::string("OpenGL shader: ") + log);
        }
        return shader;
    }

    GLuint link(const char *vertex_source, const char *fragment_source)
    {
        const GLuint vertex = compile(GL_VERTEX_SHADER, vertex_source);
        const GLuint fragment = compile(GL_FRAGMENT_SHADER, fragment_source);
        const GLuint program = glCreateProgram();
        glAttachShader(program, vertex);
        glAttachShader(program, fragment);
        glLinkProgram(program);
        glDeleteShader(vertex);
        glDeleteShader(fragment);
        GLint ok = GL_FALSE;
        glGetProgramiv(program, GL_LINK_STATUS, &ok);
        if (!ok)
        {
            char log[1024] = "";
            glGetProgramInfoLog(program, sizeof(log), nullptr, log);
            throw std::runtime_error(std::string("OpenGL shader program: ") + log);
        }
        return program;
    }

    // false if the card had no memory for them
    bool fill_buffer(GLuint buffer, const void *data, std::size_t bytes)
    {
        glBindBuffer(GL_ARRAY_BUFFER, buffer);
        for (int n = 0; n < 16 && glGetError() != GL_NO_ERROR; n++) // an older error is not this call's
        {
        }
        glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(bytes), data, GL_DYNAMIC_DRAW);
        return glGetError() == GL_NO_ERROR;
    }

    void set_uniform(GLuint program, const char *name, const Eigen::Matrix4f &value) { glUniformMatrix4fv(glGetUniformLocation(program, name), 1, GL_FALSE, value.data()); }
    void set_uniform(GLuint program, const char *name, float x, float y) { glUniform2f(glGetUniformLocation(program, name), x, y); }
    void set_uniform(GLuint program, const char *name, float value) { glUniform1f(glGetUniformLocation(program, name), value); }
    void set_uniform(GLuint program, const char *name, int value) { glUniform1i(glGetUniformLocation(program, name), value); }
}

VertexBuffer::VertexBuffer()
{
    glGenVertexArrays(1, &array_);
    glGenBuffers(1, &buffer_);
    glBindVertexArray(array_);
    glBindBuffer(GL_ARRAY_BUFFER, buffer_);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), reinterpret_cast<const void *>(offsetof(Vertex, position)));
    glEnableVertexAttribArray(1);
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(Vertex), reinterpret_cast<const void *>(offsetof(Vertex, colour)));
    glBindVertexArray(0);
}

VertexBuffer::~VertexBuffer()
{
    glDeleteBuffers(1, &buffer_);
    glDeleteVertexArrays(1, &array_);
}

void VertexBuffer::set(const std::vector<Vertex> &vertices)
{
    glBindBuffer(GL_ARRAY_BUFFER, buffer_);
    glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(vertices.size() * sizeof(Vertex)), vertices.data(), GL_DYNAMIC_DRAW);
    size_ = static_cast<int>(vertices.size());
}

CloudBuffer::CloudBuffer()
{
    glGenVertexArrays(1, &array_);
    glGenBuffers(1, &buffer_);
    glBindVertexArray(array_);
    glBindBuffer(GL_ARRAY_BUFFER, buffer_);
    glEnableVertexAttribArray(0);
    glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, sizeof(CloudPoint), reinterpret_cast<const void *>(offsetof(CloudPoint, position)));
    glEnableVertexAttribArray(1);
    // and the time and the distance behind it
    static_assert(offsetof(CloudPoint, time_s) == offsetof(CloudPoint, reflectivity) + sizeof(float));
    static_assert(offsetof(CloudPoint, distance_m) == offsetof(CloudPoint, time_s) + sizeof(float));
    glVertexAttribPointer(1, 3, GL_FLOAT, GL_FALSE, sizeof(CloudPoint), reinterpret_cast<const void *>(offsetof(CloudPoint, reflectivity)));
    glEnableVertexAttribArray(2);
    glVertexAttribPointer(2, 1, GL_UNSIGNED_SHORT, GL_FALSE, sizeof(CloudPoint), reinterpret_cast<const void *>(offsetof(CloudPoint, normalized)));
    static_assert(sizeof(CloudPoint) == 28); // a point more in size is a slower view
    glBindVertexArray(0);
}

CloudBuffer::~CloudBuffer()
{
    glDeleteBuffers(1, &buffer_);
    glDeleteVertexArrays(1, &array_);
}

bool CloudBuffer::set(const std::vector<CloudPoint> &points)
{
    if (!fill_buffer(buffer_, points.data(), points.size() * sizeof(CloudPoint)))
    {
        // no storage: a draw from it would read what is not there (master review of bc66114a)
        glBufferData(GL_ARRAY_BUFFER, 0, nullptr, GL_DYNAMIC_DRAW);
        size_ = 0;
        return false;
    }
    size_ = static_cast<int>(points.size());
    return true;
}

Renderer::Renderer()
    : program_(link(vertex_shader, fragment_shader)), cloud_program_(link(cloud_vertex_shader, fragment_shader)), edge_program_(link(edge_vertex_shader, edge_fragment_shader)),
      nearest_program_(link(edge_vertex_shader, nearest_fragment_shader))
{
    glGenVertexArrays(1, &no_vertices_);
    glGenQueries(timings, queries_);
    glGenTextures(1, &ramp_);
    glGenTextures(1, &target_colour_);
    glGenTextures(1, &target_depth_);
    glGenFramebuffers(1, &target_);
    glGenTextures(1, &nearest_);
    glGenFramebuffers(1, &nearest_target_);
    for (const GLuint texture : {ramp_, target_colour_, target_depth_})
    {
        glBindTexture(GL_TEXTURE_2D, texture);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    }
}

Renderer::~Renderer()
{
    glDeleteFramebuffers(1, &target_);
    glDeleteFramebuffers(1, &nearest_target_);
    for (const GLuint texture : {ramp_, target_colour_, target_depth_, nearest_})
        glDeleteTextures(1, &texture);
    glDeleteVertexArrays(1, &no_vertices_);
    glDeleteQueries(timings, queries_);
    for (const GLuint program : {program_, cloud_program_, edge_program_, nearest_program_})
        glDeleteProgram(program);
}

void Renderer::begin(int x, int y, int width, int height, const Eigen::Vector3f &background, const Eigen::Matrix4f &view, const Eigen::Matrix4f &projection)
{
    x_ = x;
    y_ = y;
    width_ = std::max(width, 1);
    height_ = std::max(height, 1);
    background_ = background;
    projection_ = projection;
    map_to_clip_ = projection * view;
    glViewport(x_, y_, width_, height_);
    glClearColor(background.x(), background.y(), background.z(), 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
}

void Renderer::prepare_target()
{
    if (target_width_ == width_ && target_height_ == height_)
        return;
    target_width_ = width_;
    target_height_ = height_;
    nearest_levels_ = 0; // of the old size
    glBindTexture(GL_TEXTURE_2D, target_colour_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width_, height_, 0, GL_RGBA, GL_UNSIGNED_BYTE, nullptr);
    glBindTexture(GL_TEXTURE_2D, target_depth_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT24, width_, height_, 0, GL_DEPTH_COMPONENT, GL_UNSIGNED_INT, nullptr);
    glBindFramebuffer(GL_FRAMEBUFFER, target_);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, target_colour_, 0);
    glFramebufferTexture2D(GL_FRAMEBUFFER, GL_DEPTH_ATTACHMENT, GL_TEXTURE_2D, target_depth_, 0);
}

void Renderer::begin_cloud(ColourMode mode, const ValueRange &range, float edge_shading, const CloudHiding &hiding)
{
    hiding_ = hiding;
    // the clouds timed, unless the query of this slot still waits for its answer (a slow card: that frame is not timed)
    timing_ = !query_pending_[next_query_];
    if (timing_)
        glBeginQuery(GL_TIME_ELAPSED, queries_[next_query_]);
    glActiveTexture(GL_TEXTURE0);
    edge_shading_ = edge_shading;
    off_screen_ = edge_shading_ > 0.0f || hiding_.on;
    if (off_screen_)
    {
        prepare_target();
        glBindFramebuffer(GL_FRAMEBUFFER, target_);
        glViewport(0, 0, width_, height_);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    }

    glBindTexture(GL_TEXTURE_2D, ramp_);
    if (ramp_mode_ != mode)
    {
        unsigned char colours[256][4];
        for (int k = 0; k < 256; k++)
        {
            const Colour c = ramp_colour(mode, static_cast<float>(k) / 255.0f);
            const float channels[3] = {c.r, c.g, c.b};
            for (int n = 0; n < 3; n++)
                colours[k][n] = static_cast<unsigned char>(std::lround(channels[n] * 255.0f));
            colours[k][3] = 255;
        }
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 256, 1, 0, GL_RGBA, GL_UNSIGNED_BYTE, colours);
        ramp_mode_ = mode;
    }
    glUseProgram(cloud_program_);
    set_uniform(cloud_program_, "mode", static_cast<int>(mode));
    set_uniform(cloud_program_, "range", range.low, range.high);
    set_uniform(cloud_program_, "ramp", 0);
    set_uniform(cloud_program_, "map_to_clip", map_to_clip_);
}

void Renderer::prepare_cloud(const CloudBuffer &points, const Eigen::Affine3f &placement, float size_px)
{
    glUseProgram(cloud_program_);
    set_uniform(cloud_program_, "placement", placement.matrix());
    glPointSize(size_px);
    glBindVertexArray(points.array_);
}

void Renderer::draw_cloud(const CloudBuffer &points, const Eigen::Affine3f &placement, float size_px, int count)
{
    prepare_cloud(points, placement, size_px);
    const int drawn = count < 0 ? points.size_ : std::min(count, points.size_);
    glDrawArrays(GL_POINTS, 0, drawn);
}

void Renderer::draw_cloud(const CloudBuffer &points, const Eigen::Affine3f &placement, float size_px, const CloudRuns &runs)
{
    if (runs.first.empty() || points.size_ == 0) // no points on the card: the runs are the main memory's (CloudBuffer::set)
        return;
    prepare_cloud(points, placement, size_px);
    glMultiDrawArrays(GL_POINTS, runs.first.data(), runs.count.data(), static_cast<GLsizei>(runs.first.size()));
}

std::optional<float> Renderer::depth_at(const Eigen::Vector2f &at) const
{
    constexpr int reach = 6;
    const int x = static_cast<int>(at.x()), y = height_ - 1 - static_cast<int>(at.y());
    const int left = std::max(x - reach, 0), right = std::min(x + reach, width_ - 1);
    const int low = std::max(y - reach, 0), high = std::min(y + reach, height_ - 1);
    if (left > right || low > high)
        return std::nullopt;
    std::vector<float> depths(static_cast<std::size_t>(right - left + 1) * static_cast<std::size_t>(high - low + 1), 1.0f);
    glReadPixels(x_ + left, y_ + low, right - left + 1, high - low + 1, GL_DEPTH_COMPONENT, GL_FLOAT, depths.data());
    const float nearest = *std::min_element(depths.begin(), depths.end());
    return nearest < 1.0f ? std::optional(nearest) : std::nullopt;
}

std::optional<Renderer::CloudTiming> Renderer::take_cloud_timing()
{
    for (int k = 0; k < timings; k++)
    {
        const int slot = (next_query_ + k) % timings; // the oldest first: next_query_ is the slot begun longest ago
        if (!query_pending_[slot])
            continue;
        GLint ready = 0;
        glGetQueryObjectiv(queries_[slot], GL_QUERY_RESULT_AVAILABLE, &ready);
        if (!ready)
            continue;
        GLuint64 ns = 0;
        glGetQueryObjectui64v(queries_[slot], GL_QUERY_RESULT, &ns);
        query_pending_[slot] = false;
        return CloudTiming{query_spacing_[slot], static_cast<double>(ns) / 1e6};
    }
    return std::nullopt;
}

void Renderer::find_nearest()
{
    constexpr int most_levels = 7; // blocks of 128 pixels: a gap of 8 cm half a metre from the eye
    glActiveTexture(GL_TEXTURE2);
    glBindTexture(GL_TEXTURE_2D, nearest_);
    if (nearest_levels_ == 0)
    {
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST_MIPMAP_NEAREST);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
        int w = width_, h = height_, level = 0;
        glTexImage2D(GL_TEXTURE_2D, 0, GL_RG32F, w, h, 0, GL_RG, GL_FLOAT, nullptr); // not read: level 0 is the depths
        while (level < most_levels && std::min(w, h) > 1)
        {
            w = std::max(w / 2, 1);
            h = std::max(h / 2, 1);
            glTexImage2D(GL_TEXTURE_2D, ++level, GL_RG32F, w, h, 0, GL_RG, GL_FLOAT, nullptr);
        }
        nearest_levels_ = level;
    }
    glBindFramebuffer(GL_FRAMEBUFFER, nearest_target_);
    glUseProgram(nearest_program_);
    set_uniform(nearest_program_, "depths", 1);
    set_uniform(nearest_program_, "finer", 2);
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, target_depth_);
    glActiveTexture(GL_TEXTURE2);
    glBindVertexArray(no_vertices_);
    glDisable(GL_DEPTH_TEST);
    for (int level = 1; level <= nearest_levels_; level++)
    {
        // the level written is kept out of those that can be read
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_BASE_LEVEL, 0);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, level - 1);
        glFramebufferTexture2D(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, GL_TEXTURE_2D, nearest_, level);
        glViewport(0, 0, std::max(width_ >> level, 1), std::max(height_ >> level, 1));
        set_uniform(nearest_program_, "level", level);
        glDrawArrays(GL_TRIANGLES, 0, 3);
    }
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAX_LEVEL, nearest_levels_);
    glEnable(GL_DEPTH_TEST);
    glActiveTexture(GL_TEXTURE0);
}

void Renderer::set_hiding_uniforms()
{
    set_uniform(edge_program_, "nearest", 2);
    set_uniform(edge_program_, "levels", hiding_.on ? nearest_levels_ : 0);
    set_uniform(edge_program_, "margin_m", hiding_.margin_m);
    set_uniform(edge_program_, "gap_at_1m_px", 0.5f * static_cast<float>(height_) * projection_(1, 1) * hiding_.gap_m);
    set_uniform(edge_program_, "least_gap_px", hiding_.least_gap_px);
}

void Renderer::end_cloud(float spacing_px)
{
    if (timing_)
    {
        glEndQuery(GL_TIME_ELAPSED);
        query_spacing_[next_query_] = spacing_px;
        query_pending_[next_query_] = true;
        next_query_ = (next_query_ + 1) % timings;
        timing_ = false;
    }
    if (!off_screen_)
        return;
    if (hiding_.on)
        find_nearest();
    glBindFramebuffer(GL_FRAMEBUFFER, 0);
    glViewport(x_, y_, width_, height_);
    glUseProgram(edge_program_);
    set_uniform(edge_program_, "projection", projection_);
    set_uniform(edge_program_, "corner", static_cast<float>(x_), static_cast<float>(y_));
    set_uniform(edge_program_, "strength", edge_shading_);
    set_uniform(edge_program_, "colours", 0);
    set_uniform(edge_program_, "depths", 1);
    set_hiding_uniforms();
    glActiveTexture(GL_TEXTURE1);
    glBindTexture(GL_TEXTURE_2D, target_depth_);
    glActiveTexture(GL_TEXTURE0);
    glBindTexture(GL_TEXTURE_2D, target_colour_);
    glBindVertexArray(no_vertices_);
    // its depth goes into the window, for what is drawn afterwards
    glDepthFunc(GL_ALWAYS);
    glDrawArrays(GL_TRIANGLES, 0, 3);
    glDepthFunc(GL_LESS);
}

void Renderer::draw_points(const VertexBuffer &vertices, float size_px, const Eigen::Affine3f &placement)
{
    glUseProgram(program_);
    set_uniform(program_, "map_to_clip", map_to_clip_ * placement.matrix());
    glPointSize(size_px);
    glBindVertexArray(vertices.array_);
    glDrawArrays(GL_POINTS, 0, vertices.size_);
}

void Renderer::draw_lines(const VertexBuffer &vertices)
{
    glUseProgram(program_);
    set_uniform(program_, "map_to_clip", map_to_clip_);
    glBindVertexArray(vertices.array_);
    glDrawArrays(GL_LINES, 0, vertices.size_);
}
