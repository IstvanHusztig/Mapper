#include "renderer.h"

#include <glad/gl.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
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
    // the start of both cloud vertex shaders
    const char *const cloud_point_glsl = R"(#version 330 core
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
)";

    const char *const cloud_vertex_main = R"(
uniform mat4 map_to_clip;
out vec3 vertex_colour;
void main()
{
    vec4 placed = placement * vec4(position, 1.0);
    gl_Position = map_to_clip * placed;
    vertex_colour = colour_of(placed);
}
)";

    // The web's lines as strips of a width (10.6l, a test round): the line's two ends, each moved to both sides across
    // the line on the screen. A line with an end behind the eye is left out (the lines are centimetres long).
    const char *const web_vertex_main = R"(
uniform mat4 map_to_clip;
out vec3 end_colour;
void main()
{
    vec4 placed = placement * vec4(position, 1.0);
    gl_Position = map_to_clip * placed;
    end_colour = colour_of(placed);
}
)";

    const char *const web_geometry_shader = R"(#version 330 core
layout(lines) in;
layout(triangle_strip, max_vertices = 4) out;
uniform vec2 picture_px;
uniform float width_px;
in vec3 end_colour[];
out vec3 vertex_colour;
void main()
{
    vec4 a = gl_in[0].gl_Position, b = gl_in[1].gl_Position;
    if (a.w <= 0.0 || b.w <= 0.0)
        return;
    vec2 along = (b.xy / b.w - a.xy / a.w) * picture_px;
    float length_px = length(along);
    along = length_px > 0.0 ? along / length_px : vec2(1.0, 0.0);
    vec2 across = vec2(-along.y, along.x) * width_px / picture_px;
    vertex_colour = end_colour[0];
    gl_Position = vec4(a.xy + across * a.w, a.zw);
    EmitVertex();
    gl_Position = vec4(a.xy - across * a.w, a.zw);
    EmitVertex();
    vertex_colour = end_colour[1];
    gl_Position = vec4(b.xy + across * b.w, b.zw);
    EmitVertex();
    gl_Position = vec4(b.xy - across * b.w, b.zw);
    EmitVertex();
    EndPrimitive();
}
)";

    // The points on a surface as discs lying in it (per-term-probes 10.6l). A point becomes a square on the screen large
    // enough for its disc; the fragment shader keeps of it what a ray through the pixel hits of the disc, at the depth
    // it is hit. Towards its rim a disc's depth falls back, by half its radius at the rim (a shallow bowl seen from
    // behind): the points of a wall stand a centimetre before and behind each other, and flat discs would end in steps
    // of depth that the edge shading draws as a ring around each. Bowls that overlap meet without a step, and each
    // point shows around itself.
    // The disc's radius: its share of the points' spacing there, or of the spacing the cloud is drawn at where that is
    // wider (a cloud far away or moving is drawn thinner than it is; 1.38: the spacing of points one grid cell apart, as
    // cloud_surfaces.h measures a spacing). A disc of a cloud drawn thinner, or one under 4 pixels across, is too small
    // to show how it lies: it is the square the point is, of the disc's size, which costs a fraction of a disc (far
    // walls are most of the points drawn). The codes are SurfacePoint's (surface_spacing_m, surface_end_m), and the
    // rule of who gets a disc is has_disc's. The placement is taken as rigid, the projection as symmetric (Camera's).
    const char *const disc_vertex_main = R"(
layout(location = 3) in vec2 surface_normal;
layout(location = 4) in vec2 surface_spacing_end;
uniform mat4 view;
uniform mat4 projection;
uniform vec4 viewport; // of the picture drawn into: its corner and its size [px]
uniform float disc_share;
uniform float drawn_spacing_px;
uniform float point_px;
uniform float most_px;
flat out vec3 vertex_colour;
flat out vec3 disc_centre; // as the eye sees it
flat out vec3 disc_normal;
flat out float disc_radius; // 0: the point as it is
flat out vec2 point_at;     // [px]
void main()
{
    vec4 placed = placement * vec4(position, 1.0);
    vec4 seen = view * placed;
    gl_Position = projection * seen;
    vertex_colour = colour_of(placed);
    point_at = viewport.xy + (gl_Position.xy / gl_Position.w * 0.5 + 0.5) * viewport.zw;
    disc_centre = seen.xyz;
    disc_normal = vec3(0.0, 0.0, 1.0);
    disc_radius = 0.0;
    gl_PointSize = point_px;
    float spacing_code = surface_spacing_end.x, end_code = surface_spacing_end.y;
    if (spacing_code < 0.5)
        return;
    float spacing = 0.001 * exp2((spacing_code - 1.0) / 20.0);
    if (end_code < 254.5 && end_code * 0.002 < disc_share * spacing)
        return;
    bool orthographic = projection[3][3] > 0.5;
    float away = max(-seen.z, 1e-6);
    float px_per_m = 0.5 * viewport.w * projection[1][1] / (orthographic ? 1.0 : away);
    float drawn_spacing = 1.38 * drawn_spacing_px / px_per_m;
    float radius = disc_share * max(spacing, drawn_spacing);
    float across = 2.0 * radius * px_per_m;
    if (across <= point_px)
        return;
    if (drawn_spacing > spacing || across < 4.0)
    {
        gl_PointSize = min(across, most_px);
        return;
    }
    // beside the view's axis a ball's picture is wider than at its middle
    float size = across * (orthographic ? 1.0 : length(seen.xyz) / away) + 1.0;
    vec2 n = surface_normal / 127.0;
    vec3 normal = vec3(n, 1.0 - abs(n.x) - abs(n.y));
    float fold = max(-normal.z, 0.0);
    normal.x += normal.x >= 0.0 ? -fold : fold;
    normal.y += normal.y >= 0.0 ? -fold : fold;
    disc_normal = mat3(view) * (mat3(placement) * normalize(normal));
    disc_radius = radius;
    gl_PointSize = min(size, most_px);
}
)";

    const char *const disc_fragment_shader = R"(#version 330 core
uniform mat4 projection;
uniform vec4 viewport;
uniform float point_px;
flat in vec3 vertex_colour;
flat in vec3 disc_centre;
flat in vec3 disc_normal;
flat in float disc_radius;
flat in vec2 point_at;
out vec4 pixel_colour;
void main()
{
    pixel_colour = vec4(vertex_colour, 1.0);
    gl_FragDepth = gl_FragCoord.z;
    if (disc_radius <= 0.0)
        return;
    // the ray through this pixel, as the eye sees it
    vec2 at = (gl_FragCoord.xy - viewport.xy) / viewport.zw * 2.0 - 1.0;
    vec2 aside = vec2(at.x / projection[0][0], at.y / projection[1][1]);
    bool orthographic = projection[3][3] > 0.5;
    vec3 from = orthographic ? vec3(aside, 0.0) : vec3(0.0);
    vec3 ray = orthographic ? vec3(0.0, 0.0, -1.0) : vec3(aside, -1.0);
    float facing = dot(ray, disc_normal);
    if (abs(facing) > 1e-6)
    {
        float along = dot(disc_centre - from, disc_normal) / facing;
        vec3 hit = from + along * ray;
        vec3 off = hit - disc_centre;
        float rim = dot(off, off) / (disc_radius * disc_radius); // 0 at the centre, 1 at the rim
        if ((orthographic || along > 0.0) && rim <= 1.0)
        {
            vec4 clip = projection * vec4(hit + 0.5 * disc_radius * rim * normalize(ray), 1.0);
            gl_FragDepth = clamp(0.5 * clip.z / clip.w + 0.5, 0.0, 1.0);
            return;
        }
    }
    // beside the disc: the point itself stays, as without discs (a disc seen from its edge is nothing)
    vec2 beside = abs(gl_FragCoord.xy - point_at);
    if (max(beside.x, beside.y) > 0.5 * point_px)
        discard;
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

    GLuint link(const char *vertex_source, const char *fragment_source, const char *geometry_source = nullptr)
    {
        const GLuint vertex = compile(GL_VERTEX_SHADER, vertex_source);
        const GLuint fragment = compile(GL_FRAGMENT_SHADER, fragment_source);
        const GLuint geometry = geometry_source ? compile(GL_GEOMETRY_SHADER, geometry_source) : 0;
        const GLuint program = glCreateProgram();
        glAttachShader(program, vertex);
        glAttachShader(program, fragment);
        if (geometry != 0)
            glAttachShader(program, geometry);
        glLinkProgram(program);
        glDeleteShader(vertex);
        glDeleteShader(fragment);
        if (geometry != 0)
            glDeleteShader(geometry);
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
    void set_uniform4(GLuint program, const char *name, const Eigen::Vector4f &v) { glUniform4f(glGetUniformLocation(program, name), v.x(), v.y(), v.z(), v.w()); }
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
    clear_surfaces();
    glDeleteBuffers(1, &buffer_);
    glDeleteVertexArrays(1, &array_);
}

bool CloudBuffer::set_surfaces(const std::vector<SurfacePoint> &surfaces)
{
    clear_surfaces();
    if (size_ == 0 || surfaces.size() != static_cast<std::size_t>(size_))
        return false;
    glGenBuffers(1, &surface_buffer_);
    if (!fill_buffer(surface_buffer_, surfaces.data(), surfaces.size() * sizeof(SurfacePoint)))
    {
        glDeleteBuffers(1, &surface_buffer_);
        surface_buffer_ = 0;
        return false;
    }
    // as numbers, not as shares of the largest: the shader reads the codes
    static_assert(offsetof(SurfacePoint, end) == offsetof(SurfacePoint, spacing) + 1);
    glBindVertexArray(array_);
    glEnableVertexAttribArray(3);
    glVertexAttribPointer(3, 2, GL_BYTE, GL_FALSE, sizeof(SurfacePoint), reinterpret_cast<const void *>(offsetof(SurfacePoint, normal)));
    glEnableVertexAttribArray(4);
    glVertexAttribPointer(4, 2, GL_UNSIGNED_BYTE, GL_FALSE, sizeof(SurfacePoint), reinterpret_cast<const void *>(offsetof(SurfacePoint, spacing)));
    glBindVertexArray(0);
    return true;
}

void CloudBuffer::clear_surfaces()
{
    if (surface_buffer_ == 0)
        return;
    glBindVertexArray(array_);
    glDisableVertexAttribArray(3);
    glDisableVertexAttribArray(4);
    glBindVertexArray(0);
    glDeleteBuffers(1, &surface_buffer_);
    surface_buffer_ = 0;
}

bool CloudBuffer::set(const std::vector<CloudPoint> &points)
{
    clear_surfaces();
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

CloudWeb::~CloudWeb()
{
    clear();
}

void CloudWeb::clear()
{
    if (lines_ == 0)
        return;
    glDeleteBuffers(1, &lines_);
    lines_ = 0;
    indices_ = 0;
    points_.set({});
}

bool CloudWeb::set(const std::vector<CloudPoint> &points, const std::vector<std::uint32_t> &lines)
{
    clear();
    if (!points_.set(points))
        return false;
    glGenBuffers(1, &lines_);
    return set_lines(lines);
}

bool CloudWeb::set_lines(const std::vector<std::uint32_t> &lines)
{
    if (lines_ == 0)
        return false;
    if (lines.size() > static_cast<std::size_t>(std::numeric_limits<int>::max()) || !fill_buffer(lines_, lines.data(), lines.size() * sizeof(std::uint32_t)))
    {
        clear();
        return false;
    }
    indices_ = static_cast<int>(lines.size());
    return true;
}

Renderer::Renderer()
    : program_(link(vertex_shader, fragment_shader)), cloud_program_(link((std::string(cloud_point_glsl) + cloud_vertex_main).c_str(), fragment_shader)),
      disc_program_(link((std::string(cloud_point_glsl) + disc_vertex_main).c_str(), disc_fragment_shader)),
      web_program_(link((std::string(cloud_point_glsl) + web_vertex_main).c_str(), fragment_shader, web_geometry_shader)), edge_program_(link(edge_vertex_shader, edge_fragment_shader)),
      nearest_program_(link(edge_vertex_shader, nearest_fragment_shader))
{
    GLfloat sizes[2] = {1.0f, 64.0f};
    glGetFloatv(GL_POINT_SIZE_RANGE, sizes);
    most_point_px_ = std::max(sizes[1], 1.0f);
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
    for (const GLuint program : {program_, cloud_program_, disc_program_, web_program_, edge_program_, nearest_program_})
        glDeleteProgram(program);
}

void Renderer::begin(int x, int y, int width, int height, const Eigen::Vector3f &background, const Eigen::Matrix4f &view, const Eigen::Matrix4f &projection)
{
    x_ = x;
    y_ = y;
    width_ = std::max(width, 1);
    height_ = std::max(height, 1);
    background_ = background;
    view_ = view;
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

void Renderer::begin_cloud(ColourMode mode, const ValueRange &range, float edge_shading, const CloudDiscs &discs, const CloudHiding &hiding)
{
    discs_ = discs;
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
    glUseProgram(web_program_);
    set_uniform(web_program_, "map_to_clip", map_to_clip_);
    set_uniform(web_program_, "picture_px", static_cast<float>(width_), static_cast<float>(height_));
    for (const GLuint program : {web_program_, disc_program_, cloud_program_})
    {
        if (program == disc_program_ && discs_.share <= 0.0f)
            continue;
        glUseProgram(program);
        set_uniform(program, "mode", static_cast<int>(mode));
        set_uniform(program, "range", range.low, range.high);
        set_uniform(program, "ramp", 0);
    }
    set_uniform(cloud_program_, "map_to_clip", map_to_clip_);
    if (discs_.share > 0.0f)
        set_disc_uniforms();
}

void Renderer::set_disc_uniforms()
{
    glUseProgram(disc_program_);
    set_uniform(disc_program_, "view", view_);
    set_uniform(disc_program_, "projection", projection_);
    // the off-screen picture starts at its own corner
    const Eigen::Vector2f corner = off_screen_ ? Eigen::Vector2f::Zero() : Eigen::Vector2f(static_cast<float>(x_), static_cast<float>(y_));
    set_uniform4(disc_program_, "viewport", Eigen::Vector4f(corner.x(), corner.y(), static_cast<float>(width_), static_cast<float>(height_)));
    set_uniform(disc_program_, "disc_share", discs_.share);
    set_uniform(disc_program_, "drawn_spacing_px", discs_.spacing_px);
    set_uniform(disc_program_, "most_px", most_point_px_);
}

void Renderer::prepare_cloud(const CloudBuffer &points, const Eigen::Affine3f &placement, float size_px)
{
    const bool discs = discs_.share > 0.0f && points.has_surfaces();
    const GLuint program = discs ? disc_program_ : cloud_program_;
    glUseProgram(program);
    set_uniform(program, "placement", placement.matrix());
    if (discs)
    {
        glEnable(GL_PROGRAM_POINT_SIZE); // the shader's: a disc's size on the screen
        set_uniform(program, "point_px", size_px);
    }
    else
    {
        glDisable(GL_PROGRAM_POINT_SIZE);
        glPointSize(size_px);
    }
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

void Renderer::draw_cloud_web(const CloudWeb &web, const Eigen::Affine3f &placement, float width_px, const std::vector<std::pair<std::uint32_t, std::uint32_t>> &runs)
{
    if (web.indices_ == 0 || web.points_.size_ == 0 || runs.empty())
        return;
    if (width_px > 1.0f)
    {
        glUseProgram(web_program_);
        set_uniform(web_program_, "placement", placement.matrix());
        set_uniform(web_program_, "width_px", width_px);
        glBindVertexArray(web.points_.array_);
    }
    else
        prepare_cloud(web.points_, placement, 1.0f);
    glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, web.lines_); // the cloud's vertex array is bound: it keeps this
    std::vector<const void *> from;
    std::vector<GLsizei> indices;
    for (const auto &[first, lines] : runs)
    {
        from.push_back(reinterpret_cast<const void *>(2 * static_cast<std::size_t>(first) * sizeof(std::uint32_t)));
        indices.push_back(static_cast<GLsizei>(2 * lines));
    }
    glMultiDrawElements(GL_LINES, indices.data(), GL_UNSIGNED_INT, from.data(), static_cast<GLsizei>(runs.size()));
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
    glDisable(GL_PROGRAM_POINT_SIZE);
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
