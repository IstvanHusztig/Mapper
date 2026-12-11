#include "renderer.h"

#include <glad/gl.h>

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

Renderer::Renderer()
{
    const GLuint vertex = compile(GL_VERTEX_SHADER, vertex_shader);
    const GLuint fragment = compile(GL_FRAGMENT_SHADER, fragment_shader);
    program_ = glCreateProgram();
    glAttachShader(program_, vertex);
    glAttachShader(program_, fragment);
    glLinkProgram(program_);
    glDeleteShader(vertex);
    glDeleteShader(fragment);
    GLint ok = GL_FALSE;
    glGetProgramiv(program_, GL_LINK_STATUS, &ok);
    if (!ok)
    {
        char log[1024] = "";
        glGetProgramInfoLog(program_, sizeof(log), nullptr, log);
        throw std::runtime_error(std::string("OpenGL shader program: ") + log);
    }
    map_to_clip_location_ = glGetUniformLocation(program_, "map_to_clip");
}

Renderer::~Renderer()
{
    glDeleteProgram(program_);
}

void Renderer::begin(int x, int y, int width, int height, const Eigen::Vector3f &background, const Eigen::Matrix4f &map_to_clip)
{
    glViewport(x, y, width, height);
    glClearColor(background.x(), background.y(), background.z(), 1.0f);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);
    glUseProgram(program_);
    glUniformMatrix4fv(map_to_clip_location_, 1, GL_FALSE, map_to_clip.data());
}

void Renderer::draw_points(const VertexBuffer &vertices, float size_px)
{
    glPointSize(size_px);
    glBindVertexArray(vertices.array_);
    glDrawArrays(GL_POINTS, 0, vertices.size_);
}

void Renderer::draw_lines(const VertexBuffer &vertices)
{
    glBindVertexArray(vertices.array_);
    glDrawArrays(GL_LINES, 0, vertices.size_);
}
