#pragma once

// What render_bench's parts share: the clock, the statistics of frame times, the window and the camera's matrices.

#include "camera.h"

#include <glad/gl.h>
#include <GLFW/glfw3.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <vector>

#ifdef _WIN32
#define NOMINMAX
#undef APIENTRY
#include <windows.h>
#include <psapi.h>
#endif

using Clock = std::chrono::steady_clock;

inline double seconds_since(Clock::time_point t0)
{
    return std::chrono::duration<double>(Clock::now() - t0).count();
}

inline double peak_memory_gb()
{
#ifdef _WIN32
    PROCESS_MEMORY_COUNTERS c{};
    if (GetProcessMemoryInfo(GetCurrentProcess(), &c, sizeof(c)))
        return static_cast<double>(c.PeakWorkingSetSize) / (1024.0 * 1024.0 * 1024.0);
#endif
    return -1.0;
}

inline Eigen::Matrix4f look_at(const Eigen::Vector3f &eye, const Eigen::Vector3f &target, const Eigen::Vector3f &up)
{
    const Eigen::Vector3f f = (target - eye).normalized();
    const Eigen::Vector3f s = f.cross(up).normalized();
    const Eigen::Vector3f u = s.cross(f);
    Eigen::Matrix4f m = Eigen::Matrix4f::Identity();
    m.block<1, 3>(0, 0) = s.transpose();
    m.block<1, 3>(1, 0) = u.transpose();
    m.block<1, 3>(2, 0) = -f.transpose();
    m(0, 3) = -s.dot(eye);
    m(1, 3) = -u.dot(eye);
    m(2, 3) = f.dot(eye);
    return m;
}

struct Stats
{
    double median_ms = 0, p95_ms = 0, max_ms = 0;
};

inline Stats stats_of(std::vector<double> ms)
{
    Stats s;
    if (ms.empty())
        return s;
    std::sort(ms.begin(), ms.end());
    s.median_ms = ms[ms.size() / 2];
    s.p95_ms = ms[std::min(ms.size() - 1, static_cast<std::size_t>(std::ceil(0.95 * static_cast<double>(ms.size()))) - 1)];
    s.max_ms = ms.back();
    return s;
}

inline GLFWwindow *open_window(int width, int height)
{
    if (!glfwInit())
        return nullptr;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);
    GLFWwindow *window = glfwCreateWindow(width, height, "render_bench", nullptr, nullptr);
    if (!window)
        return nullptr;
    glfwMakeContextCurrent(window);
    if (!gladLoadGL(glfwGetProcAddress))
        return nullptr;
    glfwSwapInterval(0);
    return window;
}

// the window's drawing set up as the GUI's: its size, the renderer, the camera's projection
struct Drawing
{
    GLFWwindow *window = nullptr;
    int width = 0, height = 0;
    Eigen::Matrix4f projection;
};

inline Drawing drawing_in(GLFWwindow *window)
{
    Drawing d;
    d.window = window;
    glfwGetFramebufferSize(window, &d.width, &d.height);
    d.projection = Camera().projection(static_cast<float>(d.width), static_cast<float>(d.height));
    return d;
}
