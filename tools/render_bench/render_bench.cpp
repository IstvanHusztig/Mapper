// render_bench: how fast the GUI's renderer draws a saved result's cloud (per-term-probes task 10.0).
//
//   render_bench <result folder or .laz> [--budgets 1,3,10,all] [--frames 120] [--size 1920x1080]
//                [--edge 0.25] [--point-size 1.4] [--order time|shuffled] [--layers n] [--csv <file>]
//   render_bench <result folder> --marked <million> <point sizes, e.g. 1.4,4,6>
//
// Loads the merged cloud (scan_lio_merged.laz) with LASzip, uploads it to the graphics card with the GUI's own
// Renderer and Camera, and draws it along two fixed camera paths (an orbit that shows the whole map, one close inside
// it) once for every point budget: a random subset of that many million points ("all" = every point), the stand-in for
// what a level-of-detail view would draw while the camera moves. Each frame is timed from the start of the drawing to
// glFinish, without waiting for the screen (swap interval 0). Prints the load and upload times, the peak memory, the
// graphics card's name and, per budget and path, the median, 95th percentile and largest frame time. Changes nothing.
//
// --marked (per-term-probes 10.2b): the result view as it draws with a marked section loaded: the overview read as the
// GUI reads it, a section of the walk's middle at full density (at most <million> points, from its own chunk clouds),
// and per point size the overview whole and on the coarser level the view chooses (overview_level), along the path over
// the whole map and one around the section.

#include "camera.h"
#include "console_reporting.h"
#include "full_density.h"
#include "colour.h"
#include "renderer.h"
#include "saved_result_folder.h"
#include "scene.h"

#include <glad/gl.h>
#include <GLFW/glfw3.h>
#include <laszip/laszip_api.h>

#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#ifdef _WIN32
#define NOMINMAX
#undef APIENTRY
#include <windows.h>
#include <psapi.h>
#endif

namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

namespace
{
    double seconds_since(Clock::time_point t0)
    {
        return std::chrono::duration<double>(Clock::now() - t0).count();
    }

    double peak_memory_gb()
    {
#ifdef _WIN32
        PROCESS_MEMORY_COUNTERS c{};
        if (GetProcessMemoryInfo(GetCurrentProcess(), &c, sizeof(c)))
            return static_cast<double>(c.PeakWorkingSetSize) / (1024.0 * 1024.0 * 1024.0);
#endif
        return -1.0;
    }

    struct Loaded
    {
        std::vector<CloudPoint> points;
        Eigen::Vector3f low = Eigen::Vector3f::Constant(std::numeric_limits<float>::max());
        Eigen::Vector3f high = Eigen::Vector3f::Constant(std::numeric_limits<float>::lowest());
        double seconds = 0.0;
    };

    bool load_laz(const fs::path &file, Loaded &out, std::string &why)
    {
        const Clock::time_point t0 = Clock::now();
        laszip_POINTER h = nullptr;
        if (laszip_create(&h))
        {
            why = "laszip_create failed";
            return false;
        }
        laszip_BOOL compressed = 0;
        if (laszip_open_reader(h, file.string().c_str(), &compressed))
        {
            why = "cannot open " + file.string();
            laszip_destroy(h);
            return false;
        }
        laszip_header *header = nullptr;
        laszip_get_header_pointer(h, &header);
        laszip_point *point = nullptr;
        laszip_get_point_pointer(h, &point);
        const laszip_I64 count = header->extended_number_of_point_records ? static_cast<laszip_I64>(header->extended_number_of_point_records)
                                                                          : static_cast<laszip_I64>(header->number_of_point_records);
        out.points.resize(static_cast<std::size_t>(count));
        double first_time = std::numeric_limits<double>::max();
        std::vector<double> times(static_cast<std::size_t>(count));
        for (laszip_I64 i = 0; i < count; i++)
        {
            if (laszip_read_point(h))
            {
                why = "read error at point " + std::to_string(i);
                laszip_close_reader(h);
                laszip_destroy(h);
                return false;
            }
            CloudPoint &p = out.points[static_cast<std::size_t>(i)];
            p.position = Eigen::Vector3f(static_cast<float>(point->X * header->x_scale_factor + header->x_offset),
                                         static_cast<float>(point->Y * header->y_scale_factor + header->y_offset),
                                         static_cast<float>(point->Z * header->z_scale_factor + header->z_offset));
            p.reflectivity = static_cast<float>(point->intensity);
            times[static_cast<std::size_t>(i)] = point->gps_time;
            first_time = std::min(first_time, point->gps_time);
            out.low = out.low.cwiseMin(p.position);
            out.high = out.high.cwiseMax(p.position);
        }
        for (std::size_t i = 0; i < out.points.size(); i++)
            out.points[i].time_s = static_cast<float>(times[i] - first_time);
        laszip_close_reader(h);
        laszip_destroy(h);
        out.seconds = seconds_since(t0);
        return true;
    }

    // a random subset of about `budget` points (each kept with probability budget / n), fixed seed
    std::vector<CloudPoint> subset(const std::vector<CloudPoint> &all, std::size_t budget)
    {
        if (budget >= all.size())
            return all;
        std::vector<CloudPoint> kept;
        kept.reserve(budget + budget / 10);
        std::mt19937_64 rng(20261214);
        std::uniform_real_distribution<double> u(0.0, 1.0);
        const double p = static_cast<double>(budget) / static_cast<double>(all.size());
        for (const CloudPoint &point : all)
            if (u(rng) < p)
                kept.push_back(point);
        return kept;
    }

    Eigen::Matrix4f look_at(const Eigen::Vector3f &eye, const Eigen::Vector3f &target, const Eigen::Vector3f &up)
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

    Stats stats_of(std::vector<double> ms)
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

    std::vector<std::string> split(const std::string &text, char by)
    {
        std::vector<std::string> parts;
        std::stringstream in(text);
        std::string part;
        while (std::getline(in, part, by))
            parts.push_back(part);
        return parts;
    }

    GLFWwindow *open_window(int width, int height)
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

    int marked_bench(const fs::path &folder, double million, const std::vector<std::string> &sizes, int frames)
    {
        ConsoleReporter console;
        SavedResult result;
        std::vector<SavedPoint> section;
        try
        {
            result = read_saved_result(folder, SavedResultOptions{}, nullptr, console);
            if (result.trajectory.empty())
                throw std::runtime_error("no trajectory");
            const double mid = 0.5 * (result.trajectory.front().time_s + result.trajectory.back().time_s);
            const double from = mid - 60.0, to = mid + 60.0;
            FullDensityReader reader(folder);
            std::vector<SavedPoint> all;
            for (const std::size_t c : chunks_covering(reader.times(), from, to))
            {
                std::vector<SavedPoint> part = reader.read(c, nullptr);
                all.insert(all.end(), part.begin(), part.end());
            }
            section = section_points(all, from, to, static_cast<std::size_t>(std::llround(million * 1e6)));
        }
        catch (const std::exception &e)
        {
            std::fprintf(stderr, "marked: %s\n", e.what());
            return 1;
        }
        const double start = result.trajectory.front().time_s;
        std::vector<CloudPoint> overview;
        overview.reserve(result.cloud.size());
        for (std::size_t i = 0; i < result.cloud.size(); i++)
            overview.push_back({result.cloud[i].position, result.cloud[i].reflectivity, static_cast<float>(result.cloud[i].time_s - start), 0.0f,
                                i < result.cloud_levels.size() ? result.cloud_levels[i] : std::uint8_t{255}});
        std::stable_sort(overview.begin(), overview.end(), [](const CloudPoint &a, const CloudPoint &b) { return a.coarser > b.coarser; });
        std::array<std::size_t, coarser_grid_levels + 1> at{};
        for (int l = 0; l <= coarser_grid_levels; l++)
            at[static_cast<std::size_t>(l)] = static_cast<std::size_t>(
                std::count_if(overview.begin(), overview.end(), [&](const CloudPoint &p) { return p.coarser >= l; }));
        std::vector<CloudPoint> marked;
        Eigen::Vector3f section_centre = Eigen::Vector3f::Zero();
        for (const SavedPoint &p : section)
        {
            marked.push_back({p.position, p.reflectivity, static_cast<float>(p.time_s - start), 0.0f});
            section_centre += p.position;
        }
        if (!marked.empty())
            section_centre /= static_cast<float>(marked.size());
        std::printf("overview %zu points, by coarser level:", overview.size());
        for (int l = 0; l <= coarser_grid_levels; l++)
            std::printf(" %d: %zu (%.3f m)", l, at[static_cast<std::size_t>(l)], l == 0 ? 0.0 : coarser_grid_m(SavedResultOptions{}.finest_m, l));
        std::printf("\nsection: the walk's middle 120 s, %zu points; peak memory %.2f GB\n", marked.size(), peak_memory_gb());

        const int width = 1920, height = 1080;
        GLFWwindow *window = open_window(width, height);
        if (!window)
            return 1;
        std::printf("graphics: %s\n", reinterpret_cast<const char *>(glGetString(GL_RENDERER)));
        int fb_width = 0, fb_height = 0;
        glfwGetFramebufferSize(window, &fb_width, &fb_height);
        Renderer renderer;
        while (glGetError() != GL_NO_ERROR)
        {
        }
        CloudBuffer overview_buffer, section_buffer;
        overview_buffer.set(overview);
        section_buffer.set(marked);
        glFinish();
        Eigen::Vector3f low = Eigen::Vector3f::Constant(1e30f), high = Eigen::Vector3f::Constant(-1e30f);
        for (const CloudPoint &p : overview)
        {
            low = low.cwiseMin(p.position);
            high = high.cwiseMax(p.position);
        }
        Camera camera;
        const Eigen::Matrix4f projection = camera.projection(static_cast<float>(fb_width), static_cast<float>(fb_height));
        const Eigen::Vector3f centre = 0.5f * (low + high);
        const float radius = 0.5f * (high - low).head<2>().norm();
        const ValueRange range{low.z(), high.z()};
        struct Path
        {
            const char *name;
            Eigen::Vector3f centre;
            float distance_m, height_m;
        };
        const Path paths[] = {{"overview", centre, 1.3f * radius / std::tan(0.5f * 1.0f), 0.6f * radius}, {"section", section_centre, 8.0f, 2.0f}};
        const std::size_t at_default = static_cast<std::size_t>(std::llround((5.0 + million) * 1e6));
        std::printf("%6s %-9s %5s %10s %10s %10s %8s %8s\n", "px", "path", "level", "overview", "section", "median_ms", "p95_ms", "max_ms");
        for (const std::string &text : sizes)
        {
            const float size = std::stof(text);
            const int chosen = overview_level(at, marked.size(), size, at_default);
            std::vector<int> levels{0};
            for (const int l : {chosen, coarser_grid_levels})
                if (l != levels.back())
                    levels.push_back(l);
            for (const int level : levels)
            {
                for (const Path &path : paths)
                {
                    std::vector<double> ms;
                    for (int f = -5; f < frames; f++)
                    {
                        glfwPollEvents();
                        const float a = 2.0f * 3.14159265f * static_cast<float>(std::max(f, 0)) / static_cast<float>(frames);
                        const Eigen::Vector3f eye = path.centre + Eigen::Vector3f(path.distance_m * std::cos(a), path.distance_m * std::sin(a), path.height_m);
                        const Eigen::Matrix4f view = look_at(eye, path.centre, Eigen::Vector3f::UnitZ());
                        const Clock::time_point t0 = Clock::now();
                        renderer.begin(0, 0, fb_width, fb_height, Eigen::Vector3f(0.1f, 0.1f, 0.1f), view, projection);
                        renderer.begin_cloud(ColourMode::Height, range, 0.25f);
                        renderer.draw_cloud(overview_buffer, Eigen::Affine3f::Identity(), size, static_cast<int>(at[static_cast<std::size_t>(level)]));
                        renderer.draw_cloud(section_buffer, Eigen::Affine3f::Identity(), size);
                        renderer.end_cloud();
                        glFinish();
                        if (f >= 0)
                            ms.push_back(1000.0 * seconds_since(t0));
                        glfwSwapBuffers(window);
                    }
                    const Stats st = stats_of(ms);
                    std::printf("%6.1f %-9s %5d %10zu %10zu %10.1f %8.1f %8.1f\n", size, path.name, level, at[static_cast<std::size_t>(level)],
                                marked.size(), st.median_ms, st.p95_ms, st.max_ms);
                }
            }
        }
        glfwDestroyWindow(window);
        glfwTerminate();
        return 0;
    }
}

int main(int argc, char **argv)
{
    if (argc < 2)
    {
        std::cerr << "usage: render_bench <result folder or .laz> [--budgets 1,3,10,all] [--frames 120] [--size 1920x1080] "
                     "[--edge 0.25] [--point-size 1.4] [--order time|shuffled] [--layers n] [--csv <file>]\n";
        return 2;
    }
    fs::path input = argv[1];
    // --loader: only the result view's loader on a result folder (per-term-probes 10.2): its time and peak memory, no
    // window, nothing drawn
    if (argc >= 3 && std::string(argv[2]) == "--loader")
    {
        ConsoleReporter console;
        const auto start = std::chrono::steady_clock::now();
        try
        {
            SavedResultOptions options;
            if (argc >= 5) // --loader <finest cm> <coarsest cm>
            {
                options.finest_m = std::stod(argv[3]) / 100.0;
                options.coarsest_m = std::stod(argv[4]) / 100.0;
            }
            const SavedResult r = read_saved_result(input, options, nullptr, console);
            const double s = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
            std::printf("loader: %.2f s, peak memory %.2f GB; %zu nodes, %zu windows (%zu judged), %zu points read, %zu shown%s; %zu "
                        "coverage lines\n",
                        s, peak_memory_gb(), r.trajectory.size(), r.windows.size(),
                        static_cast<std::size_t>(std::count_if(r.windows.begin(), r.windows.end(), [](const SavedWindow &w) { return w.verdict.has_value(); })),
                        r.points_read, r.cloud.size(), r.cloud_capped ? " (capped)" : "", r.coverage.size());
            for (int k = 0; k < 3; k++)
                std::printf("  %s: grid %.4f m, %zu cells, %zu points\n", k == 0 ? "flat" : k == 1 ? "rough" : "detail", r.cloud_grids_m[k],
                            r.cells_by_kind[k], r.points_by_kind[k]);
            std::printf("  shape: %s\n", r.overview_shape.c_str());
            for (const std::string &line : r.coverage)
                std::printf("  %s\n", line.c_str());
            return 0;
        }
        catch (const std::exception &e)
        {
            std::fprintf(stderr, "loader: %s\n", e.what());
            return 1;
        }
    }
    if (argc >= 5 && std::string(argv[2]) == "--marked")
        return marked_bench(input, std::stod(argv[3]), split(argv[4], ','), argc >= 7 && std::string(argv[5]) == "--frames" ? std::stoi(argv[6]) : 120);
    std::string budgets_text = "1,3,10,all";
    int frames = 120, width = 1920, height = 1080;
    float edge = 0.25f, point_size = 1.4f;
    std::string csv;
    int layers = 1;
    bool shuffled = false; // --order shuffled: the subset's points in a random order, as a prefix of a shuffled chunk is
    if ((argc - 2) % 2 != 0)
    {
        std::cerr << "an option without its value: " << argv[argc - 1] << "\n";
        return 2;
    }
    for (int i = 2; i + 1 < argc; i += 2)
    {
        const std::string key = argv[i], value = argv[i + 1];
        if (key == "--budgets")
            budgets_text = value;
        else if (key == "--frames")
            frames = std::stoi(value);
        else if (key == "--size")
        {
            const std::vector<std::string> wh = split(value, 'x');
            if (wh.size() != 2)
                return 2;
            width = std::stoi(wh[0]);
            height = std::stoi(wh[1]);
        }
        else if (key == "--edge")
            edge = std::stof(value);
        else if (key == "--point-size")
            point_size = std::stof(value);
        else if (key == "--csv")
            csv = value;
        else if (key == "--order" && (value == "time" || value == "shuffled"))
            shuffled = value == "shuffled";
        else if (key == "--layers") // the subset laid out as this many layers, each in time order (point i in layer i mod n)
            layers = std::stoi(value);
        else
        {
            std::cerr << "unknown option " << key << "\n";
            return 2;
        }
    }
    if (fs::is_directory(input))
        input /= "scan_lio_merged.laz";

    Loaded cloud;
    std::string why;
    if (!load_laz(input, cloud, why))
    {
        std::cerr << why << "\n";
        return 1;
    }
    const double file_mb = static_cast<double>(fs::file_size(input)) / 1e6;
    std::printf("cloud: %s, %.1f MB, %zu points, %.1f MB in memory as the GUI keeps them\n", input.string().c_str(), file_mb,
                cloud.points.size(), static_cast<double>(cloud.points.size() * sizeof(CloudPoint)) / 1e6);
    std::printf("load (LASzip, one thread): %.2f s; peak memory after load %.2f GB\n", cloud.seconds, peak_memory_gb());

    if (!glfwInit())
        return 1;
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
    glfwWindowHint(GLFW_RESIZABLE, GLFW_FALSE);
    GLFWwindow *window = glfwCreateWindow(width, height, "render_bench", nullptr, nullptr);
    if (!window)
    {
        std::cerr << "no OpenGL 3.3 window\n";
        glfwTerminate();
        return 1;
    }
    glfwMakeContextCurrent(window);
    if (!gladLoadGL(glfwGetProcAddress))
        return 1;
    glfwSwapInterval(0);
    std::printf("graphics: %s (%s)\n", reinterpret_cast<const char *>(glGetString(GL_RENDERER)), reinterpret_cast<const char *>(glGetString(GL_VERSION)));
    int fb_width = 0, fb_height = 0;
    glfwGetFramebufferSize(window, &fb_width, &fb_height);
    std::printf("view: %d x %d pixels, point size %.2f px, edge shading %.2f\n", fb_width, fb_height, point_size, edge);

    Renderer renderer;
    while (glGetError() != GL_NO_ERROR)
    {
    } // an error left from making the renderer is not the first upload's (master review)
    Camera camera;
    const Eigen::Matrix4f projection = camera.projection(static_cast<float>(fb_width), static_cast<float>(fb_height));
    const Eigen::Vector3f centre = 0.5f * (cloud.low + cloud.high);
    const Eigen::Vector3f extent = cloud.high - cloud.low;
    const float radius = 0.5f * extent.head<2>().norm();
    ValueRange range{cloud.low.z(), cloud.high.z()};

    struct Path
    {
        const char *name;
        float distance_m, height_m;
    };
    // the whole map in view; and close inside it, as when looking at a wall
    const Path paths[] = {{"overview", 1.3f * radius / std::tan(0.5f * 1.0f), 0.6f * radius}, {"inside", 8.0f, 2.0f}};

    std::ofstream out;
    if (!csv.empty())
    {
        out.open(csv);
        out << "budget_points,path,order,layers,point_size_px,edge_shading,frames,upload_s,median_ms,p95_ms,max_ms\n";
    }
    std::printf("%12s %-9s %9s %10s %8s %8s\n", "points", "path", "upload_s", "median_ms", "p95_ms", "max_ms");
    for (const std::string &b : split(budgets_text, ','))
    {
        const std::size_t budget = b == "all" ? cloud.points.size() : static_cast<std::size_t>(std::stod(b) * 1e6);
        std::vector<CloudPoint> drawn = subset(cloud.points, budget);
        if (shuffled)
        {
            const Clock::time_point t_shuffle = Clock::now();
            std::mt19937_64 rng(7);
            std::shuffle(drawn.begin(), drawn.end(), rng);
            std::printf("shuffled %zu points in %.2f s\n", drawn.size(), seconds_since(t_shuffle));
        }
        if (layers > 1)
        {
            std::vector<CloudPoint> laid;
            laid.reserve(drawn.size());
            for (int layer = 0; layer < layers; layer++)
                for (std::size_t i = static_cast<std::size_t>(layer); i < drawn.size(); i += static_cast<std::size_t>(layers))
                    laid.push_back(drawn[i]);
            drawn.swap(laid);
        }
        CloudBuffer buffer;
        const Clock::time_point t_up = Clock::now();
        buffer.set(drawn);
        glFinish();
        const double upload_s = seconds_since(t_up);
        const GLenum error = glGetError();
        if (error != GL_NO_ERROR)
        {
            std::printf("%12zu upload failed: OpenGL error 0x%x (graphics memory?)\n", drawn.size(), error);
            continue;
        }
        for (const Path &path : paths)
        {
            std::vector<double> ms;
            for (int f = -5; f < frames; f++) // 5 frames to warm up, not counted
            {
                glfwPollEvents();
                const float a = 2.0f * 3.14159265f * static_cast<float>(std::max(f, 0)) / static_cast<float>(frames);
                const Eigen::Vector3f eye = centre + Eigen::Vector3f(path.distance_m * std::cos(a), path.distance_m * std::sin(a), path.height_m);
                const Eigen::Matrix4f view = look_at(eye, centre, Eigen::Vector3f::UnitZ());
                const Clock::time_point t0 = Clock::now();
                renderer.begin(0, 0, fb_width, fb_height, Eigen::Vector3f(0.1f, 0.1f, 0.1f), view, projection);
                renderer.begin_cloud(ColourMode::Height, range, edge);
                renderer.draw_cloud(buffer, Eigen::Affine3f::Identity(), point_size);
                renderer.end_cloud();
                glFinish();
                if (f >= 0)
                    ms.push_back(1000.0 * seconds_since(t0));
                glfwSwapBuffers(window);
            }
            const GLenum draw_error = glGetError(); // a driver that runs out of memory at the first draw (master review)
            if (draw_error != GL_NO_ERROR)
            {
                while (glGetError() != GL_NO_ERROR)
                {
                } // every flag, so that the next orbit starts clean
                std::printf("%12zu %-9s drawing failed: OpenGL error 0x%x\n", drawn.size(), path.name, draw_error);
                continue;
            }
            const Stats s = stats_of(ms);
            std::printf("%12zu %-9s %9.2f %10.1f %8.1f %8.1f\n", drawn.size(), path.name, upload_s, s.median_ms, s.p95_ms, s.max_ms);
            if (out)
                out << drawn.size() << "," << path.name << "," << (shuffled ? "shuffled" : "time") << "," << layers << "," << point_size << ","
                    << edge << "," << frames << "," << upload_s << "," << s.median_ms << "," << s.p95_ms << "," << s.max_ms << "\n";
        }
    }
    std::printf("peak memory: %.2f GB\n", peak_memory_gb());
    glfwDestroyWindow(window);
    glfwTerminate();
    return 0;
}
