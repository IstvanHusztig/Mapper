// render_bench: how fast the GUI's renderer draws a saved result's cloud (per-term-probes task 10.0).
//
//   render_bench <result folder or .laz> [--budgets 1,3,10,all] [--frames 120] [--size 1920x1080]
//                [--edge 0.25] [--point-size 1.4] [--order time|shuffled] [--layers n] [--csv <file>]
//   render_bench <result folder> --marked <million> <point sizes, e.g. 1.4,4,6>
//   render_bench <result folder> --pick <million>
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
#include "picking.h"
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

    // a camera path: once around centre at this distance and height, looking at it
    struct Orbit
    {
        const char *name;
        Eigen::Vector3f centre;
        float distance_m, height_m;
    };

    // the frame times of one orbit, each from the start of the drawing to glFinish (5 frames to warm up, not counted)
    template <typename Draw>
    std::vector<double> orbit_ms(GLFWwindow *window, const Orbit &orbit, int frames, const Draw &draw)
    {
        std::vector<double> ms;
        for (int f = -5; f < frames; f++)
        {
            glfwPollEvents();
            const float a = 2.0f * 3.14159265f * static_cast<float>(std::max(f, 0)) / static_cast<float>(frames);
            const Eigen::Vector3f eye = orbit.centre + Eigen::Vector3f(orbit.distance_m * std::cos(a), orbit.distance_m * std::sin(a), orbit.height_m);
            const Eigen::Matrix4f view = look_at(eye, orbit.centre, Eigen::Vector3f::UnitZ());
            const Clock::time_point t0 = Clock::now(); // the drawing only, as before the split
            draw(view);
            glFinish();
            if (f >= 0)
                ms.push_back(1000.0 * seconds_since(t0));
            glfwSwapBuffers(window);
        }
        return ms;
    }

    // the window's drawing set up as the GUI's: its size, the renderer, the camera's projection
    struct Drawing
    {
        GLFWwindow *window = nullptr;
        int width = 0, height = 0;
        Eigen::Matrix4f projection;
    };

    Drawing drawing_in(GLFWwindow *window)
    {
        Drawing d;
        d.window = window;
        glfwGetFramebufferSize(window, &d.width, &d.height);
        d.projection = Camera().projection(static_cast<float>(d.width), static_cast<float>(d.height));
        return d;
    }

    // the overview and the walk's middle 120 s at full density (at most million points), as the GUI reads them
    struct MarkedInput
    {
        SavedResult result;
        std::vector<SavedPoint> section;
    };

    MarkedInput read_marked(const fs::path &folder, double million)
    {
        ConsoleReporter console;
        MarkedInput in;
        in.result = read_saved_result(folder, SavedResultOptions{}, nullptr, console);
        if (in.result.trajectory.empty())
            throw std::runtime_error("no trajectory");
        const double mid = 0.5 * (in.result.trajectory.front().time_s + in.result.trajectory.back().time_s);
        const double from = mid - 60.0, to = mid + 60.0;
        FullDensityReader reader(folder);
        std::vector<SavedPoint> all;
        for (const std::size_t c : chunks_covering(reader.times(), from, to))
        {
            std::vector<SavedPoint> part = reader.read(c, nullptr);
            all.insert(all.end(), part.begin(), part.end());
        }
        in.section = section_points(all, from, to, static_cast<std::size_t>(std::llround(million * 1e6)));
        return in;
    }

    // the overview's points, most kept first, as the view uploads them; at[l]: how many are of coarser level l
    std::vector<CloudPoint> overview_by_level(const SavedResult &result, std::array<std::size_t, coarser_grid_levels + 1> &at)
    {
        const double start = result.trajectory.front().time_s;
        std::vector<CloudPoint> overview;
        overview.reserve(result.cloud.size());
        for (std::size_t i = 0; i < result.cloud.size(); i++)
            overview.push_back({result.cloud[i].position, result.cloud[i].reflectivity, static_cast<float>(result.cloud[i].time_s - start), 0.0f,
                                i < result.cloud_levels.size() ? result.cloud_levels[i] : std::uint8_t{255}});
        std::stable_sort(overview.begin(), overview.end(), [](const CloudPoint &a, const CloudPoint &b) { return a.coarser > b.coarser; });
        for (int l = 0; l <= coarser_grid_levels; l++)
            at[static_cast<std::size_t>(l)] =
                static_cast<std::size_t>(std::count_if(overview.begin(), overview.end(), [&](const CloudPoint &p) { return p.coarser >= l; }));
        return overview;
    }

    std::vector<CloudPoint> section_cloud(const std::vector<SavedPoint> &section, double start, Eigen::Vector3f &centre)
    {
        std::vector<CloudPoint> marked;
        centre = Eigen::Vector3f::Zero();
        for (const SavedPoint &p : section)
        {
            marked.push_back({p.position, p.reflectivity, static_cast<float>(p.time_s - start), 0.0f});
            centre += p.position;
        }
        if (!marked.empty())
            centre /= static_cast<float>(marked.size());
        return marked;
    }

    // where the camera goes, without the GL buffers (the pick bench opens no window)
    struct Framing
    {
        std::array<std::size_t, coarser_grid_levels + 1> at{};
        ValueRange range;
        Orbit orbits[2];
    };

    struct MarkedScene : Framing
    {
        CloudBuffer overview, section;
        std::size_t section_points = 0;
    };

    // per point size: the overview whole, on the level the view chooses, and on the coarsest, along both paths
    void marked_size(const Drawing &d, Renderer &renderer, const MarkedScene &scene, float size, int frames)
    {
        std::vector<int> levels{0};
        for (const int l : {overview_level(scene.at, scene.section_points, size), coarser_grid_levels})
            if (l != levels.back())
                levels.push_back(l);
        for (const int level : levels)
            for (const Orbit &orbit : scene.orbits)
            {
                const std::size_t drawn = scene.at[static_cast<std::size_t>(level)];
                const Stats st = stats_of(orbit_ms(d.window, orbit, frames, [&](const Eigen::Matrix4f &view) {
                    renderer.begin(0, 0, d.width, d.height, Eigen::Vector3f(0.1f, 0.1f, 0.1f), view, d.projection);
                    renderer.begin_cloud(ColourMode::Height, scene.range, 0.25f);
                    renderer.draw_cloud(scene.overview, Eigen::Affine3f::Identity(), size, static_cast<int>(drawn));
                    renderer.draw_cloud(scene.section, Eigen::Affine3f::Identity(), size);
                    renderer.end_cloud();
                }));
                std::printf("%6.1f %-9s %5d %10zu %10zu %10.1f %8.1f %8.1f\n", size, orbit.name, level, drawn, scene.section_points, st.median_ms,
                            st.p95_ms, st.max_ms);
            }
    }

    // the overview's extent: the orbit over the whole map and the height range
    void frame_overview(const std::vector<CloudPoint> &overview, const Eigen::Vector3f &section_centre, Framing &scene)
    {
        Eigen::Vector3f low = Eigen::Vector3f::Constant(1e30f), high = Eigen::Vector3f::Constant(-1e30f);
        for (const CloudPoint &p : overview)
        {
            low = low.cwiseMin(p.position);
            high = high.cwiseMax(p.position);
        }
        const float radius = 0.5f * (high - low).head<2>().norm();
        scene.range = ValueRange{low.z(), high.z()};
        scene.orbits[0] = {"overview", 0.5f * (low + high), 1.3f * radius / std::tan(0.5f * 1.0f), 0.6f * radius};
        scene.orbits[1] = {"section", section_centre, 8.0f, 2.0f};
    }

    int marked_bench(const fs::path &folder, double million, const std::vector<std::string> &sizes, int frames)
    {
        MarkedInput in;
        try
        {
            in = read_marked(folder, million);
        }
        catch (const std::exception &e)
        {
            std::fprintf(stderr, "marked: %s\n", e.what());
            return 1;
        }
        MarkedScene scene;
        const std::vector<CloudPoint> overview = overview_by_level(in.result, scene.at);
        Eigen::Vector3f section_centre;
        const std::vector<CloudPoint> marked = section_cloud(in.section, in.result.trajectory.front().time_s, section_centre);
        scene.section_points = marked.size();
        std::printf("overview %zu points, by coarser level:", overview.size());
        for (int l = 0; l <= coarser_grid_levels; l++)
            std::printf(" %d: %zu (%.3f m)", l, scene.at[static_cast<std::size_t>(l)], l == 0 ? 0.0 : coarser_grid_m(SavedResultOptions{}.finest_m, l));
        std::printf("\nsection: the walk's middle 120 s, %zu points; peak memory %.2f GB\n", marked.size(), peak_memory_gb());

        GLFWwindow *window = open_window(1920, 1080);
        if (!window)
            return 1;
        std::printf("graphics: %s\n", reinterpret_cast<const char *>(glGetString(GL_RENDERER)));
        const Drawing d = drawing_in(window);
        Renderer renderer;
        while (glGetError() != GL_NO_ERROR)
        {
        }
        scene.overview.set(overview);
        scene.section.set(marked);
        glFinish();
        frame_overview(overview, section_centre, scene);
        std::printf("%6s %-9s %5s %10s %10s %10s %8s %8s\n", "px", "path", "level", "overview", "section", "median_ms", "p95_ms", "max_ms");
        for (const std::string &text : sizes)
            marked_size(d, renderer, scene, std::stof(text), frames);
        glfwDestroyWindow(window);
        glfwTerminate();
        return 0;
    }


    // --pick (per-term-probes 10.4, design D35): a click's pick_point on the result view's scene as drawn with a marked
    // section: the overview at full level and on the level the view chooses, the section whole; along both paths, at the
    // window's middle and 200 px off it; no window, the CPU only
    int pick_bench(const fs::path &folder, double million)
    {
        std::setvbuf(stdout, nullptr, _IONBF, 0); // the table so far, should a step stop the bench
        MarkedInput in;
        try
        {
            in = read_marked(folder, million);
        }
        catch (const std::exception &e)
        {
            std::fprintf(stderr, "pick: %s\n", e.what());
            return 1;
        }
        std::printf("read: %zu overview points, %zu section points\n", in.result.cloud.size(), in.section.size());
        Framing marked;
        const std::vector<CloudPoint> overview = overview_by_level(in.result, marked.at);
        Eigen::Vector3f section_centre;
        const std::vector<CloudPoint> section_points = section_cloud(in.section, in.result.trajectory.front().time_s, section_centre);
        frame_overview(overview, section_centre, marked);
        std::printf("framed\n");
        Scene scene;
        scene.sessions.resize(1);
        Session &session = scene.sessions[0];
        for (const CloudPoint &p : overview)
            session.add_point(p);
        SectionCloud section;
        section.id = 1;
        section.from_s = section_points.empty() ? 0.0f : section_points.front().time_s;
        section.to_s = section_points.empty() ? 0.0f : section_points.back().time_s;
        section.points = section_points;
        session.add_section(std::move(section));
        std::printf("overview %zu points (drawn chunks %zu points), section %zu points\n", overview.size(), session.shown_cloud_points(), section_points.size());
        const float width = 1920.0f, height = 1080.0f;
        const Eigen::Matrix4f projection = Camera().projection(width, height);
        const int view_level = overview_level(marked.at, section_points.size(), 1.4f);
        std::printf("%-9s %5s %8s %10s %10s %10s\n", "path", "level", "clicks", "hits", "median_ms", "max_ms");
        for (const Orbit &orbit : marked.orbits)
            for (const int level : {0, view_level})
            {
                std::vector<double> ms;
                int hits = 0;
                for (int k = 0; k < 24; k++)
                {
                    const float a = 2.0f * 3.14159265f * static_cast<float>(k) / 24.0f;
                    const Eigen::Vector3f eye = orbit.centre + Eigen::Vector3f(orbit.distance_m * std::cos(a), orbit.distance_m * std::sin(a), orbit.height_m);
                    const Eigen::Matrix4f m = projection * look_at(eye, orbit.centre, Eigen::Vector3f::UnitZ());
                    for (const Eigen::Vector2f cursor : {Eigen::Vector2f(width / 2, height / 2), Eigen::Vector2f(width / 2 + 200.0f, height / 2)})
                    {
                        const Clock::time_point t0 = Clock::now();
                        const auto hit = pick_point(scene, DrawnCloud{static_cast<std::size_t>(level), true}, m, width, height, cursor, 2.7f);
                        ms.push_back(1000.0 * seconds_since(t0));
                        hits += hit ? 1 : 0;
                    }
                }
                const Stats st = stats_of(ms);
                std::printf("%-9s %5d %8zu %10d %10.1f %10.1f\n", orbit.name, level, ms.size(), hits, st.median_ms, st.max_ms);
            }
        return 0;
    }

    // --loader: only the result view's loader on a result folder (per-term-probes 10.2): its time and peak memory, no
    // window, nothing drawn
    int loader_bench(const fs::path &input, int argc, char **argv)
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

    // the budget bench's options
    struct BudgetOptions
    {
        std::string budgets = "1,3,10,all";
        int frames = 120, width = 1920, height = 1080;
        float edge = 0.25f, point_size = 1.4f;
        std::string csv;
        int layers = 1;       // --layers: the subset laid out as this many layers, each in time order (point i in layer i mod n)
        bool shuffled = false; // --order shuffled: the subset's points in a random order, as a prefix of a shuffled chunk is
    };

    // one option and its value; false for an unknown one or a bad value
    bool read_option(const std::string &key, const std::string &value, BudgetOptions &o)
    {
        if (key == "--budgets")
            o.budgets = value;
        else if (key == "--frames")
            o.frames = std::stoi(value);
        else if (key == "--size")
        {
            const std::vector<std::string> wh = split(value, 'x');
            if (wh.size() != 2)
                return false;
            o.width = std::stoi(wh[0]);
            o.height = std::stoi(wh[1]);
        }
        else if (key == "--edge")
            o.edge = std::stof(value);
        else if (key == "--point-size")
            o.point_size = std::stof(value);
        else if (key == "--csv")
            o.csv = value;
        else if (key == "--order" && (value == "time" || value == "shuffled"))
            o.shuffled = value == "shuffled";
        else if (key == "--layers")
            o.layers = std::stoi(value);
        else
        {
            std::cerr << "unknown option " << key << "\n";
            return false;
        }
        return true;
    }

    // the subset as it is drawn: shuffled, or laid out in layers
    void arrange(std::vector<CloudPoint> &drawn, const BudgetOptions &o)
    {
        if (o.shuffled)
        {
            const Clock::time_point t_shuffle = Clock::now();
            std::mt19937_64 rng(7);
            std::shuffle(drawn.begin(), drawn.end(), rng);
            std::printf("shuffled %zu points in %.2f s\n", drawn.size(), seconds_since(t_shuffle));
        }
        if (o.layers <= 1)
            return;
        std::vector<CloudPoint> laid;
        laid.reserve(drawn.size());
        for (int layer = 0; layer < o.layers; layer++)
            for (std::size_t i = static_cast<std::size_t>(layer); i < drawn.size(); i += static_cast<std::size_t>(o.layers))
                laid.push_back(drawn[i]);
        drawn.swap(laid);
    }

    // one budget: uploaded, then drawn along both paths
    void budget_run(const Drawing &d, Renderer &renderer, const std::vector<CloudPoint> &drawn, const BudgetOptions &o, const Orbit (&orbits)[2],
                    const ValueRange &range, std::ofstream &out)
    {
        CloudBuffer buffer;
        const Clock::time_point t_up = Clock::now();
        buffer.set(drawn);
        glFinish();
        const double upload_s = seconds_since(t_up);
        if (const GLenum error = glGetError(); error != GL_NO_ERROR)
        {
            std::printf("%12zu upload failed: OpenGL error 0x%x (graphics memory?)\n", drawn.size(), error);
            return;
        }
        for (const Orbit &orbit : orbits)
        {
            const std::vector<double> ms = orbit_ms(d.window, orbit, o.frames, [&](const Eigen::Matrix4f &view) {
                renderer.begin(0, 0, d.width, d.height, Eigen::Vector3f(0.1f, 0.1f, 0.1f), view, d.projection);
                renderer.begin_cloud(ColourMode::Height, range, o.edge);
                renderer.draw_cloud(buffer, Eigen::Affine3f::Identity(), o.point_size);
                renderer.end_cloud();
            });
            if (const GLenum draw_error = glGetError(); draw_error != GL_NO_ERROR) // a driver that runs out of memory at the first draw (master review)
            {
                while (glGetError() != GL_NO_ERROR)
                {
                } // every flag, so that the next orbit starts clean
                std::printf("%12zu %-9s drawing failed: OpenGL error 0x%x\n", drawn.size(), orbit.name, draw_error);
                continue;
            }
            const Stats s = stats_of(ms);
            std::printf("%12zu %-9s %9.2f %10.1f %8.1f %8.1f\n", drawn.size(), orbit.name, upload_s, s.median_ms, s.p95_ms, s.max_ms);
            if (out)
                out << drawn.size() << "," << orbit.name << "," << (o.shuffled ? "shuffled" : "time") << "," << o.layers << "," << o.point_size << ","
                    << o.edge << "," << o.frames << "," << upload_s << "," << s.median_ms << "," << s.p95_ms << "," << s.max_ms << "\n";
        }
    }

    int budget_bench(fs::path input, const BudgetOptions &o)
    {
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
        std::printf("cloud: %s, %.1f MB, %zu points, %.1f MB in memory as the GUI keeps them\n", input.string().c_str(), file_mb, cloud.points.size(),
                    static_cast<double>(cloud.points.size() * sizeof(CloudPoint)) / 1e6);
        std::printf("load (LASzip, one thread): %.2f s; peak memory after load %.2f GB\n", cloud.seconds, peak_memory_gb());

        GLFWwindow *window = open_window(o.width, o.height);
        if (!window)
        {
            std::cerr << "no OpenGL 3.3 window\n";
            glfwTerminate();
            return 1;
        }
        std::printf("graphics: %s (%s)\n", reinterpret_cast<const char *>(glGetString(GL_RENDERER)), reinterpret_cast<const char *>(glGetString(GL_VERSION)));
        const Drawing d = drawing_in(window);
        std::printf("view: %d x %d pixels, point size %.2f px, edge shading %.2f\n", d.width, d.height, o.point_size, o.edge);
        Renderer renderer;
        while (glGetError() != GL_NO_ERROR)
        {
        } // an error left from making the renderer is not the first upload's (master review)
        const Eigen::Vector3f centre = 0.5f * (cloud.low + cloud.high);
        const float radius = 0.5f * (cloud.high - cloud.low).head<2>().norm();
        // the whole map in view; and close inside it, as when looking at a wall
        const Orbit orbits[2] = {{"overview", centre, 1.3f * radius / std::tan(0.5f * 1.0f), 0.6f * radius}, {"inside", centre, 8.0f, 2.0f}};
        std::ofstream out;
        if (!o.csv.empty())
        {
            out.open(o.csv);
            out << "budget_points,path,order,layers,point_size_px,edge_shading,frames,upload_s,median_ms,p95_ms,max_ms\n";
        }
        std::printf("%12s %-9s %9s %10s %8s %8s\n", "points", "path", "upload_s", "median_ms", "p95_ms", "max_ms");
        for (const std::string &b : split(o.budgets, ','))
        {
            std::vector<CloudPoint> drawn = subset(cloud.points, b == "all" ? cloud.points.size() : static_cast<std::size_t>(std::stod(b) * 1e6));
            arrange(drawn, o);
            budget_run(d, renderer, drawn, o, orbits, ValueRange{cloud.low.z(), cloud.high.z()}, out);
        }
        std::printf("peak memory: %.2f GB\n", peak_memory_gb());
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
    const fs::path input = argv[1];
    if (argc >= 3 && std::string(argv[2]) == "--loader")
        return loader_bench(input, argc, argv);
    if (argc >= 4 && std::string(argv[2]) == "--pick")
        return pick_bench(input, std::stod(argv[3]));
    if (argc >= 5 && std::string(argv[2]) == "--marked")
        return marked_bench(input, std::stod(argv[3]), split(argv[4], ','), argc >= 7 && std::string(argv[5]) == "--frames" ? std::stoi(argv[6]) : 120);
    if ((argc - 2) % 2 != 0)
    {
        std::cerr << "an option without its value: " << argv[argc - 1] << "\n";
        return 2;
    }
    BudgetOptions options;
    for (int i = 2; i + 1 < argc; i += 2)
        if (!read_option(argv[i], argv[i + 1], options))
            return 2;
    return budget_bench(input, options);
}
