// render_bench: how fast the GUI's renderer draws a saved result's cloud (per-term-probes task 10.0).
//
//   render_bench <result folder or .laz> [--budgets 1,3,10,all] [--frames 120] [--size 1920x1080]
//                [--edge 0.25] [--point-size 1.4] [--order time|shuffled] [--layers n] [--csv <file>]
//   render_bench <result folder> --marked <million> <point sizes, e.g. 1.4,4,6>
//   render_bench <result folder> --pick <million>
//   render_bench <result folder> --surface <million> [<csv> | times]   (times: without the slow raw points)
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
#include "surface_pick.h"
#include "surface_reference.h"
#include "tbb_executor.h"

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
#include <map>
#include <optional>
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

// the points this workstation drew within 33 ms (design D28, 1.4 px); the window measures its own (FrameCapacity)
constexpr std::size_t bench_within = 6600000;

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
        for (const int l : {overview_level(scene.at, scene.section_points, bench_within), coarser_grid_levels})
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
        const int view_level = overview_level(marked.at, section_points.size(), bench_within);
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

    // --surface (per-term-probes 10.4b, design D36): the surface rule and pick_point against the first surface of the
    // raw points, on the overview alone and with a section at full density; the times of the sorting and of a lookup
    struct Sights
    {
        const char *from;
        Eigen::Matrix4f m;
        std::vector<Eigen::Vector2f> cursors;
        std::vector<SightReference> references;
    };

    constexpr float bench_width = 1920.0f, bench_height = 1080.0f;

    // around eight places of the walk from 3, 8 and 25 m, and over the whole map; 24 cursors each
    std::vector<Sights> bench_sights(const SavedResult &result, const Orbit &whole_map)
    {
        std::vector<Sights> sights;
        const Eigen::Matrix4f projection = Camera().projection(bench_width, bench_height);
        std::mt19937 dice(36);
        const auto part = [&] { return static_cast<float>(dice()) / 4294967296.0f; };
        const auto add = [&](const char *from, const Eigen::Vector3f &centre, float angle, float away, float up) {
            const Eigen::Vector3f eye = centre + Eigen::Vector3f(away * std::cos(angle), away * std::sin(angle), up);
            Sights s{from, projection * look_at(eye, centre, Eigen::Vector3f::UnitZ()), {}, {}};
            for (int k = 0; k < 24; k++)
                s.cursors.emplace_back(bench_width * (0.1f + 0.8f * part()), bench_height * (0.1f + 0.8f * part()));
            sights.push_back(std::move(s));
        };
        constexpr int places = 8;
        for (int p = 0; p < places; p++)
        {
            const std::size_t node = result.trajectory.size() * static_cast<std::size_t>(2 * p + 1) / (2 * places);
            const Eigen::Vector3f centre = result.trajectory[node].pose.translation().cast<float>();
            for (int a = 0; a < 3; a++)
            {
                const float angle = 6.2831853f * (static_cast<float>(a) + part()) / 3.0f;
                add("3 m", centre, angle, 3.0f, 0.5f);
                add("8 m", centre, angle, 8.0f, 3.0f);
                add("25 m", centre, angle, 25.0f, 12.0f);
            }
        }
        for (int a = 0; a < 6; a++)
            add("whole map", whole_map.centre, 6.2831853f * static_cast<float>(a) / 6.0f, whole_map.distance_m, whole_map.height_m);
        return sights;
    }

    SightLine line_through(const Eigen::Matrix4f &m, const Eigen::Vector2f &cursor)
    {
        const Eigen::Matrix4d back = m.cast<double>().inverse();
        const auto at = [&](double z) {
            const Eigen::Vector4d p = back * Eigen::Vector4d(2.0 * cursor.x() / bench_width - 1.0, 1.0 - 2.0 * cursor.y() / bench_height, z, 1.0);
            return Eigen::Vector3d(p.head<3>() / p.w());
        };
        const Eigen::Vector3d start = at(-1.0);
        return {start.cast<float>(), (at(1.0) - start).normalized().cast<float>()};
    }

    struct Answers
    {
        int decided = 0, none = 0, wrong = 0;
        void count(const SightReference &reference, const std::optional<Eigen::Vector3f> &answer)
        {
            if (!reference.decided)
                return;
            decided++;
            none += !answer;
            wrong += answer && reference.off_m(*answer) > 0.3f;
        }
    };

    struct SurfaceBench
    {
        const std::vector<Sights> &sights;
        const std::vector<Eigen::Vector3f> &raw;
        std::FILE *csv;
        TbbExecutor parallel;
    };

    // what the raw points say where the rule's answer differs (slow: only those lines, and only with a table written)
    std::vector<RawAt> raw_where_differs(SurfaceBench &bench, const Sights &s, const std::vector<std::vector<SurfaceHit>> &found)
    {
        std::vector<std::size_t> differs;
        std::vector<SightLine> lines;
        std::vector<float> along;
        for (std::size_t k = 0; k < found.size() && bench.csv; k++)
            if (s.references[k].decided && !found[k].empty() && s.references[k].off_m(found[k][0].position) > 0.3f)
            {
                differs.push_back(k);
                lines.push_back(line_through(s.m, s.cursors[k]));
                along.push_back(found[k][0].distance_m);
            }
        std::vector<RawAt> raw(found.size());
        const std::vector<RawAt> there = raw_at(bench.raw, lines, along, bench.parallel);
        for (std::size_t n = 0; n < differs.size(); n++)
            raw[differs[n]] = there[n];
        return raw;
    }

    void surface_case(SurfaceBench &bench, const char *name, const Scene &scene, std::size_t level, const SurfaceRule &rule)
    {
        std::vector<double> build_ms, lookup_ms, first_ms; // a lookup of two surfaces, of the first only
        std::map<std::string, std::array<Answers, 2>> by_distance; // the surface rule, pick_point
        SurfacePicker picker; // one, as in the window: its memory is kept between two stops of the camera
        for (std::size_t v = 0; v < bench.sights.size(); v++)
        {
            const Sights &s = bench.sights[v];
            const Clock::time_point t0 = Clock::now();
            picker.build(scene, DrawnCloud{level, true}, s.m, bench_width, bench_height, bench.parallel);
            build_ms.push_back(1000.0 * seconds_since(t0));
            std::vector<std::vector<SurfaceHit>> found;
            for (const Eigen::Vector2f &cursor : s.cursors)
            {
                const Clock::time_point t1 = Clock::now();
                found.push_back(picker.surfaces_at(cursor, rule, 2));
                lookup_ms.push_back(1000.0 * seconds_since(t1));
                const Clock::time_point t2 = Clock::now();
                picker.surfaces_at(cursor, rule, 1);
                first_ms.push_back(1000.0 * seconds_since(t2));
            }
            const std::vector<RawAt> raw = raw_where_differs(bench, s, found);
            for (std::size_t k = 0; k < s.cursors.size(); k++)
            {
                const std::vector<SurfaceHit> &hits = found[k];
                const auto point = pick_point(scene, DrawnCloud{level, true}, s.m, bench_width, bench_height, s.cursors[k], 2.7f);
                const SightReference &reference = s.references[k];
                const std::optional<Eigen::Vector3f> surface = hits.empty() ? std::nullopt : std::optional(hits[0].position);
                const std::optional<Eigen::Vector3f> picked = point ? std::optional(point->position) : std::nullopt;
                for (const char *group : {s.from, "all"})
                {
                    by_distance[group][0].count(reference, surface);
                    by_distance[group][1].count(reference, picked);
                }
                if (bench.csv)
                    std::fprintf(bench.csv, "%s,%s,%zu,%zu,%.1f,%.1f,%d,%d,%.3f,%.3f,%.3f,%.3f,%d,%.3f,%zu,%.3f\n", name, s.from, v, k, s.cursors[k].x(), s.cursors[k].y(),
                                 reference.decided, reference.normal.has_value(), (reference.position - line_through(s.m, s.cursors[k]).origin).norm(),
                                 hits.empty() ? -1.0f : hits[0].distance_m, surface ? reference.off_m(*surface) : -1.0f,
                                 picked ? reference.off_m(*picked) : -1.0f, hits.empty() ? -1 : hits[0].flat, hits.empty() ? -1.0f : hits[0].radius_m, raw[k].on_line, raw[k].nearest_m);
            }
        }
        const Stats build = stats_of(build_ms), lookup = stats_of(lookup_ms), first = stats_of(first_ms);
        std::printf("\n%s: sorting median %.0f, 95%% %.0f, max %.0f ms; lookup median %.2f, 95%% %.2f, max %.2f ms; of the first surface only median %.2f, 95%% %.2f, max %.2f ms\n", name, build.median_ms, build.p95_ms, build.max_ms,
                    lookup.median_ms, lookup.p95_ms, lookup.max_ms, first.median_ms, first.p95_ms, first.max_ms);
        std::printf("  %-10s %8s | %-8s %7s %7s | %-8s %7s %7s\n", "from", "decided", "surface", "wrong", "none", "point", "wrong", "none");
        for (const auto &[from, a] : by_distance)
        {
            const double n = std::max(1, a[0].decided) / 100.0;
            std::printf("  %-10s %8d | %-8s %6.1f%% %6.1f%% | %-8s %6.1f%% %6.1f%%\n", from.c_str(), a[0].decided, "", a[0].wrong / n, a[0].none / n, "", a[1].wrong / n,
                        a[1].none / n);
        }
    }

    int surface_bench(const fs::path &folder, double million, const char *csv_file)
    {
        std::setvbuf(stdout, nullptr, _IONBF, 0);
        const MarkedInput in = read_marked(folder, million);
        Framing framing;
        const std::vector<CloudPoint> overview = overview_by_level(in.result, framing.at);
        Eigen::Vector3f section_centre;
        SectionCloud section;
        section.points = section_cloud(in.section, in.result.trajectory.front().time_s, section_centre);
        frame_overview(overview, section_centre, framing);
        std::vector<Eigen::Vector3f> raw;
        const FullDensityReader reader(folder);
        const bool times_only = csv_file && std::string(csv_file) == "times";
        for (std::size_t c = 0; c < reader.chunks() && !times_only; c++)
            for (const SavedPoint &p : reader.read(c, nullptr))
                raw.push_back(p.position);
        std::vector<Sights> sights = bench_sights(in.result, framing.orbits[0]);
        SurfaceBench bench{sights, raw, csv_file && !times_only ? std::fopen(csv_file, "w") : nullptr, {}};
        std::size_t lines = 0, decided = 0;
        for (Sights &s : sights)
        {
            std::vector<SightLine> through;
            for (const Eigen::Vector2f &c : s.cursors)
                through.push_back(line_through(s.m, c));
            s.references = first_surfaces(raw, through, bench.parallel);
            lines += through.size();
            decided += static_cast<std::size_t>(std::count_if(s.references.begin(), s.references.end(), [](const SightReference &r) { return r.decided; }));
        }
        std::printf("overview %zu points, section %zu, raw %zu; %zu views, %zu lines, %zu decided by the raw points\n", overview.size(), section.points.size(), raw.size(),
                    sights.size(), lines, decided);
        if (bench.csv)
            std::fprintf(bench.csv, "case,from,view,cursor,x,y,decided,reference_flat,reference_m,surface_m,surface_off_m,point_off_m,flat,radius_m,raw_on_line,raw_nearest_m\n");
        Scene scene;
        scene.sessions.resize(1);
        for (const CloudPoint &p : overview)
            scene.sessions[0].add_point(p);
        const double finest = *std::min_element(in.result.cloud_grids_m.begin(), in.result.cloud_grids_m.end()), flat = in.result.cloud_grids_m[0];
        const auto rule_at = [&](std::size_t level) {
            SurfaceRule rule;
            rule.spacing_m = level == 0 ? flat : std::max(flat, coarser_grid_m(finest, static_cast<int>(level)));
            return rule;
        };
        std::printf("grids: flat %.3f, finest %.3f m\n", flat, finest);
        surface_case(bench, "overview", scene, 0, rule_at(0));
        const std::size_t level = static_cast<std::size_t>(overview_level(framing.at, section.points.size(), bench_within));
        section.id = 1;
        section.from_s = section.points.empty() ? 0.0f : section.points.front().time_s;
        section.to_s = section.points.empty() ? 0.0f : section.points.back().time_s;
        scene.sessions[0].add_section(std::move(section));
        surface_case(bench, ("with a section; overview level " + std::to_string(level)).c_str(), scene, level, rule_at(level));
        if (bench.csv)
            std::fclose(bench.csv);
        std::printf("peak memory %.1f GB\n", peak_memory_gb());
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

// the benches other than the budgets', by their option; none for the budgets
std::optional<int> special_bench(const fs::path &input, int argc, char **argv)
{
    const std::string option = argc >= 3 ? argv[2] : "";
    if (option == "--loader")
        return loader_bench(input, argc, argv);
    if (argc >= 4 && option == "--pick")
        return pick_bench(input, std::stod(argv[3]));
    if (argc >= 4 && option == "--surface")
        return surface_bench(input, std::stod(argv[3]), argc >= 5 ? argv[4] : nullptr);
    if (argc >= 5 && option == "--marked")
        return marked_bench(input, std::stod(argv[3]), split(argv[4], ','), argc >= 7 && std::string(argv[5]) == "--frames" ? std::stoi(argv[6]) : 120);
    return std::nullopt;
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
    if (const std::optional<int> done = special_bench(input, argc, argv))
        return *done;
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
