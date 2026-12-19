#include "tile_bench.h"

#include "bench_common.h"
#include "cloud_cubes.h"
#include "cloud_surfaces.h"
#include "console_reporting.h"
#include "full_density.h"
#include "overview_thinning.h"
#include "point_web.h"
#include "renderer.h"
#include "saved_result_folder.h"
#include "scene.h"
#include "tbb_executor.h"
#include "web_finder.h"

#include <array>
#include <atomic>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <limits>
#include <memory>
#include <numeric>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>

namespace fs = std::filesystem;

namespace
{
    using Levels = std::array<std::size_t, coarser_grid_levels + 1>; // how many of a tile's points are of coarser level l

    // ---- the drawing: the same shader for every format, coloured by height ----

    const char *const vertex_source = R"(#version 330 core
layout(location = 0) in vec3 position;
layout(location = 1) in vec3 other;
uniform mat4 map_to_clip;
uniform vec3 origin;
uniform vec3 extent;
out vec3 shade;
void main()
{
    vec3 p = origin + position * extent;
    gl_Position = map_to_clip * vec4(p, 1.0);
    shade = vec3(fract(p.z * 0.1), 0.5, 0.5 + 1e-9 * other.x);
}
)";
    const char *const fragment_source = R"(#version 330 core
in vec3 shade;
out vec4 pixel;
void main() { pixel = vec4(shade, 1.0); }
)";

    GLuint program()
    {
        const GLuint p = glCreateProgram();
        for (const auto &[type, source] : {std::pair{GL_VERTEX_SHADER, vertex_source}, std::pair{GL_FRAGMENT_SHADER, fragment_source}})
        {
            const GLuint s = glCreateShader(type);
            glShaderSource(s, 1, &source, nullptr);
            glCompileShader(s);
            glAttachShader(p, s);
        }
        glLinkProgram(p);
        GLint ok = 0;
        glGetProgramiv(p, GL_LINK_STATUS, &ok);
        if (!ok)
            throw std::runtime_error("the bench's shader does not link");
        return p;
    }

    struct Box
    {
        Eigen::Vector3f low = Eigen::Vector3f::Constant(std::numeric_limits<float>::max());
        Eigen::Vector3f high = Eigen::Vector3f::Constant(std::numeric_limits<float>::lowest());
        void add(const Eigen::Vector3f &p)
        {
            low = low.cwiseMin(p);
            high = high.cwiseMax(p);
        }
    };

    Box box_of(const std::vector<SavedPoint> &points)
    {
        Box box;
        for (const SavedPoint &p : points)
            box.add(p.position);
        return box;
    }

    // bytes a point: 28 as the window keeps them today; 16: the position and one value; 12: the position in 16 bits a
    // side within the box, the reflectivity and room for the time
    class Points
    {
    public:
        Points(const std::vector<SavedPoint> &points, const std::vector<std::uint32_t> &order, std::size_t from, std::size_t to, int bytes, const Box &box)
            : box_(box), small_(bytes == 12)
        {
            const std::size_t stride = static_cast<std::size_t>(bytes);
            std::vector<std::uint8_t> data((to - from) * stride);
            const Eigen::Vector3f scale = Eigen::Vector3f::Constant(65535.0f).cwiseQuotient((box.high - box.low).cwiseMax(1e-3f));
            for (std::size_t i = from; i < to; i++)
            {
                const SavedPoint &p = points[order[i]];
                std::uint8_t *at = &data[(i - from) * stride];
                if (small_)
                {
                    const Eigen::Vector3f q = (p.position - box.low).cwiseProduct(scale);
                    const std::uint16_t v[4] = {static_cast<std::uint16_t>(q.x()), static_cast<std::uint16_t>(q.y()), static_cast<std::uint16_t>(q.z()),
                                                static_cast<std::uint16_t>(p.reflectivity)};
                    std::copy_n(reinterpret_cast<const std::uint8_t *>(v), 8, at);
                }
                else
                {
                    std::copy_n(reinterpret_cast<const std::uint8_t *>(p.position.data()), 12, at);
                    const float reflectivity = p.reflectivity;
                    std::copy_n(reinterpret_cast<const std::uint8_t *>(&reflectivity), 4, at + 12);
                }
            }
            glGenVertexArrays(1, &array_);
            glGenBuffers(1, &buffer_);
            glBindVertexArray(array_);
            glBindBuffer(GL_ARRAY_BUFFER, buffer_);
            glBufferData(GL_ARRAY_BUFFER, static_cast<GLsizeiptr>(data.size()), data.data(), GL_STATIC_DRAW);
            const auto offset = [](std::size_t n) { return reinterpret_cast<const void *>(n); };
            glEnableVertexAttribArray(0);
            glEnableVertexAttribArray(1);
            if (small_)
            {
                glVertexAttribPointer(0, 3, GL_UNSIGNED_SHORT, GL_TRUE, bytes, offset(0));
                glVertexAttribPointer(1, 1, GL_UNSIGNED_SHORT, GL_FALSE, bytes, offset(6));
            }
            else
            {
                glVertexAttribPointer(0, 3, GL_FLOAT, GL_FALSE, bytes, offset(0));
                glVertexAttribPointer(1, bytes == 28 ? 3 : 1, GL_FLOAT, GL_FALSE, bytes, offset(12));
            }
            glBindVertexArray(0);
            if (glGetError() != GL_NO_ERROR)
                throw std::runtime_error("the upload failed (graphics memory?)");
        }
        ~Points()
        {
            glDeleteBuffers(1, &buffer_);
            glDeleteVertexArrays(1, &array_);
        }
        Points(const Points &) = delete;
        Points &operator=(const Points &) = delete;

        void bind(GLuint p) const
        {
            const Eigen::Vector3f origin = small_ ? box_.low : Eigen::Vector3f(Eigen::Vector3f::Zero());
            const Eigen::Vector3f extent = small_ ? Eigen::Vector3f(box_.high - box_.low) : Eigen::Vector3f(Eigen::Vector3f::Ones());
            glUniform3fv(glGetUniformLocation(p, "origin"), 1, origin.data());
            glUniform3fv(glGetUniformLocation(p, "extent"), 1, extent.data());
            glBindVertexArray(array_);
        }

    private:
        Box box_;
        bool small_;
        GLuint array_ = 0, buffer_ = 0;
    };

    // ---- the order of the points in the buffer ----

    std::uint64_t spread(std::uint64_t v)
    {
        v &= 0x1fffff;
        v = (v | v << 32) & 0x1f00000000ffffull;
        v = (v | v << 16) & 0x1f0000ff0000ffull;
        v = (v | v << 8) & 0x100f00f00f00f00full;
        v = (v | v << 4) & 0x10c30c30c30c30c3ull;
        return (v | v << 2) & 0x1249249249249249ull;
    }

    std::uint64_t morton(const Eigen::Vector3f &p, const Eigen::Vector3f &low, float cell_m)
    {
        const Eigen::Vector3f q = (p - low) / cell_m;
        return spread(static_cast<std::uint64_t>(q.x())) | spread(static_cast<std::uint64_t>(q.y())) << 1 | spread(static_cast<std::uint64_t>(q.z())) << 2;
    }

    std::vector<std::uint32_t> ordered(const std::vector<SavedPoint> &points, const std::string &order, const Box &box)
    {
        std::vector<std::uint32_t> at(points.size());
        std::iota(at.begin(), at.end(), 0u);
        std::mt19937 rng(20261218);
        if (order == "shuffled")
            std::shuffle(at.begin(), at.end(), rng);
        if (order != "near" && order != "blocks")
            return at; // "time": as they were read
        std::vector<std::uint64_t> key(points.size());
        for (std::size_t i = 0; i < points.size(); i++)
            key[i] = morton(points[i].position, box.low, 0.02f);
        std::sort(at.begin(), at.end(), [&](std::uint32_t a, std::uint32_t b) { return key[a] < key[b]; });
        if (order == "near")
            return at;
        constexpr std::size_t block = 128;
        std::vector<std::size_t> blocks((at.size() + block - 1) / block);
        std::iota(blocks.begin(), blocks.end(), std::size_t{0});
        std::shuffle(blocks.begin(), blocks.end(), rng);
        std::vector<std::uint32_t> mixed;
        mixed.reserve(at.size());
        for (const std::size_t b : blocks)
            mixed.insert(mixed.end(), at.begin() + static_cast<std::ptrdiff_t>(b * block),
                         at.begin() + static_cast<std::ptrdiff_t>(std::min(at.size(), (b + 1) * block)));
        return mixed;
    }

    // ---- the views ----

    struct View
    {
        std::string name;
        Eigen::Vector3f eye;
        Eigen::Matrix4f matrix;
    };

    View view_at(const std::string &name, const Eigen::Vector3f &eye, const Eigen::Vector3f &target)
    {
        return {name, eye, look_at(eye, target, Eigen::Vector3f::UnitZ())};
    }

    // at a node of the walk, looking where the walk is a few metres further on
    Eigen::Vector3f ahead(const std::vector<ResultNode> &walk, std::size_t from)
    {
        for (std::size_t n = from; n < walk.size(); n++)
        {
            Eigen::Vector3f step = (walk[n].pose.translation() - walk[from].pose.translation()).cast<float>();
            step.z() *= 0.3f; // a walker's look, not straight up a stair
            if (step.head<2>().norm() > 2.0f)
                return step.normalized();
        }
        return Eigen::Vector3f::UnitX();
    }

    // along the walk between these times: inside it (the sensor's place), and from 8 m behind and 3 m above
    std::vector<View> walk_views(const std::vector<ResultNode> &walk, double from_s, double to_s, int count)
    {
        std::vector<View> views;
        for (int k = 0; k < count; k++)
        {
            const double t = from_s + (to_s - from_s) * (k + 0.5) / count;
            const std::size_t found = static_cast<std::size_t>(
                std::lower_bound(walk.begin(), walk.end(), t, [](const ResultNode &a, double at) { return a.time_s < at; }) - walk.begin());
            const std::size_t n = std::min(found, walk.size() - 1);
            const Eigen::Vector3f eye = walk[n].pose.translation().cast<float>(), look = ahead(walk, n);
            views.push_back(view_at("inside", eye, eye + look));
            views.push_back(view_at("near", eye - 8.0f * look + Eigen::Vector3f(0, 0, 3), eye));
        }
        return views;
    }

    std::vector<View> whole_views(const Box &box, int count)
    {
        std::vector<View> views;
        const Eigen::Vector3f centre = 0.5f * (box.low + box.high);
        const float radius = 0.5f * (box.high - box.low).head<2>().norm(), away = 1.3f * radius / std::tan(0.5f);
        for (int k = 0; k < count; k++)
        {
            const float a = 2.0f * 3.14159265f * static_cast<float>(k) / static_cast<float>(count);
            views.push_back(view_at("whole", centre + Eigen::Vector3f(away * std::cos(a), away * std::sin(a), 0.6f * radius), centre));
        }
        return views;
    }

    // the median of a view's frames, from the start of the drawing to glFinish; the first two are not counted
    template <typename Draw> double view_ms(const Drawing &d, GLuint p, const View &view, float point_px, const Draw &draw)
    {
        const Eigen::Matrix4f map_to_clip = d.projection * view.matrix;
        std::vector<double> ms;
        for (int f = -2; f < 7; f++)
        {
            glfwPollEvents();
            const Clock::time_point t0 = Clock::now();
            glViewport(0, 0, d.width, d.height);
            glEnable(GL_DEPTH_TEST);
            glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
            glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
            glUseProgram(p);
            glUniformMatrix4fv(glGetUniformLocation(p, "map_to_clip"), 1, GL_FALSE, map_to_clip.data());
            glPointSize(point_px);
            draw(map_to_clip);
            glFinish();
            if (f >= 0)
                ms.push_back(1000.0 * seconds_since(t0));
            glfwSwapBuffers(d.window);
        }
        if (const GLenum error = glGetError(); error != GL_NO_ERROR)
            throw std::runtime_error("drawing failed, OpenGL error " + std::to_string(error));
        return stats_of(ms).median_ms;
    }

    SavedResult read_result(const fs::path &folder, const SavedResultOptions &options = {})
    {
        ConsoleReporter console;
        SavedResult result = read_saved_result(folder, options, nullptr, console);
        if (result.trajectory.empty() || result.cloud.empty())
            throw std::runtime_error("no trajectory or no cloud");
        result.cloud_levels.resize(result.cloud.size(), std::uint8_t{0});
        std::printf("overview: %zu points of %zu\n", result.cloud.size(), result.points_read);
        return result;
    }

    struct Window
    {
        Window() : handle(open_window(1920, 1080))
        {
            if (!handle)
                throw std::runtime_error("no OpenGL 3.3 window");
            std::printf("graphics: %s\n", reinterpret_cast<const char *>(glGetString(GL_RENDERER)));
            while (glGetError() != GL_NO_ERROR)
            {
            }
        }
        ~Window()
        {
            glfwDestroyWindow(handle);
            glfwTerminate();
        }
        Window(const Window &) = delete;
        Window &operator=(const Window &) = delete;
        GLFWwindow *handle;
    };

    // ---- --card ----

    struct CardCase
    {
        double million;
        int bytes;
        const char *order;
        float point_px;
    };

    std::vector<SavedPoint> thinned(const std::vector<SavedPoint> &all, std::size_t count)
    {
        if (count >= all.size())
            return all;
        std::vector<SavedPoint> kept;
        kept.reserve(count + count / 10);
        std::mt19937 rng(20261214);
        std::uniform_real_distribution<double> u(0.0, 1.0);
        for (const SavedPoint &p : all)
            if (u(rng) < static_cast<double>(count) / static_cast<double>(all.size()))
                kept.push_back(p);
        return kept;
    }

    void card_case(const Drawing &d, GLuint p, const std::vector<SavedPoint> &all, const std::vector<View> &views, const CardCase &c, std::ofstream &out)
    {
        const std::vector<SavedPoint> points = thinned(all, static_cast<std::size_t>(c.million * 1e6));
        const Box box = box_of(points);
        const std::vector<std::uint32_t> order = ordered(points, c.order, box);
        constexpr std::size_t chunk = 100000; // as the window's chunks
        std::vector<std::unique_ptr<Points>> chunks;
        for (std::size_t from = 0; from < order.size(); from += chunk)
            chunks.push_back(std::make_unique<Points>(points, order, from, std::min(order.size(), from + chunk), c.bytes, box));
        std::printf("%8.2f %6d %-9s %5.1f", static_cast<double>(points.size()) / 1e6, c.bytes, c.order, c.point_px);
        for (const View &view : views)
        {
            const double ms = view_ms(d, p, view, c.point_px, [&](const Eigen::Matrix4f &) {
                for (std::size_t k = 0; k < chunks.size(); k++)
                {
                    chunks[k]->bind(p);
                    glDrawArrays(GL_POINTS, 0, static_cast<GLsizei>(std::min(chunk, order.size() - k * chunk)));
                }
            });
            std::printf(" %9.1f", ms);
            if (out)
                out << points.size() << "," << c.bytes << "," << c.order << "," << c.point_px << "," << view.name << "," << ms << "\n";
        }
        std::printf("\n");
        std::fflush(stdout);
    }

    std::vector<CardCase> card_cases(double all_million)
    {
        std::vector<CardCase> cases;
        for (const double m : {0.01, 1.0, 2.0, 4.0, 8.0, 16.0, 32.0})
            if (m <= all_million)
                cases.push_back({m, 28, "time", 1.4f});
        const double m = std::min(4.0, all_million);
        for (const float px : {1.0f, 2.0f, 3.0f, 6.0f, 12.0f})
            cases.push_back({m, 28, "time", px});
        for (const int bytes : {28, 16, 12})
            for (const char *order : {"time", "shuffled", "near", "blocks"})
                cases.push_back({m, bytes, order, 1.4f});
        cases.push_back({m, 28, "time", 1.4f}); // as at the start: has the card slowed down meanwhile?
        return cases;
    }

    int run_card(const fs::path &folder, const char *csv)
    {
        const SavedResult result = read_result(folder);
        const Box box = box_of(result.cloud);
        std::vector<View> views{whole_views(box, 8)[1]};
        for (const View &v : walk_views(result.trajectory, result.trajectory.front().time_s, result.trajectory.back().time_s, 1))
            views.push_back(v);
        const Eigen::Vector3f above = 0.5f * (box.low + box.high) + Eigen::Vector3f(0, 0, 1000);
        views.push_back(view_at("away", above, above + Eigen::Vector3f(0.1f, 0, 1))); // every point behind the camera
        Window window;
        const Drawing d = drawing_in(window.handle);
        const GLuint p = program();
        std::ofstream out;
        if (csv)
        {
            out.open(csv);
            out << "points,bytes,order,point_px,view,ms\n";
        }
        std::printf("the card's time [ms], median of 7 frames\n%8s %6s %-9s %5s %9s %9s %9s %9s\n", "million", "bytes", "order", "px", "whole", "inside",
                    "near", "away");
        for (const CardCase &c : card_cases(static_cast<double>(result.cloud.size()) / 1e6))
            card_case(d, p, result.cloud, views, c, out);
        return 0;
    }

    // ---- --tiles: the window's own cubes and renderer ----

    struct CubeChunk
    {
        CloudBuffer buffer;
        std::vector<Eigen::Vector3f> positions; // of the buffer's points
        std::vector<CloudCube> cubes;
        Eigen::AlignedBox3f box;
    };

    struct CubedCloud
    {
        double finest_m = 0.025; // of its levels
        std::size_t cubes = 0;
        std::vector<std::unique_ptr<CubeChunk>> chunks;
        ValueRange heights;
    };

    // the points in chunks of 100,000, as the window keeps them, each chunk cut into cubes
    CubedCloud cubed(const std::vector<SavedPoint> &points, const std::vector<std::uint8_t> &levels, double finest_m, float side_m)
    {
        CubedCloud cloud;
        cloud.finest_m = finest_m;
        std::vector<std::pair<std::uint64_t, std::uint32_t>> at(points.size());
        for (std::size_t i = 0; i < points.size(); i++)
            at[i] = {cloud_cube_key(points[i].position, side_m), static_cast<std::uint32_t>(i)};
        std::sort(at.begin(), at.end());
        constexpr std::size_t chunk_points = Session::chunk_points;
        for (std::size_t from = 0; from < at.size(); from += chunk_points)
        {
            const std::size_t to = std::min(at.size(), from + chunk_points);
            std::vector<Eigen::Vector3f> positions;
            std::vector<std::uint8_t> level;
            for (std::size_t i = from; i < to; i++)
            {
                positions.push_back(points[at[i].second].position);
                level.push_back(levels[at[i].second]);
            }
            CutCloud cut = cut_into_cubes(positions, level, side_m);
            std::vector<CloudPoint> ordered;
            for (const std::uint32_t k : cut.order)
                ordered.push_back({positions[k], static_cast<float>(points[at[from + k].second].reflectivity), 0.0f, 0.0f, level[k]});
            cloud.chunks.push_back(std::make_unique<CubeChunk>());
            CubeChunk &chunk = *cloud.chunks.back();
            chunk.buffer.set(ordered);
            for (const CloudPoint &p : ordered)
                chunk.positions.push_back(p.position);
            chunk.cubes = std::move(cut.cubes);
            for (const CloudCube &cube : chunk.cubes)
                chunk.box.extend(cube.box);
            cloud.cubes += chunk.cubes.size();
        }
        const Box box = box_of(points);
        cloud.heights = {box.low.z(), box.high.z()};
        return cloud;
    }

    struct Drawn
    {
        std::size_t points = 0, in_view = 0, tiles = 0; // in_view: every point of the cubes in view
        double choose_ms = 0.0, ms = 0.0;
        double filled = 0.0; // the share of the picture's pixels with something drawn
    };

    // the picture just drawn, before it is shown: its rows from the lowest, three bytes a pixel
    std::vector<unsigned char> picture_of(const Drawing &d)
    {
        std::vector<unsigned char> pixels(static_cast<std::size_t>(d.width) * d.height * 3);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadBuffer(GL_BACK);
        glReadPixels(0, 0, d.width, d.height, GL_RGB, GL_UNSIGNED_BYTE, pixels.data());
        return pixels;
    }

    // the share of the picture just drawn where something is: a depth nearer than the far end
    double filled_share(const Drawing &d)
    {
        std::vector<float> depths(static_cast<std::size_t>(d.width) * d.height);
        glPixelStorei(GL_PACK_ALIGNMENT, 1);
        glReadBuffer(GL_BACK);
        glReadPixels(0, 0, d.width, d.height, GL_DEPTH_COMPONENT, GL_FLOAT, depths.data());
        return static_cast<double>(std::count_if(depths.begin(), depths.end(), [](float depth) { return depth < 1.0f; })) / static_cast<double>(depths.size());
    }

    void save_picture(const Drawing &d, const fs::path &file)
    {
        const std::vector<unsigned char> pixels = picture_of(d);
        std::ofstream out(file, std::ios::binary);
        out << "P6\n" << d.width << " " << d.height << "\n255\n";
        for (int row = d.height - 1; row >= 0; row--)
            out.write(reinterpret_cast<const char *>(pixels.data()) + static_cast<std::size_t>(row) * d.width * 3, static_cast<std::streamsize>(d.width) * 3);
    }

    // the runs of each chunk's points to draw; spacing_px 0: every point of the cubes in view
    Drawn choose(const CubedCloud &cloud, const Eigen::Matrix4f &map_to_clip, float height, float spacing_px, std::vector<CloudRuns> &runs)
    {
        Drawn drawn;
        const Clock::time_point t0 = Clock::now();
        const CubeView view(map_to_clip, height, spacing_px);
        for (std::size_t k = 0; k < cloud.chunks.size(); k++)
        {
            runs[k].clear();
            if (!view.sees(cloud.chunks[k]->box))
                continue;
            for (const CloudCube &cube : cloud.chunks[k]->cubes)
                if (const std::uint32_t n = view.points_of(cube, cloud.finest_m))
                {
                    runs[k].add(cube.first, n);
                    drawn.points += n;
                    drawn.in_view += cube.at[0];
                    drawn.tiles++;
                }
        }
        drawn.choose_ms = 1000.0 * seconds_since(t0);
        return drawn;
    }

    // a frame's median time as the window draws it, with its edge shading
    Drawn draw_view(const Drawing &d, Renderer &renderer, const CubedCloud &cloud, const View &view, float spacing_px, float point_px, float disc_share = 0.0f)
    {
        Drawn drawn;
        std::vector<CloudRuns> runs(cloud.chunks.size());
        std::vector<double> ms;
        for (int f = -2; f < 7; f++)
        {
            glfwPollEvents();
            const Clock::time_point t0 = Clock::now();
            drawn = choose(cloud, d.projection * view.matrix, static_cast<float>(d.height), spacing_px, runs);
            renderer.begin(0, 0, d.width, d.height, Eigen::Vector3f(0.1f, 0.1f, 0.1f), view.matrix, d.projection);
            renderer.begin_cloud(ColourMode::Height, cloud.heights, 0.25f, {disc_share, std::max(spacing_px, 1.0f)});
            for (std::size_t k = 0; k < runs.size(); k++)
                renderer.draw_cloud(cloud.chunks[k]->buffer, Eigen::Affine3f::Identity(), point_px, runs[k]);
            renderer.end_cloud();
            glFinish();
            if (f >= 0)
                ms.push_back(1000.0 * seconds_since(t0));
            if (f == 6)
                drawn.filled = filled_share(d);
            glfwSwapBuffers(d.window);
        }
        if (const GLenum error = glGetError(); error != GL_NO_ERROR)
            throw std::runtime_error("drawing failed, OpenGL error " + std::to_string(error));
        drawn.ms = stats_of(ms).median_ms;
        return drawn;
    }

    template <typename Value> std::string middle_and_most(const std::vector<Drawn> &all, const Value &value)
    {
        std::vector<double> v;
        for (const Drawn &one : all)
            v.push_back(value(one));
        const Stats s = stats_of(v);
        char text[40];
        std::snprintf(text, sizeof(text), "%7.2f /%7.2f", s.median_ms, s.max_ms);
        return text;
    }

    // what is cut into cubes and looked at
    struct TileInput
    {
        const char *what;
        const std::vector<SavedPoint> &points;
        const std::vector<std::uint8_t> &levels;
        double finest_m;
        std::vector<View> views;
    };

    void tile_row(const Drawing &d, Renderer &renderer, const TileInput &in, const CubedCloud &cloud, float side_m, float spacing_px, const char *name, std::ofstream &out)
    {
        std::vector<Drawn> all;
        for (std::size_t v = 0; v < in.views.size(); v++)
        {
            if (in.views[v].name != name)
                continue;
            const Drawn one = draw_view(d, renderer, cloud, in.views[v], spacing_px, std::max(1.4f, spacing_px));
            all.push_back(one);
            if (out)
                out << in.what << "," << side_m << "," << spacing_px << "," << name << "," << v << "," << one.tiles << "," << one.in_view << "," << one.points << ","
                    << one.choose_ms << "," << one.ms << "\n";
        }
        if (all.empty())
            return;
        std::printf("%5.0f %7zu %7.1f %-7s %s %s %s %s %s\n", side_m, cloud.cubes, spacing_px, name,
                    middle_and_most(all, [](const Drawn &a) { return static_cast<double>(a.in_view) / 1e6; }).c_str(),
                    middle_and_most(all, [](const Drawn &a) { return static_cast<double>(a.points) / 1e6; }).c_str(),
                    middle_and_most(all, [](const Drawn &a) { return static_cast<double>(a.tiles); }).c_str(),
                    middle_and_most(all, [](const Drawn &a) { return a.choose_ms; }).c_str(), middle_and_most(all, [](const Drawn &a) { return a.ms; }).c_str());
        std::fflush(stdout);
    }

    void tile_table(const Drawing &d, Renderer &renderer, const TileInput &in, std::ofstream &out)
    {
        std::printf("\n%s: %.2f million points; median / most over the views\n%5s %7s %7s %-7s %-16s %-16s %-16s %-16s %-16s\n", in.what,
                    static_cast<double>(in.points.size()) / 1e6, "cube", "cubes", "spacing", "view", "in view [M]", "drawn [M]", "cubes drawn", "choosing [ms]",
                    "frame [ms]");
        for (const float side_m : {2.0f, 3.0f, 4.0f, 6.0f})
        {
            const CubedCloud cloud = cubed(in.points, in.levels, in.finest_m, side_m);
            for (const float spacing_px : {0.0f, 1.0f, 2.0f})
                for (const char *name : {"whole", "near", "inside"})
                    tile_row(d, renderer, in, cloud, side_m, spacing_px, name, out);
        }
    }

    // every recorded point between these times
    std::vector<SavedPoint> read_section(const fs::path &folder, double from_s, double to_s)
    {
        FullDensityReader reader(folder);
        std::vector<SavedPoint> read;
        for (const std::size_t c : chunks_covering(reader.times(), from_s, to_s))
        {
            const std::vector<SavedPoint> part = reader.read(c, nullptr);
            read.insert(read.end(), part.begin(), part.end());
        }
        return section_points(read, from_s, to_s);
    }

    int run_tiles(const fs::path &folder, const char *csv)
    {
        const SavedResult result = read_result(folder);
        const double from = result.trajectory.front().time_s, to = result.trajectory.back().time_s, mid = 0.5 * (from + to);
        const std::vector<SavedPoint> section = read_section(folder, mid - 60.0, mid + 60.0);
        const std::vector<std::uint8_t> section_levels = coarser_levels(section, section_finest_m);

        Window window;
        const Drawing d = drawing_in(window.handle);
        Renderer renderer;
        std::ofstream out;
        if (csv)
        {
            out.open(csv);
            out << "cloud,cube_m,spacing_px,view,view_number,cubes_drawn,points_in_view,points_drawn,choose_ms,frame_ms\n";
        }
        std::vector<View> views = walk_views(result.trajectory, from, to, 12);
        for (const View &v : whole_views(box_of(result.cloud), 8))
            views.push_back(v);
        tile_table(d, renderer, {"overview", result.cloud, result.cloud_levels, SavedResultOptions{}.finest_m, views}, out);
        tile_table(d, renderer, {"section", section, section_levels, section_finest_m, walk_views(result.trajectory, mid - 60.0, mid + 60.0, 8)}, out);
        std::printf("peak memory %.2f GB\n", peak_memory_gb());
        return 0;
    }

    // ---- --discs (per-term-probes 10.6l) ----

    // the cloud's surfaces found and sent to the graphics card with its points, as the window does it
    void find_surfaces(const SavedResult &result, CubedCloud &cloud)
    {
        TbbExecutor parallel;
        CloudSurfaces surfaces;
        Clock::time_point t0 = Clock::now();
        for (const SavedPoint &p : result.cloud)
            surfaces.add(p.position);
        const double add_s = seconds_since(t0);
        t0 = Clock::now();
        surfaces.judge(parallel);
        const double judge_s = seconds_since(t0);
        t0 = Clock::now();
        std::vector<std::vector<SurfacePoint>> found(cloud.chunks.size());
        parallel.for_each_index(cloud.chunks.size(), [&](std::size_t k) {
            for (const Eigen::Vector3f &p : cloud.chunks[k]->positions)
                found[k].push_back(surfaces.of(p));
        });
        const double look_s = seconds_since(t0);
        std::size_t points = 0, on_surface = 0, discs = 0;
        for (std::size_t k = 0; k < found.size(); k++)
        {
            if (!cloud.chunks[k]->buffer.set_surfaces(found[k]))
                throw std::runtime_error("no memory on the graphics card for the surfaces");
            for (const SurfacePoint &s : found[k])
            {
                points++;
                on_surface += s.spacing != 0 ? 1 : 0;
                discs += has_disc(s, 0.71f) ? 1 : 0;
            }
        }
        std::printf("surfaces: the points' sums %.2f s, the cells judged %.2f s, looked up for %zu points %.2f s; %.0f MB kept\n", add_s, judge_s, points, look_s,
                    static_cast<double>(surfaces.bytes()) / 1e6);
        for (int level = 0; level < CloudSurfaceRule::levels; level++)
        {
            const CloudSurfaces::Counts c = surfaces.counts()[level];
            std::printf("  cells of %2.0f cm: %8zu, judged %8zu, on a surface %8zu, of them with an end near %8zu\n", 5.0 * (1 << level), c.cells, c.judged, c.surface, c.margin);
        }
        std::printf("  points on a surface %.1f %%, with a disc of 0.71 %.1f %%\n", 100.0 * on_surface / points, 100.0 * discs / points);
    }

    // how a cloud is drawn in a row of the table
    struct DiscCase
    {
        const char *name;
        float point_px, disc_share, spacing_px;
    };

    int run_discs(const fs::path &folder, const char *pictures, const SavedResultOptions &options)
    {
        const SavedResult result = read_result(folder, options);
        Window window;
        const Drawing d = drawing_in(window.handle);
        Renderer renderer;
        CubedCloud cloud = cubed(result.cloud, result.cloud_levels, options.finest_m, cloud_cube_m);
        find_surfaces(result, cloud);
        const double from = result.trajectory.front().time_s, to = result.trajectory.back().time_s;
        std::vector<View> views = walk_views(result.trajectory, from, to, 12);
        for (const View &v : whole_views(box_of(result.cloud), 8))
            views.push_back(v);
        const DiscCase cases[] = {{"points 1 px", 1.0f, 0.0f, 1.0f},     {"points 2 px", 2.0f, 0.0f, 1.0f},     {"points 4 px", 4.0f, 0.0f, 1.0f},
                                  {"discs 0.50", 1.0f, 0.5f, 1.0f},      {"discs 0.71", 1.0f, 0.71f, 1.0f},     {"discs 1.00", 1.0f, 1.0f, 1.0f},
                                  {"points 1 px, moving", 1.0f, 0.0f, 3.0f}, {"discs 0.71, moving", 1.0f, 0.71f, 3.0f}};
        std::printf("\n%-8s %-20s %-16s %-16s %-16s\n", "view", "drawn as", "drawn [M]", "frame [ms]", "filled [%]");
        for (const char *name : {"whole", "near", "inside"})
            for (const DiscCase &c : cases)
            {
                std::vector<Drawn> all;
                for (std::size_t v = 0; v < views.size(); v++)
                {
                    if (views[v].name != name)
                        continue;
                    all.push_back(draw_view(d, renderer, cloud, views[v], c.spacing_px, c.point_px, c.disc_share));
                    if (pictures && c.spacing_px == 1.0f && v < 8)
                    {
                        // the frame again: the one before is on the screen now
                        std::vector<CloudRuns> runs(cloud.chunks.size());
                        choose(cloud, d.projection * views[v].matrix, static_cast<float>(d.height), c.spacing_px, runs);
                        renderer.begin(0, 0, d.width, d.height, Eigen::Vector3f(0.1f, 0.1f, 0.1f), views[v].matrix, d.projection);
                        renderer.begin_cloud(ColourMode::Height, cloud.heights, 0.25f, {c.disc_share, c.spacing_px});
                        for (std::size_t k = 0; k < runs.size(); k++)
                            renderer.draw_cloud(cloud.chunks[k]->buffer, Eigen::Affine3f::Identity(), c.point_px, runs[k]);
                        renderer.end_cloud();
                        glFinish();
                        std::string file = std::string(name) + "_" + std::to_string(v) + "_" + c.name + ".ppm";
                        std::replace(file.begin(), file.end(), ' ', '_');
                        save_picture(d, fs::path(pictures) / file);
                    }
                }
                std::printf("%-8s %-20s %s %s %s\n", name, c.name, middle_and_most(all, [](const Drawn &a) { return static_cast<double>(a.points) / 1e6; }).c_str(),
                            middle_and_most(all, [](const Drawn &a) { return a.ms; }).c_str(), middle_and_most(all, [](const Drawn &a) { return 100.0 * a.filled; }).c_str());
                std::fflush(stdout);
            }
        std::printf("peak memory %.2f GB\n", peak_memory_gb());
        return 0;
    }

    struct WebCase
    {
        const char *name;
        float disc_share;
        float reach = 0.0f; // the longest line in grid steps; 0: no web
        float width_px = 1.0f;
        CloudHiding hiding = {};
        float point_px = 1.0f;
    };

    struct WebOnCard
    {
        std::shared_ptr<const FoundWeb> found;
        CloudWeb card;
        std::vector<WebBlock> blocks; // of the lines on the card
    };

    Drawn draw_web_view(const Drawing &d, Renderer &renderer, const CubedCloud &cloud, const View &view, const WebCase &c, const WebOnCard &web, const fs::path &picture)
    {
        Drawn drawn;
        std::vector<CloudRuns> runs(cloud.chunks.size());
        std::vector<double> ms;
        for (int f = -2; f < 7; f++)
        {
            glfwPollEvents();
            const Clock::time_point t0 = Clock::now();
            drawn = choose(cloud, d.projection * view.matrix, static_cast<float>(d.height), 1.0f, runs);
            renderer.begin(0, 0, d.width, d.height, Eigen::Vector3f(0.1f, 0.1f, 0.1f), view.matrix, d.projection);
            renderer.begin_cloud(ColourMode::Height, cloud.heights, 0.25f, {c.disc_share, 1.0f}, c.hiding);
            for (std::size_t k = 0; k < runs.size(); k++)
                renderer.draw_cloud(cloud.chunks[k]->buffer, Eigen::Affine3f::Identity(), c.point_px, runs[k]);
            if (c.reach > 0.0f)
                renderer.draw_cloud_web(web.card, Eigen::Affine3f::Identity(), c.width_px, web_runs(web.blocks, CubeView(d.projection * view.matrix, static_cast<float>(d.height), 1.0f), web.found->grid_m));
            renderer.end_cloud();
            glFinish();
            if (f >= 0)
                ms.push_back(1000.0 * seconds_since(t0));
            if (f == 6)
            {
                drawn.filled = filled_share(d);
                if (!picture.empty())
                    save_picture(d, picture);
            }
            glfwSwapBuffers(d.window);
        }
        if (const GLenum error = glGetError(); error != GL_NO_ERROR)
            throw std::runtime_error("drawing failed, OpenGL error " + std::to_string(error));
        drawn.ms = stats_of(ms).median_ms;
        return drawn;
    }

    int run_web(const fs::path &folder, const char *pictures, const SavedResultOptions &options)
    {
        const SavedResult result = read_result(folder, options);
        Window window;
        const Drawing d = drawing_in(window.handle);
        Renderer renderer;
        CubedCloud cloud = cubed(result.cloud, result.cloud_levels, options.finest_m, cloud_cube_m);
        WebOnCard web;
        {
            std::vector<CloudPoint> points;
            for (std::size_t k = 0; k < result.cloud.size(); k++)
                points.push_back({result.cloud[k].position, static_cast<float>(result.cloud[k].reflectivity), 0.0f, 0.0f, result.cloud_levels[k]});
            TbbExecutor parallel;
            const std::atomic<bool> stop{false};
            const Clock::time_point t0 = Clock::now();
            web.found = make_web(points, options.finest_m, 0.0, WebFinder::most_points, parallel, stop);
            std::printf("web: %zu lines between %zu points, grid %.1f cm, found in %.2f s\n", web.found->lengths.size(), web.found->points.size(), 100.0 * web.found->grid_m, seconds_since(t0));
            if (!web.card.set(web.found->points, web.found->lines))
                throw std::runtime_error("no memory on the graphics card for the web");
        }
        const double from = result.trajectory.front().time_s, to = result.trajectory.back().time_s;
        const std::vector<View> views = walk_views(result.trajectory, from, to, 6);
        const WebCase cases[] = {{"points", 0.0f}, {"web 1.0", 0.0f, 1.0f}, {"web 1.5", 0.0f, 1.5f}, {"web 1.0 3px", 0.0f, 1.0f, 3.0f}};
        std::printf("\n%-8s %-20s %-16s %-16s\n", "view", "drawn as", "frame [ms]", "filled [%]");
        for (const char *name : {"near", "inside"})
            for (const WebCase &c : cases)
            {
                const Clock::time_point t0 = Clock::now();
                if (c.reach > 0.0f)
                {
                    const std::vector<std::uint32_t> lines = web_lines_up_to(web.found->lines, web.found->lengths, c.reach);
                    web.blocks = web_blocks(*web.found, lines);
                    if (!web.card.set_lines(lines))
                        throw std::runtime_error("no memory on the graphics card for the web's lines");
                }
                const double lines_ms = 1000.0 * seconds_since(t0);
                std::vector<Drawn> all;
                for (std::size_t v = 0; v < views.size(); v++)
                {
                    if (views[v].name != name)
                        continue;
                    std::string file = std::string(name) + "_" + std::to_string(v) + "_" + c.name + ".ppm";
                    std::replace(file.begin(), file.end(), ' ', '_');
                    all.push_back(draw_web_view(d, renderer, cloud, views[v], c, web, pictures && v < 8 ? fs::path(pictures) / file : fs::path()));
                }
                std::printf("%-8s %-20s %s %s  lines chosen in %.0f ms\n", name, c.name, middle_and_most(all, [](const Drawn &a) { return a.ms; }).c_str(),
                            middle_and_most(all, [](const Drawn &a) { return 100.0 * a.filled; }).c_str(), lines_ms);
                std::fflush(stdout);
            }
        return 0;
    }

    int run_hiding(const fs::path &folder, const char *pictures)
    {
        SavedResultOptions options;
        options.finest_m = options.coarsest_m = 0.02; // the window's own
        const SavedResult result = read_result(folder, options);
        Window window;
        const Drawing d = drawing_in(window.handle);
        Renderer renderer;
        const CubedCloud cloud = cubed(result.cloud, result.cloud_levels, options.finest_m, cloud_cube_m);
        std::vector<View> views = walk_views(result.trajectory, result.trajectory.front().time_s, result.trajectory.back().time_s, 6);
        views.push_back(whole_views(box_of(result.cloud), 8)[1]);
        const WebOnCard no_web;
        const auto with = [](const char *name, CloudHiding hiding) { return WebCase{name, 0.0f, 0.0f, 1.0f, hiding, 2.0f}; };
        const WebCase cases[] = {with("points", {}), with("gap 4", {true, 0.04f}), with("gap 8", {true, 0.08f}), with("gap 16", {true, 0.16f})};
        std::printf("%zu points\n%-8s %-10s %-16s %-16s\n", result.cloud.size(), "view", "hiding", "frame [ms]", "filled [%]");
        for (const char *name : {"near", "inside", "whole"})
            for (const WebCase &c : cases)
            {
                std::vector<Drawn> all;
                for (std::size_t v = 0; v < views.size(); v++)
                {
                    if (views[v].name != name)
                        continue;
                    std::string file = std::string(name) + "_" + std::to_string(v) + "_" + c.name + ".ppm";
                    std::replace(file.begin(), file.end(), ' ', '_');
                    all.push_back(draw_web_view(d, renderer, cloud, views[v], c, no_web, pictures ? fs::path(pictures) / file : fs::path()));
                }
                std::printf("%-8s %-10s %s %s\n", name, c.name, middle_and_most(all, [](const Drawn &a) { return a.ms; }).c_str(),
                            middle_and_most(all, [](const Drawn &a) { return 100.0 * a.filled; }).c_str());
                std::fflush(stdout);
            }
        return 0;
    }

    int named(const char *name, int (*run)(const fs::path &, const char *), const fs::path &folder, const char *csv)
    {
        try
        {
            return run(folder, csv);
        }
        catch (const std::exception &e)
        {
            std::fprintf(stderr, "%s: %s\n", name, e.what());
            return 1;
        }
    }
}

int card_bench(const fs::path &folder, const char *csv) { return named("card", run_card, folder, csv); }
int tile_bench(const fs::path &folder, const char *csv) { return named("tiles", run_tiles, folder, csv); }
int hiding_bench(const fs::path &folder, const char *pictures) { return named("hide", run_hiding, folder, pictures); }
int web_bench(const fs::path &folder, const char *pictures, double finest_cm)
{
    try
    {
        SavedResultOptions options;
        options.finest_m = options.coarsest_m = finest_cm / 100.0;
        return run_web(folder, pictures, options);
    }
    catch (const std::exception &e)
    {
        std::fprintf(stderr, "web: %s\n", e.what());
        return 1;
    }
}

int disc_bench(const fs::path &folder, const char *pictures, double finest_cm, double coarsest_cm)
{
    try
    {
        SavedResultOptions options;
        options.finest_m = finest_cm / 100.0;
        options.coarsest_m = std::max(finest_cm, coarsest_cm) / 100.0;
        return run_discs(folder, pictures && std::string(pictures) != "-" ? pictures : nullptr, options);
    }
    catch (const std::exception &e)
    {
        std::fprintf(stderr, "discs: %s\n", e.what());
        return 1;
    }
}
