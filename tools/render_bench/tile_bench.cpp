#include "tile_bench.h"

#include "bench_common.h"
#include "cloud_cubes.h"
#include "console_reporting.h"
#include "full_density.h"
#include "overview_thinning.h"
#include "picking.h"
#include "renderer.h"
#include "saved_result_folder.h"
#include "scene.h"

#include <array>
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
        double coloured = 0.0; // and of those not of the background's colour (the hiding's bench)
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

    // the share of the picture just drawn that is not of its first pixel's colour: the background's in a corner nothing is drawn in
    double coloured_share(const Drawing &d)
    {
        const std::vector<unsigned char> pixels = picture_of(d);
        std::size_t coloured = 0;
        for (std::size_t p = 0; p < pixels.size(); p += 3)
            coloured += std::equal(pixels.begin(), pixels.begin() + 3, pixels.begin() + static_cast<std::ptrdiff_t>(p)) ? 0 : 1;
        return static_cast<double>(coloured) / static_cast<double>(pixels.size() / 3);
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
    Drawn draw_view(const Drawing &d, Renderer &renderer, const CubedCloud &cloud, const View &view, float spacing_px, float point_px)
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
            renderer.begin_cloud(ColourMode::Height, cloud.heights, 0.25f);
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

    // ---- --hide (per-term-probes 10.6m) ----

    constexpr float least_reach = CloudHiding{}.least_reach_px; // the window's, at a spacing of one pixel

    struct HidingCase
    {
        const char *name;
        CloudHiding hiding;
    };

    Drawn draw_hiding_view(const Drawing &d, Renderer &renderer, const CubedCloud &cloud, const View &view, const CloudHiding &hiding, const fs::path &picture)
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
            renderer.begin_cloud(ColourMode::Height, cloud.heights, 0.25f, hiding);
            for (std::size_t k = 0; k < runs.size(); k++)
                renderer.draw_cloud(cloud.chunks[k]->buffer, Eigen::Affine3f::Identity(), 2.0f, runs[k]);
            renderer.end_cloud();
            glFinish();
            if (f >= 0)
                ms.push_back(1000.0 * seconds_since(t0));
            if (f == 6)
            {
                drawn.filled = filled_share(d);
                drawn.coloured = coloured_share(d);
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
        const HidingCase cases[] = {{"points", {}},
                                    {"hide 4", {true, 0.04f}},
                                    {"fill 4", {true, 0.04f, 0.10f, least_reach, true}},
                                    {"hide 6", {true, 0.06f}},
                                    {"fill 6", {true, 0.06f, 0.10f, least_reach, true}},
                                    {"fill 8", {true, 0.08f, 0.10f, least_reach, true}}};
        std::printf("%zu points\n%-8s %-10s %-16s %-16s %-16s\n", result.cloud.size(), "view", "hiding", "frame [ms]", "coloured [%]", "covered [%]");
        for (const char *name : {"near", "inside", "whole"})
            for (const HidingCase &c : cases)
            {
                std::vector<Drawn> all;
                for (std::size_t v = 0; v < views.size(); v++)
                {
                    if (views[v].name != name)
                        continue;
                    std::string file = std::string(name) + "_" + std::to_string(v) + "_" + c.name + ".ppm";
                    std::replace(file.begin(), file.end(), ' ', '_');
                    all.push_back(draw_hiding_view(d, renderer, cloud, views[v], c.hiding, pictures ? fs::path(pictures) / file : fs::path()));
                }
                std::printf("%-8s %-10s %s %s %s\n", name, c.name, middle_and_most(all, [](const Drawn &a) { return a.ms; }).c_str(),
                            middle_and_most(all, [](const Drawn &a) { return 100.0 * a.coloured; }).c_str(),
                            middle_and_most(all, [](const Drawn &a) { return 100.0 * a.filled; }).c_str());
                std::fflush(stdout);
            }
        return 0;
    }

    // ---- --hide-check (per-term-probes 10.6n): the hiding and the filling on made-up points with known answers ----

    constexpr float check_grid_m = 0.015f;

    CloudPoint check_point(const Eigen::Vector3f &at) { return {at, 0.0f, 0.0f, 0.0f}; }
    // on the line of sight through the middle of the wall's cell (j, k), at `along` times the wall's distance
    Eigen::Vector3f through_cell(int j, int k, float along)
    {
        return along * Eigen::Vector3f(2.0f, check_grid_m * (static_cast<float>(j) + 0.5f), check_grid_m * (static_cast<float>(k) + 0.5f));
    }
    bool in_hole(const Eigen::Vector3f &p, float grown_m) { return std::abs(p.y() + 0.5f) < 0.1f + grown_m && std::abs(p.z()) < 0.1f + grown_m; }

    // A wall 2 m before the eye, 2 m by 1.2 m, its points 1.5 cm apart, with a hole of 20 cm and one point missing; a
    // point 1 m behind it and one 5 cm behind it, both seen between its points.
    const Eigen::Vector3f check_missing(2.0f, check_grid_m * 20, check_grid_m * 10), check_hole(2.0f, -0.5f, 0.0f);
    const Eigen::Vector3f check_far = through_cell(30, -20, 1.5f), check_close = through_cell(-10, 15, 1.025f);
    std::vector<CloudPoint> check_wall()
    {
        std::vector<CloudPoint> points;
        for (int j = -66; j <= 66; j++)
            for (int k = -40; k <= 40; k++)
            {
                const Eigen::Vector3f p(2.0f, check_grid_m * static_cast<float>(j), check_grid_m * static_cast<float>(k));
                if (!in_hole(p, 0.0f) && p != check_missing)
                    points.push_back(check_point(p));
            }
        points.push_back(check_point(check_far));
        points.push_back(check_point(check_close));
        return points;
    }

    // the middles of the wall's cells away from the hole and from the two points behind it
    std::vector<Eigen::Vector3f> wall_cells()
    {
        std::vector<Eigen::Vector3f> places;
        for (int j = -64; j < 64; j++)
            for (int k = -38; k < 38; k++)
                if (const Eigen::Vector3f p = through_cell(j, k, 1.0f); !in_hole(p, 0.03f) && !(j == 30 && k == -20) && !(j == -10 && k == 15))
                    places.push_back(p);
        return places;
    }

    // places in the wall's plane 3 to 10 cm beyond its rim, and inside the hole 3 cm from its rim
    std::vector<Eigen::Vector3f> beside_wall()
    {
        std::vector<Eigen::Vector3f> places;
        for (float y = -1.09f; y <= 1.09f; y += 0.005f)
            for (float z = -0.70f; z <= 0.70f; z += 0.005f)
            {
                const Eigen::Vector3f p(2.0f, y, z);
                const float beyond = std::max(std::abs(y) - 0.99f, std::abs(z) - 0.60f);
                if ((beyond > 0.03f && beyond <= 0.10f) || in_hole(p, -0.03f))
                    places.push_back(p);
            }
        return places;
    }

    // two walls 5 cm apart, seen along them, from 1.5 m to 3 m before the eye; and places in the middle between them
    std::vector<CloudPoint> check_doubled_wall()
    {
        std::vector<CloudPoint> points;
        for (int i = 0; i <= 100; i++)
            for (int k = -20; k <= 20; k++)
                for (const float side : {-0.025f, 0.025f})
                    points.push_back(check_point({1.5f + check_grid_m * static_cast<float>(i), side, check_grid_m * static_cast<float>(k)}));
        return points;
    }
    std::vector<Eigen::Vector3f> between_walls()
    {
        std::vector<Eigen::Vector3f> places;
        for (float z = -0.2f; z <= 0.2f; z += 0.01f)
            places.push_back({1.5f, 0.0f, z});
        return places;
    }

    // a picture just drawn: what is at a place of the map
    struct CheckPicture
    {
        Drawing d;
        Eigen::Matrix4f map_to_clip;
        std::vector<unsigned char> colours;
        std::vector<float> depths;

        std::size_t pixel(const Eigen::Vector3f &place) const
        {
            const std::optional<Eigen::Vector2f> at = pixel_of(place, map_to_clip, static_cast<float>(d.width), static_cast<float>(d.height));
            if (!at || at->x() < 0.0f || at->y() < 0.0f || at->x() >= static_cast<float>(d.width) || at->y() >= static_cast<float>(d.height))
                throw std::runtime_error("a place of the check is outside the picture");
            return static_cast<std::size_t>(d.height - 1 - static_cast<int>(at->y())) * static_cast<std::size_t>(d.width) + static_cast<std::size_t>(at->x());
        }
        // something other than the background (the picture's first pixel, a corner nothing is drawn in)
        bool drawn(const Eigen::Vector3f &place) const { return !std::equal(colours.begin(), colours.begin() + 3, colours.begin() + static_cast<std::ptrdiff_t>(3 * pixel(place))); }
        // how far the window's depth is there [m]; 0: nothing
        float metres(const Eigen::Vector3f &place) const
        {
            const float depth = depths[pixel(place)];
            return depth < 1.0f ? Camera::distance_of_depth(depth) : 0.0f;
        }
        double drawn_share(const std::vector<Eigen::Vector3f> &places) const
        {
            return static_cast<double>(std::count_if(places.begin(), places.end(), [&](const Eigen::Vector3f &p) { return drawn(p); })) / static_cast<double>(places.size());
        }
    };

    CheckPicture check_picture(const Drawing &d, Renderer &renderer, const CloudBuffer &points, const CloudHiding &hiding)
    {
        const View view = view_at("check", Eigen::Vector3f::Zero(), Eigen::Vector3f::UnitX());
        renderer.begin(0, 0, d.width, d.height, Eigen::Vector3f(0.1f, 0.1f, 0.1f), view.matrix, d.projection);
        renderer.begin_cloud(ColourMode::Height, {-1.0f, 1.0f}, 0.0f, hiding);
        renderer.draw_cloud(points, Eigen::Affine3f::Identity(), 1.0f);
        renderer.end_cloud();
        glFinish();
        CheckPicture picture{d, d.projection * view.matrix, picture_of(d), std::vector<float>(static_cast<std::size_t>(d.width) * d.height)};
        glReadPixels(0, 0, d.width, d.height, GL_DEPTH_COMPONENT, GL_FLOAT, picture.depths.data());
        glfwSwapBuffers(d.window);
        if (const GLenum error = glGetError(); error != GL_NO_ERROR)
            throw std::runtime_error("drawing failed, OpenGL error " + std::to_string(error));
        return picture;
    }

    struct Checks
    {
        int failed = 0;
        void operator()(const char *what, bool ok)
        {
            std::printf("%-7s %s\n", ok ? "ok" : "FAILED", what);
            failed += ok ? 0 : 1;
        }
    };
    bool about(float metres, float expected) { return std::abs(metres - expected) < 0.03f; }

    void check_the_wall(const Drawing &d, Renderer &renderer, Checks &check)
    {
        CloudBuffer wall;
        wall.set(check_wall());
        const CloudHiding hiding{true}, filling{true, CloudHiding{}.gap_m, 0.10f, least_reach, true}; // the gap the window starts with: 6 cm
        const CheckPicture plain = check_picture(d, renderer, wall, {}), hidden = check_picture(d, renderer, wall, hiding), filled = check_picture(d, renderer, wall, filling);
        const std::vector<Eigen::Vector3f> cells = wall_cells();
        check("without the hiding the point 1 m behind the wall is seen", plain.drawn(check_far) && about(plain.metres(check_far), 3.0f));
        check("with it the point is not drawn, and the wall covers its place", !hidden.drawn(check_far) && about(hidden.metres(check_far), 2.0f));
        check("the point 5 cm behind the wall stays", hidden.drawn(check_close) && about(hidden.metres(check_close), 2.05f));
        check("without the filling the wall is its points: between them nothing is drawn", hidden.drawn_share(cells) == 0.0);
        check("and what is behind is covered there", about(hidden.metres(check_missing), 2.0f) && about(hidden.metres(cells[cells.size() / 2]), 2.0f));
        check("with the filling the wall is closed between its points", filled.drawn_share(cells) == 1.0);
        check("the place of the missing point too, at the wall's distance", filled.drawn(check_missing) && about(filled.metres(check_missing), 2.0f));
        check("the hole of 20 cm stays open", !filled.drawn(check_hole) && filled.metres(check_hole) == 0.0f);
        check("nothing is filled beyond the wall's rim or inside the hole", filled.drawn_share(beside_wall()) == 0.0);
        check("the hidden point stays hidden, the one 5 cm behind stays", about(filled.metres(check_far), 2.0f) && about(filled.metres(check_close), 2.05f));
    }

    void check_the_doubled_wall(const Drawing &d, Renderer &renderer, Checks &check)
    {
        CloudBuffer walls;
        walls.set(check_doubled_wall());
        const std::vector<Eigen::Vector3f> between = between_walls();
        check("two walls 5 cm apart, seen along them, are not joined by a gap of 4 cm", check_picture(d, renderer, walls, {true, 0.04f, 0.10f, least_reach, true}).drawn_share(between) == 0.0);
        check("they are joined by a gap of 8 cm", check_picture(d, renderer, walls, {true, 0.08f, 0.10f, least_reach, true}).drawn_share(between) > 0.9);
    }

    int run_hiding_check(const fs::path &, const char *)
    {
        Window window;
        const Drawing d = drawing_in(window.handle);
        Renderer renderer;
        Checks check;
        check_the_wall(d, renderer, check);
        check_the_doubled_wall(d, renderer, check);
        std::printf("%s\n", check.failed == 0 ? "the hiding's check: all hold" : "the hiding's check: FAILED");
        return check.failed == 0 ? 0 : 1;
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
int hiding_check() { return named("hide-check", run_hiding_check, {}, nullptr); }
