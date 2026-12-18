#pragma once

// The webs between the points of a saved result's clouds (per-term-probes 10.6l, a test round; point_web.h): one for
// the cloud itself and one for each section at full density, found on a thread of its own while the View menu's option
// is on, one after the other. Without OpenGL: the window takes what was found to the graphics card.
//
// The cloud's web is of all its points, those a section hides too, so a section that comes, goes or is hidden only
// changes which of its lines are drawn (web_lines_shown), never the web.

#include "cloud_cubes.h"
#include "run_reporting.h"
#include "scene.h"
#include "service_ports.h"
#include "surface_finder.h"

#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

struct FoundWeb
{
    std::vector<CloudPoint> points;    // as the lines count them
    std::vector<std::uint32_t> lines;  // two points each
    std::vector<std::uint8_t> lengths; // of the lines (web_line_lengths)
    double grid_m = 0.0;               // the lengths count in it
};

// The web of these points. cell_m: over 0, of one point per cell of this size. A cloud of more than most_points points
// after it is thinned further, and the web's grid grows with it: a large cloud gets a wider web, never none.
std::shared_ptr<const FoundWeb> make_web(const std::vector<CloudPoint> &points, double grid_m, double cell_m, std::size_t most_points, ParallelExecutor &parallel,
                                         const std::atomic<bool> &stop);

// A part of a web's lines that lies together, with the box around it.
struct WebBlock
{
    std::uint32_t first = 0, lines = 0;
    Eigen::AlignedBox3f box;
};
std::vector<WebBlock> web_blocks(const FoundWeb &web, const std::vector<std::uint32_t> &lines);
// the lines a view needs (first and count, in lines): of the blocks in view whose grid is at least a pixel wide there;
// farther away the points alone fill the picture. view: one pixel's spacing.
std::vector<std::pair<std::uint32_t, std::uint32_t>> web_runs(const std::vector<WebBlock> &blocks, const CubeView &view, double grid_m);

// what decides which lines of a cloud's web are drawn
struct WebChoice
{
    float reach = 0.0f;                  // the longest, in grid steps
    std::vector<std::uint64_t> covering; // the cloud's own web: the shown sections, whose place their own webs take
    bool operator==(const WebChoice &) const = default;
};
WebChoice web_choice(const Session &session, const DiscCloud &cloud, float reach);
std::vector<std::uint32_t> web_lines_shown(const FoundWeb &web, const Session &session, const WebChoice &choice);
// whether a cloud's web is drawn at all: as its points are. cloud_shown: the View's switch for the main cloud
bool web_drawn(const Scene &scene, const DiscCloud &cloud, bool cloud_shown);

class WebFinder
{
public:
    // of one web; a larger cloud's is wider (make_web)
    static constexpr std::size_t most_points = 24'000'000;
    // a section's web is of one point per cell of this size: its points as recorded stand millimetres apart
    static constexpr double section_cell_m = 0.01;
    // a cloud denser than the first gets the web of one point per cell of the second, its lengths counted in that
    static constexpr double least_grid_m = 0.02, dense_grid_m = 0.025;

    // found(): called on the finder's thread when a web is ready (to wake the frame loop)
    WebFinder(ParallelExecutor &parallel, Logger &logger, std::function<void()> found);
    ~WebFinder();

    // Every frame. wanted: the option is on. grid_m: the grid the cloud's points stand on; lengths count in it.
    void update(const Scene &scene, bool wanted, double grid_m);
    // none: not wanted, not found yet, or it could not be (said in the log)
    std::shared_ptr<const FoundWeb> of(const DiscCloud &cloud) const;
    // the clouds that have a web
    std::vector<DiscCloud> found() const;
    // a cloud was seen for the first time: the next frame starts on it
    bool wants_frame() const { return settling_; }
    void wait();

private:
    struct Source
    {
        std::uint64_t content = 0; // the cloud's Session::cloud_content; a section's id
        double grid_m = 0.0;
        bool operator==(const Source &) const = default;
    };
    struct Target
    {
        Source source;
        bool start = false; // a web for it may be started now (it stands still, it is shown)
    };
    using Targets = std::map<DiscCloud, Target>;
    struct Known
    {
        Source source;
        std::shared_ptr<const FoundWeb> web;
    };
    struct Job
    {
        DiscCloud cloud;
        Source source;
        std::shared_ptr<std::atomic<bool>> stop = std::make_shared<std::atomic<bool>>(false);
        std::thread thread;
    };
    struct Answer
    {
        std::shared_ptr<const FoundWeb> web;
        double seconds = 0.0;
        std::string failure;
    };
    Targets targets_of(const Scene &scene, bool wanted, double grid_m);
    void take_answer();
    void start(const DiscCloud &cloud, const Source &source, std::vector<CloudPoint> points, double cell_m);

    ParallelExecutor &parallel_;
    Logger &logger_;
    std::function<void()> found_;
    std::map<std::size_t, std::uint64_t> seen_; // each session's content in the frame before
    bool settling_ = false;
    std::map<DiscCloud, Known> known_;
    std::optional<Job> job_;
    std::mutex mutex_;
    std::optional<Answer> answer_; // under the mutex
};
