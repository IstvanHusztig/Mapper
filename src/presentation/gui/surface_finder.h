#pragma once

// The surfaces of the clouds a view shows, for the discs drawn on them (per-term-probes 10.6l): found on a thread of
// its own while the view's option is on, one cloud after the other, and given up when it is off, so the option costs
// nothing while it is off. Only a saved result's cloud and its marked sections: a run's preview still grows. Without
// OpenGL.

#include "cloud_surfaces.h"
#include "run_reporting.h"
#include "scene.h"
#include "service_ports.h"

#include <atomic>
#include <compare>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

// a cloud of the scene: a session's own (section 0) or one of its marked sections (SectionCloud::id)
struct DiscCloud
{
    std::size_t session = 0;
    std::uint64_t section = 0;
    auto operator<=>(const DiscCloud &) const = default;
};

// a cloud's surfaces as they were found; number: another one for every finding, 0 with none
struct FoundSurfaces
{
    std::shared_ptr<const CloudSurfaces> surfaces;
    std::uint64_t number = 0;
};

// the surface under each of a cloud's points, found a part at a time (a frame must not wait for a large cloud's)
struct SurfaceLookup
{
    std::vector<SurfacePoint> found; // of the first `done` points
    std::size_t done = 0;
    bool complete(const std::vector<CloudPoint> &points) const { return done == points.size(); }
};
// the next points' surfaces, at most `budget` of them, which it takes from the budget
void look_up(const CloudSurfaces &surfaces, const std::vector<CloudPoint> &points, SurfaceLookup &lookup, std::size_t &budget, ParallelExecutor &parallel);

// What a part of a cloud has on the graphics card of its points' surfaces, and what a frame must do about it: the
// decisions of the view's upload, without the graphics card.
class DiscUpload
{
public:
    enum class Step
    {
        Nothing, // the card has what was found (or none, and none was found)
        Clear,   // none found for this cloud any more: the card's go
        Later,   // some of the points' surfaces are still to be looked up: the next frame
        Upload   // surfaces() go to the card, then sent()
    };
    // Looks up at most `budget` points' surfaces, which it takes from the budget. A new finding starts the lookup
    // again.
    Step advance(const FoundSurfaces &found, const std::vector<CloudPoint> &points, std::size_t &budget, ParallelExecutor &parallel);
    const std::vector<SurfacePoint> &surfaces() const { return lookup_.found; }
    void sent() { lookup_ = SurfaceLookup(); }
    // the part's points on the card are others: it has no surfaces there
    void points_changed() { *this = DiscUpload(); }

private:
    std::uint64_t on_card_ = 0, looked_up_from_ = 0; // FoundSurfaces::number; 0: none
    SurfaceLookup lookup_;
};

class SurfaceFinder
{
public:
    // a cloud of more points is judged from one point in n, the nearest n that keeps it under this
    static constexpr std::size_t most_points = 8'000'000;

    // found: called on the finder's thread when a cloud's surfaces are there (the view draws a frame)
    SurfaceFinder(ParallelExecutor &parallel, Logger &logger, std::function<void()> found);
    ~SurfaceFinder();
    SurfaceFinder(const SurfaceFinder &) = delete;
    SurfaceFinder &operator=(const SurfaceFinder &) = delete;

    // Once a frame, on the view's thread: what the scene shows now. Not wanted: everything found is given up.
    void update(const Scene &scene, bool wanted);
    // none while they are not found yet, or not wanted; a cloud that changed has none until they are found again
    FoundSurfaces of(const DiscCloud &cloud) const;
    // a cloud's surfaces are being found, or wait for it (a finding not wanted any more stops after the cell size it
    // is at, seconds for tens of millions of points)
    bool finding() const { return job_.has_value() || waiting_; }
    // a cloud was seen for the first time: the next frame's update starts on it, so there must be one
    bool wants_frame() const { return settling_; }
    // until the finding that runs is done (the tests)
    void wait();

private:
    struct Known
    {
        std::uint64_t content = 0; // of the cloud they are of
        FoundSurfaces found;       // no surfaces: they could not be found (not tried again)
    };
    struct Job
    {
        DiscCloud cloud;
        std::uint64_t content = 0;
        bool dropped = false; // not wanted any more: its answer is thrown away
        std::shared_ptr<std::atomic<bool>> stop = std::make_shared<std::atomic<bool>>(false);
        std::thread thread;
    };
    struct Answer
    {
        std::shared_ptr<const CloudSurfaces> surfaces; // none: it failed
        std::string failure;
        double seconds = 0.0;
        std::size_t points = 0, each_stands_for = 1;
    };
    using Wanted = std::map<DiscCloud, std::uint64_t>; // the clouds whose surfaces are wanted, and what each holds
    Wanted wanted_clouds(const Scene &scene, bool wanted);
    void take_answer();
    void drop_job();
    // the first cloud without surfaces, unless a finding runs
    void start_next(const Scene &scene, const Wanted &clouds);
    void start(const DiscCloud &cloud, std::uint64_t content, std::vector<Eigen::Vector3f> positions, std::size_t each_stands_for);

    ParallelExecutor &parallel_;
    Logger &logger_;
    std::function<void()> found_;
    std::map<DiscCloud, Known> known_;
    std::map<std::size_t, std::uint64_t> seen_; // each session's cloud as the last frame had it
    std::optional<Job> job_;
    bool waiting_ = false; // a cloud waits for its turn
    bool settling_ = false;
    std::uint64_t next_number_ = 0;
    mutable std::mutex mutex_;
    std::optional<Answer> answer_; // the job's, under the mutex
};
