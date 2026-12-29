#include <doctest/doctest.h>

#include "angle_units.h"
#include "loop_closure.h"
#include "loop_closure_capture.h"
#include "loop_closure_capture_file.h"
#include "loop_closure_replay.h"
#include "memory_point_store.h"
#include "synthetic_recording.h"
#include "tbb_executor.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <set>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

// The loop closure with its registrations computed several at a time (change loop-closure-parallel-fits) against the one
// that computes them one by one: bit for bit the same result. On the loop recording (two laps around a block) with every
// fourth point and a short range of the rough search, which make a registration cheap; what is compared does not depend on
// them.

using namespace synthetic;

namespace
{
    struct KeptLines : Logger
    {
        std::vector<std::string> lines;
        void write(LogLevel, std::string_view message) override { lines.emplace_back(message); }
        std::vector<std::string> with(const std::string &text) const
        {
            std::vector<std::string> found;
            std::copy_if(lines.begin(), lines.end(), std::back_inserter(found), [&](const std::string &l) { return l.find(text) != std::string::npos; });
            return found;
        }
        std::vector<std::string> without(const std::string &text) const
        {
            std::vector<std::string> rest;
            std::copy_if(lines.begin(), lines.end(), std::back_inserter(rest), [&](const std::string &l) { return l.find(text) == std::string::npos; });
            return rest;
        }
    };

    struct KeptCapture : LoopClosureCaptureSink
    {
        LoopClosureCapture capture;
        bool write(const LoopClosureCapture &c, std::string &) override
        {
            capture = c;
            return true;
        }
    };

    // the last index first, or the odd ones before the even ones
    struct OtherOrder : ParallelExecutor
    {
        enum Order
        {
            Reversed,
            OddFirst
        } order;
        std::size_t groups = 0, largest = 0;
        explicit OtherOrder(Order o) : order(o) {}
        void for_each_index(std::size_t n, const std::function<void(std::size_t)> &body) override
        {
            groups++;
            largest = std::max(largest, n);
            if (order == Reversed)
                for (std::size_t i = n; i-- > 0;)
                    body(i);
            else
                for (const std::size_t first : {std::size_t(1), std::size_t(0)})
                    for (std::size_t i = first; i < n; i += 2)
                        body(i);
        }
    };

    // the second lap drifts away sideways and upwards; the points stay as seen from the true path
    struct DriftedLoop
    {
        Recording recording = loop_recording(2);
        MemoryPointStore store;

        explicit DriftedLoop(double climb_m)
        {
            for (std::size_t w = 0; w < recording.points.size(); w++)
            {
                auto thinned = recording.points[w];
                thinned.clear();
                for (std::size_t p = 0; p < recording.points[w].size(); p += 4)
                    thinned.push_back(recording.points[w][p]);
                store.save(PointSet::WindowIntermediate, w, thinned);
            }
            const double t_end = recording.windows.back().timestamps.back().first;
            for (Window &w : recording.windows)
                for (std::size_t n = 0; n < w.poses.size(); n++)
                {
                    const double f = (w.timestamps[n].first - recording.lap_time_s) / (t_end - recording.lap_time_s);
                    if (f < 0.0)
                        continue;
                    w.poses[n] = Eigen::Translation3d(0.2 * f, 0.3 * f, climb_m) * w.poses[n];
                    w.motion_model_poses[n] = w.poses[n];
                }
        }
    };

    OdometryConfig loop_config()
    {
        OdometryConfig c;
        c.use_loop_closure = true;
        c.loop_closure_segment_windows = 4;
        c.loop_closure_min_path_m = 8.0;
        c.loop_closure_radius_per_path = 0.5;
        c.loop_closure_search_radius_m = 8.0;
        c.loop_closure_max_vertical_offset_m = 1.5;
        c.loop_closure_max_correction_m = 1.0;
        c.loop_closure_min_fitness = 0.2; // the thinned points overlap less than a recording's
        c.min_distance_lidar = 0.15;
        c.max_distance_lidar = 25.0;
        return c;
    }

    // the second lap counts as the floor above: 0.3 m higher, with floors told apart from 0.1 m on
    OdometryConfig cross_floor_config()
    {
        OdometryConfig c = loop_config();
        c.loop_closure_max_vertical_offset_m = 0.1;
        c.loop_closure_cross_floor_max_vertical_m = 4.0;
        c.loop_closure_cross_floor_min_fitness = 0.2;
        return c;
    }

    struct Outcome
    {
        std::vector<Window> windows;
        int loops = 0;
        KeptLines logger;
        KeptCapture sink;
        std::string capture_bytes; // the capture as its file holds it: every value of every registration
    };

    Outcome close(DriftedLoop &walk, const OdometryConfig &config, ParallelExecutor *parallel)
    {
        Outcome o;
        o.windows = walk.recording.windows;
        o.loops = run_loop_closure(o.windows, config, walk.store, o.logger, &o.sink, nullptr, {}, parallel);
        const auto file = std::filesystem::temp_directory_path() / "lidar_odometry_tests_loop_closure_parallel.bin";
        std::string why;
        REQUIRE(write_loop_closure_capture(file, o.sink.capture, config, why));
        {
            std::ifstream in(file, std::ios::binary);
            o.capture_bytes.assign(std::istreambuf_iterator<char>(in), {});
        }
        std::filesystem::remove(file);
        return o;
    }

    bool same_nodes(const std::vector<Window> &a, const std::vector<Window> &b)
    {
        if (a.size() != b.size())
            return false;
        for (std::size_t w = 0; w < a.size(); w++)
            for (std::size_t n = 0; n < a[w].poses.size(); n++)
                if (a[w].poses[n].matrix() != b[w].poses[n].matrix())
                    return false;
        return true;
    }

    // one by one against the last first, odd before even, and TBB's threads
    void check_same_at_any_order(DriftedLoop &walk, const OdometryConfig &config, const Outcome &one_by_one)
    {
        OtherOrder reversed(OtherOrder::Reversed), odd_first(OtherOrder::OddFirst);
        TbbExecutor threads;
        for (ParallelExecutor *parallel : std::vector<ParallelExecutor *>{&reversed, &odd_first, &threads})
        {
            const Outcome several = close(walk, config, parallel);
            CHECK(several.loops == one_by_one.loops);
            CHECK(same_nodes(several.windows, one_by_one.windows));
            CHECK(several.logger.without("loop closure times:") == one_by_one.logger.without("loop closure times:"));
            CHECK((several.capture_bytes == one_by_one.capture_bytes)); // not printed when they differ
        }
        CHECK(reversed.groups >= 1);
        CHECK(reversed.largest >= 2);
    }

    // asks a source for registrations and notes which pairs it was told of before
    class ToldBefore : public LoopClosureRegistrations
    {
    public:
        explicit ToldBefore(const std::vector<LoopClosureSegment> &segments) : segments_(segments) {}
        void prepare(const std::vector<LoopPair> &pairs) override
        {
            groups.push_back(pairs.size());
            told_.clear();
            for (const LoopPair &p : pairs)
                CHECK(told_.insert({p.i, p.j, p.cross_floor}).second);
        }
        const LoopClosureTry *registration(int i, int j, bool cross_floor) override
        {
            asked++;
            not_told += told_.count({i, j, cross_floor}) == 0;
            refused_.i = i;
            refused_.j = j;
            refused_.cross_floor = cross_floor;
            refused_.registered = true;
            refused_.centre = segments_[j].center;
            return &refused_;
        }
        std::vector<std::size_t> groups;
        int asked = 0, not_told = 0;

    private:
        const std::vector<LoopClosureSegment> &segments_;
        std::set<std::tuple<int, int, bool>> told_;
        LoopClosureTry refused_;
    };
}

TEST_CASE("loop closure at once: every registration the search asks for was named before, in groups of whole segments")
{
    // ten laps with the later ones on a floor of their own: more pairs than one group
    std::vector<Window> windows;
    for (int lap = 0; lap < 10; lap++)
        for (int w = 0; w < 40; w++)
        {
            Window window;
            for (int n = 0; n < 2; n++)
            {
                const double a = 2.0 * M_PI * (w + 0.5 * n) / 40.0;
                window.poses.push_back(Eigen::Translation3d(8.0 * std::cos(a), 8.0 * std::sin(a), lap % 2 * 2.0) * Eigen::Affine3d::Identity());
                window.timestamps.emplace_back(lap * 40.0 + w + 0.5 * n, 0.0);
            }
            window.motion_model_poses = window.poses;
            windows.push_back(window);
        }
    OdometryConfig config = loop_config();
    config.loop_closure_cross_floor_max_vertical_m = 4.0;
    const std::vector<LoopClosureSegment> segments = loop_closure_segments(windows, config);
    ToldBefore registrations(segments);
    NullLogger logger;
    close_loops(windows, segments, registrations, config, logger);
    MESSAGE(registrations.asked, " registrations asked for, ", registrations.groups.size(), " groups");
    CHECK(registrations.asked > 100);
    CHECK(registrations.not_told == 0);
    REQUIRE(registrations.groups.size() >= 3);
    // refused ones only: all that was named is asked for; a group ends with the segment that fills it (at most 8 pairs)
    std::size_t named = 0;
    for (std::size_t g = 0; g < registrations.groups.size(); g++)
    {
        named += registrations.groups[g];
        CHECK(registrations.groups[g] < 32 + 8);
        if (g + 1 < registrations.groups.size())
            CHECK(registrations.groups[g] >= 32);
    }
    CHECK(named == static_cast<std::size_t>(registrations.asked));
}

TEST_CASE("loop closure at once: the same floor, bit for bit as one by one, in any order")
{
    DriftedLoop walk(0.0);
    const OdometryConfig config = loop_config();
    const Outcome one_by_one = close(walk, config, nullptr);
    MESSAGE(one_by_one.sink.capture.tries.size(), " registrations, ", one_by_one.loops, " loops");
    REQUIRE(one_by_one.loops >= 1);
    REQUIRE(!same_nodes(one_by_one.windows, walk.recording.windows));
    check_same_at_any_order(walk, config, one_by_one);
}

TEST_CASE("loop closure at once: between floors, registrations computed but not asked for are in no result")
{
    DriftedLoop walk(0.3);
    const OdometryConfig config = cross_floor_config();
    const Outcome one_by_one = close(walk, config, nullptr);
    REQUIRE(one_by_one.loops >= 1);
    check_same_at_any_order(walk, config, one_by_one);

    // some were computed for nothing, and the log says how many
    TbbExecutor threads;
    const Outcome several = close(walk, config, &threads);
    const std::vector<std::string> times = several.logger.with("loop closure times:");
    REQUIRE(times.size() == 1);
    MESSAGE(times.front());
    CHECK(times.front().find(std::to_string(several.sink.capture.tries.size()) + " registrations asked for") != std::string::npos);
    CHECK(times.front().find(" 0 more computed ahead") == std::string::npos);
    const std::vector<std::string> alone = one_by_one.logger.with("loop closure times:");
    REQUIRE(alone.size() == 1);
    CHECK(alone.front().find(" 0 more computed ahead") != std::string::npos);

    // a replay registers nothing and has no such line
    KeptLines replay_log;
    const LoopClosureReplayResult replay = replay_loop_closure(several.sink.capture, config, replay_log);
    CHECK(replay.identical_nodes == replay.nodes);
    CHECK(replay_log.with("loop closure times:").empty());
}

TEST_CASE("loop closure at once: a stop comes before a group of registrations, on the run's own thread")
{
    DriftedLoop walk(0.0);
    const OdometryConfig config = loop_config();
    const std::vector<Window> before = walk.recording.windows;
    const std::size_t segments = loop_closure_segments(before, config).size();
    std::vector<Window> windows = before;
    NullLogger logger;
    OtherOrder counting(OtherOrder::Reversed);
    const std::thread::id own = std::this_thread::get_id();
    std::size_t calls = 0;
    // a checkpoint per segment read, then one per group: the run is stopped at the first group
    const std::function<void()> stop = [&] {
        CHECK(std::this_thread::get_id() == own);
        if (++calls > segments)
            throw RunCancelled();
    };
    CHECK_THROWS_AS(run_loop_closure(windows, config, walk.store, logger, nullptr, nullptr, stop, &counting), RunCancelled);
    CHECK(counting.groups == 0);
    CHECK(same_nodes(windows, before));

    // not stopped: as many checkpoints as segments and groups, with TBB's threads too
    calls = 0;
    const std::function<void()> count = [&] {
        CHECK(std::this_thread::get_id() == own);
        calls++;
    };
    run_loop_closure(windows, config, walk.store, logger, nullptr, nullptr, count, &counting);
    CHECK(counting.groups >= 1);
    CHECK(calls == segments + counting.groups);
    TbbExecutor threads;
    calls = 0;
    windows = before;
    run_loop_closure(windows, config, walk.store, logger, nullptr, nullptr, count, &threads);
    CHECK(calls == segments + counting.groups);
}
