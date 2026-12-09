#include <doctest/doctest.h>

#include "gui_progress.h"
#include "memory_point_store.h"
#include "passage_stage.h"
#include "serial_executor.h"

#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <new>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

// The passage stage's own guards (change passage-fit-stage; code review R41): the clocks, as tools/passage_chain.py's
// clocks() refuses them.

namespace
{
    struct QuietLogger : Logger
    {
        std::vector<std::string> lines;
        void write(LogLevel, std::string_view message) override { lines.emplace_back(message); }
    };

    struct QuietProgress : ProgressReporter
    {
        void stage_started(RunStage) override {}
        void progress(std::size_t, std::size_t) override {}
        void checkpoint() override {}
    };

    // IMU samples every 5 ms over [t0, t0 + length]
    Imu imu_from(double t0, double length)
    {
        Imu imu;
        for (double t = 0.0; t <= length + 1e-9; t += 0.005)
            imu.push_back({{t0 + t, 1.7e9 + t0 + t}, Eigen::Vector3f::Zero(), Eigen::Vector3f(0.0f, 0.0f, 1.0f)});
        return imu;
    }

    // windows of 0.4 s whose nodes are the samples of the windows' clock from 0.6 s to `end`, each with readings
    std::vector<Window> walk_until(double end)
    {
        std::vector<Window> windows;
        for (double w0 = 0.6; w0 + 0.4 <= end + 1e-9; w0 += 0.4)
        {
            Window w;
            for (int k = 0; k < 80; k++)
            {
                const double t = w0 + 0.005 * k;
                Eigen::Affine3d pose = Eigen::Affine3d::Identity();
                pose.translation() = Eigen::Vector3d(0.5 * t, 0.0, 0.0);
                w.poses.push_back(pose);
                w.timestamps.push_back({t, 1.7e9 + t});
            }
            w.motion_model_poses = w.poses;
            w.readings = WindowReadings{};
            windows.push_back(w);
        }
        return windows;
    }

    bool same_poses(const std::vector<Window> &a, const std::vector<Window> &b)
    {
        if (a.size() != b.size())
            return false;
        for (std::size_t w = 0; w < a.size(); w++)
        {
            if (a[w].poses.size() != b[w].poses.size())
                return false;
            for (std::size_t k = 0; k < a[w].poses.size(); k++)
                if (a[w].poses[k].matrix() != b[w].poses[k].matrix())
                    return false;
        }
        return true;
    }

    // a state of one update as revisit_fit.py exports it (every array the update path reads, the Python's inputs too), on
    // the nodes of `windows` and the range 2-10 s
    RevisitStateFile update_state(const std::vector<Window> &windows)
    {
        using U = std::vector<std::uint64_t>;
        std::vector<double> t, pose;
        for (const Window &w : windows)
            for (std::size_t k = 0; k < w.poses.size(); k++)
            {
                t.push_back(w.timestamps[k].first);
                const Eigen::Matrix4d m = w.poses[k].matrix();
                for (int i = 0; i < 4; i++)
                    for (int j = 0; j < 4; j++)
                        pose.push_back(m(i, j));
            }
        const std::size_t N = t.size();
        const RevisitKnots knots = revisit_knots({{2.0, 10.0}}, 0.2);
        const std::size_t K = static_cast<std::size_t>(knots.K());
        RevisitStateFile st;
        st.put_int("level", {1}, {1});
        st.put_int("iteration", {1}, {1});
        st.put("t", {N}, t);
        st.put("base_pose", U{N, 4, 4}, pose);
        st.put_int("knot_ids", {K}, knots.ids);
        st.put("ranges", U{1, 2}, {2.0, 10.0});
        st.put("theta", U{K, 3}, std::vector<double>(3 * K, 0.0));
        st.put("u", U{K, 3}, std::vector<double>(3 * K, 0.0));
        st.put("bias", U{2, 3}, std::vector<double>(6, 0.0));
        st.put("offset", {3}, {0.0, 0.0, 0.0});
        st.put_int("gauge", {1}, {0});
        st.put("factor_before", {1}, {1.0});
        st.put("last_dir", {0}, {});
        st.put("local_cap_s", {1}, {0.0});
        st.put_int("reversal_damping", {1}, {0});
        st.put("gyro_scale", {3}, {1.0, 1.0, 1.0});
        st.put("gyro", U{N, 3}, std::vector<double>(3 * N, 0.0));
        st.put("acc", U{N, 3}, std::vector<double>(3 * N, 0.0));
        st.put("unit", {1}, {1.0});
        st.put("bias0", {3}, {0.0, 0.0, 0.0});
        st.put_int("force", {1}, {1});
        st.put("still", U{0, 2}, {});
        st.put("rests", U{0, 5}, {});
        st.put("along_t", {1}, {5.0});
        st.put("along_sigma", {1}, {0.1});
        st.put("along_all_t", {1}, {5.0});
        st.put("along_all_sigma", {1}, {0.1});
        st.put("along_view_direction", U{1, 3}, {1.0, 0.0, 0.0});
        st.put("along_direction", {3}, {1.0, 0.0, 0.0});
        st.put("stretches", U{1, 6}, {0.0, 2.0, 10.0, 1.0, 0.0, 0.0});
        return st;
    }

    void drop(RevisitStateFile &st, const std::string &name)
    {
        for (auto it = st.arrays.begin(); it != st.arrays.end(); ++it)
            if (it->first == name)
            {
                st.arrays.erase(it);
                return;
            }
    }

    void replace(RevisitStateFile &st, const std::string &name, RevisitStateArray a)
    {
        for (auto &[n, x] : st.arrays)
            if (n == name)
                x = std::move(a);
    }

    // the stage run with `state` for `update`: -> its summary; the windows must come back bit for bit
    PassageFitSummary with_state(const RevisitStateFile &state, const std::string &update)
    {
        std::vector<Window> windows = walk_until(20.0);
        const std::vector<Window> before = windows;
        MemoryPointStore points;
        QuietLogger logger;
        QuietProgress progress;
        OdometryConfig config;
        SerialExecutor serial;
        PassageStageOptions options;
        options.state = &state;
        options.state_file = "state.bin";
        options.update = update;
        const PassageFitSummary s = run_passage_stage(windows, config, points, imu_from(0.0, 20.0), serial, logger, progress, nullptr, options);
        CHECK(same_poses(windows, before));
        CHECK(s.portions.empty());
        return s;
    }
} // namespace

TEST_CASE("passage stage: a state checked before it is read (code review R47), each fault refused with its reason, the windows bit for bit")
{
    const RevisitStateFile good = update_state(walk_until(20.0));
    SUBCASE("a state without acc")
    {
        RevisitStateFile st = good;
        drop(st, "acc");
        const PassageFitSummary s = with_state(st, "1.1");
        CHECK(s.status == "failed");
        CHECK(s.error == "the state state.bin is refused: the state has no acc");
    }
    SUBCASE("level stored as float64")
    {
        RevisitStateFile st = good;
        RevisitStateArray a;
        a.type = 'd';
        a.shape = {1};
        a.f = {1.0};
        replace(st, "level", a);
        const PassageFitSummary s = with_state(st, "1.1");
        CHECK(s.status == "failed");
        CHECK(s.error == "the state state.bin is refused: the state's level is stored as float64, not as an integer");
    }
    SUBCASE("a base_pose too short, for one update and for the carry")
    {
        RevisitStateFile st = good;
        RevisitStateArray a = *st.find("base_pose");
        const std::size_t n = a.f.size();
        a.f.resize(n - 16);
        replace(st, "base_pose", a);
        for (const char *update : {"1.1", "carry"})
        {
            CAPTURE(update);
            const PassageFitSummary s = with_state(st, update);
            CHECK(s.status == "failed");
            CHECK(s.error == "the state state.bin is refused: the state's base_pose has " + std::to_string(n - 16) + " values, not " + std::to_string(n));
        }
    }
    SUBCASE("a last_dir of another length")
    {
        RevisitStateFile st = good;
        RevisitStateArray a = *st.find("last_dir");
        a.f = {0.1, 0.2, 0.3, 0.4, 0.5};
        a.shape = {5};
        replace(st, "last_dir", a);
        const std::size_t K = static_cast<std::size_t>(revisit_knots({{2.0, 10.0}}, 0.2).K());
        const PassageFitSummary s = with_state(st, "1.1");
        CHECK(s.status == "failed");
        CHECK(s.error == "the state state.bin is refused: the state's last_dir has 5 values, not 0 or " + std::to_string(6 * K));
    }
    SUBCASE("theta of another knot count")
    {
        RevisitStateFile st = good;
        RevisitStateArray a = *st.find("theta");
        a.f.resize(a.f.size() - 3);
        replace(st, "theta", a);
        const PassageFitSummary s = with_state(st, "1.1");
        CHECK(s.status == "failed");
        CHECK(s.error.find("the state's theta has ") != std::string::npos);
    }
    SUBCASE("a state from before the gyro was scaled (no gyro_scale; change passage-fit-three-flaws D3)")
    {
        RevisitStateFile st = good;
        drop(st, "gyro_scale");
        const PassageFitSummary s = with_state(st, "1.1");
        CHECK(s.status == "failed");
        CHECK(s.error == "the state state.bin is refused: the state has no gyro_scale");
    }
    SUBCASE("a state scaled otherwise than the run's settings")
    {
        RevisitStateFile st = good;
        replace(st, "gyro_scale", RevisitStateArray{'d', {3}, {1.0, 1.0, 1.004}, {}});
        const PassageFitSummary s = with_state(st, "1.1");
        CHECK(s.status == "failed");
        CHECK(s.error.find("the state's gyro is scaled by 1 1 1.004, this run's settings scale it by 1 1 1") != std::string::npos);
    }
}

TEST_CASE("passage stage: the clocks agree when the IMU starts at the clock's zero and spans the nodes")
{
    const Imu imu = imu_from(0.0014, 30.0);
    CHECK(passage_clock_refusal(imu, 0.63, 29.9).empty());
    // a node a little outside the IMU's span, within the limit
    CHECK(passage_clock_refusal(imu, 0.0, 30.05).empty());
}

TEST_CASE("passage stage: an IMU that starts away from the clock's zero is refused")
{
    const std::string why = passage_clock_refusal(imu_from(0.2, 30.0), 0.63, 29.9);
    CHECK(why.find("the IMU starts 0.2000 s from the windows' clock's zero") != std::string::npos);
}

TEST_CASE("passage stage: nodes outside the IMU's samples are refused")
{
    const Imu imu = imu_from(0.0, 30.0);
    CHECK(passage_clock_refusal(imu, 100.6, 129.9).find("lie outside the IMU's samples") != std::string::npos);
    CHECK(passage_clock_refusal(imu, -0.5, 29.9).find("lie outside the IMU's samples") != std::string::npos);
}

TEST_CASE("passage stage: IMU stamps 100 s off the node times stop the stage before the stations, the windows untouched")
{
    std::vector<Window> windows = walk_until(20.0);
    const std::vector<Window> before = windows;
    MemoryPointStore points;
    QuietLogger logger;
    QuietProgress progress;
    OdometryConfig config;
    SerialExecutor serial;
    const PassageFitSummary s = run_passage_stage(windows, config, points, imu_from(100.0, 30.0), serial, logger, progress, nullptr);
    CHECK(s.ran);
    CHECK(s.status == "failed");
    CHECK(s.error.find("the clocks: the IMU starts 100.0000 s") != std::string::npos);
    REQUIRE(windows.size() == before.size());
    for (std::size_t w = 0; w < windows.size(); w++)
        for (std::size_t k = 0; k < windows[w].poses.size(); k++)
            CHECK(windows[w].poses[k].matrix() == before[w].poses[k].matrix());
}

// ---- the portions' loop (task 6.1) on made-up walks ------------------------------------------------------------------
// The whole fits take 20 to 85 s each (Release): the planted seam runs; the first portion that stops (40 s), two
// portions (85 s), one thread against many (33 s) and the paused fit (about 40 s) are doctest::skip:
// -tc="passage stage*" --no-skip.

namespace
{
    constexpr double PI_ = 3.141592653589793;
    constexpr double G_ = 9.80665;

    // a corridor along x (1.2 m wide, 2 m high, a 0.3 m step at x = 2.4, pilasters every 2.5 m) walked out and back
    // `laps` times, x(t) = A (1 - cos(2 pi (t - 0.6) / T)) / 2 with A = 6 m and T = 28 s (the two visits of a place more
    // than visit_gap_s 12 s apart up to x = 3.7 m): nodes every 10 ms from 0.6 s,
    // windows of 0.4 s, the IMU every 5 ms on the same clock (gyro 0, the specific force of the walk in g); the points
    // seen from each node (`per_node`, within 1.5 m along) in its frame, the scene off the voxel grid; the windows' poses are the truth with the walk from
    // `shift_from` s on moved by `shift` along x and turned by `yaw_deg` about the vertical (the points go with them);
    // windows wholly inside `empty` keep no points
    struct Corridor
    {
        std::vector<Window> windows;
        MemoryPointStore points;
        Imu imu;
    };

    std::unique_ptr<Corridor> corridor(int laps, double shift, double shift_from, std::pair<double, double> empty = {0.0, 0.0}, int per_node = 300,
                                       double yaw_deg = 0.0)
    {
        auto c = std::make_unique<Corridor>();
        const double A = 6.0, T = 28.0, t_end = 0.6 + T * laps;
        const auto x_of = [&](double t) { return 0.5 * A * (1.0 - std::cos(2.0 * PI_ * (t - 0.6) / T)); };
        const auto a_of = [&](double t) { return 0.5 * A * std::pow(2.0 * PI_ / T, 2) * std::cos(2.0 * PI_ * (t - 0.6) / T); };
        for (double t = 0.0; t <= t_end + 0.4 + 1e-9; t += 0.005)
        {
            const double tt = std::nearbyint(t * 200.0) / 200.0;
            const double a = tt < 0.6 ? 0.0 : a_of(tt);
            c->imu.push_back({{tt, 1.7e9 + tt}, Eigen::Vector3f::Zero(), Eigen::Vector3f(static_cast<float>(a / G_), 0.0f, 1.0f)});
        }
        std::mt19937_64 rng(7);
        const Eigen::Vector3d off_grid(0.037, 0.053, 0.071); // the scene off the voxel grid
        std::uniform_real_distribution<double> unit(0.0, 1.0);
        std::normal_distribution<double> gauss(0.0, 0.004);
        const int nodes = static_cast<int>(std::lround((t_end - 0.6) / 0.01));
        for (int w0 = 0; w0 + 40 <= nodes; w0 += 40)
        {
            Window w;
            std::vector<Point3Di> pts;
            for (int j = 0; j < 40; j++)
            {
                const double t = 0.6 + 0.01 * (w0 + j);
                const Eigen::Vector3d truth = Eigen::Vector3d(x_of(t), 0.0, 1.2) + off_grid;
                Eigen::Affine3d pose = Eigen::Affine3d::Identity();
                pose.translation() = truth + (t >= shift_from ? Eigen::Vector3d(shift, 0.0, 0.0) : Eigen::Vector3d::Zero());
                if (t >= shift_from)
                    pose.linear() = Eigen::AngleAxisd(yaw_deg * PI_ / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
                w.poses.push_back(pose);
                w.timestamps.push_back({t, 1.7e9 + t});
                for (int i = 0; i < per_node; i++)
                {
                    const double x = x_of(t) + (2.0 * unit(rng) - 1.0) * 1.5, y = (unit(rng) - 0.5) * 1.2, z = unit(rng) * 2.0;
                    const double pick = unit(rng);
                    Eigen::Vector3d W;
                    if (pick < 0.3)
                        W = Eigen::Vector3d(x, y, x >= 2.4 ? 0.3 : 0.0);
                    else if (pick < 0.5)
                        W = Eigen::Vector3d(x, y, 2.3);
                    else if (pick < 0.85)
                        W = Eigen::Vector3d(x, unit(rng) < 0.5 ? 0.6 : -0.6, z);
                    else
                    {
                        const double fx = std::nearbyint(x / 2.5) * 2.5 + 0.03;
                        W = Eigen::Vector3d(fx, (unit(rng) < 0.5 ? 1.0 : -1.0) * (0.6 - unit(rng) * 0.25), z);
                    }
                    W += Eigen::Vector3d(gauss(rng), gauss(rng), gauss(rng)) + off_grid;
                    Point3Di p{};
                    p.point = W - truth;
                    p.timestamp = t + 0.01 * unit(rng);
                    p.index_pose = j;
                    pts.push_back(p);
                }
            }
            w.motion_model_poses = w.poses;
            WindowReadings r;
            r.information_ratio = 1.0;
            w.readings = r;
            if (w.timestamps.front().first >= empty.first && w.timestamps.back().first <= empty.second)
                pts.clear();
            c->points.save(PointSet::WindowIntermediate, c->windows.size(), pts);
            c->windows.push_back(std::move(w));
        }
        return c;
    }

    PassagePortion portion(int n, double t0, double t1, bool to_fit = true)
    {
        PassagePortion p;
        p.n = n;
        p.stretches = {n - 1};
        p.range[0] = t0;
        p.range[1] = t1;
        p.to_fit = to_fit;
        p.reason = to_fit ? "" : "one pass";
        return p;
    }

    // the plan of `portions` on the corridor: its windows as the start (the stations' trajectory), the nodes of `moved`
    // [s] moved by `move` as the stations would place a stretch, one stretch along x per portion, no station views
    PassageFitPlan plan_of(const std::vector<Window> &windows, std::vector<PassagePortion> portions, double walk_end,
                           std::pair<double, double> moved = {0.0, 0.0}, const Eigen::Vector3d &move = Eigen::Vector3d::Zero())
    {
        PassageFitPlan plan;
        for (const Window &w : windows)
            for (std::size_t k = 0; k < w.poses.size(); k++)
            {
                const double t = w.timestamps[k].first;
                plan.start.t.push_back(t);
                plan.start.R.push_back(w.poses[k].linear());
                plan.start.p.push_back(w.poses[k].translation() + (t >= moved.first && t <= moved.second ? move : Eigen::Vector3d::Zero()));
            }
        for (const PassagePortion &p : portions)
        {
            RevisitAlong a;
            RevisitAlongStretch s;
            s.number = p.stretches.front();
            s.t0 = p.range[0];
            s.t1 = p.range[1];
            s.direction = Eigen::Vector3d::UnitX();
            a.stretches.push_back(s);
            a.direction = s.direction;
            plan.along.push_back(a);
        }
        plan.portions = std::move(portions);
        plan.walk = {0.6, walk_end};
        return plan;
    }

    // every node's pose (and motion-model pose) of the windows is the track's, bit for bit
    bool same_track(const std::vector<Window> &windows, const RevisitTrack &track)
    {
        std::size_t k = 0;
        for (const Window &w : windows)
            for (std::size_t j = 0; j < w.poses.size(); j++, k++)
                if (k >= track.t.size() || w.poses[j].linear() != track.R[k] || w.poses[j].translation() != track.p[k] ||
                    w.motion_model_poses[j].matrix() != w.poses[j].matrix())
                    return false;
        return k == track.t.size();
    }

    // the stations move 5-8 s by 20 cm sideways (the existing cases' "stations' trajectory", code review R49)
    constexpr std::pair<double, double> MOVED{5.0, 8.0};
    const Eigen::Vector3d MOVE(0.0, 0.2, 0.0);

    // the schedule shortened for the tests: one update per level taken whole, one capped, one damped
    OdometryConfig short_schedule()
    {
        OdometryConfig c;
        c.passage_fit_updates_whole = 1;
        c.passage_fit_updates_capped = 1;
        c.passage_fit_updates_damped = 1;
        return c;
    }

    struct Tables : PassageReport
    {
        std::vector<PassageReportTable> kept;
        bool table(const PassageReportTable &t) override
        {
            kept.push_back(t);
            return true;
        }
        const PassageReportTable *find(const std::string &name) const
        {
            for (const PassageReportTable &t : kept)
                if (t.name == name)
                    return &t;
            return nullptr;
        }
    };

    // the report code after the fit fails as an allocation would: std::bad_alloc when the table `fail_on` is kept
    struct FailingTables : Tables
    {
        std::string fail_on;
        bool table(const PassageReportTable &t) override
        {
            if (t.name == fail_on)
                throw std::bad_alloc();
            return Tables::table(t);
        }
    };

    struct CountingProgress : ProgressReporter
    {
        std::size_t checkpoints = 0, updates = 0, last_done = 0, last_total = 0;
        void stage_started(RunStage) override {}
        void progress(std::size_t done, std::size_t total) override
        {
            updates++;
            last_done = done;
            last_total = total;
        }
        void checkpoint() override { checkpoints++; }
    };

    // a ParallelExecutor on four threads, indices handed out from the end (another order than the serial one)
    struct ThreadsExecutor : ParallelExecutor
    {
        void for_each_index(std::size_t n, const std::function<void(std::size_t)> &body) override
        {
            std::vector<std::thread> pool;
            for (std::size_t k = 0; k < 4; k++)
                pool.emplace_back([&, k]
                                  {
                                      for (std::size_t i = n; i-- > 0;)
                                          if (i % 4 == k)
                                              body(i);
                                  });
            for (std::thread &t : pool)
                t.join();
        }
    };

    // the planted failure (design D6, task 6.1): the stage's parallel loops run through the executor it is given; this one
    // throws std::bad_alloc as an allocation that fails would, from its `fail_at`-th loop on
    struct FailingExecutor : ParallelExecutor
    {
        std::size_t calls = 0, fail_at = 1;
        void for_each_index(std::size_t n, const std::function<void(std::size_t)> &body) override
        {
            if (++calls >= fail_at)
                throw std::bad_alloc();
            for (std::size_t i = 0; i < n; i++)
                body(i);
        }
    };

    struct Ran
    {
        PassageFitLoop loop;
        Tables tables;
        QuietLogger logger;
        CountingProgress progress;
    };

    std::unique_ptr<Ran> run_loop(Corridor &c, const PassageFitPlan &plan, const OdometryConfig &config, ParallelExecutor &executor,
                                  ProgressReporter *progress = nullptr, PassageReport *report = nullptr)
    {
        auto r = std::make_unique<Ran>();
        r->loop = passage_fit_portions(c.windows, plan, config, c.points, c.imu, executor, r->logger, progress ? *progress : r->progress,
                                       report ? report : &r->tables, {});
        return r;
    }

    bool logged(const QuietLogger &l, const std::string &part)
    {
        for (const std::string &x : l.lines)
            if (x.find(part) != std::string::npos)
                return true;
        return false;
    }
} // namespace

TEST_CASE("passage stage: no blind stretch: nothing is fitted and the windows stay bit for bit")
{
    auto c = corridor(1, 0.0, 1e9);
    const std::vector<Window> before = c->windows;
    QuietLogger logger;
    CountingProgress progress;
    SerialExecutor serial;
    Tables tables;
    const PassageFitSummary s = run_passage_stage(c->windows, OdometryConfig{}, c->points, c->imu, serial, logger, progress, &tables);
    CHECK(s.status == "no blind stretch");
    CHECK(s.portions.empty());
    CHECK(logged(logger, "passage fit summary: no blind stretch"));
    CHECK(same_poses(c->windows, before));
}

TEST_CASE("passage stage: a portion that passes its place once is not fitted and nothing is written, the windows bit for bit the input's "
          "(design D4 of blind-edges-in-fitted-portions)")
{
    auto c = corridor(1, 0.15, 14.6);
    const std::vector<Window> before = c->windows;
    SerialExecutor serial;
    const PassageFitPlan plan = plan_of(c->windows, {portion(1, 3.0, 26.2, false)}, 28.6, MOVED, MOVE);
    const auto r = run_loop(*c, plan, short_schedule(), serial);
    REQUIRE(r->loop.error.empty());
    REQUIRE(r->loop.portions.size() == 1);
    CHECK(r->loop.portions[0].status == "not fitted");
    CHECK(r->loop.portions[0].reason == "one pass");
    CHECK_FALSE(logged(r->logger, "the coarse stage"));
    CHECK(same_poses(c->windows, before));
    for (const Window &w : c->windows)
        for (std::size_t k = 0; k < w.poses.size(); k++)
            CHECK(w.motion_model_poses[k].matrix() == w.poses[k].matrix());
    const PassageReportTable *result = r->tables.find("passage_result");
    REQUIRE(result);
    REQUIRE(result->rows.size() == 1);
    CHECK(result->rows[0][4] == "not fitted");
    CHECK(result->rows[0][5] == "");
}

TEST_CASE("passage stage: a portion above passage_fit_max_unknowns is refused before any fit, with its size and the limit")
{
    auto c = corridor(1, 0.15, 14.6);
    const std::vector<Window> before = c->windows;
    OdometryConfig config = short_schedule();
    config.passage_fit_max_unknowns = 100;
    SerialExecutor serial;
    const PassageFitPlan plan = plan_of(c->windows, {portion(1, 3.0, 26.2)}, 28.6, MOVED, MOVE);
    const auto r = run_loop(*c, plan, config, serial);
    REQUIRE(r->loop.portions.size() == 1);
    CHECK(r->loop.portions[0].status == "refused");
    // 116 knots of 0.2 s over 23.2 s: 6 x 117 = 702 unknowns at least, before the gyro bias's and the offset's
    CHECK(r->loop.portions[0].reason.find(" unknowns, above passage_fit_max_unknowns 100") != std::string::npos);
    CHECK_FALSE(logged(r->logger, "the coarse stage"));
    CHECK(r->tables.find("passage_fit_p1") == nullptr);
    CHECK(same_track(c->windows, plan.start));
    CHECK_FALSE(same_poses(c->windows, before));
}

TEST_CASE("passage stage: an allocation that fails stops the portion (out of memory), the windows the stations' bit for bit")
{
    auto c = corridor(1, 0.15, 14.6);
    const std::vector<Window> before = c->windows;
    FailingExecutor failing;
    const PassageFitPlan plan = plan_of(c->windows, {portion(1, 3.0, 26.2)}, 28.6, MOVED, MOVE);
    const auto r = run_loop(*c, plan, short_schedule(), failing);
    REQUIRE(r->loop.error.empty());
    REQUIRE(r->loop.portions.size() == 1);
    CHECK(r->loop.portions[0].status == "stopped");
    CHECK(r->loop.portions[0].reason == "out of memory (an allocation failed)");
    CHECK(failing.calls >= 1);
    CHECK(same_track(c->windows, plan.start));
    CHECK_FALSE(same_poses(c->windows, before));
}

TEST_CASE("passage stage: a stretch the stations moved, its portion not fitted, keeps the stations' poses whether the other portion stops or "
          "is published (code review R49)")
{
    // the stations move 1.0-2.0 s by 20 cm sideways; that stretch's portion passes its place once
    SUBCASE("the other portion stops by the fit's rule")
    {
        // no points in the windows of 3.0-5.0 s: the other portion has no pairs
        auto c = corridor(1, 0.15, 14.6, {3.0, 5.0});
        const std::vector<Window> before = c->windows;
        SerialExecutor serial;
        const PassageFitPlan plan = plan_of(c->windows, {portion(1, 1.0, 2.0, false), portion(2, 3.2, 4.8)}, 28.6, {1.0, 2.0}, MOVE);
        const auto r = run_loop(*c, plan, short_schedule(), serial);
        REQUIRE(r->loop.error.empty());
        REQUIRE(r->loop.portions.size() == 2);
        CHECK(r->loop.portions[0].status == "not fitted");
        CAPTURE(r->loop.portions[1].reason);
        CHECK(r->loop.portions[1].status == "stopped");
        CHECK(same_track(c->windows, plan.start));
        CHECK_FALSE(same_poses(c->windows, before));
    }
    SUBCASE("the other portion is published")
    {
        auto c = corridor(1, 0.15, 7.6);
        SerialExecutor serial;
        const PassageFitPlan plan = plan_of(c->windows, {portion(1, 1.0, 2.0, false), portion(2, 4.0, 11.0)}, 14.6, {1.0, 2.0}, MOVE);
        const auto r = run_loop(*c, plan, short_schedule(), serial);
        REQUIRE(r->loop.error.empty());
        REQUIRE(r->loop.portions.size() == 2);
        CHECK(r->loop.portions[0].status == "not fitted");
        CAPTURE(r->loop.portions[1].reason);
        CHECK(r->loop.portions[1].status == "published");
        // the walk before the fitted range is carried rigidly: the stretch keeps the stations' 20 cm step against the
        // node before it (0.6 s), as the stations placed it
        std::vector<Eigen::Vector3d> at;
        for (const Window &w : c->windows)
            for (const Eigen::Affine3d &pose : w.poses)
                at.push_back(pose.translation());
        REQUIRE(at.size() == plan.start.p.size());
        const std::size_t outside = 0, inside = 60; // 0.6 s and 1.2 s
        REQUIRE(plan.start.t[inside] >= 1.0);
        REQUIRE(plan.start.t[inside] <= 2.0);
        const double stations_step = (plan.start.p[inside] - plan.start.p[outside]).norm(), written_step = (at[inside] - at[outside]).norm();
        CHECK(written_step == doctest::Approx(stations_step).epsilon(1e-9));
        CHECK(std::abs((plan.start.p[inside] - plan.start.p[outside]).y()) == doctest::Approx(0.2).epsilon(1e-9));
    }
}

TEST_CASE("passage stage: an allocation that fails in the report after a portion is published stops that portion; its write is undone "
          "(code review R51)")
{
    auto c = corridor(1, 0.15, 7.6);
    const std::vector<Window> before = c->windows;
    SerialExecutor serial;
    FailingTables failing;
    failing.fail_on = "passage_fit_p1"; // the first of the portion's tables, kept after passage_settle wrote the windows (R57: the pieces last)
    const PassageFitPlan plan = plan_of(c->windows, {portion(1, 4.0, 11.0)}, 14.6);
    const auto r = run_loop(*c, plan, short_schedule(), serial, nullptr, &failing);
    REQUIRE(r->loop.error.empty());
    REQUIRE(r->loop.portions.size() == 1);
    CHECK(r->loop.portions[0].status == "stopped");
    CHECK(r->loop.portions[0].reason == "out of memory (an allocation failed)");
    CHECK(same_track(c->windows, plan.start));
    CHECK(same_poses(c->windows, before));
    const PassageReportTable *result = failing.find("passage_result");
    REQUIRE(result);
    REQUIRE(result->rows.size() == 1);
    CHECK(result->rows[0][4] == "stopped");
    CHECK(result->rows[0][5] == "");
    const PassageReportTable *witness = failing.find("passage_witness");
    REQUIRE(witness);
    CHECK(witness->rows.empty());
    // code review R55: none of the portion's own tables stays (the knots and the updates were built before the failure)
    CHECK(failing.find("passage_fit_p1") == nullptr);
    CHECK(failing.find("passage_pieces_p1") == nullptr);
    CHECK(failing.find("passage_updates_p1") == nullptr);
    const PassageReportTable *judged = failing.find("passage_witness_judged");
    REQUIRE(judged);
    CHECK(judged->rows.empty());
}

namespace
{
    // a point store that cannot read the points of one window (code review R54); when it refuses them it keeps the
    // windows' poses of that moment (`watch`), the trajectory the portions before had left
    struct RefusingStore : PointStore
    {
        PointStore &inner;
        std::size_t refused;
        const std::vector<Window> *watch = nullptr;
        std::vector<Window> at_refusal;
        std::size_t refusals = 0;
        RefusingStore(PointStore &inner_, std::size_t refused_) : inner(inner_), refused(refused_) {}
        bool save(PointSet set, std::size_t index, const std::vector<Point3Di> &points) override { return inner.save(set, index, points); }
        bool load(PointSet set, std::size_t index, std::vector<Point3Di> &points) override
        {
            if (index != refused)
                return inner.load(set, index, points);
            if (watch && refusals == 0)
                at_refusal = *watch;
            refusals++;
            return false;
        }
        void clear() override { inner.clear(); }
        std::string location() const override { return inner.location(); }
    };

    bool has_table_of(const Tables &t, const std::string &suffix)
    {
        for (const PassageReportTable &x : t.kept)
            if (x.name.size() >= suffix.size() && x.name.compare(x.name.size() - suffix.size(), suffix.size(), suffix) == 0)
                return true;
        return false;
    }
} // namespace

TEST_CASE("passage stage: points of a later portion that cannot be read stop that portion only; the published one before it stays "
          "(code review R54)")
{
    auto c = corridor(1, 0.15, 7.6);
    SerialExecutor serial;
    // window 50 (20.6-21.0 s) lies inside portion 2 and outside portion 1 and its witness (cut at 16.0 s)
    RefusingStore store(c->points, 50);
    store.watch = &c->windows;
    const PassageFitPlan plan = plan_of(c->windows, {portion(1, 4.0, 11.0), portion(2, 16.0, 24.0)}, 28.6);
    QuietLogger logger;
    CountingProgress progress;
    Tables tables;
    const PassageFitLoop loop = passage_fit_portions(c->windows, plan, short_schedule(), store, c->imu, serial, logger, progress, &tables, {});
    REQUIRE(loop.error.empty());
    REQUIRE(loop.portions.size() == 2);
    CAPTURE(loop.portions[0].reason);
    REQUIRE(loop.portions[0].status == "published");
    CHECK(loop.portions[1].status == "stopped");
    CHECK(loop.portions[1].reason == "the points of its range could not be read");
    CHECK(store.refusals == 1);
    // the trajectory the first portion published, not the stations' base and not the loop closure's
    REQUIRE_FALSE(store.at_refusal.empty());
    CHECK(same_poses(c->windows, store.at_refusal));
    CHECK_FALSE(same_track(c->windows, plan.start));
    for (const Window &w : c->windows)
        for (std::size_t k = 0; k < w.poses.size(); k++)
            CHECK(w.motion_model_poses[k].matrix() == w.poses[k].matrix());
    // the first portion's tables, none of the second's; the result names both
    CHECK(tables.find("passage_fit_p1") != nullptr);
    CHECK(tables.find("passage_pieces_p1") != nullptr);
    CHECK(tables.find("passage_updates_p1") != nullptr);
    CHECK_FALSE(has_table_of(tables, "_p2"));
    const PassageReportTable *result = tables.find("passage_result");
    REQUIRE(result);
    REQUIRE(result->rows.size() == 2);
    CHECK(result->rows[0][4] == "published");
    CHECK(result->rows[1][4] == "stopped");
    CHECK(result->rows[1][5] == "");
    CHECK(result->rows[1][6] == "the points of its range could not be read");
    const PassageReportTable *witness = tables.find("passage_witness");
    REQUIRE(witness);
    for (const auto &row : witness->rows)
        CHECK(row[0] == "1");
    CHECK(logged(logger, "portion 2"));
}

TEST_CASE("passage stage: a portion whose witness's points cannot be read is stopped; the windows keep the stations' base (code review R54)")
{
    auto c = corridor(1, 0.15, 7.6);
    const std::vector<Window> before = c->windows;
    SerialExecutor serial;
    // window 30 (12.6-13.0 s): in the witness after the range (11.0-14.6 s), not in the range
    RefusingStore store(c->points, 30);
    const PassageFitPlan plan = plan_of(c->windows, {portion(1, 4.0, 11.0)}, 14.6, MOVED, MOVE);
    QuietLogger logger;
    CountingProgress progress;
    Tables tables;
    const PassageFitLoop loop = passage_fit_portions(c->windows, plan, short_schedule(), store, c->imu, serial, logger, progress, &tables, {});
    REQUIRE(loop.error.empty());
    REQUIRE(loop.portions.size() == 1);
    CHECK(loop.portions[0].status == "stopped");
    CHECK(loop.portions[0].reason == "the points of its witness could not be read");
    CHECK(store.refusals == 1);
    CHECK(same_track(c->windows, plan.start));
    CHECK_FALSE(same_poses(c->windows, before));
    CHECK_FALSE(has_table_of(tables, "_p1"));
    const PassageReportTable *result = tables.find("passage_result");
    REQUIRE(result);
    REQUIRE(result->rows.size() == 1);
    CHECK(result->rows[0][4] == "stopped");
    CHECK(result->rows[0][6] == "the points of its witness could not be read");
    const PassageReportTable *witness = tables.find("passage_witness");
    REQUIRE(witness);
    CHECK(witness->rows.empty());
    CHECK(progress.last_done == progress.last_total);
}

TEST_CASE("passage stage: node stamps that are not IMU samples fail the whole stage with an exception (code review R54)")
{
    auto c = corridor(1, 0.15, 7.6);
    // the IMU every 10 ms, halfway between the nodes: every node 5 ms from its nearest sample (the limit is 2.5 ms)
    Imu half;
    for (const ImuSample &s : c->imu)
        if (std::llround(s.timestamps.first * 200.0) % 2 == 1)
            half.push_back(s);
    SerialExecutor serial;
    const PassageFitPlan plan = plan_of(c->windows, {portion(1, 1.0, 2.0, false), portion(2, 4.0, 11.0)}, 14.6, MOVED, MOVE);
    QuietLogger logger;
    CountingProgress progress;
    Tables tables;
    std::string what;
    try
    {
        passage_fit_portions(c->windows, plan, short_schedule(), c->points, half, serial, logger, progress, &tables, {});
    }
    catch (const std::runtime_error &e)
    {
        what = e.what();
    }
    CHECK(what == "passage fit: portion 2: the nodes' stamps are not IMU samples of this recording (more than 2.5 ms apart)");
    // nothing of the loop reaches the report: the caller writes the failed result (code review R52)
    CHECK(tables.kept.empty());
}

TEST_CASE("passage stage: an allocation that fails at the second portion's first call stops it only; the first stays published (code "
          "review R51)" * doctest::skip())
{
    SerialExecutor serial;
    // the first alone (the second not fitted), counting the executor's calls
    auto alone = corridor(1, 0.15, 14.6);
    FailingExecutor counting;
    counting.fail_at = static_cast<std::size_t>(-1);
    const auto first = run_loop(*alone, plan_of(alone->windows, {portion(1, 3.0, 26.2), portion(2, 26.6, 28.4, false)}, 28.6), short_schedule(), counting);
    REQUIRE(first->loop.portions.size() == 2);
    REQUIRE(first->loop.portions[0].status == "published");
    REQUIRE(counting.calls >= 1);
    // both, the executor failing on its first call after the first portion's
    auto c = corridor(1, 0.15, 14.6);
    FailingExecutor failing;
    failing.fail_at = counting.calls + 1;
    const auto both = run_loop(*c, plan_of(c->windows, {portion(1, 3.0, 26.2), portion(2, 26.6, 28.4)}, 28.6), short_schedule(), failing);
    REQUIRE(both->loop.error.empty());
    REQUIRE(both->loop.portions.size() == 2);
    CHECK(both->loop.portions[0].status == "published");
    CHECK(both->loop.portions[1].status == "stopped");
    CHECK(both->loop.portions[1].reason == "out of memory (an allocation failed)");
    CHECK(failing.calls == counting.calls + 1);
    CHECK(same_poses(c->windows, alone->windows));
}

TEST_CASE("passage stage: a stretch's direction turned with the start (stretch_along; code review R50)")
{
    // nodes every 10 ms over 0-2 s; the stations' rotations the identity, the start's turned 0.3 deg about the vertical
    // from 1.0 s on
    RevisitTrack stations, start;
    const double turn = 0.3 * PI_ / 180.0;
    for (int k = 0; k <= 200; k++)
    {
        const double t = 0.01 * k;
        stations.t.push_back(t);
        stations.R.push_back(Eigen::Matrix3d::Identity());
        stations.p.push_back(Eigen::Vector3d(t, 0.0, 0.0));
        start.t.push_back(t);
        start.R.push_back(t >= 1.0 - 1e-12 ? Eigen::AngleAxisd(turn, Eigen::Vector3d::UnitZ()).toRotationMatrix() : Eigen::Matrix3d::Identity());
        start.p.push_back(stations.p.back());
    }
    CHECK(passage_turn_at(stations, start, 0.5) == 0.0);
    CHECK(passage_turn_at(stations, start, 0.995) == doctest::Approx(turn).epsilon(1e-12)); // the first node at or after
    CHECK(passage_turn_at(stations, start, 5.0) == doctest::Approx(turn).epsilon(1e-12));   // beyond the last node: the last
    RevisitAlong along;
    const Eigen::Vector3d d1(0.6, 0.8, 0.0), d2(1.0, 0.0, 0.0);
    along.stretches.push_back({1, 0.2, 0.8, d1, 0.0, 2});
    along.stretches.push_back({2, 1.2, 1.8, d2, 0.0, 1});
    along.t = {0.3, 0.4, 1.5};
    along.sigma = {0.02, 0.02, 0.02};
    along.view_direction = {d1, d1, d2};
    along.direction = d1;
    const RevisitAlong turned = passage_turned_along(along, stations, start);
    CHECK(turned.stretches[0].direction == d1); // not turned: bit for bit
    CHECK(turned.stretches[0].turn_deg == 0.0);
    CHECK(turned.view_direction[0] == d1);
    CHECK(turned.view_direction[1] == d1);
    CHECK(turned.stretches[1].direction.x() == doctest::Approx(std::cos(turn)).epsilon(1e-12));
    CHECK(turned.stretches[1].direction.y() == doctest::Approx(std::sin(turn)).epsilon(1e-12));
    CHECK(turned.stretches[1].turn_deg == doctest::Approx(0.3).epsilon(1e-12));
    CHECK(turned.view_direction[2] == turned.stretches[1].direction);
    CHECK(turned.direction == d1);
    CHECK(turned.t == along.t);
}

TEST_CASE("passage stage: a contradicted witness keeps the start; a supported one publishes the written walk (design D5's decision)")
{
    const std::vector<Window> start = walk_until(10.0);
    RevisitTrack current;
    for (const Window &w : start)
        for (std::size_t k = 0; k < w.poses.size(); k++)
        {
            current.t.push_back(w.timestamps[k].first);
            current.R.push_back(w.poses[k].linear());
            current.p.push_back(w.poses[k].translation());
        }
    RevisitTrack written = current;
    for (Eigen::Vector3d &p : written.p)
        p += Eigen::Vector3d(0.0, 0.05, 0.0);
    // the witness on the start and on the result: along (the second axis of REVISIT_AXES' order: vertical, along,
    // sideways) 5 cm and five sigmas further apart after the fit
    RevisitBetween on_start, on_result;
    on_start.n = on_result.n = 600;
    on_start.count = on_result.count = {200, 200, 200};
    on_start.voxels = on_result.voxels = {30, 30, 30};
    on_start.comp = Eigen::Vector3d(0.0, 0.0, 0.0);
    on_start.sigma = on_result.sigma = Eigen::Vector3d(0.01, 0.01, 0.01);
    on_result.comp = Eigen::Vector3d(0.0, 0.05, 0.0);
    SUBCASE("contradicted")
    {
        std::vector<Window> windows = start;
        RevisitTrack cur = current;
        const PassageDecision d = passage_settle(windows, cur, written, on_start, on_result);
        CHECK(d.status == "contradicted");
        CHECK(d.reason == "along: the two sides' displacement +0.0 cm before, +5.0 cm after the fit (sigma 1.0 cm)");
        CHECK(d.witness.outcome == "contradicted");
        CHECK(same_poses(windows, start));
        CHECK(cur.p == current.p);
    }
    SUBCASE("supported: published")
    {
        std::vector<Window> windows = start;
        RevisitTrack cur = current;
        const PassageDecision d = passage_settle(windows, cur, written, on_start, on_start);
        CHECK(d.status == "published");
        CHECK(d.reason == "supported");
        CHECK(windows[3].poses[5].translation() == written.p[3 * 80 + 5]);
        CHECK(windows[3].motion_model_poses[5].matrix() == windows[3].poses[5].matrix());
        CHECK(cur.p == written.p);
    }
    SUBCASE("a side missing: published, not judged along, never called supported")
    {
        std::vector<Window> windows = start;
        RevisitTrack cur = current;
        const PassageDecision d = passage_settle(windows, cur, written, on_start, std::nullopt);
        CHECK(d.status == "published");
        CHECK(d.reason == "not judged along");
    }
}

TEST_CASE("passage stage: a portion with a planted seam is fitted and published; the tables carry the Python's columns")
{
    auto c = corridor(1, 0.15, 14.6);
    const std::vector<Window> before = c->windows;
    SerialExecutor serial;
    const auto r = run_loop(*c, plan_of(c->windows, {portion(1, 3.0, 26.2)}, 28.6), short_schedule(), serial);
    REQUIRE(r->loop.error.empty());
    REQUIRE(r->loop.portions.size() == 1);
    CAPTURE(r->loop.portions[0].reason);
    CHECK(r->loop.portions[0].status == "published");
    CHECK_FALSE(same_poses(c->windows, before));
    for (const char *name : {"passage_result", "passage_fit_p1", "passage_updates_p1", "passage_pieces_p1", "passage_witness", "passage_witness_judged"})
    {
        CAPTURE(name);
        REQUIRE(r->tables.find(name) != nullptr);
    }
    const PassageReportTable &pieces = *r->tables.find("passage_pieces_p1");
    CHECK(pieces.rows.size() == 2);
    CHECK(pieces.columns.size() == 25);
    CHECK(r->tables.find("passage_fit_p1")->columns.size() == 23);
    CHECK(r->tables.find("passage_result")->rows[0][5] == r->loop.portions[0].reason);
    // the schedule: 5 levels x 1 whole, 1 capped, 1 damped: the progress ends at the portion's budget of 7 updates
    CHECK(r->progress.last_done == 7);
    CHECK(r->progress.last_total == 7);
    CHECK(r->progress.checkpoints >= 7);
    CHECK(logged(r->logger, "knots held by the prior along"));
}

namespace
{
    bool same_table(const Tables &a, const Tables &b, const std::string &name)
    {
        const PassageReportTable *x = a.find(name), *y = b.find(name);
        return x && y && x->columns == y->columns && x->rows == y->rows;
    }

} // namespace

TEST_CASE("passage stage: the first portion stops by the fit's rule; the second is fitted from the unchanged trajectory" * doctest::skip())
{
    // no points in the windows of 0.6-2.6 s: the first portion has no pairs
    auto c = corridor(1, 0.15, 14.6, {0.0, 2.6});
    const std::vector<Window> before = c->windows;
    SerialExecutor serial;
    const auto both = run_loop(*c, plan_of(c->windows, {portion(1, 0.8, 2.4), portion(2, 3.0, 26.2)}, 28.6), short_schedule(), serial);
    REQUIRE(both->loop.error.empty());
    REQUIRE(both->loop.portions.size() == 2);
    CHECK(both->loop.portions[0].portion == 1);
    CHECK(both->loop.portions[0].status == "stopped");
    CHECK(both->loop.portions[0].reason.find("the coarse stage stopped: level 1") != std::string::npos);
    CHECK(both->loop.portions[1].portion == 2);
    CHECK(both->loop.portions[1].status == "published");
    // the second alone, from the same windows: the same fit
    auto alone_c = corridor(1, 0.15, 14.6, {0.0, 2.6});
    REQUIRE(same_poses(alone_c->windows, before));
    const auto alone = run_loop(*alone_c, plan_of(alone_c->windows, {portion(2, 3.0, 26.2)}, 28.6), short_schedule(), serial);
    REQUIRE(alone->loop.portions.size() == 1);
    CHECK(same_table(both->tables, alone->tables, "passage_fit_p2"));
    CHECK(same_table(both->tables, alone->tables, "passage_updates_p2"));
    CHECK(same_table(both->tables, alone->tables, "passage_pieces_p2"));
    CHECK(alone->loop.portions[0].status == "published");
    CHECK(same_poses(c->windows, alone_c->windows));
    // the first is reported with its reason and its updates up to the stop, no knots of a stage it did not finish
    const PassageReportTable *result = both->tables.find("passage_result");
    REQUIRE(result);
    REQUIRE(result->rows.size() == 2);
    CHECK(result->rows[0][4] == "stopped");
    CHECK(result->rows[0][6] == both->loop.portions[0].reason);
    CHECK(both->tables.find("passage_fit_p1") == nullptr);
    CHECK(both->tables.find("passage_updates_p1") != nullptr);
}

TEST_CASE("passage stage: two portions in the order of the walk, the second from the trajectory the first published" * doctest::skip())
{
    auto c = corridor(2, 0.15, 14.6);
    SerialExecutor serial;
    const auto both = run_loop(*c, plan_of(c->windows, {portion(1, 3.0, 26.2), portion(2, 31.0, 54.2)}, 56.6), short_schedule(), serial);
    REQUIRE(both->loop.portions.size() == 2);
    REQUIRE(both->loop.portions[0].status == "published");
    // the first alone, then the second from the windows it left, its stretch's direction turned as the loop turns it
    // against the stations' trajectory (code review R50; here the stations' trajectory is the second run's start)
    auto step = corridor(2, 0.15, 14.6);
    const PassageFitPlan stations = plan_of(step->windows, {portion(1, 3.0, 26.2), portion(2, 31.0, 54.2, false)}, 56.6);
    const auto first = run_loop(*step, stations, short_schedule(), serial);
    REQUIRE(first->loop.portions[0].status == "published");
    PassageFitPlan from_first = plan_of(step->windows, {portion(1, 3.0, 26.2, false), portion(2, 31.0, 54.2)}, 56.6);
    from_first.along[1] = passage_turned_along(stations.along[1], stations.start, from_first.start);
    const auto second = run_loop(*step, from_first, short_schedule(), serial);
    CHECK(same_table(both->tables, second->tables, "passage_fit_p2"));
    CHECK(same_table(both->tables, second->tables, "passage_updates_p2"));
    CHECK(both->loop.portions[1].status == second->loop.portions[1].status);
    CHECK(same_poses(c->windows, step->windows));
    // the log names them in the order of the walk
    std::size_t at1 = 0, at2 = 0;
    for (std::size_t i = 0; i < both->logger.lines.size(); i++)
    {
        if (both->logger.lines[i].find("passage fit: portion 1 (3.0-26.2 s") != std::string::npos && !at1)
            at1 = i + 1;
        if (both->logger.lines[i].find("passage fit: portion 2 (31.0-54.2 s") != std::string::npos && !at2)
            at2 = i + 1;
    }
    CHECK(at1 > 0);
    CHECK(at2 > at1);
}

TEST_CASE("passage stage: a later portion's stretch turned by the yaw the first published portion's carry gave its start (code review R50)" *
          doctest::skip())
{
    // a yaw step of 0.3 deg with the shift at 14.6 s: the first portion's fit takes it out, its carry turns the walk after it
    SerialExecutor serial;
    auto step = corridor(2, 0.15, 14.6, {0.0, 0.0}, 300, 0.3);
    const PassageFitPlan plan = plan_of(step->windows, {portion(1, 3.0, 26.2), portion(2, 31.0, 54.2)}, 56.6);
    const auto first = run_loop(*step, plan_of(step->windows, {portion(1, 3.0, 26.2), portion(2, 31.0, 54.2, false)}, 56.6), short_schedule(), serial);
    REQUIRE(first->loop.portions[0].status == "published");
    RevisitTrack after_first = plan.start;
    std::size_t k = 0;
    for (const Window &w : step->windows)
        for (const Eigen::Affine3d &pose : w.poses)
        {
            after_first.R[k] = pose.linear();
            after_first.p[k++] = pose.translation();
        }
    const RevisitAlong expected = passage_turned_along(plan.along[1], plan.start, after_first);
    CAPTURE(expected.stretches[0].turn_deg);
    CHECK(std::abs(expected.stretches[0].turn_deg) > 0.05);
    auto c = corridor(2, 0.15, 14.6, {0.0, 0.0}, 300, 0.3);
    const auto both = run_loop(*c, plan, short_schedule(), serial);
    REQUIRE(both->loop.portions.size() == 2);
    REQUIRE(both->loop.portions[0].status == "published");
    const RevisitAlongStretch &s = expected.stretches[0];
    const std::string line = "stretch 1 31.0-54.2 s " + revisit_py_format(s.direction.x(), "+.6f") + " " + revisit_py_format(s.direction.y(), "+.6f") +
                             " (turned " + revisit_py_format(s.turn_deg, "+.3f") + " deg with the start)";
    CAPTURE(line);
    CHECK(logged(both->logger, line));
    // the first portion's own stretch is not turned (its start is the stations')
    CHECK(logged(both->logger, "stretch 0 3.0-26.2 s +1.000000 +0.000000 (turned +0.000 deg with the start)"));
}

TEST_CASE("passage stage: one thread and many give the portions' loop bit for bit" * doctest::skip())
{
    auto a = corridor(1, 0.15, 14.6);
    auto b = corridor(1, 0.15, 14.6);
    SerialExecutor serial;
    ThreadsExecutor threads;
    const auto ra = run_loop(*a, plan_of(a->windows, {portion(1, 3.0, 26.2)}, 28.6), short_schedule(), serial);
    const auto rb = run_loop(*b, plan_of(b->windows, {portion(1, 3.0, 26.2)}, 28.6), short_schedule(), threads);
    REQUIRE(ra->loop.portions.size() == 1);
    CHECK(ra->loop.portions[0].status == rb->loop.portions[0].status);
    CHECK(ra->loop.portions[0].reason == rb->loop.portions[0].reason);
    CHECK(same_poses(a->windows, b->windows));
    for (const char *name : {"passage_fit_p1", "passage_updates_p1", "passage_pieces_p1", "passage_witness", "passage_witness_judged"})
    {
        CAPTURE(name);
        CHECK(same_table(ra->tables, rb->tables, name));
    }
}

namespace
{
    // Pause during the fit (the spec's "Paused during the fit"): the run waits at a checkpoint until another thread
    // resumes it, as the GUI's Pause and Resume do
    struct PausingProgress : ProgressReporter
    {
        std::size_t checkpoints = 0, pause_at = 3;
        bool paused = false;
        std::mutex m;
        std::condition_variable cv;
        bool resumed = false;
        void stage_started(RunStage) override {}
        void progress(std::size_t, std::size_t) override {}
        void checkpoint() override
        {
            if (++checkpoints != pause_at)
                return;
            paused = true;
            std::thread resume([this]
                               {
                                   std::this_thread::sleep_for(std::chrono::milliseconds(200));
                                   std::lock_guard<std::mutex> lock(m);
                                   resumed = true;
                                   cv.notify_all();
                               });
            {
                std::unique_lock<std::mutex> lock(m);
                cv.wait(lock, [this] { return resumed; });
            }
            resume.join();
        }
    };
} // namespace

TEST_CASE("passage stage: a fit paused at a checkpoint and resumed gives the result of a run not paused (task 6.2)" * doctest::skip())
{
    auto a = corridor(1, 0.15, 7.6);
    auto b = corridor(1, 0.15, 7.6);
    SerialExecutor serial;
    const auto ra = run_loop(*a, plan_of(a->windows, {portion(1, 4.0, 11.0)}, 14.6), short_schedule(), serial);
    PausingProgress pausing;
    const auto rb = run_loop(*b, plan_of(b->windows, {portion(1, 4.0, 11.0)}, 14.6), short_schedule(), serial, &pausing);
    CHECK(pausing.paused);
    REQUIRE(ra->loop.portions.size() == 1);
    CHECK(ra->loop.portions[0].status == "published");
    CHECK(pausing.checkpoints >= 7);
    CHECK(ra->loop.portions[0].status == rb->loop.portions[0].status);
    CHECK(same_poses(a->windows, b->windows));
    CHECK(same_table(ra->tables, rb->tables, "passage_updates_p1"));
}

namespace
{
    // the GUI's own progress (presentation layer): Pause pressed at the fit's third checkpoint, Resume 200 ms later from
    // another thread, as the view does
    struct GuiPausedOnce : GuiProgress
    {
        using GuiProgress::GuiProgress;
        std::size_t checkpoints = 0;
        bool was_paused = false;
        std::thread resume;
        void checkpoint() override
        {
            if (++checkpoints == 3)
            {
                set_paused(true);
                was_paused = paused();
                resume = std::thread([this]
                                     {
                                         std::this_thread::sleep_for(std::chrono::milliseconds(200));
                                         set_paused(false);
                                     });
            }
            GuiProgress::checkpoint();
        }
        ~GuiPausedOnce()
        {
            if (resume.joinable())
                resume.join();
        }
    };
} // namespace

// task 6.2's view-model case, at the level the pause lives on: the GUI's GuiProgress is the stage's ProgressReporter
TEST_CASE("passage stage: the GUI's Pause during the fit and Resume give the result of a run not paused (task 6.2)" * doctest::skip())
{
    auto a = corridor(1, 0.15, 7.6);
    auto b = corridor(1, 0.15, 7.6);
    SerialExecutor serial;
    const auto ra = run_loop(*a, plan_of(a->windows, {portion(1, 4.0, 11.0)}, 14.6), short_schedule(), serial);
    QuietProgress console;
    GuiPausedOnce gui(console);
    gui.reset();
    gui.stage_started(RunStage::PassageFit);
    const auto t0 = std::chrono::steady_clock::now();
    const auto rb = run_loop(*b, plan_of(b->windows, {portion(1, 4.0, 11.0)}, 14.6), short_schedule(), serial, &gui);
    CHECK(gui.was_paused);
    CHECK_FALSE(gui.paused());
    CHECK(gui.stage() == RunStage::PassageFit);
    CHECK(gui.checkpoints >= 7);
    CHECK(std::chrono::steady_clock::now() - t0 >= std::chrono::milliseconds(200)); // it waited for the Resume
    REQUIRE(ra->loop.portions.size() == 1);
    CHECK(ra->loop.portions[0].status == "published");
    CHECK(ra->loop.portions[0].status == rb->loop.portions[0].status);
    CHECK(same_poses(a->windows, b->windows));
    CHECK(same_table(ra->tables, rb->tables, "passage_updates_p1"));
}

// ---- change blind-edges-in-fitted-portions: the stage follows the loop closure (D3); the review's R57 and R59 ----

namespace
{
    PassageProtectedRange protected_range(int first, int last)
    {
        PassageProtectedRange r;
        r.portion = 1;
        r.first_window = first;
        r.last_window = last;
        return r;
    }
} // namespace

TEST_CASE("passage stage: a portion to be fitted outside the loop closure's protected ranges is not fitted, with the reason; without ranges the "
          "list is as it is (design D3)")
{
    // portion 1 (stretch 0, windows 10-20) to be fitted, portion 2 (stretch 1, windows 40-50) to be fitted
    const std::vector<PassagePortion> listed{portion(1, 3.0, 9.0), portion(2, 15.0, 21.0)};
    const std::vector<std::pair<int, int>> stretches{{10, 20}, {40, 50}};
    QuietLogger logger;
    // no ranges handed in: the check is off
    const std::vector<PassagePortion> off = passage_follow_loop_closure(listed, stretches, std::nullopt, logger);
    REQUIRE(off.size() == 2);
    CHECK(off[0].to_fit);
    CHECK(off[1].to_fit);
    CHECK(logger.lines.empty());
    // portion 1's stretch protected, portion 2's not: portion 2 is not fitted with the reason, and warned about
    const std::vector<PassagePortion> on = passage_follow_loop_closure(listed, stretches, std::vector<PassageProtectedRange>{protected_range(5, 25)}, logger);
    CHECK(on[0].to_fit);
    CHECK_FALSE(on[1].to_fit);
    CHECK(on[1].reason == "its loop edges were used (one pass on the trajectory before the loop closure)");
    CHECK(logged(logger, "passage fit: portion 2 passes its place more than once, but its blind stretches do not all lie in a range"));
    CHECK_FALSE(logged(logger, "no portion the stage fits has a stretch there"));
    // a range that only partly holds a stretch does not cover it
    CHECK_FALSE(passage_follow_loop_closure(listed, stretches, std::vector<PassageProtectedRange>{protected_range(12, 60)}, logger)[0].to_fit);
    // no range protected: neither is fitted
    const std::vector<PassagePortion> none = passage_follow_loop_closure(listed, stretches, std::vector<PassageProtectedRange>{}, logger);
    CHECK_FALSE(none[0].to_fit);
    CHECK_FALSE(none[1].to_fit);
}

TEST_CASE("passage stage: a range the loop closure protected where the stage fits nothing is warned about (design D3)")
{
    const std::vector<PassagePortion> listed{portion(1, 3.0, 9.0, false)};
    QuietLogger logger;
    const std::vector<PassagePortion> out = passage_follow_loop_closure(listed, {{10, 20}}, std::vector<PassageProtectedRange>{protected_range(5, 25)}, logger);
    CHECK_FALSE(out[0].to_fit);
    CHECK(out[0].reason == "one pass");
    CHECK(logged(logger, "the loop closure protected windows 5-25 (its portion 1), but no portion the stage fits has a stretch there"));
}

TEST_CASE("passage stage: a portion the loop closure did not protect is not fitted and nothing is written for it (design D3, D4)")
{
    auto c = corridor(1, 0.15, 14.6);
    const std::vector<Window> before = c->windows;
    SerialExecutor serial;
    QuietLogger logger;
    const std::vector<PassagePortion> followed =
        passage_follow_loop_closure({portion(1, 3.0, 26.2)}, {{5, 60}}, std::vector<PassageProtectedRange>{}, logger);
    const PassageFitPlan plan = plan_of(c->windows, followed, 28.6, MOVED, MOVE);
    const auto r = run_loop(*c, plan, short_schedule(), serial);
    REQUIRE(r->loop.error.empty());
    REQUIRE(r->loop.portions.size() == 1);
    CHECK(r->loop.portions[0].status == "not fitted");
    CHECK(r->loop.portions[0].reason == "its loop edges were used (one pass on the trajectory before the loop closure)");
    CHECK_FALSE(logged(r->logger, "the coarse stage"));
    CHECK(same_poses(c->windows, before));
}

TEST_CASE("passage stage: the report fails on the last of a published portion's tables (the pieces): the portion is stopped, its write undone, "
          "no pieces table, and its held knots leave the count (code review R57, R59)")
{
    auto c = corridor(1, 0.15, 7.6);
    const std::vector<Window> before = c->windows;
    SerialExecutor serial;
    FailingTables failing;
    failing.fail_on = "passage_pieces_p1";
    const PassageFitPlan plan = plan_of(c->windows, {portion(1, 4.0, 11.0)}, 14.6);
    const auto r = run_loop(*c, plan, short_schedule(), serial, nullptr, &failing);
    REQUIRE(r->loop.error.empty());
    REQUIRE(r->loop.portions.size() == 1);
    CHECK(r->loop.portions[0].status == "stopped");
    CHECK(r->loop.portions[0].reason == "out of memory (an allocation failed)");
    CHECK(same_track(c->windows, plan.start));
    CHECK(same_poses(c->windows, before));
    CHECK(failing.find("passage_pieces_p1") == nullptr);
    // the knots and the updates were handed before the pieces, as a fit stopped on the way hands them (design D6)
    CHECK(failing.find("passage_fit_p1") != nullptr);
    CHECK(failing.find("passage_updates_p1") != nullptr);
    // R59: the held knots the portion logged are not in the loop's count
    bool held_logged = false;
    for (const std::string &line : r->logger.lines)
        held_logged = held_logged || (line.find("passage fit: portion 1: ") != std::string::npos && line.find(" knots held by the prior along") != std::string::npos &&
                                      line.find("passage fit: portion 1: 0 of ") == std::string::npos);
    MESSAGE("the portion logged held knots: ", held_logged);
    CHECK(r->loop.held_along == 0);
}
