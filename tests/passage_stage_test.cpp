#include <doctest/doctest.h>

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
    // `shift_from` s on moved by `shift` along x (the points go with them); windows wholly inside `empty` keep no points
    struct Corridor
    {
        std::vector<Window> windows;
        MemoryPointStore points;
        Imu imu;
    };

    std::unique_ptr<Corridor> corridor(int laps, double shift, double shift_from, std::pair<double, double> empty = {0.0, 0.0}, int per_node = 300)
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

    // the plan of `portions` on the corridor: its windows as the start, one stretch along x per portion, no station views
    PassageFitPlan plan_of(const std::vector<Window> &windows, std::vector<PassagePortion> portions, double walk_end)
    {
        PassageFitPlan plan;
        for (const Window &w : windows)
            for (std::size_t k = 0; k < w.poses.size(); k++)
            {
                plan.start.t.push_back(w.timestamps[k].first);
                plan.start.R.push_back(w.poses[k].linear());
                plan.start.p.push_back(w.poses[k].translation());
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
                                  ProgressReporter *progress = nullptr)
    {
        auto r = std::make_unique<Ran>();
        r->loop = passage_fit_portions(c.windows, plan, config, c.points, c.imu, executor, r->logger, progress ? *progress : r->progress, &r->tables, {});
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

TEST_CASE("passage stage: a portion that passes its place once is not fitted, the windows bit for bit")
{
    auto c = corridor(1, 0.15, 14.6);
    const std::vector<Window> before = c->windows;
    SerialExecutor serial;
    const auto r = run_loop(*c, plan_of(c->windows, {portion(1, 3.0, 26.2, false)}, 28.6), short_schedule(), serial);
    REQUIRE(r->loop.error.empty());
    REQUIRE(r->loop.portions.size() == 1);
    CHECK(r->loop.portions[0].status == "not fitted");
    CHECK(r->loop.portions[0].reason == "one pass");
    CHECK_FALSE(logged(r->logger, "the coarse stage"));
    CHECK(same_poses(c->windows, before));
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
    const auto r = run_loop(*c, plan_of(c->windows, {portion(1, 3.0, 26.2)}, 28.6), config, serial);
    REQUIRE(r->loop.portions.size() == 1);
    CHECK(r->loop.portions[0].status == "refused");
    // 116 knots of 0.2 s over 23.2 s: 6 x 117 = 702 unknowns at least, before the gyro bias's and the offset's
    CHECK(r->loop.portions[0].reason.find(" unknowns, above passage_fit_max_unknowns 100") != std::string::npos);
    CHECK_FALSE(logged(r->logger, "the coarse stage"));
    CHECK(r->tables.find("passage_fit_p1") == nullptr);
    CHECK(same_poses(c->windows, before));
}

TEST_CASE("passage stage: an allocation that fails stops the portion (out of memory), the windows bit for bit")
{
    auto c = corridor(1, 0.15, 14.6);
    const std::vector<Window> before = c->windows;
    FailingExecutor failing;
    const auto r = run_loop(*c, plan_of(c->windows, {portion(1, 3.0, 26.2)}, 28.6), short_schedule(), failing);
    REQUIRE(r->loop.error.empty());
    REQUIRE(r->loop.portions.size() == 1);
    CHECK(r->loop.portions[0].status == "stopped");
    CHECK(r->loop.portions[0].reason == "out of memory (an allocation failed)");
    CHECK(failing.calls >= 1);
    CHECK(same_poses(c->windows, before));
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
    // the first alone, then the second from the windows it left
    auto step = corridor(2, 0.15, 14.6);
    const auto first = run_loop(*step, plan_of(step->windows, {portion(1, 3.0, 26.2), portion(2, 31.0, 54.2, false)}, 56.6), short_schedule(), serial);
    REQUIRE(first->loop.portions[0].status == "published");
    const auto second = run_loop(*step, plan_of(step->windows, {portion(1, 3.0, 26.2, false), portion(2, 31.0, 54.2)}, 56.6), short_schedule(), serial);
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
