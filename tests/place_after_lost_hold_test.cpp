// Finding the place again after a section without hold (change place-after-lost-hold): the comparison against its Python
// reference, the move over the section, and the window loop's step on made-up walks. No recorded data.

#include <doctest/doctest.h>

#include "lost_hold_step.h"
#include "memory_point_store.h"
#include "odometry_snapshot_file.h"
#include "place_after_lost_hold.h"
#include "run_odometry.h"
#include "synthetic_recording.h"
#include "window_capture_file.h"

#include <cmath>
#include <random>
#include <vector>

using synthetic::NullLogger;

namespace
{
    using Points = std::vector<Eigen::Vector3d>;
    using Posts = std::vector<Eigen::Vector2d>;

    const Posts trees = {{-4.1, 1.3}, {-2.7, -3.2}, {0.4, 4.4}, {1.9, -1.7}, {3.6, 2.2}, {5.2, -3.9}, {-5.5, -0.8}, {2.3, 5.8}};

    Posts equal_pillars()
    {
        Posts row;
        for (int k = 0; k < 19; k++)
            row.emplace_back(0.75 * k - 6.75, 2.0);
        return row;
    }

    // n points on every post, the same formula as the reference's answers below were made with
    Points seen(const Posts &posts, int first, int n, const Eigen::Vector2d &off = Eigen::Vector2d::Zero(), double size = 0.25)
    {
        Points out;
        for (const Eigen::Vector2d &post : posts)
            for (int k = first; k < first + n; k++)
            {
                const double a = 2.399963 * k, r = size + 0.02 * std::sin(1.7 * k), h = 0.618034 * k;
                out.emplace_back(post.x() + r * std::cos(a) + off.x(), post.y() + r * std::sin(a) + off.y(), 0.8 + 2.2 * (h - std::floor(h)));
            }
        return out;
    }

    void check(const PlaceAnswer &a, int points, double stays, double fits, double next, const Eigen::Vector2d &shift, PlaceVerdict verdict)
    {
        CHECK(a.points == points);
        CHECK(a.stays == doctest::Approx(stays));
        CHECK(a.fits == doctest::Approx(fits));
        CHECK(a.next_place == doctest::Approx(next));
        CHECK((a.shift - shift).norm() < 1e-9);
        CHECK(place_verdict_text(a.verdict) == place_verdict_text(verdict));
    }

    constexpr double window_s = 0.36;

    // a walk standing at the origin, 1 m above it: window i starts at i window_s and has three nodes
    struct Walk
    {
        std::vector<Window> windows;
        WindowLoopCarry carry;
        NullLogger logger;

        // the next window sees the posts, placed `off` their true place; hold: its information ratio is above the limit
        std::optional<PlaceMove> step(const Posts &posts, const Eigen::Vector2d &off, bool hold) { return step(posts, off, off, hold); }
        // the same with its first node `off` and its last `off_at_end`, most of the points at the first
        std::optional<PlaceMove> step(const Posts &posts, const Eigen::Vector2d &off, const Eigen::Vector2d &off_at_end, bool hold)
        {
            const int i = static_cast<int>(windows.size());
            Window w;
            w.poses.assign(3, Eigen::Affine3d::Identity());
            for (int k = 0; k < 3; k++)
            {
                const Eigen::Vector2d at = k == 0 ? off : off_at_end;
                w.poses[k].translation() = Eigen::Vector3d(at.x(), at.y(), 1.0);
                w.timestamps.emplace_back((i + k / 3.0) * window_s, 0.0);
            }
            w.readings = WindowReadings{};
            w.readings->information_ratio = hold ? 0.05 : 0.01;
            windows.push_back(w);
            std::vector<Point3Di> points;
            for (const Eigen::Vector3d &p : seen(posts, 3000 * i, 600))
            {
                Point3Di q{};
                q.point = p - Eigen::Vector3d(0.0, 0.0, 1.0);
                q.index_pose = points.size() < 3600 && points.size() % 4 == 3 ? 2 : 0; // six of the eight posts at the last node too
                points.push_back(q);
            }
            return follow_lost_hold(points, windows, windows.size() - 1, carry, logger);
        }
        // n of them; the first move one of them gives
        std::optional<PlaceMove> steps(int n, const Posts &posts, const Eigen::Vector2d &off, bool hold)
        {
            std::optional<PlaceMove> first;
            for (int k = 0; k < n; k++)
                if (const auto move = step(posts, off, hold); move && !first)
                    first = move;
            return first;
        }
    };

    const Posts nothing;
    const Eigen::Vector2d right(0.0, 0.0), slipped(0.06, -0.52);

    struct CountingProgress : ProgressReporter
    {
        int changes = 0;
        void stage_started(RunStage) override {}
        void progress(std::size_t, std::size_t) override {}
        void checkpoint() override {}
        void change_finished_windows(const std::function<void()> &change) override
        {
            changes++;
            change();
        }
    };
}

TEST_CASE("place after lost hold: the comparison gives the Python reference's answers")
{
    check(compare_places(seen(trees, 0, 2000), seen(trees, 5000, 2000, {0.08, 0.5})), 352, 0.0, 1.0, 0.125, {-0.05, -0.475}, PlaceVerdict::counts);
    check(compare_places(seen(trees, 0, 2000), seen(trees, 5000, 2000, {0.03, 0.0})), 352, 1.0, 1.0, 0.125, {0.025, 0.0}, PlaceVerdict::stands_right);
    check(compare_places(seen(equal_pillars(), 0, 2000), seen(equal_pillars(), 5000, 2000, {0.35, 0.0})), 861, 0.0, 1.0, 0.9512195121951219,
          {-0.35, 0.05}, PlaceVerdict::not_the_only);
    CHECK(compare_places(seen(trees, 0, 2000), seen(trees, 5000, 2000, {0.0, 2.4})).verdict == PlaceVerdict::too_few_points);
    CHECK(compare_places({}, {}).verdict == PlaceVerdict::too_few_points);
    // more points than the comparison takes: thinned evenly, as the reference does
    check(compare_places(seen(trees, 0, 6000, {0.0, 0.0}, 1.5), seen(trees, 9000, 6000, {-0.63, 0.21}, 1.5)), 1312, 0.0, 1.0, 0.22027439024390244,
          {0.6500000000000001, -0.2}, PlaceVerdict::counts);
}

TEST_CASE("place after lost hold: only points above the ground and between the ranges take part")
{
    std::vector<Eigen::Affine3d> poses(1, Eigen::Affine3d(Eigen::Translation3d(10.0, 0.0, 1.5)));
    std::vector<Point3Di> points;
    for (const Eigen::Vector3d &p : {Eigen::Vector3d(3, 0, 0), Eigen::Vector3d(3, 0, -1.4), Eigen::Vector3d(0.5, 0, 0), Eigen::Vector3d(20, 0, 0), Eigen::Vector3d(4, 0, -0.5)})
    {
        Point3Di q{};
        q.point = p;
        points.push_back(q);
    }
    points.back().index_pose = 0;
    const Points kept = points_above_ground(points, poses);
    REQUIRE(kept.size() == 2);
    CHECK((kept[0] - Eigen::Vector3d(13, 0, 1.5)).norm() < 1e-12);
    CHECK((kept[1] - Eigen::Vector3d(14, 0, 1.0)).norm() < 1e-12);
}

TEST_CASE("place after lost hold: a turn without hold, the slip found by the second window that sees the surroundings again")
{
    Walk walk;
    CHECK_FALSE(walk.steps(10, trees, right, true));
    CHECK_FALSE(walk.steps(4, nothing, slipped, false));
    walk.carry.surface_reference.push_back({{1.0, 1.0, 1.0, 0.0f}});
    walk.carry.velocity_cov.setZero();
    bool hold = false;
    SUBCASE("hold back at once") { hold = true; }
    SUBCASE("still without hold, since the map lies elsewhere") {}
    CHECK_FALSE(walk.step(trees, slipped, hold));
    const auto move = walk.step(trees, slipped, hold);
    REQUIRE(move);
    CHECK(move->first_lost == 10);
    CHECK(move->first_found == 14);
    CHECK(move->last == 15);
    CHECK((move->shift + slipped).norm() < 0.05);
    CHECK_FALSE(walk.carry.lost_hold.section);

    // the next window continues from the moved end, not the solved one, which the window keeps for the record
    CHECK((end_to_continue_from(walk.windows, 15, walk.carry).translation() - Eigen::Vector3d(slipped.x() + move->shift.x(), slipped.y() + move->shift.y(), 1.0)).norm() < 1e-12);
    CHECK((end_to_continue_from(walk.windows, 14, walk.carry).translation() - walk.windows[14].poses.back().translation()).norm() == 0.0);
    CHECK(window_before_previous(walk.windows, 16, walk.carry) == &walk.windows[14]);
    CHECK(window_before_previous(walk.windows, 17, walk.carry) == nullptr); // the ends of 15 and 16 lie on either side of the move
    // what it is matched against and how far its start speed is trusted
    CHECK(walk.carry.surface_reference.back()[0].y == doctest::Approx(1.0 + move->shift.y()));
    CHECK(walk.carry.velocity_cov(0, 0) == doctest::Approx(std::pow(move->shift.norm() / (4 * window_s), 2)));
    CHECK(walk.carry.velocity_cov(2, 2) == 0.0);

    // the path at the end: no step, right from the first window that found its place, untouched before the section
    CountingProgress progress;
    const std::vector<Window> before = walk.windows;
    apply_place_moves(walk.windows, walk.carry, progress);
    CHECK(progress.changes == 1);
    double largest = 0.0, last = 0.0;
    for (std::size_t w = 0; w < walk.windows.size(); w++)
        for (std::size_t k = 0; k < 3; k++)
        {
            const double moved = (walk.windows[w].poses[k].translation() - before[w].poses[k].translation()).norm();
            largest = std::max(largest, moved - last);
            last = moved;
            CHECK(walk.windows[w].poses[k].translation().z() == 1.0);
        }
    CHECK(largest == doctest::Approx(move->shift.norm() / 12.0));
    CHECK(last == doctest::Approx(move->shift.norm()));
    CHECK((walk.windows[9].poses[2].translation() - before[9].poses[2].translation()).norm() == 0.0);
    CHECK_FALSE(walk.windows[9].readings->place_found_again);
    CHECK(walk.windows[12].readings->place_found_again);
    std::vector<WindowRecordRow> rows(2);
    rows[0].window = 9;
    rows[1].window = 12;
    rows[0].readings = rows[1].readings = WindowReadings{};
    mark_moved_sections(rows, walk.carry);
    CHECK_FALSE(rows[0].readings->place_found_again);
    CHECK(rows[1].readings->place_found_again);
}

TEST_CASE("place after lost hold: a replay from a record whose run moved the path elsewhere is refused")
{
    // windows 0 to 5, one metre each; the recorded run moved the path at window 3, or did not
    const Eigen::Vector2d shift(0.0, -0.5);
    const auto recorded = [&](bool moved)
    {
        std::vector<WindowRecordRow> rows(6);
        for (std::size_t i = 0; i < rows.size(); i++)
        {
            const Eigen::Vector2d off = moved && i > 3 ? shift : Eigen::Vector2d::Zero();
            rows[i].window = i;
            rows[i].poses = {Eigen::Affine3d(Eigen::Translation3d(i + 0.01 + off.x(), off.y(), 0.0)), Eigen::Affine3d(Eigen::Translation3d(i + 1.0 + off.x(), off.y(), 0.0))};
            rows[i].readings = WindowReadings{};
            rows[i].readings->place_found_again = moved && i >= 1 && i <= 3;
        }
        return rows;
    };
    const PlaceMove move{1, 2, 3, shift};
    CHECK(why_moves_differ(recorded(true), 3, 6, move).empty());
    CHECK(why_moves_differ(recorded(false), 3, 6, std::nullopt).empty());
    CHECK(why_moves_differ(recorded(true), 2, 6, std::nullopt).empty()); // within the section
    const std::string only_replay = why_moves_differ(recorded(false), 3, 6, move), only_record = why_moves_differ(recorded(true), 3, 6, std::nullopt);
    CHECK(only_replay.find("window 2 or before") != std::string::npos);
    CHECK(only_record.find("window 2 or before") != std::string::npos);
    // the next window's own solve pulled it back over most of the shift: the mark still says that the path was moved
    std::vector<WindowRecordRow> pulled_back = recorded(true);
    pulled_back[4].poses.front().translation().y() = 0.2 * shift.y();
    CHECK(why_moves_differ(pulled_back, 3, 6, move).empty());
    CHECK(why_moves_differ(recorded(false), 3, 4, move).empty()); // the last window before the replay's own: it continues from the moved end
}

TEST_CASE("place after lost hold: where the path stays")
{
    Walk walk;
    CHECK_FALSE(walk.steps(10, trees, right, true));
    SUBCASE("it stands right after the section")
    {
        CHECK_FALSE(walk.steps(4, nothing, right, false));
        CHECK_FALSE(walk.step(trees, right, true));
        CHECK_FALSE(walk.carry.lost_hold.section); // over at once
    }
    SUBCASE("one window without hold is no section")
    {
        CHECK_FALSE(walk.steps(1, nothing, slipped, false));
        CHECK_FALSE(walk.steps(12, trees, slipped, true));
    }
    SUBCASE("two windows in a row that do not agree")
    {
        CHECK_FALSE(walk.steps(4, nothing, slipped, false));
        for (int k = 0; k < 6; k++)
            CHECK_FALSE(walk.step(trees, k % 2 ? slipped : Eigen::Vector2d(0.6, 0.6), true));
    }
    SUBCASE("9 s without hold are still asked about for the full 3 s")
    {
        CHECK_FALSE(walk.steps(25, nothing, slipped, false));
        CHECK_FALSE(walk.steps(6, nothing, slipped, true));
        CHECK(walk.carry.lost_hold.section); // 11 s after its start
        CHECK_FALSE(walk.steps(4, nothing, slipped, true));
        CHECK_FALSE(walk.carry.lost_hold.section);
    }
    SUBCASE("a section longer than 10 s")
    {
        CHECK_FALSE(walk.steps(30, nothing, slipped, false));
        CHECK_FALSE(walk.steps(4, trees, slipped, false));
        CHECK(walk.carry.lost_hold.section);
        CHECK_FALSE(walk.steps(4, trees, slipped, true));
        CHECK_FALSE(walk.carry.lost_hold.section);
    }
    SUBCASE("the old surroundings do not come back within 3 s")
    {
        CHECK_FALSE(walk.steps(4, nothing, slipped, false));
        CHECK_FALSE(walk.steps(10, nothing, slipped, true));
        CHECK_FALSE(walk.carry.lost_hold.section);
    }
    CHECK(walk.carry.lost_hold.moves.empty());
    CountingProgress progress;
    const std::vector<Window> before = walk.windows;
    apply_place_moves(walk.windows, walk.carry, progress);
    CHECK(progress.changes == 0);
    for (std::size_t w = 0; w < before.size(); w++)
        CHECK(walk.windows[w].poses[1].matrix() == before[w].poses[1].matrix());
}

TEST_CASE("place after lost hold: a window pulled back to its place by its own solve is not moved again")
{
    // small slips come right without the correction once the scans hold again: most of the window still lies off, its end does not
    Walk walk;
    walk.steps(10, trees, right, true);
    walk.steps(4, nothing, slipped, false);
    CHECK_FALSE(walk.step(trees, slipped, true));
    CHECK_FALSE(walk.step(trees, slipped, right, true));
    REQUIRE(walk.carry.lost_hold.section);
    const PlaceAnswer whole = *walk.carry.lost_hold.section->last;
    INFO(place_verdict_text(whole.verdict), ": stays ", whole.stays, ", fits ", whole.fits, ", next ", whole.next_place, ", shift ", whole.shift.x(), " ", whole.shift.y());
    CHECK(whole.verdict == PlaceVerdict::counts); // the whole window alone would have moved the path
    REQUIRE(walk.carry.lost_hold.section->end_told);
    CHECK(*walk.carry.lost_hold.section->end_told != PlaceVerdict::counts); // its end said no, for the log
    CHECK_FALSE(walk.steps(3, trees, right, true));
    CHECK(walk.carry.lost_hold.moves.empty());
    CHECK_FALSE(walk.carry.lost_hold.section);
}

TEST_CASE("place after lost hold: equal pillars move nothing")
{
    Walk walk;
    CHECK_FALSE(walk.steps(10, equal_pillars(), right, true));
    CHECK_FALSE(walk.steps(4, nothing, {0.35, 0.0}, false));
    CHECK_FALSE(walk.steps(12, equal_pillars(), {0.35, 0.0}, true));
}

TEST_CASE("place after lost hold: a window capture's replay is refused with it on")
{
    OdometryConfig c;
    c.use_place_after_lost_hold = true;
    CHECK(capture_replay_refusal(WindowCapture{}, odometry_settings_hash(c), c).find("--replay-from") != std::string::npos);
}

namespace
{
    struct NoPreview : PreviewSink
    {
        void calibration_validation(const std::vector<Point3Di> &, std::size_t, Logger &) override {}
        void window_cloud(std::size_t, const std::vector<Eigen::Vector3d> &, const std::vector<unsigned short> &, const std::vector<double> &) override {}
        std::string location() const override { return "none"; }
    };

    // Standing among the trees; for four windows only the ground is seen, and meanwhile the walker steps 0.6 m aside,
    // which nothing tells the odometry. Then the trees are back. The ground lies inside a cell of the map, not on a boundary.
    constexpr int first_lost = 14, first_back = 18, windows_of_walk = 30, nodes = 6;
    const Eigen::Vector3d stands(0.025, 0.025, 1.3), stands_after = stands + Eigen::Vector3d(0.1, -0.6, 0.0);

    std::vector<Window> walk_aside(bool find_the_place)
    {
        OdometryConfig config;
        config.nr_iter = 10;
        config.real_time_threshold_seconds = 1000.0; // the time limit must not end a window here
        config.in_out_params_indoor.resolution_X = config.in_out_params_indoor.resolution_Y = config.in_out_params_indoor.resolution_Z = 0.3;
        config.use_exact_ndt_bucket_statistics = true; // as shipped: a plane then holds only across itself
        config.use_place_after_lost_hold = find_the_place;

        std::mt19937 engine(7);
        const auto uniform = [&](double from, double to) { return from + (to - from) * (engine() / 4294967296.0); };
        std::vector<Window> windows;
        MemoryPointStore store;
        OdometryState state;
        state.m_g = Eigen::Translation3d(stands) * Eigen::Affine3d::Identity();
        for (int w = 0; w < windows_of_walk; w++)
        {
            const Eigen::Vector3d at = w < first_back ? stands : stands_after;
            const bool lost = w >= first_lost && w < first_back;
            Window window;
            std::vector<Point3Di> points;
            const auto add = [&](const Eigen::Vector3d &world, int node) {
                Point3Di p{};
                p.point = world - at;
                p.timestamp = (w + (node + 0.5) / nodes) * window_s;
                p.index_pose = node;
                points.push_back(p);
            };
            for (int k = 0; k < nodes; k++)
            {
                const double t = (w + k / static_cast<double>(nodes)) * window_s;
                window.poses.push_back(state.m_g);
                window.timestamps.emplace_back(t, t);
                for (int n = 0; n < 200; n++)
                    add({uniform(-6, 6), uniform(-6, 6), 0.1 + uniform(-0.005, 0.005)}, k);
                if (!lost)
                    for (const Eigen::Vector2d &tree : trees)
                        for (int n = 0; n < 40; n++)
                        {
                            const double a = uniform(0, 6.283185), r = 0.25 + uniform(-0.005, 0.005);
                            add({tree.x() + r * std::cos(a), tree.y() + r * std::sin(a), uniform(0.2, 3.0)}, k);
                        }
            }
            window.motion_model_poses = window.poses;
            store.save(PointSet::WindowIntermediate, w, points);
            if (w == 0)
                state.initial_points = points;
            windows.push_back(std::move(window));
        }
        NoPreview preview;
        CountingProgress progress;
        NullLogger logger;
        double ts_failure = 0.0;
        REQUIRE(optimize_windows(windows, config, state, ts_failure, false, store, preview, logger, progress));
        return windows;
    }

    double off_by(const Window &w, const Eigen::Vector3d &truth) { return (w.poses.back().translation() - truth).head<2>().norm(); }
}

TEST_CASE("place after lost hold: a whole run's windows stand where the walker stood after the section, and the section is marked")
{
    const std::vector<Window> without = walk_aside(false), with = walk_aside(true);
    for (int w = first_lost; w < first_back; w++) // else the walk is no case for the rule
    {
        CAPTURE(w);
        REQUIRE(without[w].readings);
        REQUIRE(without[w].readings->information_ratio < lost_hold_information_ratio);
    }
    CHECK(off_by(without.back(), stands_after) > 0.4); // the matching alone does not find back
    CHECK(off_by(with[first_lost - 1], stands) < 0.05);
    for (int w = first_back + 1; w < windows_of_walk; w++)
    {
        CAPTURE(w);
        CHECK(off_by(with[w], stands_after) < 0.10);
    }
    for (int w = 0; w < windows_of_walk; w++)
    {
        CAPTURE(w);
        REQUIRE(with[w].readings);
        CHECK_FALSE(without[w].readings->place_found_again);
        if (w >= first_lost && w < first_back)
            CHECK(with[w].readings->place_found_again);
    }
}
