#include <doctest/doctest.h>

#include "revisit_carry.h"
#include "revisit_fit.h"
#include "revisit_witness.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <limits>
#include <optional>
#include <cmath>
#include <functional>
#include <random>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

// The revisit fit (change passage-fit-stage, task 5.5) on made-up passages. Each case names the case of
// tests/test_revisit_fit.py it carries over. The scenes are drawn with this file's own random numbers, and the fit
// runs as the chain runs it (no coarse tie, no free-space round, which the Python's tests have on), so the limits the
// Python asserts hold, not its values. The whole fits take tens of seconds: those cases are doctest::skip (run them
// with -tc="revisit fit*" --no-skip).

namespace
{
    constexpr double PI = 3.141592653589793;
    const Eigen::Vector3d OFF_GRID(0.037, 0.053, 0.071);

    // the Python tests' RULE: 0.2 m voxels, 3 updates per level
    RevisitRule test_rule()
    {
        RevisitRule r;
        r.voxel_m = 0.2;
        r.max_iterations = 3;
        return r;
    }

    class QuietLogger : public Logger
    {
    public:
        void write(LogLevel, std::string_view message) override { text += std::string(message) + "\n"; }
        std::string text;
    };

    struct Visit
    {
        double t0, t1, x0, x1;
    };
    const std::vector<Visit> OUT_AND_BACK{{0.0, 5.0, 0.0, 5.0}, {20.0, 25.0, 5.0, 0.0}};

    std::vector<std::pair<double, double>> ranges_of(const std::vector<Visit> &visits)
    {
        std::vector<std::pair<double, double>> r;
        for (const Visit &v : visits)
            r.emplace_back(v.t0, v.t1);
        return r;
    }

    struct SceneOptions
    {
        double width = 1.2, height = 2.0, step_h = 0.3, bumps = 0.0, rate = 100.0, reach = 2.0, noise = 0.004, spacing = 2.5;
        bool step = false, pilasters = false, turn = false;
        double step_x = 0.0;
        int per_node = 400;
    };

    struct Scene
    {
        RevisitTrack truth;
        std::vector<std::int32_t> node;
        std::vector<Eigen::Vector3d> xyz;
        std::vector<double> t;
    };

    // passage() of the Python test: a passage along x, a sensor walked through it 1.2 m above the ground, the points of
    // the ground (a step, bumps), ceiling, walls, the step's riser and pilasters every `spacing` where the sensor is
    Scene passage(std::uint64_t seed, const std::vector<Visit> &visits, const SceneOptions &o)
    {
        std::mt19937_64 rng(seed);
        std::uniform_real_distribution<double> unit(0.0, 1.0);
        std::normal_distribution<double> gauss(0.0, o.noise);
        Scene s;
        std::vector<double> px;
        std::vector<int> visit;
        bool back = false;
        std::vector<bool> heading;
        for (std::size_t k = 0; k < visits.size(); k++)
        {
            const Visit &v = visits[k];
            back = v.x1 == v.x0 ? back : v.x1 < v.x0;
            heading.push_back(back);
            for (double t = v.t0; t < v.t1 - 1e-12; t += 1.0 / o.rate)
            {
                s.truth.t.push_back(t);
                px.push_back(v.x0 + (v.x1 - v.x0) * (t - v.t0) / (v.t1 - v.t0));
                visit.push_back(static_cast<int>(k));
            }
        }
        const std::size_t N = s.truth.t.size();
        const Eigen::Matrix3d turned = Eigen::AngleAxisd(PI, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        for (std::size_t k = 0; k < N; k++)
        {
            s.truth.R.push_back(o.turn && heading[static_cast<std::size_t>(visit[k])] ? turned : Eigen::Matrix3d::Identity());
            s.truth.p.emplace_back(px[k], 0.0, 1.2);
        }
        const auto ground = [&](double x, double y)
        {
            const double z = o.step && x >= o.step_x ? o.step_h : 0.0;
            return z + o.bumps * (std::sin(2 * PI * x / 1.1 + 0.3) + 0.5 * std::sin(2 * PI * y / 0.9 + 1.0) + std::sin(2 * PI * (x + y) / 1.7)) / 2.5;
        };
        const std::vector<double> area{2 * o.reach * o.width, 2 * o.reach * o.width, 2 * o.reach * o.height, 2 * o.reach * o.height,
                                       o.step ? o.width * o.step_h : 0.0, o.pilasters ? 4 * 0.25 * o.height * (2 * o.reach / o.spacing) : 0.0};
        std::discrete_distribution<int> which(area.begin(), area.end());
        for (std::size_t k = 0; k < N; k++)
        {
            const double sx = px[k];
            for (int i = 0; i < o.per_node; i++)
            {
                const int w = which(rng);
                const double x = sx + (2 * unit(rng) - 1) * o.reach, y = (unit(rng) - 0.5) * o.width, z = unit(rng) * o.height;
                Eigen::Vector3d W;
                bool keep = true;
                if (w == 0)
                {
                    W = Eigen::Vector3d(x, y, ground(x, y));
                    if (o.step && sx >= o.step_x && x < o.step_x)
                        keep = 1.2 - 1.2 * (sx - o.step_x) / std::max(sx - x, 1e-9) >= o.step_h;
                }
                else if (w == 1)
                    W = Eigen::Vector3d(x, y, o.height + (o.step ? o.step_h : 0.0));
                else if (w == 2 || w == 3)
                {
                    const double yy = w == 2 ? o.width / 2 : -o.width / 2;
                    W = Eigen::Vector3d(x, yy, z + ground(x, yy));
                }
                else if (w == 4)
                {
                    W = Eigen::Vector3d(o.step_x, y, unit(rng) * o.step_h);
                    keep = sx < o.step_x && std::abs(sx - o.step_x) < o.reach;
                }
                else
                {
                    const double base = std::nearbyint(x / o.spacing) * o.spacing;
                    const bool backface = unit(rng) < 0.5;
                    const double fx = base + (backface ? 0.15 : 0.0);
                    const double side = unit(rng) < 0.5 ? 1.0 : -1.0;
                    W = Eigen::Vector3d(fx, side * (o.width / 2 - unit(rng) * 0.25), z);
                    keep = (backface ? sx > fx : sx < fx) && std::abs(sx - fx) < o.reach;
                }
                W += Eigen::Vector3d(gauss(rng), gauss(rng), gauss(rng));
                if (!keep)
                    continue;
                s.node.push_back(static_cast<std::int32_t>(k));
                s.xyz.push_back(s.truth.R[k].transpose() * (W - s.truth.p[k]));
                s.t.push_back(s.truth.t[k] + unit(rng) / o.rate);
            }
        }
        for (Eigen::Vector3d &p : s.truth.p)
            p += OFF_GRID; // the points go with the poses: the whole scene lies off the voxel grid
        return s;
    }

    // the track with its poses between t0 and t1 displaced by `shift` (the planted error: the points go with them)
    RevisitTrack moved(const RevisitTrack &track, const Eigen::Vector3d &shift, double t0, double t1)
    {
        RevisitTrack out = track;
        for (std::size_t k = 0; k < out.t.size(); k++)
            if (out.t[k] >= t0 && out.t[k] < t1)
                out.p[k] += shift;
        return out;
    }

    // inertial_of of the Python test: the gyro of the turn between nodes, the specific force of the true motion in g
    RevisitInertial inertial_of(const RevisitTrack &track)
    {
        const std::size_t n = track.t.size();
        RevisitInertial in;
        in.gyro.assign(n, Eigen::Vector3d::Zero());
        in.acc.assign(n, Eigen::Vector3d::Zero());
        std::vector<Eigen::Vector3d> v(n - 1), jump(n, Eigen::Vector3d::Zero()), acc(n, Eigen::Vector3d::Zero());
        std::vector<double> dt(n - 1);
        for (std::size_t k = 0; k + 1 < n; k++)
        {
            dt[k] = track.t[k + 1] - track.t[k];
            v[k] = (track.p[k + 1] - track.p[k]) / dt[k];
        }
        for (std::size_t k = 1; k + 1 < n; k++)
            if (dt[k - 1] <= 0.05 && dt[k] <= 0.05)
                jump[k] = v[k] - v[k - 1];
        for (std::size_t k = 0; k + 1 < n; k++)
            acc[k] = 0.5 * (jump[k] + jump[k + 1]) / dt[k];
        for (std::size_t k = 0; k + 1 < n; k++)
            if (dt[k] <= 0.05)
                in.gyro[k + 1] += revisit_rot_log(track.R[k].transpose() * track.R[k + 1]) / dt[k];
        for (std::size_t k = 0; k < n; k++)
            in.acc[k] = track.R[k].transpose() * (acc[k] + Eigen::Vector3d(0.0, 0.0, REVISIT_GRAVITY)) / REVISIT_GRAVITY;
        in.unit = REVISIT_GRAVITY / revisit_rest_size(in.acc);
        return in;
    }

    RevisitFitResult run_fit(const Scene &s, const RevisitTrack &start, const RevisitRule &rule, const RevisitInertial *inertial,
                             const std::vector<Visit> &visits, const RevisitParallelFor &parallel, RevisitFitOptions options = {})
    {
        RevisitFitInputs in;
        in.start = start;
        in.node = &s.node;
        in.xyz = &s.xyz;
        in.t = &s.t;
        in.ranges = ranges_of(visits);
        in.inertial = inertial;
        QuietLogger logger;
        return revisit_fit(in, rule, options, parallel, logger);
    }

    // a ParallelFor on threads: indices handed out from the end, so the order differs from the serial one
    RevisitParallelFor threads()
    {
        return [](std::size_t n, const std::function<void(std::size_t)> &body)
        {
            std::vector<std::thread> pool;
            const std::size_t T = 4;
            for (std::size_t k = 0; k < T; k++)
                pool.emplace_back([&, k]
                                  {
                                      for (std::size_t i = n; i-- > 0;)
                                          if (i % T == k)
                                              body(i);
                                  });
            for (std::thread &th : pool)
                th.join();
        };
    }

    // errors of the Python test: the largest position error with the mean offset removed inside the knots [m], the
    // largest rotation error [deg]
    std::pair<double, double> errors(const RevisitFitResult &res, const RevisitTrack &truth)
    {
        std::vector<std::size_t> in;
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (std::size_t k = 0; k < truth.t.size(); k++)
            if (truth.t[k] >= res.knots.time.front() && truth.t[k] <= res.knots.time.back())
            {
                in.push_back(k);
                mean += res.pose.p[k] - truth.p[k];
            }
        mean /= static_cast<double>(in.size());
        double pos = 0.0, rot = 0.0;
        for (const std::size_t k : in)
        {
            pos = std::max(pos, (res.pose.p[k] - truth.p[k] - mean).norm());
            rot = std::max(rot, revisit_rot_log(res.pose.R[k] * truth.R[k].transpose()).norm() * 180.0 / PI);
        }
        return {pos, rot};
    }
} // namespace

TEST_CASE("revisit fit: without the local cap one divisor for all (LocalCap.test_without_the_setting_one_divisor_for_all)")
{
    const RevisitKnots knots = revisit_knots({{10.0, 20.0}}, 0.2);
    std::vector<Eigen::Vector3d> du(static_cast<std::size_t>(knots.K()), Eigen::Vector3d::Constant(0.01)), dth(du.size(), Eigen::Vector3d::Zero());
    const auto at = [&](double t)
    {
        std::size_t q = 0;
        for (std::size_t k = 0; k < knots.time.size(); k++)
            if (std::abs(knots.time[k] - t) < std::abs(knots.time[q] - t))
                q = k;
        return q;
    };
    du[at(12.0)] = Eigen::Vector3d(0.4, 0.0, 0.0);
    du[at(18.0)] = Eigen::Vector3d(0.0, 0.08, 0.0);
    const Eigen::VectorXd d = revisit_cap_scales(knots, du, dth, 0.1, RevisitRule{});
    for (int q = 0; q < d.size(); q++)
        CHECK(d[q] == doctest::Approx(4.0).epsilon(1e-12));

    SUBCASE("per knot: no knot beyond the cap, far knots untouched (LocalCap.test_per_knot_no_knot_beyond_the_cap_and_far_knots_untouched)")
    {
        RevisitRule rule;
        rule.local_cap_s = 1.0;
        const Eigen::VectorXd e = revisit_cap_scales(knots, du, dth, 0.1, rule);
        CHECK(e[static_cast<int>(at(12.0))] == doctest::Approx(4.0));
        CHECK(e[static_cast<int>(at(18.0))] == doctest::Approx(1.0));
        for (int q = 0; q < e.size(); q++)
        {
            const double t = knots.time[static_cast<std::size_t>(q)];
            CHECK(du[static_cast<std::size_t>(q)].cwiseAbs().maxCoeff() / e[q] <= 0.1 + 1e-12);
            if (std::abs(t - 12.0) >= 1.0 - 1e-9)
                CHECK(e[q] == doctest::Approx(1.0));
            else
                CHECK(e[q] == doctest::Approx(1.0 + 3.0 * (1.0 - std::abs(t - 12.0))).epsilon(1e-9));
        }
    }
}

TEST_CASE("revisit fit: a rotation beyond 3 deg counts and chains do not mix (LocalCap.test_a_rotation_beyond_3_deg_counts_and_chains_do_not_mix)")
{
    const RevisitKnots knots = revisit_knots({{10.0, 11.0}, {12.0, 13.0}}, 0.2);
    std::vector<Eigen::Vector3d> du(static_cast<std::size_t>(knots.K()), Eigen::Vector3d::Zero()), dth = du;
    int last = 0;
    for (int q = 0; q < knots.K(); q++)
        if (knots.chain[static_cast<std::size_t>(q)] == 0)
            last = q;
    dth[static_cast<std::size_t>(last)].z() = 6.0 * PI / 180.0;
    RevisitRule rule;
    rule.local_cap_s = 5.0;
    const Eigen::VectorXd d = revisit_cap_scales(knots, du, dth, 0.1, rule);
    CHECK(d[last] == doctest::Approx(2.0));
    for (int q = 0; q < knots.K(); q++)
        if (knots.chain[static_cast<std::size_t>(q)] == 1)
            CHECK(d[q] == 1.0);
}

TEST_CASE("revisit fit: a reversing update is shortened (Fit.test_a_reversing_update_is_shortened)")
{
    const std::vector<double> a{1.0, 0.0}, minus{-1.0, 0.0}, twice{2.0, 0.0}, across{0.0, 1.0};
    CHECK(revisit_step_factor(1.0, {}, a) == 1.0);
    CHECK(revisit_step_factor(1.0, a, minus) == 0.5);
    CHECK(revisit_step_factor(0.5, minus, a) == 0.25);
    CHECK(revisit_step_factor(0.25, a, twice) == 0.5);
    CHECK(revisit_step_factor(0.5, a, across) == 1.0);
    CHECK(revisit_step_factor(1.0, a, a) == 1.0);
}

TEST_CASE("revisit fit: a last direction of another length is refused, not read beyond its end (code review R47)")
{
    CHECK_THROWS_AS(revisit_step_factor(1.0, {1.0}, {1.0, 0.0}), std::invalid_argument);
    CHECK_THROWS_AS(revisit_step_factor(1.0, {1.0, 0.0, 0.0}, {1.0, 0.0}), std::invalid_argument);
}

TEST_CASE("revisit fit: the moves are read per stretch by hand (Fit.test_the_moves_are_read_per_stretch_by_hand, its verdicts)")
{
    // two stretches of 2 s: one moved back and forth by 1 cm, one by 1 cm twice the same way; the rest at rest
    const RevisitKnots knots = revisit_knots({{0.0, 5.9}}, 0.2);
    const std::size_t K = static_cast<std::size_t>(knots.K());
    std::vector<Eigen::Vector3d> travel(K, Eigen::Vector3d::UnitX());
    std::vector<std::vector<std::array<float, 6>>> applied(2, std::vector<std::array<float, 6>>(K, std::array<float, 6>{}));
    applied[0][3][0] = 0.01f;
    applied[1][3][0] = -0.01f;
    applied[0][13][0] = 0.01f;
    applied[1][13][0] = 0.01f;
    RevisitRule rule;
    const std::vector<RevisitStretchMove> st = revisit_stretch_reading(knots, travel, applied, rule);
    REQUIRE(st.size() == 4);
    CHECK(st[0].verdict == "back and forth");
    CHECK(st[0].path_m == doctest::Approx(0.02).epsilon(1e-6));
    CHECK(st[0].net_m == doctest::Approx(0.0).epsilon(1e-9));
    CHECK(st[1].verdict == "still moving");
    CHECK(st[1].along_m == doctest::Approx(0.02).epsilon(1e-6));
    CHECK(st[2].verdict == "at rest");
    CHECK(st[0].updates == 2);
}

TEST_CASE("revisit fit: one thread and many give an update's normal matrix, step and poses bit for bit (design D4; the spec's \"One thread and many\")")
{
    SceneOptions o;
    o.pilasters = true;
    o.step = true;
    o.step_x = 3.6;
    o.bumps = 0.02;
    o.per_node = 300;
    const Scene s = passage(31, OUT_AND_BACK, o);
    const RevisitTrack start = moved(s.truth, Eigen::Vector3d(0.05, 0.02, 0.04), 20.0, 25.0);
    const RevisitInertial inertial = inertial_of(s.truth);
    RevisitFitOptions opt;
    opt.one_update = true;
    const RevisitRule rule = test_rule();
    const RevisitFitResult a = run_fit(s, start, rule, &inertial, OUT_AND_BACK, revisit_serial(), opt);
    const RevisitFitResult b = run_fit(s, start, rule, &inertial, OUT_AND_BACK, threads(), opt);
    CAPTURE(a.stopped);
    REQUIRE(a.stopped.empty());
    REQUIRE(a.one.has_value());
    REQUIRE(b.one.has_value());
    CHECK(a.one->pair_d == b.one->pair_d);
    for (std::size_t p = 0; p < a.one->parts.size(); p++)
    {
        CAPTURE(p);
        CHECK(a.one->parts[p].dense() == b.one->parts[p].dense());
        CHECK(a.one->gradients[p] == b.one->gradients[p]);
    }
    CHECK(a.one->delta == b.one->delta);
    CHECK(a.one->step == b.one->step);

    // and a whole level-1 update applied: the same corrections bit for bit
    RevisitRule one_level = rule;
    one_level.max_iterations = 1;
    RevisitFitOptions first;
    first.last_level = 1;
    const RevisitFitResult c = run_fit(s, start, one_level, &inertial, OUT_AND_BACK, revisit_serial(), first);
    const RevisitFitResult d = run_fit(s, start, one_level, &inertial, OUT_AND_BACK, threads(), first);
    REQUIRE(c.stopped.empty());
    CHECK(c.theta == d.theta);
    CHECK(c.u == d.u);
    CHECK(c.pose.p == d.pose.p);
}

TEST_CASE("revisit fit: a start beyond the gate stops the fit (Fit.test_a_start_beyond_the_gate_stops_the_fit)")
{
    SceneOptions o;
    o.pilasters = true;
    o.step = true;
    o.step_x = 3.6;
    o.bumps = 0.02;
    o.per_node = 300;
    const Scene s = passage(12, OUT_AND_BACK, o);
    const RevisitFitResult res = run_fit(s, moved(s.truth, Eigen::Vector3d(0.0, 0.0, 2.5), 20.0, 25.0), test_rule(), nullptr, OUT_AND_BACK, revisit_serial());
    CAPTURE(res.stopped);
    CHECK(res.stopped.find("too far off") != std::string::npos);
}

TEST_CASE("revisit fit: a featureless tube keeps along at the prior and says so (Fit.test_a_featureless_tube_keeps_along_at_the_prior_and_says_so)" *
          doctest::skip())
{
    SceneOptions o;
    o.per_node = 300;
    const Scene s = passage(17, OUT_AND_BACK, o);
    const RevisitFitResult res = run_fit(s, moved(s.truth, Eigen::Vector3d(0.3, 0.0, 0.3), 20.0, 25.0), test_rule(), nullptr, OUT_AND_BACK, revisit_serial());
    REQUIRE(res.stopped.empty());
    double along = 0.0, height = 0.0, sigma_along = 1e300, sigma_up = 0.0;
    bool weak_along = true, weak_up = false;
    for (std::size_t q = 0; q < res.knots.time.size(); q++)
        if (res.knots.time[q] >= 20.0)
        {
            along = std::max(along, std::abs(res.u[q].x()));
            height = std::max(height, std::abs(res.u[q].z() + 0.3));
            sigma_along = std::min(sigma_along, res.sigma[q][1]);
            sigma_up = std::max(sigma_up, res.sigma[q][0]);
            weak_along = weak_along && res.weak[q][1];
            weak_up = weak_up || res.weak[q][0];
        }
    CHECK(along < 0.03);  // along: not moved, nothing holds it
    CHECK(height < 0.03); // the height is still recovered
    CHECK(sigma_along > 10.0 * sigma_up);
    CHECK(weak_along);
    CHECK_FALSE(weak_up); // vertical: held by the patches
}

TEST_CASE("revisit fit: errors planted on both visits are recovered (Fit.test_errors_planted_on_both_visits_are_recovered)" * doctest::skip())
{
    SceneOptions o;
    o.pilasters = true;
    o.step = true;
    o.step_x = 3.6;
    o.bumps = 0.02;
    o.per_node = 300;
    o.turn = true;
    const Scene s = passage(11, OUT_AND_BACK, o);
    RevisitTrack start = s.truth;
    for (std::size_t k = 0; k < start.t.size(); k++)
    {
        const double t = start.t[k];
        if (t < 20.0)
            start.p[k].z() += 0.02 * t; // the first visit drifts up by 0.1 m
        else
        {
            start.p[k] += Eigen::Vector3d(0.30, 0.15, 0.3 + 0.04 * (t - 20.0));
            start.R[k] = revisit_rot_exp(Eigen::Vector3d(0.0, PI / 180.0, 0.0)) * start.R[k];
        }
    }
    const RevisitInertial inertial = inertial_of(s.truth);
    const RevisitFitResult res = run_fit(s, start, test_rule(), &inertial, OUT_AND_BACK, revisit_serial());
    REQUIRE(res.stopped.empty());
    const auto [pos, rot] = errors(res, s.truth);
    CHECK(pos < 0.03);
    CHECK(rot < 0.3);
}

// ---- the carry and the witness (task 5.7) ------------------------------------------------------------------------------


TEST_CASE("revisit carry: the walk beyond keeps its shape and the pose across each end is the start's (WalkBeyond.test_the_walk_beyond_keeps_its_shape_"
          "and_the_pose_across_each_end_is_the_starts, on a made-up correction)")
{
    // a walk 0-48 s, turning slowly; inside the range 10-35 s a correction that grows with time (shift and turn), as a fit
    // leaves it; the walk before and after carried with the handle of 10 s
    RevisitTrack start;
    for (double t = 0.0; t < 48.0; t += 0.01)
    {
        start.t.push_back(t);
        start.R.push_back(revisit_rot_exp(Eigen::Vector3d(0.0, 0.0, 0.02 * t)));
        start.p.emplace_back(0.5 * t, 0.1 * std::sin(t), 1.2);
    }
    const std::vector<std::pair<double, double>> ranges{{10.0, 35.0}};
    const RevisitKnots knots = revisit_knots(ranges, 0.2);
    std::vector<Eigen::Vector3d> theta, u;
    for (const double tq : knots.time)
    {
        theta.emplace_back(0.001 * (tq - 10.0), 0.0005, 0.002 * (tq - 20.0));
        u.emplace_back(0.01 * (tq - 10.0), -0.02, 0.003 * tq);
    }
    const RevisitTrack fitted = revisit_corrected(start, knots, theta, u, ranges);
    RevisitRule rule;
    rule.end_handle_s = 10.0;
    std::vector<RevisitPiece> pieces;
    QuietLogger logger;
    std::string why;
    const RevisitTrack P = revisit_written_pose(start, fitted, knots, ranges, rule, pieces, logger, why);
    REQUIRE(why.empty());
    const std::vector<std::size_t> idx = revisit_corrected_nodes(start, knots, ranges);
    REQUIRE(pieces.size() == 2);
    CHECK(pieces[0].side == "before");
    CHECK(pieces[1].side == "after");
    const auto M = [](const RevisitTrack &X, std::size_t k)
    {
        Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
        m.block<3, 3>(0, 0) = X.R[k];
        m.block<3, 1>(0, 3) = X.p[k];
        return m;
    };
    const std::size_t b0 = 0, b1 = idx.front() - 1, a0 = idx.back() + 1, a1 = start.t.size() - 1;
    for (const auto &[from, to] : {std::pair<std::size_t, std::size_t>{b0, b1}, {a0, a1}})
        for (std::size_t k = from; k <= to; k += 50)
            CHECK(((M(P, from).inverse() * M(P, k)) - (M(start, from).inverse() * M(start, k))).cwiseAbs().maxCoeff() < 1e-9);
    for (const auto &[a, b] : {std::pair<std::size_t, std::size_t>{b1, idx.front()}, {idx.back(), a0}})
        CHECK(((M(P, a).inverse() * M(P, b)) - (M(start, a).inverse() * M(start, b))).cwiseAbs().maxCoeff() < 1e-9);
    for (const RevisitPiece &p : pieces)
        for (const double v : p.across)
            CHECK(std::abs(v) < 1e-6);
    CHECK((P.p[a1] - start.p[a1]).norm() > 0.2); // the walk after the range did move
}

namespace
{
    // facing_pairs of the Python test: n pairs facing x (5 % scatter), spread over `voxels` voxels, each with its own error
    void facing_pairs(std::uint64_t seed, int voxels, std::vector<Eigen::Vector3d> &normals, std::vector<double> &d,
                      std::vector<std::array<std::int64_t, 3>> &cluster, int n = 400, double error_m = 0.03, double move_m = 0.02)
    {
        std::mt19937_64 rng(seed);
        std::normal_distribution<double> g(0.0, 1.0);
        std::vector<double> ve(static_cast<std::size_t>(voxels));
        for (double &e : ve)
            e = error_m * g(rng);
        const int per = (n + voxels - 1) / voxels;
        for (int i = 0; i < n; i++)
        {
            Eigen::Vector3d nm = Eigen::Vector3d(1.0, 0.0, 0.0) + 0.05 * Eigen::Vector3d(g(rng), g(rng), g(rng));
            nm.normalize();
            const int v = i / per;
            normals.push_back(nm);
            d.push_back(move_m * nm.x() + ve[static_cast<std::size_t>(v)] + 0.005 * g(rng));
            cluster.push_back({v, 0, 0});
        }
    }
} // namespace

TEST_CASE("revisit witness: pairs from one or two voxels read not measured (WitnessSigma.test_pairs_from_one_or_two_voxels_read_not_measured)")
{
    const RevisitRule rule = test_rule();
    for (const int voxels : {1, 2, rule.min_voxels - 1})
    {
        std::vector<Eigen::Vector3d> normals;
        std::vector<double> d;
        std::vector<std::array<std::int64_t, 3>> cluster;
        facing_pairs(60 + static_cast<std::uint64_t>(voxels), voxels, normals, d, cluster);
        const auto [comp, sigma] = revisit_class_displacement(normals, d, Eigen::Matrix3d::Identity(), cluster, rule);
        CAPTURE(voxels);
        CHECK(std::isnan(comp[0]));
        CHECK(std::isnan(sigma[0]));
    }
    std::vector<Eigen::Vector3d> normals;
    std::vector<double> d;
    std::vector<std::array<std::int64_t, 3>> cluster;
    facing_pairs(70, rule.min_voxels, normals, d, cluster);
    const auto [comp, sigma] = revisit_class_displacement(normals, d, Eigen::Matrix3d::Identity(), cluster, rule);
    CHECK(std::isfinite(comp[0]));
    CHECK(sigma[0] > 0.0);
}

TEST_CASE("revisit witness: the small-sample factor on a known case (WitnessSigma.test_the_small_sample_factor_on_a_known_case)")
{
    std::vector<Eigen::Vector3d> normals(10, Eigen::Vector3d::UnitX());
    std::vector<double> d;
    std::vector<std::array<std::int64_t, 3>> cluster;
    const double mean[5] = {-0.002, -0.001, 0.0, 0.001, 0.002};
    for (int v = 0; v < 5; v++)
        for (const double e : {-0.0005, 0.0005})
        {
            d.push_back(0.003 + mean[v] + e);
            cluster.push_back({v, 0, 0});
        }
    const auto [comp, sigma] = revisit_class_displacement(normals, d, Eigen::Matrix3d::Identity(), cluster, test_rule());
    CHECK(comp[0] == doctest::Approx(0.003).epsilon(1e-12));
    CHECK(sigma[0] == doctest::Approx(std::sqrt(5.0 / 4.0 * 40.0e-6) / 10.0).epsilon(1e-12));
    CHECK((std::isnan(comp[1]) && std::isnan(comp[2]) && std::isnan(sigma[1]) && std::isnan(sigma[2])));
}

namespace
{
    RevisitBetween between_of(const Scene &s, const RevisitTrack &track, const std::vector<std::pair<double, double>> &ranges)
    {
        const RevisitRule rule = test_rule();
        const RevisitPlacedPoints placed = revisit_place(track, s.node, s.xyz, s.t);
        const RevisitPatches P = revisit_form_patches(placed, rule, rule.voxel_m);
        return revisit_between_ranges(P, revisit_travel(track.t, track.p), ranges, rule, revisit_serial());
    }
} // namespace

TEST_CASE("revisit witness: the later side planted off along reads its displacement (BetweenRanges.test_the_later_side_planted_off_along_reads_its_"
          "displacement)")
{
    SceneOptions o;
    o.pilasters = true;
    o.step = true;
    o.step_x = 2.6;
    const Scene s = passage(51, OUT_AND_BACK, o);
    const RevisitBetween b = between_of(s, moved(s.truth, Eigen::Vector3d(0.10, 0.0, 0.0), 20.0, 25.0), ranges_of(OUT_AND_BACK));
    const RevisitRule rule = test_rule();
    CHECK(std::min({b.count[0], b.count[1], b.count[2]}) >= rule.min_pairs);
    CHECK(std::abs(b.comp[1] - 0.10) <= 2.0 * b.sigma[1]);
    CHECK(std::abs(b.comp[0]) <= std::max(2.0 * b.sigma[0], 0.001));
    CHECK(std::abs(b.comp[2]) <= std::max(2.0 * b.sigma[2], 0.001));
    CHECK(b.voxels[1] >= rule.min_voxels);
}

TEST_CASE("revisit witness: no surface facing along is not measured and the others are given (BetweenRanges.test_no_surface_facing_along_is_not_"
          "measured_and_the_others_are_given)")
{
    const Scene s = passage(53, OUT_AND_BACK, SceneOptions{});
    const RevisitBetween b = between_of(s, moved(s.truth, Eigen::Vector3d(0.10, 0.0, 0.05), 20.0, 25.0), ranges_of(OUT_AND_BACK));
    CHECK((std::isnan(b.comp[1]) && std::isnan(b.sigma[1])));
    CHECK(std::abs(b.comp[0] - 0.05) <= std::max(3.0 * b.sigma[0], 0.005));
    CHECK((std::isfinite(b.comp[2]) && std::isfinite(b.sigma[2])));
}

namespace
{
    std::array<RevisitWitnessReading, 3> reading(double along, double side, double up, long long n = 200, double sigma = 0.01)
    {
        return {RevisitWitnessReading{n, along, sigma}, RevisitWitnessReading{n, side, sigma}, RevisitWitnessReading{n, up, sigma}};
    }
} // namespace

TEST_CASE("revisit witness: worse needs more than 3 cm and more than three sigmas (WitnessReading.test_worse_needs_more_than_3_cm_and_more_than_three_"
          "sigmas, test_the_size_counts_not_the_sign..., test_the_larger_of_the_two_sigmas..., test_a_direction_with_too_few_pairs...)")
{
    const RevisitWitnessRule r;
    CHECK(r.witness_s == 20.0);
    CHECK(r.witness_worse_m == 0.03);
    CHECK(r.witness_sigmas == 3.0);
    RevisitWitness w = revisit_judge_witness(reading(0, 0, 0, 200, 0.005), reading(0.031, 0, 0, 200, 0.005), 20, r);
    CHECK(w.outcome == "contradicted");
    CHECK(w.worse == std::vector<std::string>{"along"});
    CHECK(revisit_judge_witness(reading(0, 0, 0, 200, 0.005), reading(0.029, 0, 0, 200, 0.005), 20, r).outcome == "supported");
    CHECK(revisit_judge_witness(reading(0, 0, 0, 200, 0.017), reading(0, 0, 0.05, 200, 0.017), 20, r).outcome == "supported");
    w = revisit_judge_witness(reading(0, 0, 0, 200, 0.016), reading(0, 0, 0.05, 200, 0.016), 20, r);
    CHECK(w.worse == std::vector<std::string>{"vertical"});
    CHECK(revisit_judge_witness(reading(0.10, 0, 0), reading(-0.20, 0, 0), 20, r).worse == std::vector<std::string>{"along"});
    CHECK(revisit_judge_witness(reading(0.10, 0.10, 0.10), reading(-0.01, 0.0, 0.01), 20, r).outcome == "supported");
    // the larger of the two sigmas
    auto a = reading(0, 0, 0, 200, 0.005), b = a;
    b[0] = {200, 0.05, 0.020};
    CHECK(revisit_judge_witness(a, b, 20, r).outcome == "supported");
    auto c = a;
    c[0] = {200, 0.12, 0.005};
    CHECK(revisit_judge_witness(b, c, 20, r).outcome == "contradicted");
    c[0] = {200, 0.10, 0.005};
    CHECK(revisit_judge_witness(b, c, 20, r).outcome == "supported");
    // too few pairs or no value: not judged, never worse; along short: not judged along
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const std::array<RevisitWitnessReading, 3> s0{RevisitWitnessReading{200, 0.0, 0.01}, {19, 0.0, 0.01}, {200, nan, nan}};
    const std::array<RevisitWitnessReading, 3> s1{RevisitWitnessReading{200, 0.0, 0.01}, {19, 0.5, 0.01}, {200, 0.5, 0.01}};
    w = revisit_judge_witness(s0, s1, 20, r);
    CHECK(w.directions[0].judged);
    CHECK_FALSE(w.directions[1].judged);
    CHECK_FALSE(w.directions[2].judged);
    CHECK(w.directions[1].why.find("fewer than 20 pairs") != std::string::npos);
    CHECK(w.directions[2].why.find("NOT MEASURED") != std::string::npos);
    CHECK(w.outcome == "supported");
    auto full = reading(0, 0, 0);
    auto shortly = full;
    shortly[0] = {5, 0.9, 0.01};
    CHECK(revisit_judge_witness(full, shortly, 20, r).outcome == "not judged along");
}

TEST_CASE("revisit witness: the witness ranges of a portion between neighbours (WitnessReading.test_the_witness_ranges_of_a_portion_between_neighbours)")
{
    const std::vector<std::pair<int, std::pair<double, double>>> ports{{1, {20.0, 100.0}}, {2, {110.0, 270.0}}, {3, {270.0, 300.0}}};
    const RevisitWitnessRule r;
    RevisitWitnessRanges w = revisit_witness_ranges(ports, 0, {12.0, 320.0}, r);
    CHECK(w.before == std::make_optional(std::make_pair(12.0, 20.0)));
    CHECK(w.after == std::make_optional(std::make_pair(100.0, 110.0)));
    CHECK(std::find(w.notes.begin(), w.notes.end(), "before: cut at the rest (12.0 s)") != w.notes.end());
    CHECK(std::find(w.notes.begin(), w.notes.end(), "after: cut at portion 2 (110.0 s)") != w.notes.end());
    w = revisit_witness_ranges(ports, 1, {12.0, 320.0}, r);
    CHECK(w.before == std::make_optional(std::make_pair(100.0, 110.0)));
    CHECK_FALSE(w.after.has_value());
    w = revisit_witness_ranges(ports, 2, {12.0, 320.0}, r);
    CHECK_FALSE(w.before.has_value());
    CHECK(w.after == std::make_optional(std::make_pair(300.0, 320.0)));
}

TEST_CASE("revisit witness: the reading is the between row as the chain reads it, every digit (WitnessReading.test_the_reading_is_taken_"
          "from_the_between_rows_the_tool_writes; change passage-fit-three-flaws D4)")
{
    RevisitBetween b;
    b.count = {100, 200, 0};
    b.comp = Eigen::Vector3d(0.01004, -0.02, std::numeric_limits<double>::quiet_NaN());
    b.sigma = Eigen::Vector3d(0.004, 0.00504, std::numeric_limits<double>::quiet_NaN());
    const std::array<RevisitWitnessReading, 3> r = revisit_witness_reading(b);
    CHECK(r[0].n == 200);
    CHECK(r[0].comp == -0.02);
    CHECK(r[0].sigma == 0.00504);
    CHECK(r[2].n == 100);
    CHECK(r[2].comp == 0.01004);
    CHECK(r[1].n == 0);
    CHECK((std::isnan(r[1].comp) && std::isnan(r[1].sigma)));
}
