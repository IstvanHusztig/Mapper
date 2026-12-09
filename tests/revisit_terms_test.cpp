#include <doctest/doctest.h>

#include "revisit_pairs.h"
#include "revisit_patches.h"
#include "revisit_terms.h"

#include <algorithm>
#include <cmath>
#include <functional>
#include <optional>
#include <random>
#include <thread>
#include <vector>

// The revisit fit's terms (change passage-fit-stage, task 5.2): each term against a finite difference of its own
// residuals, the inputs (rests, time-shift guard, motion reading) on made-up handheld motion, and the pairs' sums with
// one thread and many. Each case names the case of tests/test_revisit_fit.py it carries over, or says that the Python
// has none for it. The made-up motion is the Python tests' hand_walk.

namespace
{
    constexpr double PI = 3.141592653589793;
    double rad(double deg) { return deg * (PI / 180.0); }

    RevisitRule test_rule()
    {
        RevisitRule r;
        r.voxel_m = 0.2;
        r.max_iterations = 3;
        return r;
    }

    double smooth(double x)
    {
        x = std::clamp(x, 0.0, 1.0);
        return x * x * x * (10.0 - 15.0 * x + 6.0 * x * x);
    }

    using Fn3 = std::function<Eigen::Vector3d(double)>;
    using Fn1 = std::function<double(double)>;

    struct Walk
    {
        RevisitTrack track;
        RevisitImu imu;
    };

    Eigen::Matrix3d attitude(const Fn1 &yaw, const Fn1 &pitch, const Fn1 &roll, double t)
    {
        return revisit_rot_exp(Eigen::Vector3d(0, 0, yaw(t))) * revisit_rot_exp(Eigen::Vector3d(0, pitch(t), 0)) * revisit_rot_exp(Eigen::Vector3d(roll(t), 0, 0));
    }

    // hand_walk of tests/test_revisit_fit.py: the attitude Rz(yaw) Ry(pitch) Rx(roll); the accelerometer sample of a node
    // is the specific force at the middle of the interval that starts there [g], plus offset [m/s2, body] and white noise
    Walk hand_walk(const Fn3 &position, const Fn1 &yaw, const Fn1 &pitch, const Fn1 &roll, double duration, double rate = 500.0, double noise = 0.0,
                   unsigned seed = 0, Eigen::Vector3d offset = Eigen::Vector3d::Zero())
    {
        Walk w;
        std::mt19937_64 rng(seed);
        std::normal_distribution<double> nd(0.0, 1.0);
        const std::size_t n = static_cast<std::size_t>(std::ceil(duration * rate));
        for (std::size_t k = 0; k < n; k++)
        {
            const double t = static_cast<double>(k) / rate;
            w.track.t.push_back(t);
            w.track.R.push_back(attitude(yaw, pitch, roll, t));
            w.track.p.push_back(position(t));
            const double mid = t + 0.5 / rate, h = 2e-3;
            const Eigen::Vector3d acc = (position(mid + h) - 2.0 * position(mid) + position(mid - h)) / (h * h);
            Eigen::Vector3d f = attitude(yaw, pitch, roll, mid).transpose() * (acc + Eigen::Vector3d(0, 0, REVISIT_GRAVITY)) + offset;
            for (int c = 0; c < 3; c++)
                f[c] += noise * nd(rng);
            w.imu.acc.push_back(f / REVISIT_GRAVITY);
        }
        w.imu.t = w.track.t;
        w.imu.unix_s = w.track.t;
        w.imu.gyro.assign(n, Eigen::Vector3d::Zero());
        for (std::size_t k = 1; k < n; k++)
            w.imu.gyro[k] = revisit_rot_log(w.track.R[k - 1].transpose() * w.track.R[k]) * rate;
        w.imu.gyro[0] = w.imu.gyro[1];
        return w;
    }

    const Fn1 zero = [](double) { return 0.0; };

    // the walker of the Python's out_and_back: rest, 20 m out along x with the steps' bounce and sway, a turn, back
    double walking(double t)
    {
        return smooth((t - 3.0) / 1.0) * (1.0 - smooth((t - 19.0) / 1.0)) + smooth((t - 24.0) / 1.0) * (1.0 - smooth((t - 40.0) / 1.0));
    }
    Eigen::Vector3d out_and_back_at(double t)
    {
        const double x = 20.0 * (smooth((t - 3.0) / 17.0) - smooth((t - 24.0) / 17.0));
        const double w = walking(t);
        return Eigen::Vector3d(x + 0.01 * w * std::sin(4.0 * PI * t), 0.015 * w * std::sin(2.0 * PI * t), 1.2 + 0.02 * w * std::sin(4.0 * PI * t + 1.0));
    }

    RevisitInertial inertial_of(const Walk &w)
    {
        RevisitInertial in;
        in.gyro = w.imu.gyro;
        in.acc = w.imu.acc;
        in.unit = REVISIT_GRAVITY / revisit_rest_size(in.acc);
        return in;
    }

    // a ParallelFor on threads, indices handed out from the end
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

    // the state of the unknowns and its update as the fit applies it: a knot's rotation from the left
    // (Exp(theta) <- Exp(d) Exp(theta)), everything else added
    struct State
    {
        std::vector<Eigen::Vector3d> theta, u, bias;
        Eigen::Vector3d offset = Eigen::Vector3d::Zero();

        State moved(int col, double h, const RevisitLayout &L) const
        {
            State s = *this;
            if (col < 6 * L.K)
            {
                const std::size_t q = static_cast<std::size_t>(col / 6);
                const int c = col % 6;
                if (c < 3)
                {
                    Eigen::Vector3d d = Eigen::Vector3d::Zero();
                    d[c] = h;
                    s.theta[q] = revisit_rot_log(revisit_rot_exp(d) * revisit_rot_exp(theta[q]));
                }
                else
                    s.u[q][c - 3] += h;
            }
            else if (col < L.col_o())
                s.bias[static_cast<std::size_t>((col - L.col_b()) / 3)][(col - L.col_b()) % 3] += h;
            else
                s.offset[col - L.col_o()] += h;
            return s;
        }
    };

    // the cost's derivative by central differences against the rows' gradient: d cost / dx_col = -2 g_col
    void check_gradient(const std::function<RevisitNormal(const State &)> &rows_at, const State &x, const RevisitLayout &L, const std::vector<int> &cols,
                        double h, double rel)
    {
        const RevisitNormal at = rows_at(x);
        for (const int col : cols)
        {
            const double fd = (rows_at(x.moved(col, h, L)).cost() - rows_at(x.moved(col, -h, L)).cost()) / (2.0 * h);
            const double rows = -2.0 * at.gradient()[col];
            INFO("column " << col << ": finite difference " << fd << ", rows " << rows);
            CHECK(std::abs(fd - rows) <= rel * std::max(std::abs(fd), 1e-6 * std::max(1.0, at.cost())));
        }
    }
} // namespace

// ---- the inputs -------------------------------------------------------------------------------------------------------

namespace
{
    Walk at_rest(double yaw_rate_deg, double pitch_deg, double tremor_deg, double tremor_m, unsigned seed = 3)
    {
        const double f = 8.0;
        Walk w = hand_walk([&](double t) { return Eigen::Vector3d(0.0, tremor_m * std::sin(2 * PI * f * t), 1.2 + tremor_m * std::sin(2 * PI * f * t + 1.0)); },
                           [&](double t) { return rad(yaw_rate_deg) * t; },
                           [&](double t) { return rad(pitch_deg) + rad(tremor_deg) * std::sin(2 * PI * f * t + 0.4); },
                           [&](double t) { return rad(tremor_deg) * std::sin(2 * PI * f * t); }, 10.0, 500.0, 0.05, seed);
        std::mt19937_64 rng(seed);
        std::normal_distribution<double> nd(0.0, rad(0.6));
        const Eigen::Vector3d bias(rad(-0.23), rad(-0.33), rad(0.02));
        for (Eigen::Vector3d &g : w.imu.gyro)
            g += bias + Eigen::Vector3d(nd(rng), nd(rng), nd(rng));
        return w;
    }
} // namespace

TEST_CASE("revisit terms: a rest held in the hand is read (Rests.test_a_rest_held_in_the_hand_is_read)")
{
    const Walk w = at_rest(0.0, 0.0, 0.03, 1e-4);
    const std::vector<RevisitRest> rests = revisit_gyro_rests(w.imu, w.track, test_rule());
    REQUIRE(rests.size() == 1);
    CHECK(std::abs(rests[0].mean.x() * 180.0 / PI + 0.23) < 0.05);
    CHECK(std::abs(rests[0].mean.y() * 180.0 / PI + 0.33) < 0.05);
    CHECK(std::abs(rests[0].mean.z() * 180.0 / PI - 0.02) < 0.05);
    CHECK(rests[0].length >= 8.0);
}

TEST_CASE("revisit terms: a steady turn about gravity is no rest (Rests.test_a_steady_turn_about_gravity_is_no_rest)")
{
    CHECK(revisit_gyro_rests(at_rest(2.0, 0.0, 0.0, 0.0).imu, at_rest(2.0, 0.0, 0.0, 0.0).track, test_rule()).empty());
}

TEST_CASE("revisit terms: a rest at sixty degrees of pitch is read (Rests.test_a_rest_at_sixty_degrees_of_pitch_is_read)")
{
    const Walk w = at_rest(0.0, 60.0, 0.0, 0.0);
    const std::vector<RevisitRest> rests = revisit_gyro_rests(w.imu, w.track, test_rule());
    REQUIRE(rests.size() == 1);
    CHECK(std::abs(rests[0].mean.x() * 180.0 / PI + 0.23) < 0.05);
    CHECK(std::abs(rests[0].mean.y() * 180.0 / PI + 0.33) < 0.05);
}

TEST_CASE("revisit terms: the time-shift guard says when it cannot tell (Motion.test_the_time_shift_guard_says_when_it_cannot_tell)")
{
    const Walk w = hand_walk([](double) { return Eigen::Vector3d(0.0, 0.0, 1.2); }, zero, zero, zero, 20.0);
    CHECK_FALSE(revisit_time_shift_guard(w.track, w.track.t, w.imu, {{0.0, 20.0}}, test_rule()).has_value());
}

TEST_CASE("revisit terms: the time-shift guard finds a shift (Motion.test_the_time_shift_guard_finds_a_shift)")
{
    // a hand shaking at 2 Hz along x, the IMU's stamps 8 ms late
    Walk w = hand_walk([](double t) { return Eigen::Vector3d(0.02 * std::sin(4.0 * PI * t), 0.0, 1.2); }, zero, zero, zero, 20.0);
    for (double &u : w.imu.unix_s)
        u += 0.008;
    RevisitRule rule = test_rule();
    rule.motion_guard_s = 0.1;
    const std::optional<double> best = revisit_time_shift_guard(w.track, w.track.t, w.imu, {{0.0, 20.0}}, rule);
    REQUIRE(best.has_value());
    CHECK(*best == doctest::Approx(8.0).epsilon(0.25));
}

TEST_CASE("revisit terms: the motion reading names a planted bump with its time (Coverage.test_the_motion_reading_names_a_planted_bump)")
{
    const Walk w = hand_walk(out_and_back_at, zero, zero, zero, 44.0, 200.0);
    const RevisitInertial in = inertial_of(w);
    const RevisitRule rule = test_rule();
    const std::vector<std::pair<double, double>> ranges{{0.0, 44.0}};
    const RevisitKnots knots = revisit_knots(ranges, rule.knot_s);
    const Eigen::Vector3d zero3 = Eigen::Vector3d::Zero();
    const RevisitMotionReading before = revisit_motion_reading(w.track, w.track, knots, ranges, &zero3, &in, rule);
    for (const double width : {2.0, 2.5, 3.0})
    {
        RevisitTrack moved = w.track;
        for (std::size_t k = 0; k < moved.t.size(); k++)
        {
            const double x = moved.t[k] - 11.0;
            if (std::abs(x) < 0.5 * width)
                moved.p[k].x() += 0.6 * (1.0 + std::cos(2.0 * PI * x / width));
        }
        const RevisitMotionReading after = revisit_motion_reading(w.track, moved, knots, ranges, &zero3, &in, rule);
        CHECK(std::abs(after.speed_t - 11.0) <= 0.5 * width + 0.5 * rule.force_window_s);
        CHECK(after.speed_mps > before.speed_mps);
        CHECK(std::max(after.centre_mps2, after.midway_mps2) > 0.3);
    }
    const RevisitMotionReading nothing = revisit_motion_reading(w.track, w.track, knots, ranges, nullptr, &in, rule);
    CHECK(std::isnan(nothing.centre_mps2));
    CHECK(std::isnan(nothing.midway_mps2));
    CHECK(nothing.speed_mps == before.speed_mps);
}

TEST_CASE("revisit terms: neighbouring accelerometer windows correlate by 0.72, 0.25, 0.03 at T/2, T, 3T/2 (from ForceTerm.test_overlapping_windows_"
          "are_weighted_by_their_correlation)")
{
    // triangle kernels of half length T = 2 s over samples of 2 ms, centres 1 s apart
    const double T = 2.0, dt_ = 0.002;
    const std::size_t per_s = 500;
    std::vector<double> dt(20 * per_s, dt_);
    std::vector<RevisitForceWindow> run;
    for (int w = 0; w < 5; w++)
    {
        RevisitForceWindow x;
        x.i = static_cast<std::size_t>(w) * per_s;
        x.k = x.i + 4 * per_s;
        for (std::size_t s = x.i; s < x.k; s++)
        {
            const double mid = (static_cast<double>(s - x.i) + 0.5) * dt_;
            x.c.push_back(dt_ * (mid < T ? mid / T : (2 * T - mid) / T) / T);
        }
        x.var = 0.02 * 0.02;
        run.push_back(x);
    }
    const Eigen::MatrixXd C = revisit_force_covariance(run, dt, 0.0);
    CHECK(C(0, 1) / C(0, 0) == doctest::Approx(0.72).epsilon(0.02));
    CHECK(C(0, 2) / C(0, 0) == doctest::Approx(0.25).epsilon(0.04));
    CHECK(C(0, 3) / C(0, 0) == doctest::Approx(0.03).epsilon(0.34));
    CHECK(C(0, 4) == 0.0);
    // with an independent part s the shared part var - s^2 scales the correlation
    const Eigen::MatrixXd Cs = revisit_force_covariance(run, dt, 0.004);
    CHECK(Cs(0, 0) == C(0, 0));
    CHECK(Cs(0, 1) / C(0, 1) == doctest::Approx((0.02 * 0.02 - 0.004 * 0.004) / (0.02 * 0.02)));
}

// ---- each term against a finite difference -------------------------------------------------------------------------

namespace
{
    struct InertialScene
    {
        Walk walk;
        RevisitInertial in;
        RevisitKnots knots;
        RevisitBiasKnots bk;
        RevisitLayout L;
        State x;
        std::vector<std::pair<double, double>> ranges{{2.0, 30.0}};
    };

    InertialScene inertial_scene()
    {
        InertialScene s;
        // a walk that turns and pitches a little, so every axis of the rotation is read
        s.walk = hand_walk(out_and_back_at, [](double t) { return 0.3 * std::sin(0.2 * t); }, [](double t) { return 0.05 * std::sin(0.31 * t); },
                           [](double t) { return 0.04 * std::cos(0.23 * t); }, 32.0, 200.0, 0.02, 7);
        s.in = inertial_of(s.walk);
        s.in.rests = {{1.0, Eigen::Vector3d(1e-4, -2e-4, 3e-5), 2.0}};
        s.knots = revisit_knots(s.ranges, 0.2);
        s.bk = revisit_bias_knots(1.0, s.knots.time.back(), 10.0);
        s.L.K = s.knots.K();
        s.L.B = s.bk.B();
        s.L.with_force = true;
        std::mt19937_64 rng(11);
        std::normal_distribution<double> nd(0.0, 1.0);
        for (int q = 0; q < s.L.K; q++)
        {
            s.x.theta.emplace_back(2e-3 * nd(rng), 2e-3 * nd(rng), 2e-3 * nd(rng));
            s.x.u.emplace_back(0.01 * nd(rng), 0.01 * nd(rng), 0.01 * nd(rng));
        }
        for (int m = 0; m < s.L.B; m++)
            s.x.bias.emplace_back(1e-4 * nd(rng), 1e-4 * nd(rng), 1e-4 * nd(rng));
        s.x.offset = Eigen::Vector3d(0.01, -0.02, 0.005);
        return s;
    }

    std::vector<int> some_columns(const RevisitLayout &L, int stride)
    {
        std::vector<int> cols;
        for (int c = 0; c < L.n(); c += stride)
            cols.push_back(c);
        for (int c = L.col_b(); c < L.n(); c++)
            cols.push_back(c);
        return cols;
    }
} // namespace

TEST_CASE("revisit terms: the gyro rows' derivative is that of their residuals (no Python case; gyro_rows against a finite difference)")
{
    const RevisitRule rule = test_rule();
    const auto rows_for = [&](const InertialScene &s)
    {
        return [&s, &rule](const State &x)
        {
            RevisitNormal r(s.L.n());
            revisit_gyro_rows(r, s.walk.track, s.knots, x.theta, s.bk, x.bias, s.in, rule, s.L.col_b());
            return r;
        };
    };
    // the knots' rotations: the rows take a small rotation's right Jacobian as one, so they hold to the residuals' own
    // size (here about 1e-2 of the derivative)
    const InertialScene s = inertial_scene();
    std::vector<int> knot_cols;
    for (int c = 0; c < s.L.col_b(); c += 7)
        knot_cols.push_back(c);
    check_gradient(rows_for(s), s.x, s.L, knot_cols, 1e-6, 2e-2);
    // the bias knots on a walk that does not turn (the rule's gyro_scale makes the weight follow the angle turned, which
    // the rows hold fixed: hence 2e-2); on turning walks, with the weight fixed, the cases below
    InertialScene straight = inertial_scene();
    straight.walk = hand_walk(out_and_back_at, zero, zero, zero, 32.0, 200.0, 0.02, 7);
    straight.in = inertial_of(straight.walk);
    straight.in.rests = s.in.rests;
    std::vector<int> bias_cols;
    for (int c = straight.L.col_b(); c < straight.L.col_o(); c++)
        bias_cols.push_back(c);
    check_gradient(rows_for(straight), straight.x, straight.L, bias_cols, 1e-6, 2e-2);
}

namespace
{
    // GyroColumns.scene of tests/test_revisit_fit.py: a walk turning at a constant rate (with a little pitch), the knots'
    // rotations and the bias knots drawn so that they differ
    InertialScene turning_scene(double rate, bool pitch = true, double theta_sigma = 2e-3, double bias_sigma = 1e-3)
    {
        InertialScene s;
        s.walk = hand_walk([](double t) { return Eigen::Vector3d(0.5 * t, 0.0, 1.2); }, [rate](double t) { return rate * t; },
                           pitch ? Fn1([](double t) { return 0.05 * std::sin(0.31 * t); }) : zero, zero, 32.0, 200.0);
        s.in = inertial_of(s.walk);
        s.knots = revisit_knots(s.ranges, 0.2);
        s.bk = revisit_bias_knots(1.0, s.knots.time.back(), 10.0);
        s.L.K = s.knots.K();
        s.L.B = s.bk.B();
        s.L.with_force = false;
        std::mt19937_64 rng(11);
        std::normal_distribution<double> nd(0.0, 1.0);
        for (int q = 0; q < s.L.K; q++)
        {
            s.x.theta.emplace_back(theta_sigma * nd(rng), theta_sigma * nd(rng), theta_sigma * nd(rng));
            s.x.u.emplace_back(0.0, 0.0, 0.0);
        }
        for (int m = 0; m < s.L.B; m++)
            s.x.bias.emplace_back(bias_sigma * nd(rng), bias_sigma * nd(rng), bias_sigma * nd(rng));
        return s;
    }

    // the rule of GyroColumns: gyro_scale 0, so the weight does not follow the angle turned (the rows hold it fixed)
    RevisitRule fixed_weight_rule()
    {
        RevisitRule r = test_rule();
        r.gyro_scale = 0.0;
        return r;
    }
} // namespace

TEST_CASE("revisit terms: on turning walks the gyro rows' cost gradient is the finite difference's, bias and knots (from "
          "GyroColumns.test_the_bias_columns_are_the_derivative_on_turning_walks and test_the_theta_columns_on_turning_walks)")
{
    const RevisitRule rule = fixed_weight_rule();
    for (const double rate : {0.06, 0.3})
    {
        CAPTURE(rate);
        const InertialScene s = turning_scene(rate);
        const auto rows_at = [&](const State &x)
        {
            RevisitNormal r(s.L.n());
            revisit_gyro_rows(r, s.walk.track, s.knots, x.theta, s.bk, x.bias, s.in, rule, s.L.col_b());
            return r;
        };
        std::vector<int> bias_cols, knot_cols;
        for (int c = s.L.col_b(); c < s.L.col_o(); c++)
            bias_cols.push_back(c);
        for (int q = 0; q < s.L.K; q += 7)
            for (int c = 0; c < 3; c++)
                knot_cols.push_back(6 * q + c);
        check_gradient(rows_at, s.x, s.L, bias_cols, 1e-6, 1e-4);
        // the knots' rotations take the residual's inverse right Jacobian as one (design D2), which leaves the gradient exact
        check_gradient(rows_at, s.x, s.L, knot_cols, 1e-6, 1e-6);
    }
}

TEST_CASE("revisit terms: each gyro interval's columns against the finite difference of its residual on turning walks, and the "
          "straight walk's length times the weight (from GyroColumns of tests/test_revisit_fit.py)")
{
    const double h = 1e-6;
    for (const double rate : {0.06, 0.3})
    {
        CAPTURE(rate);
        const InertialScene s = turning_scene(rate);
        int intervals = 0;
        for (int q = 0; q + 1 < s.L.K; q++)
        {
            const std::optional<RevisitGyroInterval> g = revisit_gyro_interval(s.walk.track, s.knots, q, s.x.theta, s.bk, s.x.bias, s.in);
            if (!g)
                continue;
            intervals++;
            CAPTURE(q);
            const auto e_at = [&](const State &x) { return revisit_gyro_interval(s.walk.track, s.knots, q, x.theta, s.bk, x.bias, s.in)->e; };
            // every bias knot: the interval's own columns, zero for a knot its steps do not weigh
            for (int m = 0; m < s.L.B; m++)
                for (int d = 0; d < 3; d++)
                {
                    const int col = s.L.col_b() + 3 * m + d;
                    const Eigen::Vector3d fd = (e_at(s.x.moved(col, h, s.L)) - e_at(s.x.moved(col, -h, s.L))) / (2.0 * h);
                    const int k = m - g->first_bias;
                    const Eigen::Vector3d column = k >= 0 && k < static_cast<int>(g->bias.size()) ? Eigen::Vector3d(g->bias[static_cast<std::size_t>(k)].col(d))
                                                                                                    : Eigen::Vector3d::Zero();
                    INFO("bias knot " << m << " axis " << d << ": finite difference " << fd.transpose() << ", column " << column.transpose());
                    CHECK((fd - column).cwiseAbs().maxCoeff() <= std::max(1e-4 * fd.cwiseAbs().maxCoeff(), 1e-6));
                }
            // the knots' rotations, to the tolerance of the bias columns (the user's decision of 2026-12-09 on design D2)
            for (const int knot : {q, q + 1})
                for (int d = 0; d < 3; d++)
                {
                    const int col = 6 * knot + d;
                    const Eigen::Vector3d fd = (e_at(s.x.moved(col, h, s.L)) - e_at(s.x.moved(col, -h, s.L))) / (2.0 * h);
                    const Eigen::Vector3d column = (knot == q + 1 ? 1.0 : -1.0) * Eigen::Vector3d(g->knot.col(d));
                    INFO("knot " << knot << " axis " << d << ": finite difference " << fd.transpose() << ", column " << column.transpose());
                    CHECK((fd - column).cwiseAbs().maxCoeff() <= std::max(1e-4 * fd.cwiseAbs().maxCoeff(), 1e-6));
                }
        }
        CHECK(intervals > 100);
    }
    // no turn, the bias and the knots' rotations at zero: an interval's bias column is the sum of its steps' lengths times
    // the bias knot's weight at each step's sample, on the diagonal
    const InertialScene st = turning_scene(0.0, false, 0.0, 0.0);
    const std::vector<double> &t = st.walk.track.t;
    for (int q = 0; q + 1 < st.L.K; q++)
    {
        const std::optional<RevisitGyroInterval> g = revisit_gyro_interval(st.walk.track, st.knots, q, st.x.theta, st.bk, st.x.bias, st.in);
        REQUIRE(g);
        std::vector<double> expected(static_cast<std::size_t>(st.L.B), 0.0);
        const std::size_t n0 = static_cast<std::size_t>(std::lower_bound(t.begin(), t.end(), st.knots.time[static_cast<std::size_t>(q)]) - t.begin());
        const std::size_t n1 = static_cast<std::size_t>(std::lower_bound(t.begin(), t.end(), st.knots.time[static_cast<std::size_t>(q + 1)]) - t.begin());
        for (std::size_t k = n0; k < n1; k++)
        {
            const RevisitBiasKnots::At w = st.bk.weights(t[k + 1]);
            expected[static_cast<std::size_t>(w.m0)] += (1.0 - w.g) * (t[k + 1] - t[k]);
            expected[static_cast<std::size_t>(w.m1)] += w.g * (t[k + 1] - t[k]);
        }
        for (int m = 0; m < st.L.B; m++)
        {
            const int k = m - g->first_bias;
            const Eigen::Matrix3d got = k >= 0 && k < static_cast<int>(g->bias.size()) ? g->bias[static_cast<std::size_t>(k)] : Eigen::Matrix3d::Zero();
            CHECK((got - expected[static_cast<std::size_t>(m)] * Eigen::Matrix3d::Identity()).cwiseAbs().maxCoeff() < 1e-9);
        }
    }
}

TEST_CASE("revisit terms: the bias rows are those of their residuals (no Python case; bias_rows against a finite difference)")
{
    const InertialScene s = inertial_scene();
    const RevisitRule rule = test_rule();
    const Eigen::Vector3d rw = revisit_bias_walk(s.in.rests, rule);
    for (const bool with_rests : {true, false})
    {
        RevisitInertial in = s.in;
        if (!with_rests)
            in.rests.clear();
        const auto rows_at = [&](const State &x)
        {
            RevisitNormal r(s.L.n());
            revisit_bias_rows(r, s.bk, x.bias, Eigen::Vector3d(1e-5, 0, 0), in, rw, rule, s.L.col_b());
            return r;
        };
        std::vector<int> cols;
        for (int c = s.L.col_b(); c < s.L.col_o(); c++)
            cols.push_back(c);
        check_gradient(rows_at, s.x, s.L, cols, 1e-6, 1e-6);
    }
}

TEST_CASE("revisit terms: the accelerometer rows' derivative is that of their residuals, whitened (no Python case; force_rows against a finite difference)")
{
    const InertialScene s = inertial_scene();
    const RevisitRule rule = test_rule();
    const auto rows_at = [&](const State &x)
    {
        RevisitNormal r(s.L.n());
        const RevisitTrack pose = revisit_corrected(s.walk.track, s.knots, x.theta, x.u, s.ranges);
        revisit_force_rows(&r, s.walk.track, pose, s.knots, s.ranges, x.offset, s.in, rule, s.L.col_o(), &x.theta);
        return r;
    };
    CHECK(rows_at(s.x).cost() > 0.0);
    check_gradient(rows_at, s.x, s.L, some_columns(s.L, 5), 1e-6, 1e-4);
}

TEST_CASE("revisit terms: the priors and the stations are those of their residuals (no Python case; prior_rows against a finite difference)")
{
    const InertialScene s = inertial_scene();
    const RevisitRule rule = test_rule();
    RevisitAlong along;
    along.direction = Eigen::Vector3d(0.6, 0.8, 0.0);
    along.stretches = {{0, 5.0, 15.0, Eigen::Vector3d(0.6, 0.8, 0.0)}, {1, 18.0, 28.0, Eigen::Vector3d(-0.8, 0.6, 0.0)}};
    for (double t = 6.0; t < 27.0; t += 1.3)
    {
        along.t.push_back(t);
        along.sigma.push_back(0.05 + 0.01 * t);
        along.view_direction.push_back(revisit_knot_directions({t}, along)[0]);
    }
    const int gauge = 40;
    for (const bool with_gyro : {true, false})
    {
        const auto rows_at = [&](const State &x)
        {
            RevisitNormal r(s.L.n()), st(s.L.n()), ac(s.L.n());
            revisit_prior_rows(r, st, ac, s.knots, x.theta, x.u, &along, gauge, with_gyro, true, x.offset, rule, s.L.col_o());
            r.merge(st);
            r.merge(ac);
            return r;
        };
        // the rotation's rows (the step prior, the gauge's heading) take the update as added to theta: only at theta = 0 is
        // the fit's left update the same to first order
        State x0 = s.x;
        for (Eigen::Vector3d &th : x0.theta)
            th.setZero();
        check_gradient(rows_at, x0, s.L, some_columns(s.L, 3), 1e-6, 1e-6);
    }
}

namespace
{
    // a corridor seen on the way out and on the way back 20 s later, the second visit 3 cm off sideways and 2 cm up
    struct PairScene
    {
        RevisitPatches P;
        RevisitPairs pr;
        RevisitKnots knots;
        std::vector<std::pair<double, double>> ranges{{0.0, 26.0}};
    };

    PairScene pair_scene()
    {
        PairScene s;
        std::vector<Eigen::Vector3d> X;
        std::vector<double> t;
        std::vector<std::int32_t> node;
        std::vector<Eigen::Vector3d> sensor;
        std::mt19937_64 rng(21);
        std::uniform_real_distribution<double> u01(0.0, 1.0);
        std::normal_distribution<double> nd(0.0, 0.003);
        for (int visit = 0; visit < 2; visit++)
            for (int k = 0; k < 50; k++)
            {
                const double tn = visit * 20.0 + 0.1 * k;
                const Eigen::Vector3d off = visit ? Eigen::Vector3d(0.0, 0.03, 0.02) : Eigen::Vector3d::Zero();
                const Eigen::Vector3d s_(0.5 + 0.08 * k, 0.6, 1.2);
                sensor.push_back(s_ + off);
                for (int i = 0; i < 1500; i++)
                {
                    const double x = s_.x() - 1.0 + 2.0 * u01(rng);
                    const int surf = static_cast<int>(u01(rng) * 4.0);
                    Eigen::Vector3d p = surf == 0 ? Eigen::Vector3d(x, 1.2 * u01(rng), nd(rng)) : surf == 1 ? Eigen::Vector3d(x, 1.2 * u01(rng), 2.4 + nd(rng))
                                      : surf == 2                       ? Eigen::Vector3d(x, nd(rng), 2.4 * u01(rng))
                                                                        : Eigen::Vector3d(x, 1.2 + nd(rng), 2.4 * u01(rng));
                    X.push_back(p + off + Eigen::Vector3d(0.037, 0.053, 0.071));
                    t.push_back(tn + 0.1 * u01(rng));
                    node.push_back(static_cast<std::int32_t>(sensor.size() - 1));
                }
            }
        for (Eigen::Vector3d &x : sensor)
            x += Eigen::Vector3d(0.037, 0.053, 0.071);
        const RevisitRule rule = test_rule();
        RevisitPlacedPoints placed;
        placed.X = X;
        placed.node = node;
        placed.sensor = sensor;
        placed.t = &t;
        s.P = revisit_form_patches(placed, rule, 0.2);
        std::vector<double> tt{0.0, 5.0, 20.0, 25.0};
        const RevisitTravel travel = revisit_travel(tt, {Eigen::Vector3d(0, 0, 0), Eigen::Vector3d(4, 0, 0), Eigen::Vector3d(4, 0, 0), Eigen::Vector3d(8, 0, 0)});
        s.pr = revisit_level_pairs(s.P, travel, 0.3, rule, revisit_serial());
        s.knots = revisit_knots(s.ranges, 0.2);
        return s;
    }

    // a pair's residual with its patches moved rigidly with their knots' corrections (no held projection): c' =
    // Exp(theta(t)) (c - sensor) + sensor + u(t)
    double moved_cost(const PairScene &s, const State &x)
    {
        double cost = 0.0;
        for (std::size_t i = 0; i < s.pr.size(); i++)
        {
            Eigen::Vector3d c[2];
            for (int side = 0; side < 2; side++)
            {
                const std::size_t g = static_cast<std::size_t>(side == 0 ? s.pr.a[i] : s.pr.b[i]);
                const RevisitKnots::At at = s.knots.weights(s.P.tm[g]);
                const Eigen::Vector3d th = (1 - at.f) * x.theta[static_cast<std::size_t>(at.q0)] + at.f * x.theta[static_cast<std::size_t>(at.q1)];
                const Eigen::Vector3d du = (1 - at.f) * x.u[static_cast<std::size_t>(at.q0)] + at.f * x.u[static_cast<std::size_t>(at.q1)];
                c[side] = revisit_rot_exp(th) * (s.P.c[g] - s.P.sensor[g]) + s.P.sensor[g] + du;
            }
            const double d = s.pr.normal[i].dot(c[1] - c[0]);
            cost += s.pr.weight[i] * d * d;
        }
        return cost;
    }
} // namespace

TEST_CASE("revisit terms: the pair rows' derivative is that of the patches moved with their knots (no Python case; pair_rows against a finite difference)")
{
    const PairScene s = pair_scene();
    REQUIRE(s.pr.size() > 100);
    RevisitHeld all;
    all.rotation.assign(static_cast<std::size_t>(s.knots.K()), Eigen::Matrix3d::Identity());
    all.translation = all.rotation;
    RevisitLayout L;
    L.K = s.knots.K();
    const RevisitNormal rows = revisit_pair_rows(s.P, s.pr, s.knots, all, L.n(), revisit_serial());
    State x0;
    x0.theta.assign(static_cast<std::size_t>(L.K), Eigen::Vector3d::Zero());
    x0.u = x0.theta;
    CHECK(rows.cost() == doctest::Approx(moved_cost(s, x0)).epsilon(1e-12));
    for (int col = 0; col < L.n(); col += 7)
    {
        const double h = 1e-6;
        const double fd = (moved_cost(s, x0.moved(col, h, L)) - moved_cost(s, x0.moved(col, -h, L))) / (2.0 * h);
        CHECK(std::abs(fd + 2.0 * rows.gradient()[col]) <= 1e-5 * std::max(std::abs(fd), 1.0));
    }
    // with the held directions a knot moves only in the motions the pairs hold: a floor and walls along x hold no
    // translation along x, so the pair rows read it only through the held directions' tilt by the normals' noise (a
    // few 1e-3 of a direction, 1e-5 of the information)
    const RevisitHeld held = revisit_held_directions(s.P, s.pr, s.knots, test_rule());
    const RevisitNormal h = revisit_pair_rows(s.P, s.pr, s.knots, held, L.n(), revisit_serial());
    const Eigen::MatrixXd N = h.dense();
    double along = 0.0, across = 0.0;
    for (int q = 0; q < L.K; q++)
    {
        along = std::max(along, std::abs(N(6 * q + 3, 6 * q + 3)));
        across = std::max(across, std::abs(N(6 * q + 4, 6 * q + 4)));
    }
    CHECK(across > 0.0);
    CHECK(along < 1e-4 * across);
}

TEST_CASE("revisit terms: one thread and many give the pairs' normal equations bit for bit (design D4)")
{
    const PairScene s = pair_scene();
    const RevisitHeld held = revisit_held_directions(s.P, s.pr, s.knots, test_rule());
    const int n = 6 * s.knots.K();
    const RevisitNormal one = revisit_pair_rows(s.P, s.pr, s.knots, held, n, revisit_serial(), std::nullopt, 50);
    const RevisitNormal many = revisit_pair_rows(s.P, s.pr, s.knots, held, n, threads(), std::nullopt, 50);
    CHECK(one.blocks() == many.blocks());
    CHECK(one.cost() == many.cost());
    CHECK((one.gradient().array() == many.gradient().array()).all());
    CHECK((one.dense().array() == many.dense().array()).all());
    CHECK(one.cost() > 0.0);
    // the classes' parts add up to the whole (within rounding: their own order of the sums)
    RevisitNormal parts(n);
    for (int c = 0; c < 5; c++)
        parts.merge(revisit_pair_rows(s.P, s.pr, s.knots, held, n, revisit_serial(), static_cast<RevisitPairClass>(c), 50));
    CHECK(parts.cost() == doctest::Approx(one.cost()).epsilon(1e-12));
    CHECK((parts.dense() - one.dense()).norm() <= 1e-12 * one.dense().norm());
}

TEST_CASE("revisit terms: the start's prior holds only the motions the pairs do not, loosened along the stations (StayFromStations.test_the_weight_is_"
          "loosened_along_the_stations_only)")
{
    const RevisitRule rule;
    RevisitHeld held;
    held.rotation = {Eigen::Matrix3d::Identity(), Eigen::Matrix3d::Zero()};
    held.translation = {Eigen::Vector3d(0, 0, 1).asDiagonal().toDenseMatrix(), Eigen::Matrix3d::Zero()};
    const std::vector<double> sigma{1.5, 0.3};
    const std::vector<Eigen::Vector3d> dir{Eigen::Vector3d(1, 0, 0), Eigen::Vector3d(0, 1, 0)};
    const Eigen::MatrixXd S = revisit_stay_matrix(held, 2, 12, rule, &sigma, &dir).dense();
    const double ws = 1.0 / (0.3 * 0.3), wa = 1.0 / (1.5 * 1.5), wr = 1.0 / std::pow(rad(2.0), 2);
    // knot 0: the rotation held, the height held; along x loosened to 1.5 m, y at 0.3 m
    CHECK(S.block(0, 0, 3, 3).norm() == 0.0);
    CHECK(S(3, 3) == doctest::Approx(wa));
    CHECK(S(4, 4) == doctest::Approx(ws));
    CHECK(S(5, 5) == 0.0);
    // knot 1: nothing held; along y at 0.3 m (the stay itself)
    CHECK(S(6, 6) == doctest::Approx(wr));
    CHECK(S(9, 9) == doctest::Approx(ws));
    CHECK(S(10, 10) == doctest::Approx(ws));
    // stay_along_sigma: the largest view within half a knot step, else the nearest, never below the stay
    RevisitAlong along;
    along.all_t = {0.0, 0.05, 1.0};
    along.all_sigma = {0.5, 0.9, 0.1};
    RevisitRule r2 = rule;
    r2.stay_from_stations = true;
    const RevisitKnots k = revisit_knots({{0.0, 1.0}}, 0.2);
    const std::vector<double> st = revisit_stay_along_sigma(k, &along, r2);
    CHECK(st[0] == 0.9);
    CHECK(st[1] == 0.9);  // 0.2 s: none within 0.1 s; the nearest is 0.05 s
    CHECK(st[5] == 0.3);  // 1.0 s: 0.1, raised to the stay
}
