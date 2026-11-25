#include <doctest/doctest.h>

#include "gait.h"
#include "window.h"

#include <cmath>
#include <functional>
#include <random>

// the gait reading (change passage-stations-and-standing-hold, spec "Gait reading of a window") on made-up accelerometer
// series at 500 Hz: a sensor held level, gravity along body z, white noise, and a vertical motion

namespace
{
    constexpr double kFs = 500.0;
    const double kPi = 3.14159265358979323846;

    struct Series
    {
        std::vector<double> t;
        std::vector<Eigen::Vector3d> acc;
    };

    Series make_series(double duration_s, const std::function<double(double)> &vertical, unsigned seed = 1, double noise_g = 0.008)
    {
        std::mt19937 rng(seed);
        std::normal_distribution<double> noise(0.0, noise_g);
        Series s;
        for (int k = 0; double(k) / kFs < duration_s; k++)
        {
            const double t = double(k) / kFs;
            s.t.push_back(t);
            s.acc.emplace_back(noise(rng), noise(rng), 1.0 + vertical(t) + noise(rng));
        }
        return s;
    }

    std::vector<GaitReading> readings(const Series &s, double from_s, double to_s)
    {
        const GaitSeries g = gait_series(s.t, s.acc, 1.0);
        std::vector<GaitReading> out;
        for (double at = from_s; at <= to_s; at += 0.36)
            out.push_back(gait_reading(g, at));
        return out;
    }

    // windows of 180 nodes (0.36 s) cut from a series
    std::vector<Window> windows_of(const Series &s)
    {
        std::vector<Window> out;
        for (size_t first = 0; first + 180 <= s.t.size(); first += 180)
        {
            Window &w = out.emplace_back();
            for (size_t k = first; k < first + 180; k++)
            {
                w.timestamps.emplace_back(s.t[k], s.t[k]);
                w.imu_acc.push_back(s.acc[k]);
                w.poses.push_back(Eigen::Affine3d::Identity());
            }
        }
        return out;
    }
} // namespace

TEST_CASE("gait: a walk at 2 Hz reads walking with its step rate")
{
    const Series s = make_series(20.0, [](double t) { return 0.08 * std::sin(2.0 * kPi * 2.0 * t); });
    for (const GaitReading &r : readings(s, 2.0, 18.0))
    {
        CHECK(r.state == GaitState::walking);
        CHECK(std::abs(r.step_rate_hz - 2.0) < 0.1);
    }
}

TEST_CASE("gait: standing while the sensor turns reads standing (nothing is asked of the rotation)")
{
    // the arm's slow motion, no step peak; the gyro is not an input
    const Series s = make_series(20.0, [](double t) { return 0.01 * std::sin(2.0 * kPi * 0.3 * t); });
    for (const GaitReading &r : readings(s, 2.0, 18.0))
        CHECK(r.state == GaitState::standing);
}

TEST_CASE("gait: travel without steps is not standing")
{
    std::mt19937 rng(7);
    std::normal_distribution<double> knot(0.0, 0.08);
    std::vector<double> knots(200);
    for (double &k : knots)
        k = knot(rng);
    const auto vertical = [&](double t)
    {
        const double x = t / 20.0 * 199.0;
        const int i = std::min(198, int(x));
        return knots[size_t(i)] + (x - i) * (knots[size_t(i) + 1] - knots[size_t(i)]);
    };
    const Series s = make_series(20.0, vertical, 3);
    int walking = 0, total = 0;
    for (const GaitReading &r : readings(s, 2.0, 18.0))
    {
        CHECK(r.state != GaitState::standing);
        walking += r.state == GaitState::walking ? 1 : 0;
        total++;
    }
    CHECK(walking < total / 4);
}

TEST_CASE("gait: a motion below the step band does not pass as walking through the band's edge")
{
    const Series s = make_series(20.0, [](double t) { return 0.08 * std::sin(2.0 * kPi * 1.0 * t); });
    for (const GaitReading &r : readings(s, 2.0, 18.0))
        CHECK(r.state != GaitState::walking);
}

TEST_CASE("gait: per window, a window next to a change of state is unknown, and the reading needs the accelerometer")
{
    const Series s = make_series(30.0, [](double t) { return t < 15.0 ? 0.08 * std::sin(2.0 * kPi * 1.6 * t) : 0.0; });
    std::vector<Window> windows = windows_of(s);
    const std::vector<GaitState> states = window_gait_states(windows, 1.0);
    REQUIRE(states.size() == windows.size());
    for (size_t i = 0; i < windows.size(); i++)
    {
        const double middle = 0.5 * (windows[i].timestamps.front().first + windows[i].timestamps.back().first);
        CAPTURE(middle);
        if (middle > 3.0 && middle < 12.0)
            CHECK(states[i] == GaitState::walking);
        if (middle > 18.0 && middle < 27.0)
            CHECK(states[i] == GaitState::standing);
        if (middle > 17.0)
            CHECK(states[i] != GaitState::walking);
    }
    // the same input gives the same states, bit for bit
    CHECK(window_gait_states(windows, 1.0) == states);
    windows[3].imu_acc.clear();
    for (GaitState g : window_gait_states(windows, 1.0))
        CHECK(g == GaitState::unknown);
}
