#include "gait.h"

#include "window.h"

#include <unsupported/Eigen/FFT>

#include <algorithm>
#include <cmath>
#include <complex>

const char *gait_state_name(GaitState state)
{
    switch (state)
    {
    case GaitState::walking:
        return "walking";
    case GaitState::standing:
        return "standing";
    default:
        return "unknown";
    }
}

GaitSeries gait_series(const std::vector<double> &t, const std::vector<Eigen::Vector3d> &acc, double gravity_norm)
{
    GaitSeries s;
    const size_t n = std::min(t.size(), acc.size());
    if (n < 2)
        return s;
    s.t.assign(t.begin(), t.begin() + long(n));
    std::vector<double> steps(n - 1);
    for (size_t i = 0; i + 1 < n; i++)
        steps[i] = t[i + 1] - t[i];
    std::nth_element(steps.begin(), steps.begin() + long(steps.size() / 2), steps.end());
    const double step = steps[steps.size() / 2];
    if (!(step > 0.0))
        return GaitSeries{};
    s.rate_hz = 1.0 / step;
    // the gravity direction: a centred running mean of gravity_span_s (its length does not matter, it is normalised)
    const long half = std::max(1L, long(std::lround(gait_rule::gravity_span_s * s.rate_hz)) / 2);
    std::vector<Eigen::Vector3d> prefix(n + 1, Eigen::Vector3d::Zero());
    for (size_t i = 0; i < n; i++)
        prefix[i + 1] = prefix[i] + acc[i];
    s.vertical.resize(n);
    for (size_t i = 0; i < n; i++)
    {
        const long a = std::max(0L, long(i) - half), b = std::min(long(n), long(i) + half);
        Eigen::Vector3d g = prefix[size_t(b)] - prefix[size_t(a)];
        const double norm = g.norm();
        s.vertical[i] = norm > 0.0 ? acc[i].dot(g / norm) - gravity_norm : 0.0;
    }
    return s;
}

GaitState classify_gait(double clearness, double vertical_rms)
{
    if (clearness >= gait_rule::walk_clear_min && vertical_rms >= gait_rule::walk_rms_min_g)
        return GaitState::walking;
    if (vertical_rms < gait_rule::stand_rms_max_g && clearness < gait_rule::stand_clear_max)
        return GaitState::standing;
    return GaitState::unknown;
}

namespace
{
    // the first sample at or after time x
    size_t first_at(const std::vector<double> &t, double x)
    {
        return size_t(std::lower_bound(t.begin(), t.end(), x) - t.begin());
    }

    // (frequency, clearness) of the strongest value of the step band; clearness 0 when it is not a true peak
    std::pair<double, double> step_peak(const std::vector<double> &x, double rate_hz)
    {
        const int N = gait_rule::spectrum_length;
        const size_t n = x.size();
        double mean = 0.0;
        for (double v : x)
            mean += v;
        mean /= double(n);
        std::vector<double> padded(size_t(N), 0.0);
        const double pi = 3.14159265358979323846;
        for (size_t k = 0; k < n; k++)
            padded[k] = (x[k] - mean) * (n > 1 ? 0.5 - 0.5 * std::cos(2.0 * pi * double(k) / double(n - 1)) : 1.0);
        Eigen::FFT<double> fft;
        std::vector<std::complex<double>> spectrum;
        fft.fwd(spectrum, padded);
        const double df = rate_hz / double(N);
        const auto power = [&](size_t j) { return std::norm(spectrum[j]); };
        const auto in_band = [&](size_t j)
        {
            const double f = double(j) * df;
            return f >= gait_rule::step_band_low_hz && f <= gait_rule::step_band_high_hz;
        };
        size_t best = 0;
        double best_power = -1.0, ref_sum = 0.0;
        size_t ref_count = 0;
        for (size_t j = 0; j <= size_t(N / 2); j++)
        {
            const double f = double(j) * df;
            if (f >= gait_rule::reference_band_low_hz && f <= gait_rule::reference_band_high_hz)
            {
                ref_sum += power(j);
                ref_count++;
            }
            if (in_band(j) && power(j) > best_power)
            {
                best_power = power(j);
                best = j;
            }
        }
        if (best_power < 0.0 || ref_count == 0)
            return {0.0, 0.0};
        const double f = double(best) * df;
        // a true peak: higher than its neighbours and not the band's edge (a stronger motion below or above the band
        // leaks into its edge)
        if (best == 0 || !in_band(best - 1) || !in_band(best + 1) || power(best) < power(best - 1) || power(best) < power(best + 1))
            return {f, 0.0};
        const double ref_mean = ref_sum / double(ref_count);
        return {f, ref_mean > 0.0 ? best_power / ref_mean : 0.0};
    }
} // namespace

GaitReading gait_reading(const GaitSeries &series, double at_s)
{
    GaitReading r;
    if (series.t.size() < 2 || !(series.rate_hz > 0.0))
        return r;
    const size_t ns = size_t(std::lround(gait_rule::spectrum_span_s * series.rate_hz));
    const size_t nm = size_t(std::lround(gait_rule::motion_span_s * series.rate_hz));
    const size_t i0 = first_at(series.t, at_s - gait_rule::spectrum_span_s / 2.0);
    const size_t j0 = first_at(series.t, at_s - gait_rule::motion_span_s / 2.0);
    if (at_s - gait_rule::spectrum_span_s / 2.0 < series.t.front() || i0 + ns > series.t.size() || j0 + nm > series.t.size())
        return r;
    const std::vector<double> x(series.vertical.begin() + long(i0), series.vertical.begin() + long(i0 + ns));
    const auto [f, clear] = step_peak(x, series.rate_hz);
    double mean = 0.0, sq = 0.0;
    for (size_t k = j0; k < j0 + nm; k++)
        mean += series.vertical[k];
    mean /= double(nm);
    for (size_t k = j0; k < j0 + nm; k++)
        sq += (series.vertical[k] - mean) * (series.vertical[k] - mean);
    r.vertical_rms = std::sqrt(sq / double(nm));
    r.clearness = clear;
    r.step_rate_hz = f;
    r.state = classify_gait(clear, r.vertical_rms);
    return r;
}

std::vector<GaitState> window_gait_states(const std::vector<Window> &windows, double gravity_norm, std::vector<GaitReading> *readings)
{
    std::vector<GaitState> states(windows.size(), GaitState::unknown);
    std::vector<double> t;
    std::vector<Eigen::Vector3d> acc;
    for (const Window &w : windows)
    {
        if (w.imu_acc.size() != w.timestamps.size() || w.timestamps.empty())
            return states;
        for (size_t k = 0; k < w.timestamps.size(); k++)
        {
            if (!t.empty() && !(w.timestamps[k].first > t.back()))
                continue; // a node repeated across a window boundary
            t.push_back(w.timestamps[k].first);
            acc.push_back(w.imu_acc[k]);
        }
    }
    const GaitSeries series = gait_series(t, acc, gravity_norm);
    std::vector<GaitState> raw(windows.size(), GaitState::unknown);
    if (readings)
        readings->assign(windows.size(), GaitReading{});
    for (size_t i = 0; i < windows.size(); i++)
    {
        const double middle = 0.5 * (windows[i].timestamps.front().first + windows[i].timestamps.back().first);
        const GaitReading r = gait_reading(series, middle);
        raw[i] = r.state;
        if (readings)
            (*readings)[i] = r;
    }
    for (size_t i = 0; i < windows.size(); i++)
    {
        const bool before = i == 0 || raw[i - 1] == raw[i];
        const bool after = i + 1 == windows.size() || raw[i + 1] == raw[i];
        states[i] = before && after ? raw[i] : GaitState::unknown;
    }
    return states;
}
