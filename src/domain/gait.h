#pragma once

// The gait reading of a hand-held recording (change passage-stations-and-standing-hold, design D1): from the accelerometer
// alone, is the person walking, standing, or neither established? Two separate tests, each on its own evidence; nothing
// is asked of the rotation rate, so a sensor turned on the arm by a person who stands reads standing. The constants are
// the frozen rule of experiments/passages/gait/RULE.md (prototype tools/gait.py).

#include <Eigen/Dense>

#include <vector>

struct Window;

enum class GaitState
{
    unknown,
    walking,
    standing
};

const char *gait_state_name(GaitState state);

namespace gait_rule
{
constexpr double gravity_span_s = 1.0;    // the mean of the accelerometer that gives the gravity direction in the body frame
constexpr double spectrum_span_s = 4.0;   // span of the step spectrum, centred on the reading's time
constexpr double motion_span_s = 2.0;     // span of the vertical motion's rms, centred on the reading's time
constexpr double step_band_low_hz = 1.2;
constexpr double step_band_high_hz = 2.6;
constexpr double reference_band_low_hz = 0.3;
constexpr double reference_band_high_hz = 6.0;
constexpr double walk_clear_min = 6.0;    // a step peak's power over the mean power of the reference band, for walking
constexpr double stand_clear_max = 10.0;  // the most a standing reading may show
constexpr double walk_rms_min_g = 0.040;  // the vertical motion's rms, at least, for walking [accelerometer units, g]
constexpr double stand_rms_max_g = 0.035; // ... below, for standing
constexpr int spectrum_length = 1 << 17;  // the zero-padded spectrum (0.004 Hz at 500 Hz)
} // namespace gait_rule

struct GaitReading
{
    GaitState state = GaitState::unknown;
    double step_rate_hz = 0.0;  // the step peak's frequency (only meaningful when walking)
    double clearness = 0.0;     // 0 when the band's largest value is not a peak
    double vertical_rms = 0.0;  // [accelerometer units]
};

// a series of accelerometer samples [accelerometer units, body frame] at increasing times [s]
struct GaitSeries
{
    std::vector<double> t;
    std::vector<double> vertical; // the specific force along the gravity direction, minus its mean size
    double rate_hz = 0.0;         // the samples' rate (1 / the median step)
};

// the vertical acceleration of a series: the specific force along a gravity_span_s mean of the accelerometer (the
// gravity direction in the body frame), minus 1 g (gravity_norm, in the accelerometer's units)
GaitSeries gait_series(const std::vector<double> &t, const std::vector<Eigen::Vector3d> &acc, double gravity_norm);

// the reading at time at_s; unknown where a span reaches beyond the series
GaitReading gait_reading(const GaitSeries &series, double at_s);

// the classification of one reading's two values (the rule's logic, for the tests)
GaitState classify_gait(double clearness, double vertical_rms);

// one state per window, from all windows' nodes in order (their timestamps and raw accelerometer): the reading at the
// window's middle; a window is standing or walking only if the readings of the windows before and after it are the same
// (a window next to a change of state is unknown). Unknown for every window when a window has no accelerometer.
std::vector<GaitState> window_gait_states(const std::vector<Window> &windows, double gravity_norm, std::vector<GaitReading> *readings = nullptr);
