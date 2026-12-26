#pragma once

// The gyro's bias from the sensor at rest at the start of a recording.

#include "imu_sample.h"

#include <Eigen/Dense>

#include <cstddef>
#include <optional>

// How long after the first sample a calm stretch is looked for [s].
constexpr double startup_gyro_bias_search_s = 5.0;
// The largest bias believed, per axis [deg/s]: a steady reading above it is a slow, even turn. The start-up biases
// measured on the Mid-360S are at most 0.56 (2026-12-26).
constexpr double startup_gyro_bias_max_deg_s = 2.0;

struct StartupGyroBias
{
    Eigen::Vector3d deg_s = Eigen::Vector3d::Zero(); // per-axis median of the calm stretch; zero when there is none
    std::optional<std::size_t> first_sample;         // where the calm stretch begins; empty: none found
    double variance = 0.0;       // summed per-axis variance of the stretch used [deg^2/s^2]
    double start_variance = 0.0; // the same for the recording's first samples
    double start_turn_deg_s = 0.0; // the largest per-axis median of the recording's first samples, without its sign
};

// Looks at stretches of nr_samples samples, one after the other from the first sample on, and takes the first one whose
// summed variance is at most max_variance and whose median is at most startup_gyro_bias_max_deg_s in size on every axis.
// The first stretch is always looked at, a later one only when it ends within startup_gyro_bias_search_s of the first
// sample. A stretch must be followed by at least one more sample.
StartupGyroBias find_startup_gyro_bias(const Imu &imu, std::size_t nr_samples, double max_variance);
