#include "inertial_state_step.h"

#include "angle_units.h"
#include "window_noise_model.h"

#include <algorithm>
#include <iomanip>

AccTerm prepare_acc_term(const Window &window, bool after_first_window, const OdometryRunSetup &setup, const WindowLoopCarry &carry,
                         const OdometryConfig &params)
{
    AccTerm t;
    t.offset_cov = carry.acc_offset_cov;
    t.window_duration_s = window.timestamps.size() > 1
                              ? window.timestamps.back().first - window.timestamps.front().first
                              : 0.0;
    if (setup.always_on && after_first_window && window.imu_acc.size() == window.poses.size())
    {
        const double rw = params.imu_acceleration_offset_rw_mps2_sqrt_s;
        t.options.enabled = true;
        t.options.acc = &window.imu_acc;
        t.options.gravity = carry.acc_gravity;
        t.options.to_mps2 = 9.80665 / carry.acc_gravity.norm();
        t.options.span_s = params.imu_acceleration_span_s;
        t.options.offset_prior_cov = random_walk_prior_cov(carry.acc_offset_cov, rw, t.window_duration_s);
        t.offset_cov = t.options.offset_prior_cov;
        t.options.noise_density_mps2_sqrt_hz = params.imu_accel_noise_density_mps2_sqrt_hz;
        t.options.floor_sigma_mps2 = params.imu_accel_floor_sigma_mps2;
        t.options.position_information_scale = params.imu_position_information_scale;
        t.options.zero_velocity_sigma_mps = params.imu_zero_velocity_sigma_mps;
        t.options.edges_follow_state = params.imu_edges_follow_state;
    }
    return t;
}

bool window_at_rest(const Window &window, const OdometryRunSetup &setup, const OdometryConfig &params)
{
    if (window.imu_acc.size() != window.poses.size() || window.imu_angles.size() != window.poses.size() ||
        window.timestamps.size() != window.poses.size())
        return false;
    return window_rests(window.poses, window.timestamps, window.imu_acc, window.imu_angles, setup.gravity_norm,
                        params.zero_velocity_acc_threshold_mps2, params.zero_velocity_gyro_threshold_deg_s * DEG_TO_RAD);
}

void prepare_velocity_state(Window &window, const PreviousVelocity &previous, bool at_rest, const OdometryRunSetup &setup,
                            const WindowLoopCarry &carry, AccTerm &t, const OdometryConfig &params)
{
    if (!t.options.enabled)
        return;
    const double initial = params.imu_velocity_initial_sigma_mps, rest = params.imu_zero_velocity_sigma_mps;
    Eigen::Vector3d mean = previous.use ? previous.velocity : Eigen::Vector3d::Zero();
    Eigen::Matrix3d cov = Eigen::Matrix3d::Identity() * (initial * initial);
    if (carry.velocity_valid && carry.velocity_mean.norm() <= params.max_prior_velocity_mps)
    {
        const double gap = std::max(window.timestamps.front().first - carry.velocity_time_s, 0.0);
        const double density = params.imu_accel_noise_density_mps2_sqrt_hz, floor = params.imu_accel_floor_sigma_mps2;
        mean = carry.velocity_mean;
        cov = velocity_prior_cov_over_gap(carry.velocity_cov, density, floor, gap);
    }
    else if (!carry.velocity_valid && carry.first_window_at_rest)
    {
        mean.setZero();
        cov = Eigen::Matrix3d::Identity() * (rest * rest);
    }
    t.options.velocity_prior_mean = mean;
    t.options.velocity_prior_cov = cov;
    t.options.at_rest = at_rest;
    window.velocity.start = mean;
    window.velocity.end = mean;
}

void update_acc_term_after_window(const Window &window, int i, const AccTerm &t, const Eigen::Vector3d &acc_offset, WindowLoopCarry &carry,
                                  Logger &logger)
{
    if (t.options.enabled)
    {
        carry.velocity_valid = true;
        carry.velocity_mean = window.velocity.end;
        carry.velocity_cov = window.velocity.end_covariance;
        carry.velocity_time_s = window.timestamps.back().first;
        carry.acc_term_windows++;
        // fold the estimated offset into the gravity vector; its uncertainty carries over as the next prior
        carry.acc_gravity += acc_offset / t.options.to_mps2;
        carry.acc_offset_cov = t.offset_cov;
        {
            const Eigen::Vector3d s = t.offset_cov.diagonal().cwiseMax(0.0).cwiseSqrt();
            log_info(logger) << "acceleration offset [m/s^2] window " << i + 1 << ": " << std::fixed << std::setprecision(3)
                             << acc_offset.x() << " " << acc_offset.y() << " " << acc_offset.z() << " (1-sigma "
                             << s.x() << " " << s.y() << " " << s.z() << ")";
        }
    }
}

void update_gyro_bias_after_window(const Window &window, int i, const OdometryRunSetup &setup, WindowLoopCarry &carry,
                                   const OdometryConfig &params, Logger &logger)
{
    if (setup.rotation_options.estimate_bias)
    {
        const Eigen::Vector3d b_deg = window.gyro_bias.mean * RAD_TO_DEG;
        const Eigen::Vector3d s_deg = window.gyro_bias.covariance.diagonal().cwiseMax(0.0).cwiseSqrt() * RAD_TO_DEG;
        log_info(logger) << "gyro bias [deg/s] window " << i + 1 << ": " << std::fixed << std::setprecision(3)
                         << b_deg.x() << " " << b_deg.y() << " " << b_deg.z() << " (1-sigma "
                         << s_deg.x() << " " << s_deg.y() << " " << s_deg.z() << ")";
        if ((window.gyro_bias.mean.cwiseAbs().array() >= setup.rotation_options.bias_max_rad_s * (1.0 - 1e-9)).any())
            log_info(logger) << "WARNING: gyro bias clamped to +-" << params.gyro_bias_max_deg_s << " deg/s in window " << i + 1 << "\n";

        carry.bias = window.gyro_bias;
    }
}
