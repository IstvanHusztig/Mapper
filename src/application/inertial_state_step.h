#pragma once

// What the window loop knows from the IMU beyond the poses: the accelerometer term with its offset and the start velocity
// (imu_always_on), and the gyro bias. How each window's priors are made from what the window before handed on, and what
// this one hands on in its turn.

#include "odometry_config.h"
#include "run_reporting.h"
#include "window.h"
#include "window_loop.h"
#include "window_steps.h"

#include <Eigen/Dense>

// accelerometer term (imu_always_on, from the second window on, like the bias): offset prior grown by its random walk
AccTerm prepare_acc_term(const Window &window, bool after_first_window, const OdometryRunSetup &setup, const WindowLoopCarry &carry,
                         const OdometryConfig &params);

// imu_always_on: is the window at rest? The rest test of predict_window_poses (window_rests) on the window's guess
bool window_at_rest(const Window &window, const OdometryRunSetup &setup, const OdometryConfig &params);

// imu_always_on: the start velocity prior (the previous window's end velocity, its covariance grown over the gap; in the first
// window with the term zero if the recording starts at rest, else the previous window's velocity with imu_velocity_initial_sigma_mps)
// and the window's velocity unknowns started from it
void prepare_velocity_state(Window &window, const PreviousVelocity &previous, bool at_rest, const OdometryRunSetup &setup,
                            const WindowLoopCarry &carry, AccTerm &t, const OdometryConfig &params);

// after the window: the end velocity becomes the next window's prior, and an estimated offset is folded into the gravity vector
void update_acc_term_after_window(const Window &window, int i, const AccTerm &t, const Eigen::Vector3d &acc_offset, WindowLoopCarry &carry,
                                  Logger &logger);

// after the window: log the estimated gyro bias (and a clamp), and carry it as the next window's prior
void update_gyro_bias_after_window(const Window &window, int i, const OdometryRunSetup &setup, WindowLoopCarry &carry,
                                   const OdometryConfig &params, Logger &logger);
