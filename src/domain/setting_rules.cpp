#include "setting_rules.h"

#include <algorithm>
#include <array>

namespace
{
using C = OdometryConfig;
using R = SettingReach;
using Added = SettingAdded;
using Trace = RemovedSetting::Trace;

// Each setting's reach is grounded on where it is read (2026-12-13): the window solve, its noise model and the window
// loop's per-window steps (replayable); the map update and the carried state (mixed); load_data, calculate_trajectory,
// compute_step_1 and the time limit (full run); the stages after the odometry (later stage).

constexpr SettingRule consistency[] = {
    {"use_consistency", &C::use_consistency, R::later_stage,
     "A last pass over the whole trajectory that aligns all scans with each other. Not together with the passage fit."},
    {"num_constistency_iter", &C::num_constistency_iter, R::later_stage,
     "How many rounds the consistency pass makes."},
};

constexpr SettingRule evaluation[] = {
    // points held out of the solve and the map: the captured map was built without them
    {"holdout_block_s", &C::holdout_block_s, R::mixed,
     "For tests: the points of every second block of this length are kept out of the calculation, to measure the map with them [s]. 0: off.", Added::later},
};

constexpr SettingRule filter_points[] = {
    // the points as loaded and cut; decimation also thins the map's update
    {"filter_threshold_xy_inner", &C::filter_threshold_xy_inner, R::full_run,
     "Points nearer to the sensor than this, measured horizontally, are dropped on loading [m]. It must cover the hand, the body and the housing."},
    {"filter_threshold_xy_outer", &C::filter_threshold_xy_outer, R::full_run,
     "Points farther from the sensor than this, measured horizontally, are dropped on loading [m]."},
    {"decimation", &C::decimation, R::mixed,
     "The grid by which a window's points are thinned for the odometry [m]. The saved clouds keep every point."},
    {"threshould_output_filter", &C::threshould_output_filter, R::no_effect,
     "Points nearer to the sensor than this are left out of the saved clouds [m]."},
    {"min_counter_concatenated_trajectory_nodes", &C::min_counter_concatenated_trajectory_nodes, R::no_effect,
     "The last saved chunk is only written if it has more windows than this. 0: always."},
    {"export_merged_laz", &C::export_merged_laz, R::no_effect,
     "Also saves the whole cloud as one file, scan_lio_merged.laz."},
};

constexpr SettingRule gyro_bias_estimation[] = {
    // switching the estimation changes what is carried
    {"use_gyro_bias_estimation", &C::use_gyro_bias_estimation, R::mixed,
     "Estimates the gyro's offset in every window, while walking. Must be off for the passage fit."},
    {"gyro_bias_rw_deg_s_sqrt_s", &C::gyro_bias_rw_deg_s_sqrt_s, R::replayable,
     "How quickly that offset may drift [deg/s per \xE2\x88\x9As]."},
    // the run's start state (start_window_loop); a capture carries its own
    {"gyro_bias_initial_sigma_deg_s", &C::gyro_bias_initial_sigma_deg_s, R::full_run,
     "How uncertain the offset is at the start [deg/s]."},
    {"gyro_bias_max_deg_s", &C::gyro_bias_max_deg_s, R::replayable,
     "The largest offset that is accepted, per axis [deg/s]."},
    // taken out at load
    {"gyro_bias_from_rests", &C::gyro_bias_from_rests, R::full_run,
     "Takes the gyro's offset from standing still at the start and the end of the recording. One of the two is enough; without either the recording isn't processed. The passage fit needs it.", Added::later},
    {"handoff_tail_nodes", &C::handoff_tail_nodes, R::replayable,
     "The last poses of a window, which see few points, are taken from the IMU before the next window starts from them: how many. 0: off."},
    {"handoff_tail_velocity_span_nr_samples", &C::handoff_tail_velocity_span_nr_samples, R::replayable,
     "Over how many IMU samples the speed for that is measured. 0: off."},
};

constexpr SettingRule imu_translation[] = {
    {"use_imu_translation_prediction", &C::use_imu_translation_prediction, R::replayable,
     "A window's first guess of the motion comes from the accelerometer. Off: from the speed before."},
    {"imu_acc_smoothing_s", &C::imu_acc_smoothing_s, R::replayable,
     "Over how much time the accelerometer is averaged for that [s]."},
    {"use_zero_velocity_detection", &C::use_zero_velocity_detection, R::replayable,
     "Notices when the sensor is at rest, and guesses no motion then."},
    {"zero_velocity_acc_threshold_mps2", &C::zero_velocity_acc_threshold_mps2, R::replayable,
     "At rest the acceleration stays below this [m/s\xC2\xB2]."},
    {"zero_velocity_gyro_threshold_deg_s", &C::zero_velocity_gyro_threshold_deg_s, R::replayable,
     "At rest the rotation stays below this [deg/s]."},
    {"imu_acceleration_span_s", &C::imu_acceleration_span_s, R::replayable,
     "The time between the poses whose change of speed is compared with the accelerometer [s]."},
    // the run's start state; a capture carries its own
    {"imu_acceleration_offset_initial_sigma_mps2", &C::imu_acceleration_offset_initial_sigma_mps2, R::full_run,
     "How uncertain the accelerometer's offset is at the start [m/s\xC2\xB2]."},
    {"imu_acceleration_offset_rw_mps2_sqrt_s", &C::imu_acceleration_offset_rw_mps2_sqrt_s, R::replayable,
     "How quickly that offset may drift [m/s\xC2\xB2 per \xE2\x88\x9As]."},
    // switches the velocity and offset unknowns: the carried state is the old setting's
    {"imu_always_on", &C::imu_always_on, R::mixed,
     "Uses the accelerometer in every window, which carries the walk through passages where the LiDAR sees nothing along the way. Needs IMU and LiDAR times that agree within a few ms."},
    {"imu_accel_noise_density_mps2_sqrt_hz", &C::imu_accel_noise_density_mps2_sqrt_hz, R::replayable,
     "The accelerometer's noise, measured at rest [m/s\xC2\xB2 per \xE2\x88\x9AHz]. Set per sensor."},
    {"imu_accel_floor_sigma_mps2", &C::imu_accel_floor_sigma_mps2, R::replayable,
     "The smallest error assumed for the accelerometer, for the shaking of walking [m/s\xC2\xB2]. Larger trusts it less."},
    // read in any window whose carried velocity is not usable
    {"imu_velocity_initial_sigma_mps", &C::imu_velocity_initial_sigma_mps, R::replayable,
     "How uncertain the speed is at the start, if the sensor isn't at rest [m/s]."},
    {"imu_zero_velocity_sigma_mps", &C::imu_zero_velocity_sigma_mps, R::replayable,
     "How firmly the speed is held at zero in a window at rest [m/s]. Smaller is firmer."},
    {"degenerate_projection_ratio", &C::degenerate_projection_ratio, R::replayable,
     "A direction the LiDAR holds by less than this share of its best one is left to the prediction and the IMU. Only works with degenerate_projection_ratio_full above 0."},
    {"degenerate_projection_ratio_full", &C::degenerate_projection_ratio_full, R::replayable,
     "From this share on the LiDAR counts fully; between degenerate_projection_ratio and this it fades in. 0: off."},
    {"lm_step_check", &C::lm_step_check, R::replayable,
     "A solver step that makes the fit worse is taken back.", Added::later},
    {"ndt_huber_cutoff", &C::ndt_huber_cutoff, R::replayable,
     "Points that fit the map worse than this many sigmas pull less, so odd ones do less harm. 0: off.", Added::later},
    {"ndt_information_scale", &C::ndt_information_scale, R::replayable,
     "How much the LiDAR counts against the IMU. 1: fully; 0.1: a tenth.", Added::later},
    {"imu_position_information_scale", &C::imu_position_information_scale, R::replayable,
     "How much the predicted positions count where the accelerometer is used. 1: fully.", Added::later},
    {"imu_edges_follow_state", &C::imu_edges_follow_state, R::replayable,
     "The predicted positions follow the estimated speed and accelerometer offset instead of holding on to their first guess.", Added::later},
};

constexpr SettingRule lidar_imu_extrinsics[] = {
    // applied to the points at load
    {"lidar_imu_lever_arm_x_m", &C::lidar_imu_lever_arm_x_m, R::full_run,
     "Added to every point: where the LiDAR sits, seen from the IMU, along x [m]. The negative of where the IMU sits, seen from the LiDAR. Set per sensor."},
    {"lidar_imu_lever_arm_y_m", &C::lidar_imu_lever_arm_y_m, R::full_run,
     "Added to every point: where the LiDAR sits, seen from the IMU, along y [m]. The negative of where the IMU sits, seen from the LiDAR. Set per sensor."},
    {"lidar_imu_lever_arm_z_m", &C::lidar_imu_lever_arm_z_m, R::full_run,
     "Added to every point: where the LiDAR sits, seen from the IMU, along z [m]. The negative of where the IMU sits, seen from the LiDAR. Set per sensor."},
};

constexpr SettingRule lidar_odometry_control[] = {
    {"use_motion_from_previous_step", &C::use_motion_from_previous_step, R::replayable,
     "A window's first guess goes on with the speed of the window before. Off: it starts without motion."},
    {"nr_iter", &C::nr_iter, R::replayable,
     "The most iterations for solving one window."},
    {"convergence_delta_threshold", &C::convergence_delta_threshold, R::replayable,
     "A window stops iterating when a step changes it by less than this. 1e-12 is practically never reached, so all iterations run; 0.01 is faster and slightly less sharp."},
    {"window_settled_step_m", &C::window_settled_step_m, R::replayable,
     "A window stops iterating once two steps in a row were smaller than this [m], in position, turn and speed. 0 switches it off: all iterations run.", Added::later},
    // the map's horizon: the captured map is the old one's
    {"sliding_window_trajectory_length_threshold", &C::sliding_window_trajectory_length_threshold, R::mixed,
     "After this much path the map the odometry matches against is rebuilt from the newer half of its points [m]."},
    {"max_distance_lidar", &C::max_distance_lidar, R::replayable,
     "Points farther from the sensor than this are not used by the odometry and the loop closure [m]."},
    // the first map
    {"threshold_initial_points", &C::threshold_initial_points, R::full_run,
     "How many points at the start make the first map."},
    // the window cut
    {"threshold_nr_poses", &C::threshold_nr_poses, R::full_run,
     "How many IMU samples make one window. The time they cover depends on the sensor's IMU rate. Set per sensor."},
    {"min_distance_lidar", &C::min_distance_lidar, R::replayable,
     "Points nearer to the sensor than this are not matched against the fine map, nor used by the loop closure [m]."},
    {"min_distance_lidar_outdoor_grid", &C::min_distance_lidar_outdoor_grid, R::replayable,
     "Points nearer to the sensor than this are not matched against the coarse map [m]."},
    {"lm_factor_initial", &C::lm_factor_initial, R::replayable,
     "How cautious the solver's first steps are: higher is more cautious."},
    // the captured map's cells were made with the old statistics
    {"use_exact_ndt_bucket_statistics", &C::use_exact_ndt_bucket_statistics, R::mixed,
     "Each map cell describes all of its points exactly. Off: the older, rougher description."},
};

constexpr SettingRule lidar_odometry_debug_info[] = {
    {"save_calibration_validation", &C::save_calibration_validation, R::no_effect, nullptr},
    {"calibration_validation_points", &C::calibration_validation_points, R::no_effect, nullptr},
    {"log_iteration_convergence", &C::log_iteration_convergence, R::no_effect, nullptr},
    {"log_stage_timing", &C::log_stage_timing, R::no_effect, nullptr},
    {"log_window_diagnostics", &C::log_window_diagnostics, R::no_effect, nullptr},
    {"log_weak_axis_diagnostics", &C::log_weak_axis_diagnostics, R::no_effect, nullptr},
    {"log_window_terms", &C::log_window_terms, R::no_effect, nullptr},
    {"log_window_verdict", &C::log_window_verdict, R::no_effect, nullptr},
    {"log_window_noise", &C::log_window_noise, R::no_effect, nullptr},
    {"write_window_record", &C::write_window_record, R::no_effect, nullptr},
    {"save_odometry_snapshot", &C::save_odometry_snapshot, R::no_effect, nullptr},
    {"capture_windows_from_s", &C::capture_windows_from_s, R::no_effect, nullptr},
    {"capture_windows_to_s", &C::capture_windows_to_s, R::no_effect, nullptr},
    {"probe_snapshot_from_s", &C::probe_snapshot_from_s, R::no_effect, nullptr},
    {"probe_snapshot_to_s", &C::probe_snapshot_to_s, R::no_effect, nullptr},
    {"probe_snapshot_stages", &C::probe_snapshot_stages, R::no_effect, nullptr},
    {"capture_loop_closure", &C::capture_loop_closure, R::no_effect, nullptr},
    {"capture_loop_closure_max_tries", &C::capture_loop_closure_max_tries, R::no_effect, nullptr},
};

constexpr SettingRule loop_closure[] = {
    {"use_loop_closure", &C::use_loop_closure, R::later_stage,
     "When the walk returns to a place it has been, the two visits are brought together and the drift in between is spread out."},
    {"loop_closure_segment_windows", &C::loop_closure_segment_windows, R::later_stage,
     "How many windows make one segment, the piece of the walk that is compared with others.", Added::from_the_start, LoopReplay::needs_registrations},
    {"loop_closure_min_path_m", &C::loop_closure_min_path_m, R::later_stage,
     "Two visits only count as a return if at least this much was walked between them [m]."},
    {"loop_closure_radius_per_path", &C::loop_closure_radius_per_path, R::later_stage,
     "The two visits may lie apart by at most this share of the path walked between them."},
    {"loop_closure_edges_per_segment", &C::loop_closure_edges_per_segment, R::later_stage,
     "How many returns on the same floor are kept per segment. 2: the best near and the best far one; 1: the best one."},
    {"loop_closure_search_radius_m", &C::loop_closure_search_radius_m, R::later_stage,
     "The two visits may lie apart by at most this, horizontally [m]."},
    {"loop_closure_max_vertical_offset_m", &C::loop_closure_max_vertical_offset_m, R::later_stage,
     "The two visits may lie apart by at most this in height, so that floors aren't confused [m]."},
    {"loop_closure_max_correction_m", &C::loop_closure_max_correction_m, R::later_stage,
     "How far around its guess a return on the same floor is searched for. One that would move the walk by clearly more than this is refused [m].", Added::from_the_start, LoopReplay::needs_registrations},
    {"loop_closure_min_fitness", &C::loop_closure_min_fitness, R::later_stage,
     "The share of the two scans that must lie on each other for a return to be accepted, 0 to 1."},
    {"loop_closure_odometry_sigma_m", &C::loop_closure_odometry_sigma_m, R::later_stage,
     "How uncertain the odometry's position is taken to be from one segment to the next [m]. Larger lets the loops correct more."},
    {"loop_closure_odometry_sigma_deg", &C::loop_closure_odometry_sigma_deg, R::later_stage,
     "How uncertain the odometry's rotation is taken to be from one segment to the next [deg]."},
    {"loop_closure_odometry_from_readings", &C::loop_closure_odometry_from_readings, R::later_stage,
     "Where the LiDAR couldn't hold the walk along a passage, the odometry is taken as less certain in that direction. Several other settings need it."},
    {"loop_closure_odometry_weak_ratio", &C::loop_closure_odometry_weak_ratio, R::later_stage,
     "A window whose LiDAR geometry holds its weakest direction by less than this share of its strongest is weak."},
    {"loop_closure_odometry_axis_tolerance_deg", &C::loop_closure_odometry_axis_tolerance_deg, R::later_stage,
     "Weak windows belong to the same stretch if their weak directions differ by at most this [deg]."},
    {"loop_closure_odometry_accelerometer_error_mps2", &C::loop_closure_odometry_accelerometer_error_mps2, R::later_stage,
     "The accelerometer's error from which the uncertainty of a weak stretch is calculated [m/s\xC2\xB2]."},
    {"loop_closure_match_check", &C::loop_closure_match_check, R::later_stage,
     "Tests every loop against all the others and drops the ones that contradict them."},
    {"loop_closure_match_check_quantile", &C::loop_closure_match_check_quantile, R::later_stage,
     "How sure that test must be before it drops a loop, between 0 and 1. Higher drops fewer."},
    {"loop_closure_skip_blind_edges", &C::loop_closure_skip_blind_edges, R::later_stage,
     "Inside passages that the passage fit will place, loops are not used: along a tube they can be wrong by metres."},
    {"loop_closure_time_support_limit", &C::loop_closure_time_support_limit, R::later_stage,
     "Drops a loop that is wrong along a passage, judged by the moments when its scans could see that."},
    {"loop_closure_height_drift_max_m", &C::loop_closure_height_drift_max_m, R::later_stage,
     "Joins two passes of one place that the walk's drift lifted apart by up to this, when many scans agree on it [m]. 0 = off."},
    {"loop_closure_hold_level", &C::loop_closure_hold_level, R::later_stage,
     "Keeps the map level: gravity, measured by the accelerometer, corrects the slow lean that makes heights wrong on long walks.", Added::later_as_off_now_on},
    {"loop_closure_level_sigma_deg", &C::loop_closure_level_sigma_deg, R::later_stage,
     "How closely each part of the walk follows gravity [deg]. Smaller follows it more closely, but takes over more of the accelerometer's noise."},
    {"loop_closure_fine_time_placement", &C::loop_closure_fine_time_placement, R::later_stage,
     "Places the stretches where the LiDAR saw nothing along the passage, from surfaces other visits saw. Not together with the passage fit."},
    {"loop_closure_fine_time_min_sigma_m", &C::loop_closure_fine_time_min_sigma_m, R::later_stage,
     "Only stretches at least this uncertain are placed that way [m]."},
    {"loop_closure_edge_sigma_m", &C::loop_closure_edge_sigma_m, R::later_stage,
     "How uncertain a loop's position is taken to be [m]. Smaller makes loops pull harder."},
    {"loop_closure_edge_sigma_deg", &C::loop_closure_edge_sigma_deg, R::later_stage,
     "How uncertain a loop's rotation is taken to be [deg]."},
    {"loop_closure_candidates", &C::loop_closure_candidates, R::later_stage,
     "How many possible returns on the same floor are tried per segment. More finds more and takes longer."},
    {"loop_closure_max_residual_m", &C::loop_closure_max_residual_m, R::later_stage,
     "A loop that still disagrees with the result by more than this is dropped as false [m]."},
    {"loop_closure_max_residual_deg", &C::loop_closure_max_residual_deg, R::later_stage,
     "A loop that still disagrees with the result by more than this angle is dropped as false [deg]."},
    {"loop_closure_cross_floor_max_vertical_m", &C::loop_closure_cross_floor_max_vertical_m, R::later_stage,
     "Also ties different floors together, through a stairwell or shaft, up to this height apart [m]. Works only if larger than loop_closure_max_vertical_offset_m; 0: off."},
    {"loop_closure_cross_floor_min_fitness", &C::loop_closure_cross_floor_min_fitness, R::later_stage,
     "The share of the scans that must lie on each other for such a tie, 0 to 1."},
    {"loop_closure_cross_floor_max_angle_deg", &C::loop_closure_cross_floor_max_angle_deg, R::later_stage,
     "A tie that would turn a floor by more than this is refused [deg]."},
    {"loop_closure_cross_floor_min_time_gap_s", &C::loop_closure_cross_floor_min_time_gap_s, R::later_stage,
     "At least this much time must lie between the two floors' scans [s]."},
    {"loop_closure_cross_floor_search_m", &C::loop_closure_cross_floor_search_m, R::later_stage,
     "How far around its guess such a tie is searched for [m].", Added::from_the_start, LoopReplay::needs_registrations},
    {"loop_closure_cross_floor_min_information_ratio", &C::loop_closure_cross_floor_min_information_ratio, R::later_stage,
     "What the two floors both see must hold every direction at least this well against its best one, so one wall alone isn't enough. 0: no check."},
    {"loop_closure_cross_floor_exclude_segments", &C::loop_closure_cross_floor_exclude_segments, R::later_stage,
     "For tests: segments never tied to another floor, such as 8-15,45-57."},
    {"loop_closure_cross_floor_only_near", &C::loop_closure_cross_floor_only_near, R::later_stage,
     "For tests: floors are only tied near this place, given as x y radius in metres."},
};

constexpr SettingRule madgwick_filter[] = {
    // the IMU-only orientation before the windows
    {"fusionConventionNwu", &C::fusionConventionNwu, R::full_run,
     "The IMU's axes are north, west, up (x forward, y left, z up). Switch on exactly one of the three conventions."},
    {"fusionConventionEnu", &C::fusionConventionEnu, R::full_run,
     "The IMU's axes are east, north, up. Switch on exactly one of the three conventions."},
    {"fusionConventionNed", &C::fusionConventionNed, R::full_run,
     "The IMU's axes are north, east, down. Switch on exactly one of the three conventions."},
    {"ahrs_gain", &C::ahrs_gain, R::full_run,
     "How strongly gravity, as the accelerometer feels it, corrects the gyro's tilt. Small: the gyro is trusted more, and walking disturbs the tilt less."},
    {"use_remove_imu_bias_from_first_stationary_scan", &C::use_remove_imu_bias_from_first_stationary_scan, R::full_run,
     "Takes the gyro's offset from the first moments of the recording, when the sensor is held still. Not used with gyro_bias_from_rests, which takes the offset itself."},
    {"startup_gyro_bias_nr_samples", &C::startup_gyro_bias_nr_samples, R::full_run,
     "How many IMU samples at the start that offset is taken from. The time they cover depends on the sensor's IMU rate. Set per sensor."},
    {"startup_gyro_bias_max_variance_deg2_s2", &C::startup_gyro_bias_max_variance_deg2_s2, R::full_run,
     "If those samples vary more than this, or show a steady turn of more than 2 deg/s, the sensor was moving: the next calm ones within 5 s of the start are taken; if there are none, no offset is taken [deg\xC2\xB2/s\xC2\xB2]."},
};

constexpr SettingRule misc[] = {
    {"clear_color", ClearColour{}, R::no_effect, nullptr},
};

constexpr SettingRule motion_model_correction[] = {
    {"motion_model_correction_om", &TaitBryanPose::om, R::replayable,
     "Experimental: a fixed rotation about x added to every step of the predicted motion [deg]."},
    {"motion_model_correction_fi", &TaitBryanPose::fi, R::replayable,
     "Experimental: a fixed rotation about y added to every step of the predicted motion [deg]."},
    {"motion_model_correction_ka", &TaitBryanPose::ka, R::replayable,
     "Experimental: a fixed rotation about z added to every step of the predicted motion [deg]."},
};

constexpr SettingRule motion_model_first_node_prior_uncertainty[] = {
    {"lidar_odometry_motion_model_fix_origin_x_1_sigma_m", &C::lidar_odometry_motion_model_fix_origin_x_1_sigma_m, R::replayable,
     "How firmly a window's first pose is held along x [m]. Smaller is firmer."},
    {"lidar_odometry_motion_model_fix_origin_y_1_sigma_m", &C::lidar_odometry_motion_model_fix_origin_y_1_sigma_m, R::replayable,
     "How firmly a window's first pose is held along y [m]."},
    {"lidar_odometry_motion_model_fix_origin_z_1_sigma_m", &C::lidar_odometry_motion_model_fix_origin_z_1_sigma_m, R::replayable,
     "How firmly a window's first pose is held along z [m]."},
    {"lidar_odometry_motion_model_fix_origin_om_1_sigma_deg", &C::lidar_odometry_motion_model_fix_origin_om_1_sigma_deg, R::replayable,
     "How firmly a window's first pose is held in its rotation about x [deg]."},
    {"lidar_odometry_motion_model_fix_origin_fi_1_sigma_deg", &C::lidar_odometry_motion_model_fix_origin_fi_1_sigma_deg, R::replayable,
     "How firmly a window's first pose is held in its rotation about y [deg]."},
    {"lidar_odometry_motion_model_fix_origin_ka_1_sigma_deg", &C::lidar_odometry_motion_model_fix_origin_ka_1_sigma_deg, R::replayable,
     "How firmly a window's first pose is held in its rotation about z [deg]."},
};

constexpr SettingRule motion_model_uncertainty[] = {
    {"lidar_odometry_motion_model_x_1_sigma_m", &C::lidar_odometry_motion_model_x_1_sigma_m, R::replayable,
     "How far a step between two neighbouring poses may differ from the predicted one along x [m]. Smaller trusts the prediction more."},
    {"lidar_odometry_motion_model_y_1_sigma_m", &C::lidar_odometry_motion_model_y_1_sigma_m, R::replayable,
     "How far a step between two neighbouring poses may differ from the predicted one along y [m]."},
    {"lidar_odometry_motion_model_z_1_sigma_m", &C::lidar_odometry_motion_model_z_1_sigma_m, R::replayable,
     "How far a step between two neighbouring poses may differ from the predicted one along z [m]."},
    {"lidar_odometry_motion_model_om_1_sigma_deg", &C::lidar_odometry_motion_model_om_1_sigma_deg, R::replayable,
     "How far a step's rotation about x may differ from the gyro's [deg]. Only used with use_time_scaled_rotation_sigma off."},
    {"lidar_odometry_motion_model_fi_1_sigma_deg", &C::lidar_odometry_motion_model_fi_1_sigma_deg, R::replayable,
     "How far a step's rotation about y may differ from the gyro's [deg]. Only used with use_time_scaled_rotation_sigma off."},
    {"lidar_odometry_motion_model_ka_1_sigma_deg", &C::lidar_odometry_motion_model_ka_1_sigma_deg, R::replayable,
     "How far a step's rotation about z may differ from the gyro's [deg]. Only used with use_time_scaled_rotation_sigma off."},
    {"lidar_odometry_motion_model_acc_1_sigma_mps2", &C::lidar_odometry_motion_model_acc_1_sigma_mps2, R::replayable,
     "How fast the speed may change from pose to pose [m/s\xC2\xB2]. Smaller gives a smoother path; 0: no such limit."},
    {"max_prior_velocity_mps", &C::max_prior_velocity_mps, R::replayable,
     "A window that ended faster than this is not believed, and the next one doesn't go on with its speed [m/s]."},
    {"prior_velocity_span_nr_samples", &C::prior_velocity_span_nr_samples, R::replayable,
     "Over how many IMU samples a window's end speed is measured."},
    {"use_time_scaled_rotation_sigma", &C::use_time_scaled_rotation_sigma, R::replayable,
     "Trusts the gyro by its measured noise and the time between two poses. Off: by the fixed values om, fi and ka."},
    {"gyro_arw_x_deg_sqrt_s", &C::gyro_arw_x_deg_sqrt_s, R::replayable,
     "The gyro's noise about x, measured with the sensor at rest [deg/\xE2\x88\x9As]. Set per sensor."},
    {"gyro_arw_y_deg_sqrt_s", &C::gyro_arw_y_deg_sqrt_s, R::replayable,
     "The gyro's noise about y, measured with the sensor at rest [deg/\xE2\x88\x9As]. Set per sensor."},
    {"gyro_arw_z_deg_sqrt_s", &C::gyro_arw_z_deg_sqrt_s, R::replayable,
     "The gyro's noise about z, measured with the sensor at rest [deg/\xE2\x88\x9As]. Set per sensor."},
    {"rotation_sigma_inflation_k", &C::rotation_sigma_inflation_k, R::replayable,
     "How many times larger than its noise the gyro's error is taken to be. Higher trusts the gyro less and the LiDAR more."},
    {"rotation_sigma_floor_deg", &C::rotation_sigma_floor_deg, R::replayable,
     "The smallest error assumed for the gyro between two poses [deg]."},
};

constexpr SettingRule output[] = {
    {"normalize_reflectivity", &C::normalize_reflectivity, R::no_effect,
     "Saves the reflectivity corrected for the angle at which the laser met the surface. The recorded value is saved beside it."},
    {"reflectivity_min_range_m", &C::reflectivity_min_range_m, R::no_effect,
     "Points nearer than this are marked as unreliable for reflectivity and keep their recorded value [m]."},
    {"reflectivity_max_incidence_deg", &C::reflectivity_max_incidence_deg, R::no_effect,
     "Points met at a flatter angle than this are marked as unreliable [deg]."},
    {"reflectivity_normal_radius_m", &C::reflectivity_normal_radius_m, R::no_effect,
     "The surface's direction is taken from the points within this radius [m]."},
    {"reflectivity_normal_voxel_m", &C::reflectivity_normal_voxel_m, R::no_effect,
     "The grid by which the cloud is thinned for that [m]."},
    {"reflectivity_flatness_max", &C::reflectivity_flatness_max, R::no_effect,
     "Where the points are less flat than this the surface has no clear direction, and they are marked."},
    {"reflectivity_saturation_value", &C::reflectivity_saturation_value, R::no_effect,
     "Points recorded at least this bright are marked as reflectors or saturated."},
    {"reflectivity_range_k", &C::reflectivity_range_k, R::no_effect,
     "Also corrects for the distance, by this power of it. 0: off."},
    {"reflectivity_range_ref_m", &C::reflectivity_range_ref_m, R::no_effect,
     "The distance at which that correction changes nothing [m]."},
    {"reflectivity_response", &C::reflectivity_response, R::no_effect,
     "How the reflectivity is corrected. cosine: for the angle, by a fixed law. fitted: for distance and angle, as measured on this recording's own surfaces."},
};

constexpr SettingRule passage_fit[] = {
    {"use_passage_fit", &C::use_passage_fit, R::later_stage,
     "After the loop closure, places the passages where the LiDAR saw nothing along the way and fits those walked more than once. Needs use_loop_closure, loop_closure_odometry_from_readings, loop_closure_skip_blind_edges and gyro_bias_from_rests. Not with use_consistency, use_gyro_bias_estimation or loop_closure_fine_time_placement. Takes long."},
    // the portions whose loop edges are left out are widened by it
    {"passage_fit_margin_s", &C::passage_fit_margin_s, R::later_stage,
     "How much of the walk before and after such a passage is fitted with it [s].", Added::from_the_start, LoopReplay::with_skip_blind_edges},
    {"passage_fit_updates_whole", &C::passage_fit_updates_whole, R::later_stage,
     "The fit's first updates, per level from coarse to fine, taken as they come."},
    {"passage_fit_updates_capped", &C::passage_fit_updates_capped, R::later_stage,
     "Then this many at the finest level, with a limit on how far each may move the walk."},
    {"passage_fit_updates_damped", &C::passage_fit_updates_damped, R::later_stage,
     "Then this many at the finest level, that slow down where they go back and forth."},
    {"passage_fit_dense_max_unknowns", &C::passage_fit_dense_max_unknowns, R::later_stage,
     "Up to this many unknowns (the longer the walk fitted, the more) the fit uses the dense solver, above it the one that needs less memory."},
    {"passage_fit_max_unknowns", &C::passage_fit_max_unknowns, R::later_stage,
     "A passage whose fit has more unknowns than this is not fitted."},
    {"passage_fit_strict", &C::passage_fit_strict, R::later_stage,
     "For tests on the command line: an error in the fit ends the run instead of keeping the loop closure's result."},
};

constexpr SettingRule paths[] = {
    {"current_output_dir", &RunPaths::current_output_dir, R::no_effect, nullptr},
    {"working_directory_preview", &RunPaths::working_directory_preview, R::no_effect, nullptr},
};

constexpr SettingRule performance[] = {
    // the time limit's clock; a replay with a change is clock-free
    {"real_time_threshold_seconds", &C::real_time_threshold_seconds, R::full_run,
     "The longest time one window may be solved for [s]. A window that reaches it stops early, so too low a value changes the map."},
};

constexpr SettingRule place_after_lost_hold[] = {
    // what was seen before the section is in no capture
    {"use_place_after_lost_hold", &C::use_place_after_lost_hold, R::mixed,
     "After a short time in which the scans held nothing (such as turning on the spot), compares what is seen above the ground with what was seen just before, and moves the path back if it slipped: only where one place fits clearly better than every other.", Added::later},
};

constexpr SettingRule sensor_calibration[] = {
    // applied to the IMU at load
    {"gyro_scale_x", &C::gyro_scale_x, R::full_run,
     "Corrects the gyro's scale about x: its readings are multiplied by this. 1: no correction.", Added::later},
    {"gyro_scale_y", &C::gyro_scale_y, R::full_run,
     "Corrects the gyro's scale about y. 1: no correction.", Added::later},
    {"gyro_scale_z", &C::gyro_scale_z, R::full_run,
     "Corrects the gyro's scale about z. 1: no correction.", Added::later},
};

constexpr SettingRule surface_pattern[] = {
    // its reference is the points of the windows before, as the run left them; built in as on since 2026-12-23
    {"use_surface_pattern", &C::use_surface_pattern, R::mixed,
     "Pattern matching: uses the light and dark spots on all surfaces around the sensor (floor, walls, ceiling) to measure how far it moved, where the scans' shape says nothing about it. It holds only as firmly as the match is sure, and not at all where nothing marks the place.", Added::later_as_off_now_on},
    {"surface_pattern_cell_m", &C::surface_pattern_cell_m, R::mixed,
     "The cells of the reflectivity picture [m]. Smaller takes much longer.", Added::later},
    {"surface_pattern_min_range_m", &C::surface_pattern_min_range_m, R::mixed,
     "Points nearer to the sensor than this are not used [m]: some sensors report near surfaces far too dark, and the edge of that zone would be taken for a pattern (Mid-360S: up to about 1.65 m).", Added::later},
    {"surface_pattern_max_range_m", &C::surface_pattern_max_range_m, R::mixed,
     "Points farther from the sensor than this are not used [m].", Added::later},
    {"surface_pattern_search_m", &C::surface_pattern_search_m, R::mixed,
     "How far off a window's first guess may be, in each direction [m]. Larger takes much longer.", Added::later},
    {"surface_pattern_floor_sigma_m", &C::surface_pattern_floor_sigma_m, R::mixed,
     "The most exact a match is taken to be [m]. Larger: the pattern counts for less against the other terms.", Added::later},
    {"surface_pattern_reference_windows", &C::surface_pattern_reference_windows, R::mixed,
     "How many windows before a window it is matched against.", Added::later},
};

constexpr SettingRule version_info[] = {
    {"software_version", &C::software_version, R::no_effect, nullptr},
    {"config_version", &C::config_version, R::no_effect, nullptr},
    {"build_date", &C::build_date, R::no_effect, nullptr},
};

constexpr SettingSection sections[] = {
    {"consistency", SettingStage::neither, true, consistency},
    {"evaluation", SettingStage::odometry, true, evaluation},
    {"filter_points", SettingStage::odometry, true, filter_points},
    {"gyro_bias_estimation", SettingStage::odometry, true, gyro_bias_estimation},
    {"imu_translation", SettingStage::odometry, true, imu_translation},
    {"lidar_imu_extrinsics", SettingStage::odometry, true, lidar_imu_extrinsics},
    {"lidar_odometry_control", SettingStage::odometry, true, lidar_odometry_control},
    {"lidar_odometry_debug_info", SettingStage::neither, false, lidar_odometry_debug_info},
    {"loop_closure", SettingStage::loop_closure, true, loop_closure},
    {"madgwick_filter", SettingStage::odometry, true, madgwick_filter},
    {"misc", SettingStage::neither, false, misc},
    {"motion_model_correction", SettingStage::odometry, true, motion_model_correction},
    {"motion_model_first_node_prior_uncertainty", SettingStage::odometry, true, motion_model_first_node_prior_uncertainty},
    {"motion_model_uncertainty", SettingStage::odometry, true, motion_model_uncertainty},
    {"output", SettingStage::neither, true, output},
    {"passage_fit", SettingStage::neither, true, passage_fit},
    {"paths", SettingStage::neither, false, paths},
    {"performance", SettingStage::odometry, true, performance},
    {"place_after_lost_hold", SettingStage::odometry, true, place_after_lost_hold},
    {"sensor_calibration", SettingStage::odometry, true, sensor_calibration},
    {"surface_pattern", SettingStage::odometry, true, surface_pattern},
    {"version_info", SettingStage::neither, false, version_info},
};

// resolution and extension first: the editor's order. The captured map's cells are the old size
constexpr GridSettingRule grid_rules[] = {
    {"resolution_X", &NdtGridParameters::resolution_X, R::mixed,
     "The size of this map's cells along x [m]. Smaller cells show more detail and need more memory."},
    {"resolution_Y", &NdtGridParameters::resolution_Y, R::mixed,
     "The size of this map's cells along y [m]."},
    {"resolution_Z", &NdtGridParameters::resolution_Z, R::mixed,
     "The size of this map's cells along z [m]."},
    {"bounding_box_extension", &NdtGridParameters::bounding_box_extension, R::mixed,
     "The spare room around this map's points when its box is set up [m]."},
    {"bounding_box_min_X", &NdtGridParameters::bounding_box_min_X},
    {"bounding_box_min_Y", &NdtGridParameters::bounding_box_min_Y},
    {"bounding_box_min_Z", &NdtGridParameters::bounding_box_min_Z},
    {"bounding_box_max_X", &NdtGridParameters::bounding_box_max_X},
    {"bounding_box_max_Y", &NdtGridParameters::bounding_box_max_Y},
    {"bounding_box_max_Z", &NdtGridParameters::bounding_box_max_Z},
    {"number_of_buckets_X", &NdtGridParameters::number_of_buckets_X},
    {"number_of_buckets_Y", &NdtGridParameters::number_of_buckets_Y},
    {"number_of_buckets_Z", &NdtGridParameters::number_of_buckets_Z},
    {"number_of_buckets", &NdtGridParameters::number_of_buckets},
};

constexpr std::nullopt_t any_value = std::nullopt;
constexpr RemovedSetting removed[] = {
    // 2026-11-16, stage 0 of docs/code-split-and-region-agents-plan.md
    {"degenerate_projection_all_point_normals", 0.0},
    {"carried_covariance_normal_information_only", 0.0},
    {"ndt_unmatched_point_cost", 0.0},
    {"use_mutliple_gaussian", 0.0},
    {"consistency_min_distance", any_value},
    {"use_robust_and_accurate_lidar_odometry", 0.0},
    {"distance_bucket", any_value},
    {"polar_angle_deg", any_value},
    {"azimutal_angle_deg", any_value},
    {"robust_and_accurate_lidar_odometry_iterations", any_value},
    {"distance_bucket_rigid_sf", any_value},
    {"polar_angle_deg_rigid_sf", any_value},
    {"azimutal_angle_deg_rigid_sf", any_value},
    {"robust_and_accurate_lidar_odometry_rigid_sf_iterations", any_value},
    {"max_distance_lidar_rigid_sf", any_value},
    {"rgd_sf_sigma_x_m", any_value},
    {"rgd_sf_sigma_y_m", any_value},
    {"rgd_sf_sigma_z_m", any_value},
    {"rgd_sf_sigma_om_deg", any_value},
    {"rgd_sf_sigma_fi_deg", any_value},
    {"rgd_sf_sigma_ka_deg", any_value},
    // 2026-11-25: the turn gyro weighting (off in every settings file, never measured to help)
    {"rotation_sigma_inflation_k_turn", 0.0, Trace::in_odometry_hash},
    // only tuned the removed weighting, but the odometry settings hash still counts it at 30: another value would load and then refuse every snapshot and capture made with it
    {"turn_rate_threshold_deg_s", 30.0, Trace::in_odometry_hash},
    // 2026-11-25: layer 2 of honest-inertial-carry, the joint velocity-offset carry (tested worse on the Livox 4 stall
    // replays, the user's decision), and the window sigma meant for it (never read by the code)
    {"imu_carry_joint_covariance", 0.0},
    {"imu_accel_window_sigma_mps2", 0.0},
    // 2026-11-25: the gyro rotation term in consistency (off in every settings file; removed on the user's decision)
    {"consistency_gyro_rotation_term", 0.0},
    {"consistency_gyro_sigma_scale", any_value},
    {"consistency_gyro_gate_deg", any_value},
    // 2026-11-25: the robust (Cauchy) kernel on the loop edges (off in every settings file, never run on real data;
    // removed on the user's decision)
    {"loop_closure_kernel_scale", 0.0, Trace::in_loop_closure_capture},
    // 2026-12-06: the standing hold (off in every settings file; removed on the user's decision, passage-fit-stage
    // 1.7). Every parameters file a run wrote from 2026-11-25 on names the three at these defaults.
    {"use_standing_hold", 0.0},
    {"standing_velocity_sigma_mps", any_value},
    {"standing_reach_sigma_m", any_value},
    // 2026-12-22: the floor's reflectivity pattern, replaced by that of all surfaces (use_surface_pattern; the user's
    // decision). Any value: the results made with it stay readable; a run of such a file says that it is ignored.
    {"use_ground_pattern", any_value},
    {"ground_pattern_sigma_m", any_value},
    {"ground_pattern_cell_m", any_value},
    {"ground_pattern_min_drop_m", any_value},
    {"ground_pattern_max_range_m", any_value},
    {"ground_pattern_reference_windows", any_value},
};
constexpr std::array<std::string_view, 2> removed_sections = {"robust_lidar_odometry", "ground_pattern"};

constexpr bool described_where_shown()
{
    for (const SettingSection &section : sections)
        for (const SettingRule &rule : section.settings)
            if (section.in_editor != (rule.description != nullptr && *rule.description != '\0'))
                return false;
    return true;
}
static_assert(described_where_shown(), "a setting the settings editor shows needs a description, and only such a one");

constexpr bool same_name(const char *a, const char *b)
{
    while (*a && *a == *b)
        a++, b++;
    return *a == *b;
}

constexpr bool named_once(const SettingRule &rule)
{
    int found = 0;
    for (const SettingSection &section : sections)
        for (const SettingRule &other : section.settings)
            found += same_name(rule.name, other.name);
    return found == 1;
}

constexpr bool rows_hold(std::span<const SettingRule> settings)
{
    for (const SettingRule &rule : settings)
        if (!named_once(rule) || (rule.added == Added::later_as_off_now_on && !std::holds_alternative<bool OdometryConfig::*>(rule.member)))
            return false;
    return true;
}
// a section each: the compiler limits the steps of one check
static_assert(rows_hold(consistency), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(evaluation), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(filter_points), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(gyro_bias_estimation), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(imu_translation), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(lidar_imu_extrinsics), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(lidar_odometry_control), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(lidar_odometry_debug_info), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(loop_closure), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(madgwick_filter), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(misc), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(motion_model_correction), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(motion_model_first_node_prior_uncertainty), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(motion_model_uncertainty), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(output), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(passage_fit), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(paths), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(performance), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(place_after_lost_hold), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(sensor_calibration), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(surface_pattern), "a setting has two rows, or one that is not a bool came as off");
static_assert(rows_hold(version_info), "a setting has two rows, or one that is not a bool came as off");

template <typename Rules>
auto find_by_name(const Rules &rules, std::string_view name) -> decltype(std::data(rules))
{
    const auto it = std::find_if(std::begin(rules), std::end(rules), [&](const auto &rule) { return name == rule.name; });
    return it != std::end(rules) ? &*it : nullptr;
}
} // namespace

std::span<const SettingSection> setting_sections()
{
    return sections;
}

const SettingRule *find_setting(std::string_view name)
{
    for (const SettingSection &section : sections)
        if (const SettingRule *rule = find_by_name(section.settings, name))
            return rule;
    return nullptr;
}

std::span<const GridSettingRule> grid_setting_rules()
{
    return grid_rules;
}

const GridSettingRule *find_grid_setting(std::string_view name)
{
    return find_by_name(grid_rules, name);
}

std::span<const RemovedSetting> removed_settings()
{
    return removed;
}

const RemovedSetting *find_removed_setting(std::string_view name)
{
    return find_by_name(removed, name);
}

bool is_removed_section(std::string_view name)
{
    return std::find(removed_sections.begin(), removed_sections.end(), name) != removed_sections.end();
}

OdometryConfig settings_when_added()
{
    OdometryConfig config;
    for (const SettingSection &section : sections)
        for (const SettingRule &rule : section.settings)
            if (rule.added == Added::later_as_off_now_on)
                config.*std::get<bool OdometryConfig::*>(rule.member) = false;
    return config;
}
