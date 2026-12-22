#include "setting_reach.h"

#include <map>

namespace
{
    using R = SettingReach;
    // Every key of the TOML. Grounded on where each setting is read (2026-12-13): the window solve, its noise model and
    // the window loop's per-window steps (replayable); the map update and the carried state (mixed); load_data,
    // calculate_trajectory, compute_step_1 and the time limit (full run); the stages after the odometry (later stage).
    const std::map<std::string, SettingReach> &table()
    {
        static const std::map<std::string, SettingReach> t = {
            // version_info, paths, misc
            {"software_version", R::no_effect}, {"config_version", R::no_effect}, {"build_date", R::no_effect},
            {"current_output_dir", R::no_effect}, {"working_directory_preview", R::no_effect}, {"clear_color", R::no_effect},
            // performance: the time limit's clock; a replay with a change is clock-free
            {"real_time_threshold_seconds", R::full_run},
            // filter_points: the points as loaded and cut; decimation also thins the map's update
            {"filter_threshold_xy_inner", R::full_run}, {"filter_threshold_xy_outer", R::full_run}, {"decimation", R::mixed},
            {"threshould_output_filter", R::no_effect}, {"min_counter_concatenated_trajectory_nodes", R::no_effect},
            {"export_merged_laz", R::no_effect},
            // madgwick_filter: the IMU-only orientation before the windows
            {"fusionConventionNwu", R::full_run}, {"fusionConventionEnu", R::full_run}, {"fusionConventionNed", R::full_run},
            {"ahrs_gain", R::full_run}, {"use_remove_imu_bias_from_first_stationary_scan", R::full_run},
            {"startup_gyro_bias_nr_samples", R::full_run}, {"startup_gyro_bias_max_variance_deg2_s2", R::full_run},
            // lidar_odometry_control
            {"use_motion_from_previous_step", R::replayable}, {"nr_iter", R::replayable}, {"convergence_delta_threshold", R::replayable},
            {"window_settled_step_m", R::replayable},
            {"sliding_window_trajectory_length_threshold", R::mixed}, // the map's horizon: the captured map is the old one's
            {"max_distance_lidar", R::replayable}, {"min_distance_lidar", R::replayable}, {"min_distance_lidar_outdoor_grid", R::replayable},
            {"threshold_initial_points", R::full_run}, {"threshold_nr_poses", R::full_run}, // the first map, the window cut
            {"lm_factor_initial", R::replayable},
            {"use_exact_ndt_bucket_statistics", R::mixed}, // the captured map's cells were made with the old statistics
            // sensor_calibration, lidar_imu_extrinsics: applied to the IMU and the points at load
            {"gyro_scale_x", R::full_run}, {"gyro_scale_y", R::full_run}, {"gyro_scale_z", R::full_run},
            {"lidar_imu_lever_arm_x_m", R::full_run}, {"lidar_imu_lever_arm_y_m", R::full_run}, {"lidar_imu_lever_arm_z_m", R::full_run},
            // lidar_odometry_debug_info
            {"save_calibration_validation", R::no_effect}, {"calibration_validation_points", R::no_effect},
            {"log_iteration_convergence", R::no_effect}, {"log_stage_timing", R::no_effect}, {"log_window_diagnostics", R::no_effect}, {"log_weak_axis_diagnostics", R::no_effect},
            {"log_window_terms", R::no_effect}, {"log_window_verdict", R::no_effect}, {"log_window_noise", R::no_effect},
            {"write_window_record", R::no_effect},
            {"save_odometry_snapshot", R::no_effect}, {"capture_windows_from_s", R::no_effect}, {"capture_windows_to_s", R::no_effect},
            {"probe_snapshot_from_s", R::no_effect}, {"probe_snapshot_to_s", R::no_effect}, {"probe_snapshot_stages", R::no_effect},
            {"capture_loop_closure", R::no_effect}, {"capture_loop_closure_max_tries", R::no_effect},
            // consistency, evaluation
            {"use_consistency", R::later_stage}, {"num_constistency_iter", R::later_stage}, {"holdout_block_s", R::mixed} /* points held out of the solve and the map: the captured map was built without them */,
            // motion_model_uncertainty
            {"lidar_odometry_motion_model_x_1_sigma_m", R::replayable}, {"lidar_odometry_motion_model_y_1_sigma_m", R::replayable},
            {"lidar_odometry_motion_model_z_1_sigma_m", R::replayable}, {"lidar_odometry_motion_model_om_1_sigma_deg", R::replayable},
            {"lidar_odometry_motion_model_fi_1_sigma_deg", R::replayable}, {"lidar_odometry_motion_model_ka_1_sigma_deg", R::replayable},
            {"lidar_odometry_motion_model_acc_1_sigma_mps2", R::replayable}, {"max_prior_velocity_mps", R::replayable},
            {"prior_velocity_span_nr_samples", R::replayable}, {"use_time_scaled_rotation_sigma", R::replayable},
            {"gyro_arw_x_deg_sqrt_s", R::replayable}, {"gyro_arw_y_deg_sqrt_s", R::replayable}, {"gyro_arw_z_deg_sqrt_s", R::replayable},
            {"rotation_sigma_inflation_k", R::replayable}, {"rotation_sigma_floor_deg", R::replayable},
            // gyro_bias_estimation: switching the estimation changes what is carried; the rests' bias is taken out at load
            {"use_gyro_bias_estimation", R::mixed}, {"gyro_bias_rw_deg_s_sqrt_s", R::replayable},
            {"gyro_bias_initial_sigma_deg_s", R::full_run}, // the run's start state (start_window_loop); a capture carries its own
            {"gyro_bias_max_deg_s", R::replayable}, {"gyro_bias_from_rests", R::full_run},
            // ground_pattern: its reference is the floor of the windows before, as the run left them
            {"use_ground_pattern", R::mixed}, {"ground_pattern_sigma_m", R::mixed}, {"ground_pattern_cell_m", R::mixed}, {"ground_pattern_min_drop_m", R::mixed}, {"ground_pattern_max_range_m", R::mixed}, {"ground_pattern_reference_windows", R::mixed},
            // surface_pattern: the same with all points of the windows before
            {"use_surface_pattern", R::mixed}, {"surface_pattern_cell_m", R::mixed}, {"surface_pattern_min_range_m", R::mixed}, {"surface_pattern_max_range_m", R::mixed}, {"surface_pattern_search_m", R::mixed}, {"surface_pattern_floor_sigma_m", R::mixed}, {"surface_pattern_reference_windows", R::mixed},
            // place_after_lost_hold: what was seen before the section is in no capture
            {"use_place_after_lost_hold", R::mixed},
            {"handoff_tail_nodes", R::replayable},
            {"handoff_tail_velocity_span_nr_samples", R::replayable},
            // loop_closure, passage_fit: later stages (the loop closure's own capture and replay)
            {"use_loop_closure", R::later_stage}, {"loop_closure_segment_windows", R::later_stage}, {"loop_closure_min_path_m", R::later_stage},
            {"loop_closure_radius_per_path", R::later_stage}, {"loop_closure_edges_per_segment", R::later_stage},
            {"loop_closure_search_radius_m", R::later_stage}, {"loop_closure_max_vertical_offset_m", R::later_stage},
            {"loop_closure_max_correction_m", R::later_stage}, {"loop_closure_min_fitness", R::later_stage},
            {"loop_closure_odometry_sigma_m", R::later_stage}, {"loop_closure_odometry_sigma_deg", R::later_stage},
            {"loop_closure_odometry_from_readings", R::later_stage}, {"loop_closure_odometry_weak_ratio", R::later_stage},
            {"loop_closure_odometry_axis_tolerance_deg", R::later_stage}, {"loop_closure_odometry_accelerometer_error_mps2", R::later_stage},
            {"loop_closure_match_check", R::later_stage}, {"loop_closure_match_check_quantile", R::later_stage},
            {"loop_closure_skip_blind_edges", R::later_stage}, {"loop_closure_time_support_limit", R::later_stage}, {"loop_closure_height_drift_max_m", R::later_stage},
            {"loop_closure_fine_time_placement", R::later_stage}, {"loop_closure_fine_time_min_sigma_m", R::later_stage},
            {"loop_closure_edge_sigma_m", R::later_stage}, {"loop_closure_edge_sigma_deg", R::later_stage},
            {"loop_closure_candidates", R::later_stage}, {"loop_closure_max_residual_m", R::later_stage},
            {"loop_closure_max_residual_deg", R::later_stage}, {"loop_closure_cross_floor_max_vertical_m", R::later_stage},
            {"loop_closure_cross_floor_min_fitness", R::later_stage}, {"loop_closure_cross_floor_max_angle_deg", R::later_stage},
            {"loop_closure_cross_floor_min_time_gap_s", R::later_stage}, {"loop_closure_cross_floor_search_m", R::later_stage},
            {"loop_closure_cross_floor_min_information_ratio", R::later_stage}, {"loop_closure_cross_floor_exclude_segments", R::later_stage},
            {"loop_closure_cross_floor_only_near", R::later_stage},
            {"use_passage_fit", R::later_stage}, {"passage_fit_margin_s", R::later_stage}, {"passage_fit_updates_whole", R::later_stage},
            {"passage_fit_updates_capped", R::later_stage}, {"passage_fit_updates_damped", R::later_stage},
            {"passage_fit_dense_max_unknowns", R::later_stage}, {"passage_fit_max_unknowns", R::later_stage}, {"passage_fit_strict", R::later_stage},
            // imu_translation
            {"use_imu_translation_prediction", R::replayable}, {"imu_acc_smoothing_s", R::replayable},
            {"use_zero_velocity_detection", R::replayable}, {"zero_velocity_acc_threshold_mps2", R::replayable},
            {"zero_velocity_gyro_threshold_deg_s", R::replayable}, {"imu_acceleration_span_s", R::replayable},
            {"imu_acceleration_offset_initial_sigma_mps2", R::full_run}, // the run's start state; a capture carries its own
            {"imu_acceleration_offset_rw_mps2_sqrt_s", R::replayable},
            {"imu_always_on", R::mixed}, // switches the velocity and offset unknowns: the carried state is the old setting's
            {"imu_accel_noise_density_mps2_sqrt_hz", R::replayable}, {"imu_accel_floor_sigma_mps2", R::replayable},
            {"imu_velocity_initial_sigma_mps", R::replayable}, // read in any window whose carried velocity is not usable
            {"imu_zero_velocity_sigma_mps", R::replayable}, {"degenerate_projection_ratio", R::replayable},
            {"degenerate_projection_ratio_full", R::replayable}, {"lm_step_check", R::replayable}, {"ndt_huber_cutoff", R::replayable},
            {"ndt_information_scale", R::replayable}, {"imu_position_information_scale", R::replayable},
            {"imu_edges_follow_state", R::replayable},
            // motion_model_correction, motion_model_first_node_prior_uncertainty
            {"motion_model_correction_om", R::replayable}, {"motion_model_correction_fi", R::replayable}, {"motion_model_correction_ka", R::replayable},
            {"lidar_odometry_motion_model_fix_origin_x_1_sigma_m", R::replayable},
            {"lidar_odometry_motion_model_fix_origin_y_1_sigma_m", R::replayable},
            {"lidar_odometry_motion_model_fix_origin_z_1_sigma_m", R::replayable},
            {"lidar_odometry_motion_model_fix_origin_om_1_sigma_deg", R::replayable},
            {"lidar_odometry_motion_model_fix_origin_fi_1_sigma_deg", R::replayable},
            {"lidar_odometry_motion_model_fix_origin_ka_1_sigma_deg", R::replayable},
            // output: written after the run
            {"normalize_reflectivity", R::no_effect}, {"reflectivity_min_range_m", R::no_effect}, {"reflectivity_max_incidence_deg", R::no_effect},
            {"reflectivity_normal_radius_m", R::no_effect}, {"reflectivity_normal_voxel_m", R::no_effect},
            {"reflectivity_flatness_max", R::no_effect}, {"reflectivity_saturation_value", R::no_effect},
            {"reflectivity_range_k", R::no_effect}, {"reflectivity_range_ref_m", R::no_effect}, {"reflectivity_response", R::no_effect},
            // the NDT grids (in_out_params_indoor / _outdoor): the captured map's cells are the old size
            {"resolution_X", R::mixed}, {"resolution_Y", R::mixed}, {"resolution_Z", R::mixed}, {"bounding_box_extension", R::mixed},
        };
        return t;
    }
}

const char *setting_reach_name(SettingReach reach)
{
    switch (reach)
    {
    case SettingReach::replayable: return "replayable";
    case SettingReach::mixed: return "mixed (its effect is partly in the captured map or carried state)";
    case SettingReach::full_run: return "needs a full run";
    case SettingReach::later_stage: return "later stage (not in the odometry)";
    case SettingReach::no_effect: return "no effect on the odometry";
    }
    return "";
}

std::optional<SettingReach> setting_reach(const std::string &key)
{
    const auto it = table().find(key);
    if (it == table().end())
        return std::nullopt;
    return it->second;
}

std::vector<std::string> keys_without_reach(const std::vector<std::string> &keys)
{
    std::vector<std::string> out;
    for (const std::string &k : keys)
        if (!setting_reach(k))
            out.push_back(k);
    return out;
}
