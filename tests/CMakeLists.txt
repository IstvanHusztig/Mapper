# Unit tests (doctest). They must run without recorded data, GUI or display.
add_executable(lidar_odometry_tests
  main.cpp
  smoke_test.cpp
  toml_golden_test.cpp
  solve_snapshot_file_test.cpp
  run_reporting_test.cpp
  recording_files_test.cpp
  remote_scans_test.cpp
  scan_copier_test.cpp
  keep_awake_test.cpp
  scan_downloader_test.cpp
  utf8_paths_test.cpp
  disk_point_store_test.cpp
  toml_config_repository_test.cpp
  optimizer_options_test.cpp
  window_steps_test.cpp
  holdout_test.cpp
  window_capture_test.cpp
  window_record_test.cpp
  window_terms_test.cpp
  term_queries_test.cpp
  run_result_test.cpp
  cloud_cubes_test.cpp
  full_density_test.cpp
  overview_thinning_test.cpp
  saved_result_test.cpp
  report_places_test.cpp
  report_later_test.cpp
  report_command_test.cpp
  cause_tracing_test.cpp
  lm_solver_test.cpp
  settled_steps_test.cpp
  window_verdict_test.cpp
  window_noise_model_test.cpp
  window_cut_test.cpp
  imu_kinematics_test.cpp
  normal_equations_test.cpp
  phase_timing_test.cpp
  scan_to_map_test.cpp
  ndt_map_test.cpp
  cloud_registration_test.cpp
  cloud_merge_test.cpp
  merged_result_test.cpp
  synthetic_recording.cpp
  synthetic_recording_test.cpp
  synthetic_inertial.cpp
  synthetic_inertial_test.cpp
  synthetic_routes.cpp
  synthetic_routes_test.cpp
  truth_statistics.cpp
  truth_statistics_test.cpp
  unit_cases_inertial_test.cpp
  unit_cases_ndt_test.cpp
  terms_at_truth_test.cpp
  accelerometer_noise_test.cpp
  loop_chains_test.cpp
  synthetic_loop.cpp
  synthetic_loop_test.cpp
  synthetic_loop_tables_test.cpp
  window_covariance_test.cpp
  lidar_claim_test.cpp
  odometry_snapshot_test.cpp
  folder_result_sink_test.cpp
  loop_closure_parallel_test.cpp
  loop_closure_test.cpp
  loop_fine_time_test.cpp
  consistency_test.cpp
  orientation_test.cpp
  fusion_orientation_test.cpp
  gui_view_model_test.cpp
  gui_app_settings_test.cpp
  gui_camera_test.cpp
  gui_live_pivot_test.cpp
  result_places_test.cpp
  place_notes_test.cpp
  spot_passes_test.cpp
  spot_seen_test.cpp
  place_card_test.cpp
  card_words_test.cpp
  place_report_test.cpp
  gui_frame_schedule_test.cpp
  gui_log_buffer_test.cpp
  gui_theme_test.cpp
  gui_colour_test.cpp
  gui_scene_test.cpp
  gui_picking_test.cpp
  gui_hidden_marks_test.cpp
  gui_surface_pick_test.cpp
  gui_surface_placing_test.cpp
  gui_click_gate_test.cpp
  gui_tab_book_test.cpp
  gui_run_queue_test.cpp
  gui_merge_test.cpp
  held_worker_test.cpp
  gui_tab_closing_test.cpp
  gui_node_facts_test.cpp
  gui_view_cube_test.cpp
  map_points_test.cpp
  surface_pattern_test.cpp
  place_after_lost_hold_test.cpp
  loop_height_drift_test.cpp
  loop_level_test.cpp
  reflectivity_test.cpp
  reflectivity_response_test.cpp
  settings_refusals_test.cpp
  passage_frame_test.cpp
  passage_rests_test.cpp
  passage_faces_test.cpp
  passage_stations_test.cpp
  passage_portions_test.cpp
  run_log_test.cpp
  failed_writes_test.cpp
  passage_stage_test.cpp
  passage_state_file_test.cpp
  revisit_pairs_test.cpp
  revisit_terms_test.cpp
  revisit_solve_test.cpp
  revisit_fit_test.cpp)

# the code under test comes from the layer libraries (lo_gui_view_model brings lo_infrastructure, lo_application and
# lo_domain)
target_link_libraries(lidar_odometry_tests PRIVATE lo_gui_view_model lo_infrastructure)

target_include_directories(
  lidar_odometry_tests
  PRIVATE ${EXTERNAL_LIBRARIES_DIRECTORY}/doctest
          ${EXTERNAL_LIBRARIES_DIRECTORY}/Fusion/Fusion
          ${EXTERNAL_LIBRARIES_DIRECTORY}
          ${EIGEN3_INCLUDE_DIR}
          ${EXTERNAL_LIBRARIES_DIRECTORY}/json/include
          ${LASZIP_INCLUDE_DIR}/LASzip/include
          ${EXTERNAL_LIBRARIES_DIRECTORY}/observation_equations/codes)

target_compile_definitions(lidar_odometry_tests PRIVATE LO_REPO_DIR="${REPOSITORY_DIRECTORY}")

if (MSVC)
  target_compile_options(lidar_odometry_tests PRIVATE /bigobj)
endif()

# the runtime DLLs (TBB) next to the test executable, as for dMapper
if(WIN32)
  add_custom_command(
    TARGET lidar_odometry_tests
    POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_RUNTIME_DLLS:lidar_odometry_tests> $<TARGET_FILE_DIR:lidar_odometry_tests>
    COMMAND_EXPAND_LISTS)
endif()

add_test(NAME lidar_odometry_tests COMMAND lidar_odometry_tests)

if (MSVC)
  target_compile_options(lidar_odometry_tests PRIVATE /we4715)
endif()

dmapper_utf8(lidar_odometry_tests)

# the window's panels, drawn by ImGui without a window (gui_panel_test.cpp)
set(GUI ${REPOSITORY_DIRECTORY}/src/presentation/gui)
add_executable(gui_panel_tests
  gui_panel_test.cpp
  ${GUI}/widgets.cpp
  ${GUI}/panels/places_list.cpp
  ${GUI}/panels/merge_panels.cpp
  ${GUI}/panels/downloader_panel.cpp
  ${GUI}/panels/run_panel.cpp
  ${GUI}/panels/stage_list.cpp
  ${GUI}/panels/tabs.cpp
  ${GUI}/panels/toolbar.cpp)
target_link_libraries(gui_panel_tests PRIVATE lo_gui_view_model lo_infrastructure imgui)
target_include_directories(
  gui_panel_tests
  PRIVATE ${GUI}
          ${EXTERNAL_LIBRARIES_DIRECTORY}/doctest
          ${EXTERNAL_LIBRARIES_DIRECTORY}
          ${EXTERNAL_LIBRARIES_DIRECTORY}/imgui
          ${EIGEN3_INCLUDE_DIR})
add_dependencies(lidar_odometry_tests gui_panel_tests) # built whenever the tests are
add_dependencies(lidar_odometry_tests ${CMD_NAME}) # run by tests/run_log_test.cpp and tests/utf8_paths_test.cpp
add_test(NAME gui_panel_tests COMMAND gui_panel_tests)
dmapper_utf8(gui_panel_tests)
