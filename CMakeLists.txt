cmake_minimum_required(VERSION 4.0.0)

set(CMAKE_POLICY_VERSION_MINIMUM 3.5)

# the application and executable name (dMapper.exe)
set(APP_NAME dMapper)
project(${APP_NAME})

# dMapper's version, set only here: year, release of the year, and a letter before the final one (27.1a = 2027, first
# release, alpha). In the result files' names and contents, the window and the program files' properties
# (src/domain/dmapper_version.h, src/presentation/gui/resource.rc).
set(DMAPPER_VERSION_MAJOR 27)
set(DMAPPER_VERSION_MINOR 1)
set(DMAPPER_VERSION_LETTER "a")
add_compile_definitions(
  DMAPPER_VERSION_MAJOR=${DMAPPER_VERSION_MAJOR}
  DMAPPER_VERSION_MINOR=${DMAPPER_VERSION_MINOR}
  DMAPPER_VERSION="${DMAPPER_VERSION_MAJOR}.${DMAPPER_VERSION_MINOR}${DMAPPER_VERSION_LETTER}"
)

set(OpenGL_GL_PREFERENCE GLVND)
set(CMAKE_CXX_STANDARD 20)

# CPU Architecture optimization options
set(HD_CPU_OPTIMIZATION "AUTO" CACHE STRING "CPU optimization target (AUTO, INTEL, AMD, ARM, GENERIC)")
set_property(CACHE HD_CPU_OPTIMIZATION PROPERTY STRINGS AUTO INTEL AMD ARM GENERIC)

if (MSVC)
    add_definitions(-D_HAS_STD_BYTE=0)

    # one floating-point mode (/fp:precise, MSVC's default) for every build: /fp:fast gained 0-2 % and made results depend on how the
    # compiler happened to order sums (see docs/PERFORMANCE.md)
    set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /O2 /GL /fp:precise")
    set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} /O2 /GL /fp:precise")
    set(CMAKE_EXE_LINKER_FLAGS_RELEASE "${CMAKE_EXE_LINKER_FLAGS_RELEASE} /LTCG")
    set(CMAKE_SHARED_LINKER_FLAGS_RELEASE "${CMAKE_SHARED_LINKER_FLAGS_RELEASE} /LTCG")
    set(CMAKE_STATIC_LINKER_FLAGS_RELEASE "${CMAKE_STATIC_LINKER_FLAGS_RELEASE} /LTCG")

    if(HD_CPU_OPTIMIZATION STREQUAL "AMD")
        set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /Oi /Ot /Oy")
        set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} /Oi /Ot /Oy")
        message(STATUS "Enabling AMD-optimized build for MSVC")
    elseif(HD_CPU_OPTIMIZATION STREQUAL "INTEL")
        set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /O2")
        set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} /O2")
        message(STATUS "Enabling Intel-optimized build for MSVC")
    elseif(HD_CPU_OPTIMIZATION STREQUAL "ARM")
        set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /O2")
        set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} /O2")
        message(STATUS "Enabling ARM-optimized build for MSVC")
    elseif(HD_CPU_OPTIMIZATION STREQUAL "AUTO")
        cmake_host_system_information(RESULT CPU_VENDOR QUERY PROCESSOR_DESCRIPTION)
        cmake_host_system_information(RESULT CPU_ARCH QUERY PROCESSOR_DESCRIPTION)
        if(CPU_ARCH MATCHES "arm" OR CPU_ARCH MATCHES "aarch64" OR CMAKE_SYSTEM_PROCESSOR MATCHES "arm" OR CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
            set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /O2")
            set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} /O2")
            message(STATUS "Auto-detected ARM processor - enabling ARM optimizations")
        elseif(CPU_VENDOR MATCHES "AMD")
            set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} /Oi /Ot /Oy")
            set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} /Oi /Ot /Oy")
            message(STATUS "Auto-detected AMD processor - enabling AMD optimizations")
        else()
            message(STATUS "Auto-detected Intel/Generic processor - using conservative optimizations")
        endif()
    else()
        message(STATUS "Using generic optimizations for MSVC")
    endif()
else()
    if(HD_CPU_OPTIMIZATION STREQUAL "AMD")
        set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3 -march=x86-64 -mtune=generic -DNDEBUG")
        set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -O3 -march=x86-64 -mtune=generic -DNDEBUG")
        message(STATUS "Enabling AMD-optimized build for GCC/Clang")
    elseif(HD_CPU_OPTIMIZATION STREQUAL "INTEL")
        set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O2 -march=x86-64 -mtune=intel -DNDEBUG")
        set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -O2 -march=x86-64 -mtune=intel -DNDEBUG")
        message(STATUS "Enabling Intel-optimized build for GCC/Clang")
    elseif(HD_CPU_OPTIMIZATION STREQUAL "ARM")
        if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64" OR CMAKE_SYSTEM_PROCESSOR MATCHES "arm64")
            set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3 -march=armv8-a -DNDEBUG")
            set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -O3 -march=armv8-a -DNDEBUG")
            message(STATUS "Enabling ARM64/AArch64 optimizations for GCC/Clang")
        else()
            set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3 -march=armv7-a -DNDEBUG")
            set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -O3 -march=armv7-a -DNDEBUG")
            message(STATUS "Enabling ARM32 optimizations for GCC/Clang")
        endif()
    elseif(HD_CPU_OPTIMIZATION STREQUAL "AUTO")
        cmake_host_system_information(RESULT CPU_VENDOR QUERY PROCESSOR_DESCRIPTION)
        if(CMAKE_SYSTEM_PROCESSOR MATCHES "arm" OR CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64" OR CMAKE_SYSTEM_PROCESSOR MATCHES "arm64")
            if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64" OR CMAKE_SYSTEM_PROCESSOR MATCHES "arm64")
                set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3 -march=armv8-a -DNDEBUG")
                set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -O3 -march=armv8-a -DNDEBUG")
                message(STATUS "Auto-detected ARM64 processor - enabling ARM optimizations")
            else()
                set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3 -march=armv7-a -DNDEBUG")
                set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -O3 -march=armv7-a -DNDEBUG")
                message(STATUS "Auto-detected ARM32 processor - enabling ARM optimizations")
            endif()
        elseif(CPU_VENDOR MATCHES "AMD")
            set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O3 -march=x86-64 -mtune=generic -DNDEBUG")
            set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -O3 -march=x86-64 -mtune=generic -DNDEBUG")
            message(STATUS "Auto-detected AMD processor - enabling AMD optimizations")
        else()
            set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O2 -march=x86-64 -mtune=intel -DNDEBUG")
            set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -O2 -march=x86-64 -mtune=intel -DNDEBUG")
            message(STATUS "Auto-detected Intel/Generic processor - using Intel optimizations")
        endif()
    else()
        set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} -O2 -march=x86-64 -DNDEBUG")
        set(CMAKE_C_FLAGS_RELEASE "${CMAKE_C_FLAGS_RELEASE} -O2 -march=x86-64 -DNDEBUG")
        message(STATUS "Using generic optimizations for GCC/Clang")
    endif()
endif()

find_package(OpenGL REQUIRED)

add_definitions(-D_USE_MATH_DEFINES)

get_filename_component(REPOSITORY_DIRECTORY ${CMAKE_CURRENT_LIST_DIR} ABSOLUTE)
set(EXTERNAL_LIBRARIES_DIRECTORY ${REPOSITORY_DIRECTORY}/3rdparty)

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)

include(cmake/platform.cmake)
include(cmake/imgui.cmake)

add_subdirectory(${EXTERNAL_LIBRARIES_DIRECTORY}/eigen)
set(EIGEN3_INCLUDE_DIR ${EXTERNAL_LIBRARIES_DIRECTORY}/eigen)
message(STATUS "Using bundled Eigen3 : ${EIGEN3_INCLUDE_DIR}")

# GLFW (the GUI's window and input), a static library. Its documentation, examples, tests and Wayland protocol files are
# not vendored
set(GLFW_LIBRARY_TYPE STATIC CACHE STRING "" FORCE)
set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_WAYLAND OFF CACHE BOOL "" FORCE)
set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
add_subdirectory(${EXTERNAL_LIBRARIES_DIRECTORY}/glfw)

# glad: the OpenGL 3.3 core functions, generated once (the command is in gl.h)
add_library(glad STATIC ${EXTERNAL_LIBRARIES_DIRECTORY}/glad/src/gl.c)
target_include_directories(glad PUBLIC ${EXTERNAL_LIBRARIES_DIRECTORY}/glad/include)

add_subdirectory(${EXTERNAL_LIBRARIES_DIRECTORY}/LASzip)
set(LASZIP_INCLUDE_DIR ${EXTERNAL_LIBRARIES_DIRECTORY})
set(LASZIP_LIBRARY laszip)

set(TBB_TEST OFF CACHE BOOL "" FORCE)
set(TBB_EXAMPLES OFF CACHE BOOL "" FORCE)
set(TBB_STRICT OFF CACHE BOOL "" FORCE)
set(TBBMALLOC_BUILD OFF CACHE BOOL "" FORCE)
set(TBB_CPF OFF CACHE BOOL "" FORCE)
add_subdirectory(${EXTERNAL_LIBRARIES_DIRECTORY}/oneTBB)

add_subdirectory(${EXTERNAL_LIBRARIES_DIRECTORY}/Fusion/Fusion)

# libssh2: the Downloader's connection to dLidar, with Windows' own encryption functions (3rdparty/libssh2/README_dMapper.md)
file(GLOB SSH2_SOURCES ${EXTERNAL_LIBRARIES_DIRECTORY}/libssh2/src/*.c)
list(REMOVE_ITEM SSH2_SOURCES ${EXTERNAL_LIBRARIES_DIRECTORY}/libssh2/src/blowfish.c) # included by bcrypt_pbkdf.c
add_library(ssh2 STATIC ${SSH2_SOURCES})
target_include_directories(ssh2 PUBLIC ${EXTERNAL_LIBRARIES_DIRECTORY}/libssh2/include)
target_compile_definitions(ssh2 PRIVATE LIBSSH2_WINCNG LIBSSH2_ECDSA_WINCNG)
target_link_libraries(ssh2 PUBLIC ws2_32 bcrypt crypt32)

# ---- layers (docs/ARCHITECTURE.md): each library gets only the include directories its layer may use, so a file that
# includes something its layer must not see doesn't compile ----

# domain: entities and the optimizers. Eigen, manif and observation_equations only; no LASzip, json, GL, ImGui, Fusion
# or TBB directories
add_library(lo_domain STATIC
  src/domain/ndt_map.cpp
  src/domain/normal_equations.cpp
  src/domain/imu_kinematics.cpp
  src/domain/window_steps.cpp
  src/domain/passage_faces.cpp
  src/domain/passage_stations.cpp
  src/domain/passage_portions.cpp
  src/domain/revisit_patches.cpp
  src/domain/revisit_pairs.cpp
  src/domain/revisit_terms.cpp
  src/domain/revisit_solve.cpp
  src/domain/revisit_fit.cpp
  src/domain/revisit_carry.cpp
  src/domain/revisit_witness.cpp
  src/domain/optimizer_options.cpp
  src/domain/scan_to_map.cpp
  src/domain/window_equations.cpp
  src/domain/window_solver.cpp
  src/domain/surface_pattern.cpp
  src/domain/place_after_lost_hold.cpp
  src/domain/motion_model_terms.cpp
  src/domain/accelerometer_term.cpp
  src/domain/ndt_term.cpp
  src/domain/window_term_table.cpp
  src/domain/window_solve_snapshot.cpp
  src/domain/lm_solver.cpp
  src/domain/settled_steps.cpp
  src/domain/window_problem.cpp
  src/domain/window_verdict.cpp
  src/domain/window_noise_model.cpp
  src/domain/reflectivity.cpp
  src/domain/reflectivity_response.cpp
  src/domain/setting_rules.cpp
  src/domain/settings_refusals.cpp
  src/domain/passage_rests.cpp
  src/domain/startup_gyro_bias.cpp
  src/domain/cloud_registration.cpp
  src/domain/cloud_merge.cpp)
target_include_directories(lo_domain PUBLIC
  src/domain
  ${EIGEN3_INCLUDE_DIR}
  ${EXTERNAL_LIBRARIES_DIRECTORY}/manif/include
  ${EXTERNAL_LIBRARIES_DIRECTORY}/observation_equations/codes)

# application: the use cases and the ports (input, output and service ports). Nothing third-party beyond the domain's:
# the AHRS (Fusion) and the parallel loops (TBB) are reached through OrientationEstimator and ParallelExecutor
add_library(lo_application STATIC
  src/application/odometry_pipeline.cpp
  src/application/planned_stages.cpp
  src/application/lidar_odometry.cpp
  src/application/run_odometry.cpp
  src/application/iteration_convergence_log.cpp
  src/application/odometry_timing_log.cpp
  src/application/window_diagnostics.cpp
  src/application/inertial_state_step.cpp
  src/application/reference_map_step.cpp
  src/application/map_points.cpp
  src/application/window_hand_off.cpp
  src/application/window_term_records.cpp
  src/application/surface_pattern_step.cpp
  src/application/lost_hold_step.cpp
  src/application/loop_height_drift.cpp
  src/application/loop_level.cpp
  src/application/loop_closure.cpp
  src/application/loop_edge_search.cpp
  src/application/loop_edge_reading.cpp
  src/application/close_loops.cpp
  src/application/loop_closure_replay.cpp
  src/application/loop_fine_time.cpp
  src/application/loop_fine_time_step.cpp
  src/application/consistency.cpp
  src/application/passage_stage.cpp
  src/application/passage_inputs.cpp
  src/application/passage_checks.cpp
  src/application/window_replay.cpp
  src/application/window_record.cpp
  src/application/probe_rows.cpp
  src/application/term_queries.cpp
  src/application/probe_registry.cpp
  src/application/run_result.cpp
  src/application/full_density.cpp
  src/application/cloud_cubes.cpp
  src/application/overview_thinning.cpp
  src/application/saved_result.cpp
  src/application/report_places.cpp
  src/application/result_places.cpp
  src/application/place_notes.cpp
  src/application/spot_passes.cpp
  src/application/lidar_hold.cpp
  src/application/place_card.cpp
  src/application/report_later.cpp
  src/application/report_command.cpp
  src/application/setting_reach.cpp
  src/application/replay_command.cpp
  src/application/remote_scans.cpp
  src/application/replay_diff.cpp)
target_include_directories(lo_application PUBLIC src/application)
target_link_libraries(lo_application PUBLIC lo_domain)

# infrastructure: the adapters (folders, LAZ, CSV, TOML, JSON, console, the Fusion AHRS, the TBB executor), with the
# include directories of those libraries only: no ImGui, GLFW or GL
add_library(lo_infrastructure STATIC
  src/infrastructure/recording_folder_source.cpp
  src/infrastructure/recording_files.cpp
  src/infrastructure/recording_hashes.cpp
  src/infrastructure/sha256.cpp
  src/infrastructure/run_log_file.cpp
  src/infrastructure/run_folder.cpp
  src/infrastructure/run_outputs.cpp
  src/infrastructure/disk_point_store.cpp
  src/infrastructure/folder_preview_sink.cpp
  src/infrastructure/laz_export.cpp
  src/infrastructure/laz_file_check.cpp
  src/infrastructure/folder_inputs.cpp
  src/infrastructure/fusion_orientation_estimator.cpp
  src/infrastructure/run_services.cpp
  src/infrastructure/tbb_executor.cpp
  src/infrastructure/folder_result_sink.cpp
  src/infrastructure/folder_passage_report.cpp
  src/infrastructure/process_memory.cpp
  src/infrastructure/passage_state_file.cpp
  src/infrastructure/toml_io.cpp
  src/infrastructure/toml_config_repository.cpp
  src/infrastructure/setting_list.cpp
  src/infrastructure/setting_file.cpp
  src/infrastructure/odometry_snapshot_file.cpp
  src/infrastructure/window_capture_file.cpp
  src/infrastructure/loop_closure_capture_file.cpp
  src/infrastructure/window_term_csv.cpp
  src/infrastructure/solve_snapshot_file.cpp
  src/infrastructure/probe_rows_csv.cpp
  src/infrastructure/run_result_folder.cpp
  src/infrastructure/loop_closure_summary_json.cpp
  src/infrastructure/merged_result.cpp
  src/infrastructure/overview_file.cpp
  src/infrastructure/place_export.cpp
  src/infrastructure/saved_result_folder.cpp
  src/infrastructure/memory_budget.cpp
  src/infrastructure/place_notes_file.cpp
  src/infrastructure/replay_poses_csv.cpp
  src/infrastructure/iteration_table_csv.cpp
  src/infrastructure/window_record_file.cpp
  src/infrastructure/sftp_scanner.cpp
  src/infrastructure/windows_password_store.cpp
  src/infrastructure/dlidar_search.cpp
  src/infrastructure/scan_copier.cpp
  src/infrastructure/durable_file.cpp
  src/infrastructure/keep_awake.cpp
  src/infrastructure/console_reporting.cpp)
target_include_directories(lo_infrastructure
  PUBLIC src/infrastructure
  PRIVATE ${EXTERNAL_LIBRARIES_DIRECTORY}/json/include
          ${EXTERNAL_LIBRARIES_DIRECTORY}/csv-parser
          ${LASZIP_INCLUDE_DIR}/LASzip/include
          ${EXTERNAL_LIBRARIES_DIRECTORY}/Fusion/Fusion)
target_link_libraries(lo_infrastructure PUBLIC lo_application PRIVATE ${PLATFORM_LASZIP_LIB} Fusion ssh2 ${PLATFORM_MISCELLANEOUS_LIBS})
if(WIN32)
  target_link_libraries(lo_infrastructure PRIVATE dnsapi advapi32) # the search for dLidars, the password store
endif()

# the build's identity (git commit, uncommitted changes, configuration) for the results JSON: build_info.h, refreshed at
# every build by cmake/build_info.cmake
string(TOUPPER "${CMAKE_BUILD_TYPE}" BUILD_TYPE_UPPER)
get_directory_property(DMAPPER_DIRECTORY_DEFINITIONS COMPILE_DEFINITIONS)
string(REPLACE ";" " " DMAPPER_DIRECTORY_DEFINITIONS "${DMAPPER_DIRECTORY_DEFINITIONS}")
set(BUILD_INFO_HEADER ${CMAKE_BINARY_DIR}/generated/build_info.h)
add_custom_target(build_info ALL
  COMMAND ${CMAKE_COMMAND}
          -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
          -DOUTPUT=${BUILD_INFO_HEADER}
          -DBUILD_TYPE=${CMAKE_BUILD_TYPE}
          "-DCOMPILER=${CMAKE_CXX_COMPILER_ID} ${CMAKE_CXX_COMPILER_VERSION}"
          "-DCXX_FLAGS=${CMAKE_CXX_FLAGS} ${CMAKE_CXX_FLAGS_${BUILD_TYPE_UPPER}}"
          "-DCOMPILE_DEFINITIONS=${DMAPPER_DIRECTORY_DEFINITIONS}"
          -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/build_info.cmake
  BYPRODUCTS ${BUILD_INFO_HEADER}
  COMMENT "build_info.h"
  VERBATIM) # the version is a text: its quotes would cut the definitions off
add_dependencies(lo_infrastructure build_info)
target_include_directories(lo_infrastructure PRIVATE ${CMAKE_BINARY_DIR}/generated)

# presentation: the GUI's view-model (its state and actions) and camera. Only the infrastructure's include directories, no
# ImGui, GLFW, GL or file dialogs, so it builds and is tested without a display
add_library(lo_gui_view_model STATIC
  src/presentation/gui/gui_view_model.cpp
  src/presentation/gui/open_result.cpp
  src/presentation/gui/opened_results.cpp
  src/presentation/gui/run_follower.cpp
  src/presentation/gui/tab_book.cpp
  src/presentation/gui/app_settings.cpp
  src/presentation/gui/clock_text.cpp
  src/presentation/gui/held_worker.cpp
  src/presentation/gui/place_exporter.cpp
  src/presentation/gui/cloud_merger.cpp
  src/presentation/gui/merge_choice.cpp
  src/presentation/gui/merge_follower.cpp
  src/presentation/gui/scan_downloader.cpp
  src/presentation/gui/downloader_tab.cpp
  src/presentation/gui/download_follower.cpp
  src/presentation/gui/place_marks.cpp
  src/presentation/gui/spot_seen.cpp
  src/presentation/gui/card_words.cpp
  src/presentation/gui/card_book.cpp
  src/presentation/gui/place_report.cpp
  src/presentation/gui/shortcuts.cpp
  src/presentation/gui/log_buffer.cpp
  src/presentation/gui/camera.cpp
  src/presentation/gui/live_pivot.cpp
  src/presentation/gui/theme.cpp
  src/presentation/gui/view_cube.cpp
  src/presentation/gui/colour.cpp
  src/presentation/gui/scene.cpp
  src/presentation/gui/picking.cpp
  src/presentation/gui/hidden_marks.cpp
  src/presentation/gui/surface_pick.cpp
  src/presentation/gui/surface_placing.cpp
  src/presentation/gui/node_facts.cpp
  src/presentation/gui/session_places.cpp
  src/presentation/gui/run_view.cpp)
target_include_directories(lo_gui_view_model PUBLIC src/presentation/gui)
target_link_libraries(lo_gui_view_model PUBLIC lo_infrastructure)

if (MSVC)
  target_compile_options(lo_domain PRIVATE /bigobj)
  target_compile_options(lo_application PRIVATE /bigobj)
  target_compile_options(lo_infrastructure PRIVATE /bigobj)
  # a function that can end without returning a value is an error (C4715 is off by default; code-review finding C27)
  target_compile_options(lo_domain PRIVATE /we4715)
  target_compile_options(lo_application PRIVATE /we4715)
  target_compile_options(lo_infrastructure PRIVATE /we4715)
  target_compile_options(lo_gui_view_model PRIVATE /we4715)
endif()

# presentation (CLI, GUI) and the composition root
set(SOURCES
  src/presentation/gui/app.cpp
  src/presentation/gui/app.h
  src/presentation/gui/renderer.cpp
  src/presentation/gui/renderer.h
  src/presentation/gui/view_input.cpp
  src/presentation/gui/view_input.h
  src/presentation/gui/window_frame.cpp
  src/presentation/gui/window_frame.h
  src/presentation/gui/widgets.cpp
  src/presentation/gui/widgets.h
  src/presentation/gui/panels/log_panel.cpp
  src/presentation/gui/panels/log_panel.h
  src/presentation/gui/panels/settings_editor.cpp
  src/presentation/gui/panels/settings_editor.h
  src/presentation/gui/panels/panels.h
  src/presentation/gui/panels/places_list.cpp
  src/presentation/gui/panels/merge_panels.cpp
  src/presentation/gui/panels/downloader_panel.cpp
  src/presentation/gui/panels/run_panel.cpp
  src/presentation/gui/panels/stage_list.cpp
  src/presentation/gui/panels/toolbar.cpp
  src/presentation/gui/panels/tabs.cpp
  src/presentation/gui/panels/status_bar.cpp
  src/presentation/gui/panels/overlays.cpp
  src/presentation/gui/file_dialogs.cpp
  src/presentation/gui/file_dialogs.h
  src/main_gui.cpp
)
# the command line (dMapper-cmd.exe)
set(CMD_SOURCES
  src/main.cpp
  src/presentation/format_time.h
  src/presentation/cli/cli.cpp
  src/presentation/cli/cli.h
  src/presentation/cli/loop_closure_replay_cli.cpp
  src/presentation/cli/probe_cli.cpp
  src/presentation/cli/replay_from_cli.cpp
)

if(WIN32)
    list(APPEND SOURCES src/presentation/gui/resource.rc)
    list(APPEND CMD_SOURCES src/presentation/gui/resource.rc)
endif()

# Every program of dMapper gets this: UTF-8 as its code page (src/presentation/utf8.manifest), so a path with any letter
# reaches the files (the user, 2026-12-19: a folder named erdő was not found). Called for each add_executable.
function(dmapper_utf8 target)
    if(WIN32)
        target_sources(${target} PRIVATE ${CMAKE_SOURCE_DIR}/src/presentation/utf8.manifest)
    endif()
endfunction()

# two programs (the user, 2026-12-16): dMapper.exe is the window, without a console (WIN32 subsystem, main() kept as the
# entry point); dMapper-cmd.exe is the command line, which never opens a window
set(CMD_NAME ${APP_NAME}-cmd)
add_executable(${APP_NAME} WIN32 ${SOURCES})
add_executable(${CMD_NAME} ${CMD_SOURCES})
dmapper_utf8(${APP_NAME})
dmapper_utf8(${CMD_NAME})
if (MSVC)
    target_link_options(${APP_NAME} PRIVATE /ENTRY:mainCRTStartup)
endif()

target_include_directories(
  ${CMD_NAME}
  PRIVATE src/presentation
          src/presentation/cli
          ${EXTERNAL_LIBRARIES_DIRECTORY}
          ${EIGEN3_INCLUDE_DIR}
          ${EXTERNAL_LIBRARIES_DIRECTORY}/json/include
          ${LASZIP_INCLUDE_DIR}/LASzip/include
          ${EXTERNAL_LIBRARIES_DIRECTORY}/observation_equations/codes
          ${EXTERNAL_LIBRARIES_DIRECTORY}/Fusion/Fusion
          ${EXTERNAL_LIBRARIES_DIRECTORY}/manif/include)

target_link_libraries(
          ${CMD_NAME}
          PRIVATE lo_infrastructure
          Fusion
          ${PLATFORM_LASZIP_LIB}
          ${PLATFORM_MISCELLANEOUS_LIBS})

target_include_directories(
  ${APP_NAME}
  PRIVATE src/presentation
          src/presentation/gui
          ${EXTERNAL_LIBRARIES_DIRECTORY}
          ${EIGEN3_INCLUDE_DIR}
          ${EXTERNAL_LIBRARIES_DIRECTORY}/imgui
          ${EXTERNAL_LIBRARIES_DIRECTORY}/imgui/backends
          ${EXTERNAL_LIBRARIES_DIRECTORY}/json/include
          ${EXTERNAL_LIBRARIES_DIRECTORY}/portable-file-dialogs
          ${LASZIP_INCLUDE_DIR}/LASzip/include
          ${EXTERNAL_LIBRARIES_DIRECTORY}/observation_equations/codes
          ${EXTERNAL_LIBRARIES_DIRECTORY}/Fusion/Fusion
          ${EXTERNAL_LIBRARIES_DIRECTORY}/manif/include)

target_link_libraries(
          ${APP_NAME}
          PRIVATE lo_gui_view_model
          lo_infrastructure
          Fusion
          ${OPENGL_gl_LIBRARY}
          ${PLATFORM_LASZIP_LIB}
          ${PLATFORM_MISCELLANEOUS_LIBS}
          imgui
          glfw
          glad)

if(WIN32)
  add_custom_command(
    TARGET ${APP_NAME}
    POST_BUILD
    COMMAND
      ${CMAKE_COMMAND} -E copy $<TARGET_RUNTIME_DLLS:${APP_NAME}>
      $<TARGET_FILE_DIR:${APP_NAME}>
    COMMAND_EXPAND_LISTS)
  add_custom_command(
    TARGET ${CMD_NAME}
    POST_BUILD
    COMMAND
      ${CMAKE_COMMAND} -E copy $<TARGET_RUNTIME_DLLS:${CMD_NAME}>
      $<TARGET_FILE_DIR:${CMD_NAME}>
    COMMAND_EXPAND_LISTS)

  # the settings the GUI starts with, beside the exe: copied only when the shipped file changes, not at every build, as the
  # GUI's settings editor saves into them
  set(DEFAULT_SETTINGS_STAMP "${CMAKE_CURRENT_BINARY_DIR}/default_settings.stamp")
  add_custom_command(
    OUTPUT "${DEFAULT_SETTINGS_STAMP}"
    COMMAND ${CMAKE_COMMAND} -E make_directory $<TARGET_FILE_DIR:${APP_NAME}>
    COMMAND ${CMAKE_COMMAND} -E copy
            "${CMAKE_CURRENT_SOURCE_DIR}/settings/default_settings.toml"
            $<TARGET_FILE_DIR:${APP_NAME}>
    COMMAND ${CMAKE_COMMAND} -E touch "${DEFAULT_SETTINGS_STAMP}"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/settings/default_settings.toml")
  add_custom_target(default_settings DEPENDS "${DEFAULT_SETTINGS_STAMP}")
  add_dependencies(${APP_NAME} default_settings)
endif()

if (MSVC)
    target_compile_options(${APP_NAME} PRIVATE /bigobj /we4715)
    target_compile_options(${CMD_NAME} PRIVATE /bigobj /we4715)
endif()

install(TARGETS ${APP_NAME} ${CMD_NAME} DESTINATION bin)

# unit tests: build the lidar_odometry_tests target, run with ctest --test-dir out/build/<preset>
enable_testing()
add_subdirectory(tests)

# tools/render_bench: how fast the GUI's renderer draws a saved result's cloud at several point budgets (per-term-probes
# 10.0); needs a display
add_executable(render_bench tools/render_bench/render_bench.cpp tools/render_bench/surface_reference.cpp tools/render_bench/tile_bench.cpp src/presentation/gui/renderer.cpp)
dmapper_utf8(render_bench)
target_include_directories(render_bench PRIVATE src/presentation/gui ${EIGEN3_INCLUDE_DIR} ${LASZIP_INCLUDE_DIR}/LASzip/include)
target_link_libraries(render_bench PRIVATE lo_gui_view_model ${OPENGL_gl_LIBRARY} ${PLATFORM_LASZIP_LIB} glfw glad)
if(WIN32)
  target_link_libraries(render_bench PRIVATE psapi)
  add_custom_command(
    TARGET render_bench
    POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_RUNTIME_DLLS:render_bench> $<TARGET_FILE_DIR:render_bench>
    COMMAND_EXPAND_LISTS)
endif()

# tools/dlidar_check: the connection to a dLidar without the window (who answers, the scans, the speed)
add_executable(dlidar_check tools/dlidar_check/dlidar_check.cpp)
dmapper_utf8(dlidar_check)
target_link_libraries(dlidar_check PRIVATE lo_infrastructure)
if(WIN32)
  add_custom_command(
    TARGET dlidar_check
    POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_RUNTIME_DLLS:dlidar_check> $<TARGET_FILE_DIR:dlidar_check>
    COMMAND_EXPAND_LISTS)
endif()

# tools/cut_recording: cuts a time range of a recording into a new input folder (LASzip only)
add_executable(cut_recording tools/cut_recording/cut_recording.cpp)
dmapper_utf8(cut_recording)
target_include_directories(cut_recording PRIVATE ${LASZIP_INCLUDE_DIR}/LASzip/include)
target_link_libraries(cut_recording PRIVATE ${PLATFORM_LASZIP_LIB})
if(WIN32)
  add_custom_command(
    TARGET cut_recording
    POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_RUNTIME_DLLS:cut_recording> $<TARGET_FILE_DIR:cut_recording>
    COMMAND_EXPAND_LISTS)
endif()
