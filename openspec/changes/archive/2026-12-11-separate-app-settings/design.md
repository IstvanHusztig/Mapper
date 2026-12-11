# Design

## Context

- All settings are members of `OdometryConfig`, loaded by `TomlIO` from sections. `clear_color` (`GuiPreferences`) is the
  one app setting in the file; nothing draws with it any more.
- The per-term table is already computed only with `log_window_terms` on (`record_window_terms`); it is off in every
  shipped file. It is computed after the window's iterations, outside the time that `real_time_threshold_seconds`
  limits, so it makes a run longer (about 9 % in a replay) but doesn't take time from the window's solve.
- `odometry_settings_hash` leaves whole sections out by name, `lidar_odometry_debug_info` among them; a setting that
  moves between sections could change the hash and make old snapshots and captures unusable.
- The window verdict and `Window::readings` are always computed: the trajectory's colours need the first, loop closure
  the second. They are not analysis options.

## Goals / Non-Goals

**Goals:** every setting has one clear place; diagnostics cost nothing unless asked for; the view is remembered.
**Non-Goals:** renaming or removing run settings; changing the command line; new analysis views.

## Decisions

### D1 What goes where

| Today's section | Settings | Goes to |
|---|---|---|
| `performance` | time limit per window | **run** (it can change the map) |
| `filter_points`, `madgwick_filter`, `lidar_odometry_control`, `in_out_params_*` | filters, orientation, odometry, map grids | **run** |
| `sensor_calibration`, `lidar_imu_extrinsics` | gyro scale, lever arm | **run** |
| `motion_model_*`, `gyro_bias_estimation`, `imu_translation` | IMU and noise model | **run** |
| `loop_closure`, `passage_fit`, `consistency` | the stages after the odometry | **run** |
| `evaluation` | hold-out | **run** (it changes the map) |
| `output` | normalized reflectivity | **run** (it changes the saved clouds) |
| `lidar_odometry_debug_info`: `log_window_terms`, `log_window_verdict`, `log_window_noise`, `log_window_diagnostics`, `log_iteration_convergence`, `log_stage_timing` | per-term table and logs | **app**, Analysis menu; in the file for the command line only |
| the rest of `lidar_odometry_debug_info` | captures, snapshot, calibration preview | **command line only**: stays in the file, not shown in the GUI |
| `misc` | `clear_color` | stays loadable, unused (open question) |
| `version_info`, `paths` | | unchanged, not editable |
| not saved today | theme, colour mode, trajectory colouring, point size, edge shading, cloud / trajectory / cube / axes shown, run panel and log open, log height | **app** |

`passage_fit_strict` sits in `passage_fit` and only sets the command line's exit code; it stays there.

### D2 One parameter file, unchanged; the app settings in a second file
The sections keep their names, so the hash, the shipped files, the tools and every old file stay valid. Moving the
diagnostics out of the parameter file was rejected: the replays and tools switch them on through it.

### D3 In the GUI the Analysis menu decides alone
At a run's start the view-model copies the config and sets its diagnostics from the app settings; the captures and
snapshot are off. "On if either says so" was rejected: a loaded file could then switch on work the user doesn't see.

### D4 `%APPDATA%\dMapper\app_settings.toml`
Not next to the exe: every build tree has its own, and an install folder may be read-only. Written to a temporary file
and renamed; saved at most once a second and at exit. With two dMappers open the last one to save wins.

### D5 The per-term files of a GUI run
The GUI's result folder is made only when saving, so the records are kept in memory (a `WindowTermSink`) and written with
the result. A run that fails or is closed writes none. The same records can feed the node card later.

## Risks / Trade-offs

- [The editor hides a diagnostic the user's file sets] → one log line at loading names the ignored keys.
- [Memory for the records on a long recording] → measured on 44_short before it is accepted (task 3.4).
- [A view option added later isn't saved] → one table of the app settings, as `TomlIO::POINTERS`; a test saves and
  loads every entry.

## Open Questions

- Remove `clear_color`? Nothing uses it. Proposed: keep it loadable here and decide in `settings-audit`.
