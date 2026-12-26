# sensor-settings Specification

## Purpose
Makes dMapper independent of one LiDAR model: every value that differs between sensors comes from the settings file, and the repository ships one tuned settings file per supported sensor.

## Requirements

### Requirement: Sensor values come from the settings file
Every value that depends on the sensor SHALL be a setting that the TOML loads and saves. The processing code SHALL NOT contain a number that only fits one sensor's IMU rate, noise or geometry. That covers:
- the IMU noise values;
- the LiDAR–IMU lever arm;
- the point filter's range;
- the window length in IMU samples;
- the tail re-propagation length;
- the start-up gyro bias window and gate.

When a setting is missing from the TOML, its built-in default SHALL apply as before.

#### Scenario: Two sensors without a rebuild
- **WHEN** one dMapper build processes a recording of each supported sensor, each with its own settings file
- **THEN** both runs complete with that sensor's values, and no code change or rebuild is needed between them

### Requirement: Start-up gyro bias window and gate are settings
When the start-up stationary bias is enabled (`use_remove_imu_bias_from_first_stationary_scan`), it SHALL be estimated from a stretch of `startup_gyro_bias_nr_samples` IMU samples, as the per-axis median. A stretch is movement when the summed per-axis variance of its samples exceeds `startup_gyro_bias_max_variance_deg2_s2`, or when its per-axis median is above 2 deg/s on any axis (a fixed limit, not a setting), so that a slow, even turn is not taken for the bias. The first stretch, from the first sample, SHALL be used when it is not movement; otherwise the next stretches, back to back, SHALL be looked at and the first one that is not movement and ends within 5 s of the first sample SHALL be used. When there is none, the bias SHALL be zero. The defaults SHALL be 1000 samples and 5.0 deg²/s². When the recording has no more IMU samples than the window, the bias SHALL be zero.

#### Scenario: Defaults reproduce the previous behaviour
- **WHEN** a recording is processed with settings that don't set the two keys, or that set them to 1000 and 5.0
- **THEN** the results are bit-identical with the results from before the settings existed

#### Scenario: Movement at the start, calm later
- **WHEN** the first stretch of samples is movement and a later stretch that ends within 5 s of the first sample is calm
- **THEN** the start-up bias is the per-axis median of the first such calm stretch, and the log says after how many seconds it starts

#### Scenario: Slow, even turn at the start
- **WHEN** the first stretch of samples has a low variance and a median above 2 deg/s on an axis
- **THEN** it is movement: the next stretches are looked at, and the log names the turn and its limit

#### Scenario: No calm stretch within 5 s
- **WHEN** every stretch that ends within 5 s of the first sample is movement
- **THEN** the start-up bias is zero and a warning says so

#### Scenario: Window sized for a slower IMU
- **WHEN** the settings set `startup_gyro_bias_nr_samples = 200` for a 200 Hz IMU
- **THEN** the start-up bias is the median of the first 200 samples, which is 1 s of data

### Requirement: One shipped settings file per supported sensor
The repository SHALL ship `settings/l2-vertical.toml` for the Unitree L2 and `settings/livox-vertical.toml` for the Livox Mid-360S, both for the vertical handheld mount. Each SHALL load without error, and SHALL save back to the same values (golden TOML test). A file whose values are not yet measured SHALL say so in its header. The Livox file's gyro noise (`gyro_arw_x/y/z_deg_sqrt_s`) SHALL be the values measured on the Livox gyro at rest, without inflation (`rotation_sigma_inflation_k` = 1), and its comment SHALL name the recording and time span they were measured on.

#### Scenario: Both sensor files load
- **WHEN** the unit tests load `settings/l2-vertical.toml` and `settings/livox-vertical.toml` and save them again
- **THEN** each saved file equals its golden TOML

#### Scenario: Renamed L2 file keeps its values
- **WHEN** the CLI processes `44_short` with `settings/l2-vertical.toml`
- **THEN** the result is bit-identical with the `44_short` manifest made with the former `settings/lidar-vertical.toml`

#### Scenario: The Livox file carries the Livox gyro's measured noise
- **WHEN** `settings/livox-vertical.toml` is read
- **THEN** its gyro ARW values are 0.0094 / 0.0224 / 0.0144 °/√s with inflation 1 and floor 0.0002°, and its comment names `raw data/livox/4`, 2–20 s, as their source

### Requirement: User documentation is sensor-neutral
The user documentation SHALL describe the sensor in general terms (the LiDAR, the IMU). It SHALL NOT contain results or defects of one sensor or one recording. That covers `README.md`, the HTML docs in `docs/`, and the code comments. Sensor-specific facts and their sources SHALL live only in that sensor's settings file and hardware sheet in `settings/`.

#### Scenario: No L2 history in the user docs
- **WHEN** the user documentation and code comments are searched for "Unitree", "L2" and "recording 44"
- **THEN** the only hits are names of settings files or hardware sheets

### Requirement: Gyro scale is a sensor setting
The settings `gyro_scale_x`, `gyro_scale_y` and `gyro_scale_z` SHALL multiply the gyro rate of every IMU sample on
that sensor axis when the recording is loaded, before any part of the processing reads the gyro (orientation filter,
start-up bias, windows). The defaults SHALL be 1.0, and at 1.0 an axis SHALL be left untouched. When any axis differs
from 1.0 the run SHALL log the three factors once.

#### Scenario: Defaults change nothing
- **WHEN** a recording is processed with settings that don't set the three keys, or set them to 1.0
- **THEN** the results are bit-identical with the results from before the settings existed

#### Scenario: Setting replaces an edited recording
- **WHEN** a recording is processed with `gyro_scale_z = 1.004`
- **THEN** each gyro z rate the processing sees is the parsed value times 1.004, rounded once to float; it equals
  that of a copy of the recording whose gyro z column was multiplied by 1.004, except for a value now and then that
  is one float step off because the CSV reader does not round decimals exactly

#### Scenario: Snapshots made before the setting
- **WHEN** an odometry snapshot or window capture written before the setting existed is used with settings that
  leave the three keys at 1.0
- **THEN** it is accepted as before

### Requirement: The Livox settings file carries the measured gyro scale
`settings/livox-vertical.toml` SHALL set the gyro scale measured on the Livox Mid-360S, and its header SHALL say
where the value comes from. The L2 settings file SHALL keep the defaults until a scale is measured for it.

#### Scenario: Livox file after the change
- **WHEN** the unit tests load `settings/livox-vertical.toml`
- **THEN** `gyro_scale_z` is the measured value and the saved file equals its golden TOML
