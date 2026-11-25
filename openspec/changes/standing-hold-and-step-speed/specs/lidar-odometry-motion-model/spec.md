## ADDED Requirements

### Requirement: Gait reading of a window
Every window SHALL carry a gait reading computed from the IMU alone: `walking` with a step rate, `standing`, or
`unknown`. `walking` SHALL require a clear step peak in the vertical acceleration, `standing` SHALL require the
acceleration to stay low for a stated time and no step peak, with no condition on the rotation rate, and every other
window SHALL be `unknown`. The reading SHALL be written to `window_features.csv` and kept in the window capture file.

#### Scenario: A walker with a known step rate
- **WHEN** the model walker of the tests walks straight at a step rate of 2 Hz
- **THEN** the windows of that stretch read `walking` with a step rate within 0.1 Hz of 2 Hz

#### Scenario: Standing while the sensor turns
- **WHEN** the sensor is turned at 30 degrees per second on an arm of 0.4 m while the body does not travel
- **THEN** the windows of that stretch read `standing`, and the rest test does not accept them

#### Scenario: Travel without steps
- **WHEN** the sensor travels at 0.3 m/s with irregular accelerations and no step peak
- **THEN** the windows read `unknown`

### Requirement: A standing window is held in place
With `use_standing_hold = true` a window that reads `standing` and is not at rest SHALL have its start and end
velocity measured as zero with `standing_velocity_sigma_mps`, and every node measured at the position where the
standing stretch began with `standing_reach_sigma_m`. The weights SHALL come from the noise model of the window. A
window that reads `walking` or `unknown` SHALL get neither term.

#### Scenario: A stop with a turn in a passage without surfaces along it
- **WHEN** the walker stops for 8 s and turns the sensor by 90 degrees and back where the scans hold nothing along
  the travel
- **THEN** the position along the travel changes by less than 0.5 m through the stop

#### Scenario: Off keeps the results
- **WHEN** a parameters TOML without `use_standing_hold` is loaded
- **THEN** the setting is false, the settings hash is the one before the setting existed, and the results are
  bit-identical to the results before it existed

#### Scenario: A term switched on without readings
- **WHEN** a window capture written before the gait readings existed is replayed with `use_standing_hold = true` or
  `use_step_speed = true`
- **THEN** the replay exits 1 and names the missing readings

### Requirement: The travel of a walking window is measured from the steps
With `use_step_speed = true` a window that reads `walking` SHALL have the length of its horizontal travel measured as
the speed of the step model times its duration, the speed being the step rate times a step length linear in the rate
(`walker_step_length_m`, `walker_step_length_slope_m_per_hz`), with a sigma from `step_speed_relative_sigma` and the
motion of the arm. The term SHALL measure no direction. A window that reads `standing` or `unknown`, or is at rest,
SHALL get no such term.

#### Scenario: A blind stretch at a steady pace
- **WHEN** the model walker walks 30 m at a steady pace where the scans hold nothing along the travel, with the
  constants of the step model set to the walker
- **THEN** the travelled length is within the stated relative sigma of 30 m, and no window is faster than 2.5 m/s

#### Scenario: Off keeps the results
- **WHEN** a parameters TOML without `use_step_speed` is loaded
- **THEN** the setting is false, the settings hash is the one before the setting existed, and the results are
  bit-identical to the results before it existed
