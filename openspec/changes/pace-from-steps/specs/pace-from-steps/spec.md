## ADDED Requirements

### Requirement: Step model of a recording
With `use_pace_from_steps` on, after the odometry's first round the system SHALL read the walk's state (walking with its
step rate, standing, unknown) per window from the IMU alone, and SHALL fit a step model (speed as a function of the step
rate) on the walked windows whose readings say the scans hold the travel. The model SHALL carry its own scatter, measured
on the same windows. With less than 60 s of such walking there SHALL be no model, the log SHALL say so, and the run's
result SHALL be the first round's.

#### Scenario: A walk with enough held walking
- **WHEN** a recording has 60 s or more of walked windows with an information ratio of at least 0.45
- **THEN** the log and the results JSON give the model's step length, its slope or "constant", the calibration's duration and its scatter per window and per stretch

#### Scenario: No calibration possible
- **WHEN** a recording has less than 60 s of such walking
- **THEN** the log says "no step model" with the seconds found, no window gets the term, and every output equals the setting off

### Requirement: Pace term in the walked windows of a weak section
In the second round the system SHALL add to each window that is walked throughout and lies in a weak run of the first
round's readings one term: the horizontal distance between the window's first and last node against the model's speed
times the window's duration. The term's weight SHALL come from the window's noise model, from the model's scatter per
window inflated by the measured correlation between neighbouring windows. A window that is standing, unknown, or whose
step rate lies outside the calibration's range SHALL get no term.

#### Scenario: A weak section walked at an even pace
- **WHEN** a weak run of at least ten walked windows is solved in the second round
- **THEN** each of them has a row `pace` in the per-term table, counted in the solve's total, and the window record says per window that the term was used, with its speed and sigma

#### Scenario: The sensor is picked up and turned
- **WHEN** the detector calls a window unknown
- **THEN** the window has no pace term and is solved as with the setting off

#### Scenario: The term's direction is undefined
- **WHEN** a window's horizontal move at a linearization is under 1 cm and it has no carried start velocity
- **THEN** the term is left out of that iteration and the window's record counts it

### Requirement: Second round from the first weak walked window
With a step model and at least one walked window in a weak run, the system SHALL rebuild the window loop's state before
the first such window from the first round's poses and SHALL solve the windows from there to the end again. The second
round's windows SHALL replace the first's in everything that follows (snapshot, record, loop closure, saving). The weak
runs and the model SHALL NOT be determined again from the second round.

#### Scenario: No weak walked section
- **WHEN** no walked window lies in a weak run
- **THEN** no window is solved again and every output file is byte-identical to the setting off, apart from the settings file's own key and the report's lines

#### Scenario: A weak section at the start of the walk
- **WHEN** the first weak walked window is window n
- **THEN** windows 1 to n-1 keep the first round's poses bit for bit, and the stage durations name the second round's time

#### Scenario: Replay of a second-round window
- **WHEN** `--replay-from` runs windows of the second round with the record's own settings
- **THEN** every window comes out bit for bit

### Requirement: Setting and refusals
`[pace_from_steps] use_pace_from_steps` SHALL be off by default and inside the odometry settings hash. With it off,
every result SHALL be bit-identical to the code before this change. A run with it on and without `imu_always_on` SHALL
be refused before it starts (CLI exit 1, the GUI shows why).

#### Scenario: Off
- **WHEN** the recordings of the end runs are processed with the setting off
- **THEN** each is IDENTICAL with its manifest

#### Scenario: Refused
- **WHEN** a TOML has `use_pace_from_steps = true` and `imu_always_on = false`
- **THEN** `dMapper-cmd` exits 1 with a line naming both keys, and nothing is written

### Requirement: Report of the sections
The results JSON SHALL list each weak walked section the term was used in: first and last window, seconds, the distance
from the steps with the model's sigma, the distance of the first round and of the second. The log SHALL carry one summary
line.

#### Scenario: One section
- **WHEN** a run used the term in one section
- **THEN** the JSON's `pace_from_steps` block has one entry with the three distances, and `--probe report` names the section among what the later rounds did

### Requirement: The step model checked against the scans
`tools/gait.py check` SHALL give, for every walked stretch of at least 10 s that the scans hold, the distance from the
steps with the model calibrated on the other stretches of the same recording against the distance from the poses, and
the scatter per window with its correlation between neighbours. The C++ reading SHALL give the same states and rates as
the Python on a recorded IMU file.

#### Scenario: Known answer
- **WHEN** `check` runs on a made-up walk with a known step length and planted pose distances
- **THEN** it returns that step length and a relative error of 0 within rounding, and a planted 5 % longer stretch is reported as +5 %
