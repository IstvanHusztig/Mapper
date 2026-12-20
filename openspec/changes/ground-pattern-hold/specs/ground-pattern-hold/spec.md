## ADDED Requirements

### Requirement: Pattern measurement of a window
With `use_ground_pattern` on, before a window's iterations the system SHALL match the reflectivity picture of the
window's floor points, placed with its guessed poses, against the picture of the floor points of the windows finished
just before it, and SHALL take the horizontal shift of the best match as the window's measurement only when the match
is clear. A window without a reference, at rest, or without a clear match SHALL have no measurement.

#### Scenario: A floor with a pattern, a known shift
- **WHEN** a made-up floor with a random reflectivity pattern is seen by two windows and the second is placed 0.30 m off
- **THEN** the measurement is 0.30 m in that direction within 2 cm

#### Scenario: A uniform floor
- **WHEN** the floor's reflectivity is the same everywhere apart from noise
- **THEN** the window has no measurement, and the run's summary counts it as not clear

### Requirement: The term
A window with a measurement SHALL get one term that holds its middle node's horizontal position at the guessed position
minus the measured shift, with the weight its noise model gives from `ground_pattern_sigma_m`. The term SHALL appear in
the per-term table as the source `ground_pattern`, counted in the solve's total.

#### Scenario: The table's sum
- **WHEN** a window with the term is linearized
- **THEN** the table's sources sum to the solve's normal equations as for every other term

### Requirement: The reading
With the per-term table on, every window's feature row SHALL carry the pattern's shift at the guess and at the result,
the peak, the second value, the common cells and clear or not, whether or not the term is used. The run SHALL log one
summary line: windows with a clear match, without, and the largest and median shift at the result.

#### Scenario: Reading without the term
- **WHEN** a run has `use_ground_pattern = false` and `log_window_terms = true`
- **THEN** the feature rows carry the reading and every result file is byte-identical to a run without the table

### Requirement: Setting, state and replay
`[ground_pattern] use_ground_pattern` SHALL be off by default and inside the odometry settings hash; with it off every
result SHALL be bit-identical to the code before this change. The reference SHALL be rebuilt by a replay from the record,
so that a window replayed with the record's own settings comes out bit for bit; a replay of a window capture made with
the setting on SHALL be refused with a line naming `--replay-from`.

#### Scenario: Off
- **WHEN** the step checks and the end runs run with the setting off
- **THEN** every guard is IDENTICAL

#### Scenario: Replay from the record
- **WHEN** windows of a run made with the setting on are replayed with `--replay-from` and the record's settings
- **THEN** every window comes out bit for bit
