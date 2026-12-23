# surface-pattern-hold Specification

## Purpose
Holding a window by the pattern of light and dark in the recorded reflectivity of all surfaces around the sensor, as firmly as the match is sure in each direction. It matters where the shape of the scans does not tell how far the sensor moved, as along a smooth passage or an even floor.

## Requirements

### Requirement: Pattern measurement of a window from every surface
With `use_surface_pattern` on, before a window's iterations the system SHALL make a picture of cells in space from every
point of the window between the two ranges from its node, placed with its guessed poses, each cell's value its mean
recorded reflectivity minus the mean of the occupied cells around it, and SHALL compare it over shifts in all three
directions with the same picture of the windows finished just before it (`surface_pattern_reference_windows`). The measurement SHALL be the best shift, to a part of a cell, together with a
3 x 3 information matrix. No surface SHALL be named or fitted: floor, walls, ceiling and irregular surfaces take part as
cells. A window without a reference, or known to be at rest (with `imu_always_on`), SHALL have no measurement. A best
place 0.9 m or more from the guess SHALL claim nothing.

#### Scenario: A patterned floor and wall, a known shift
- **WHEN** a made-up scene with a random reflectivity pattern on its floor and on a wall is seen by two windows and the
  second is placed 0.30 m off along the wall and 0.20 m up
- **THEN** the measured shift brings it back within 2 cm in every direction

#### Scenario: Up and down from a wall alone
- **WHEN** the scene is a patterned wall without a floor and the window is placed 0.25 m too high
- **THEN** the measured shift brings it down within 2 cm, with information in the vertical direction

### Requirement: The measurement states its own uncertainty per direction
The information matrix SHALL be read from the whole score surface: how sharply the fit falls off in each direction, how
far the places that fit almost as well as the best one lie from it (also between the cells), and how far the peak stands
above what unrelated pictures give. No yes/no limit on the peak SHALL decide whether a measurement counts. A direction in which the pattern does not change SHALL get
no information. A peak near the edge of the search SHALL count for less, and one at the edge for nothing.

#### Scenario: Stripes along a wall
- **WHEN** the wall's reflectivity changes across the stripes only
- **THEN** the information along the stripes is zero and across them it is not

#### Scenario: No pattern
- **WHEN** the reflectivity is the same everywhere apart from noise
- **THEN** the information is at most 1 % of that of the patterned scene of the same shape, and with exactly equal
  values the window has no measurement

#### Scenario: The true place lies outside the search
- **WHEN** the window is placed further off than the search reaches
- **THEN** the information is at most 1 % of that of the same window placed inside

#### Scenario: Claimed and true error
- **WHEN** known shifts are planted on recorded scans (the prototype's gate P1)
- **THEN** per direction at most 3 % of the errors are beyond three claimed sigmas, with one set of constants for all
  recordings (the claim is on the cautious side)

### Requirement: The term
A window with a measurement SHALL get one term that holds its middle node's position, in all three directions, at the
guessed position plus the measured shift, weighted by the measurement's information matrix. The term SHALL appear in the
per-term table as the source `surface_pattern`, counted in the solve's total, and SHALL be a source of `--term-scale`. A
window whose measurement has no information SHALL get no term.

#### Scenario: The table's sum
- **WHEN** a window with the term is linearized
- **THEN** the table's sources sum to the solve's normal equations as for every other term

#### Scenario: A well-seen section
- **WHEN** a section the scans hold in every direction is replayed with the setting on and off
- **THEN** the path differs by at most 5 mm

### Requirement: The reading
Every solved window SHALL carry, in its readings, whether the pattern measured its travel: the claimed sigma along the
window's weak axis is 0.10 m or less. The mark SHALL be stored in the window record (since schema 4, column
`floor_measured`), the odometry snapshot and the loop closure capture; files written before SHALL still load, as not
measured. With `log_window_diagnostics` each measured window SHALL log the match at its guess and at its result. The run
SHALL log one summary line.

#### Scenario: An older record
- **WHEN** a record written before this change is read
- **THEN** it loads and its windows are not measured by the pattern

### Requirement: Setting, state and replay
`[surface_pattern] use_surface_pattern` SHALL be on in the built-in defaults and in the Livox settings files, written as off
in `settings/l2-vertical.toml` (never tried on an L2 recording), and inside the odometry settings hash; with it off nothing is computed. Values that make no picture SHALL be refused before the run.
The result SHALL NOT depend on the number of threads. The reference SHALL be rebuilt by a replay from the record, so that
a window replayed with the record's own settings comes out bit for bit; a replay of a window capture made with the setting
on SHALL be refused with a line naming `--replay-from`.

#### Scenario: A file that does not name it
- **WHEN** a settings file without the key is loaded
- **THEN** the pattern is on

#### Scenario: Off
- **WHEN** a recording is processed with the setting off
- **THEN** no picture is made and no window gets the term

#### Scenario: Replay from the record
- **WHEN** windows of a run made with the setting on are replayed with `--replay-from` and the record's settings
- **THEN** every window comes out bit for bit

#### Scenario: One thread and many
- **WHEN** the same windows are measured with one thread and with all
- **THEN** shift and information are equal bit for bit

### Requirement: One pattern hold
The code SHALL hold one pattern hold: the floor's pattern is removed, and a settings file that still has its
`[ground_pattern]` keys SHALL load, each key ignored with a message.

#### Scenario: A file with the removed keys
- **WHEN** a settings file with `use_ground_pattern = true` is loaded
- **THEN** it loads and the key is ignored with a message
