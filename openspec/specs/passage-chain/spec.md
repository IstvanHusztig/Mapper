# passage-chain Specification

## Purpose
One command from the repo that corrects a recording's blind stretches after dMapper. It runs dMapper with derived
settings, then the stations and the revisit fit with the schedule accepted on recording 9, and writes the corrected
cloud. Its general measures are kept apart from a check that is valid for recording 9 only.

## Requirements

### Requirement: The chain runs from the repo without written-in paths

The chain SHALL take the recording folder and the work folder as arguments. It SHALL find dMapper's executable from the
repo's build or take it as an argument, and SHALL refuse to start, naming what is missing, when the executable, the
recording or a needed tool is not there. Each step SHALL write into the work folder and SHALL be skipped when its output
already exists.

#### Scenario: A missing executable
- **WHEN** the chain is started on a repo without a Release build and without an executable given
- **THEN** it stops before the first step and names the missing executable

#### Scenario: A step already done
- **WHEN** the chain is started again on a work folder whose stations step has its output
- **THEN** the stations step is skipped and logged as kept, and the later steps run

### Requirement: The settings are derived from a shipped sensor file

The chain SHALL write its odometry and capture settings files into the work folder from a given sensor settings file
plus a fixed list of changes, and SHALL log the list. From `settings/livox-vertical.toml`, the derived files SHALL equal
the settings recording 9's accepted result was made with, in every setting.

#### Scenario: Recording 9's settings
- **WHEN** the chain derives its two settings files from `settings/livox-vertical.toml`
- **THEN** every setting equals the one in recording 9's `settings_bias_off_g.toml` and `settings_bias_off_lc_g.toml`

### Requirement: The chain needs rests and says so

The chain SHALL find the start and end rests from the IMU. With one rest it SHALL use that rest's gyro bias for the
whole recording and say so. With none it SHALL stop before the odometry and say why.

#### Scenario: No rest
- **WHEN** a made-up recording has no still second at either end
- **THEN** the chain stops after the rests step and names the missing rests

### Requirement: General measures and the recording-9 check are kept apart

The chain SHALL run its general measures on every recording: the run health, the motion reading per level, the
stations' and the fit's reports, the share of the walk not judged. Measures that assume one straight passage or
recording 9's places SHALL be in a separate check, valid for recording 9 only. The chain's summary SHALL name a
straight-axis measure as not valid where the walked line leaves a straight axis.

#### Scenario: A passage that is not straight
- **WHEN** the chain runs on a recording whose walked line departs from a straight axis by more than the stated limit
- **THEN** the summary reports the general measures and names the straight-axis measures as not valid there

### Requirement: The chain from the repo reproduces the accepted result

On recording 9 the chain from the repo SHALL reproduce its accepted results within stated limits: by default (portions,
margin 20 s) the result accepted on 2026-12-05 (`chain\portions\gate_m20`), and with the whole walk asked for the
chain result accepted on 2026-12-02 (`chain\full_rec9`): the recess on both passes, the stairs, the walls between the
passes, and the report card.

#### Scenario: Recording 9, the default
- **WHEN** the chain from the repo runs on recording 9 without naming a fit
- **THEN** the recess edges, the stairs' differences, the walls' agreement and the report card are within the limits stated in the design against `chain\portions\gate_m20`

#### Scenario: Recording 9
- **WHEN** the chain from the repo runs on recording 9 with the whole walk asked for
- **THEN** the recess edges, the stairs' differences, the walls' agreement and the report card are within the limits stated in the design against `chain\full_rec9`

### Requirement: The fit's reports use the confirmed normal and report every update

The revisit fit SHALL take a pair's class for its counts and its term table from the confirmed normal the fit uses, and
SHALL report the costs after every update, the last of each level included. Neither SHALL change a fitted position.

#### Scenario: A pair near a class boundary
- **WHEN** a made-up pair's own normal and its confirmed normal fall in different classes
- **THEN** the counts and the term table use the confirmed normal's class

#### Scenario: Positions unchanged
- **WHEN** the fit runs on the test walk before and after the change
- **THEN** every fitted position is identical

### Requirement: The reference fit reads the IMU and the stations as dMapper does

The Python revisit fit SHALL apply the gyro scale of the settings it is given to the raw gyro samples before its gyro
terms, as dMapper's load does, and SHALL say in its log which scale it applied. The stations step SHALL write its
placement and the witness its displacement and sigma with full digits (round-trip exact), and the fit SHALL read
them so. The gyro term's bias columns SHALL be the exact derivative (as the stage's requirement states).

#### Scenario: A settings file with a gyro scale
- **WHEN** the chain runs with settings whose `gyro_scale_z` is 1.004
- **THEN** the fit's gyro samples about z are the raw ones times 1.004, and its log names the scale

#### Scenario: Full digits
- **WHEN** a station's time is 31.22804 s
- **THEN** the stations file holds 31.22804 (or more digits) and the fit reads that value
