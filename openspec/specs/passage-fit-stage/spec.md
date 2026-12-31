# passage-fit-stage Specification

## Purpose
dMapper's own passage stage: after the loop closure it places the blind stretches of a walk along their passages (the
stations) and fits the portions of the walk that pass a place twice, as the accepted Python chain does. This spec says
where the stage runs, what it refuses, when a result is published, how it fails safe, what it reports, and how it is
checked against the Python chain.

## Requirements

### Requirement: The stage is off by default, and off means unchanged

The setting `[passage_fit] use_passage_fit` SHALL be off by default and in every shipped settings file except
`settings/livox-vertical-passages.toml`. With it off, and with `gyro_bias_from_rests` off, every output file of a run
SHALL be bit for bit what the build before this change gives, except the parameters file a run writes, which names
the new settings at their defaults. The settings of `[passage_fit]` SHALL be outside the
odometry settings hash, so an odometry snapshot serves any of their values; `gyro_bias_from_rests` SHALL be inside it.

#### Scenario: The guards with the stage off
- **WHEN** the step checks and the end runs run with the shipped settings
- **THEN** every guard, replay and manifest reads IDENTICAL

#### Scenario: A snapshot and the stage's settings
- **WHEN** a run with `--from-snapshot` uses a settings file that differs from the snapshot's only in `[passage_fit]`
- **THEN** the snapshot is accepted

#### Scenario: A snapshot and the rests setting
- **WHEN** a run with `--from-snapshot` uses a settings file whose `gyro_bias_from_rests` differs from the snapshot's
- **THEN** the snapshot is refused, as for any other odometry setting

### Requirement: Settings the stage has never run with are refused before the run

With `use_passage_fit` on, dMapper SHALL refuse, before any data is processed, a settings file in which
`use_loop_closure` is off, `loop_closure_skip_blind_edges` is off, `loop_closure_odometry_from_readings` is off,
`loop_closure_fine_time_placement` is on, `use_consistency` is on, `use_gyro_bias_estimation` is on,
`gyro_bias_from_rests` is off, or a value of the stage's schedule is below 1. The
message SHALL name the setting and the reason. The CLI SHALL exit 1; the GUI SHALL show the message and not start.

#### Scenario: The fine-time step on
- **WHEN** a CLI run has `use_passage_fit = true` and `loop_closure_fine_time_placement = true`
- **THEN** it exits 1 before loading, and the message names both settings

#### Scenario: The passage settings file
- **WHEN** `settings/livox-vertical-passages.toml` is compared with `settings/livox-vertical.toml`
- **THEN** they differ in exactly the settings the design lists (the stage on, the fine-time step off, the running
  bias estimate off, the gyro bias from the rests on, the acceleration offset held, loop edges in a blind stretch not
  used, the time-support limit and the limit for loops between floors off), and the file is not refused

#### Scenario: The readings rule off
- **WHEN** a run has the stage and `loop_closure_skip_blind_edges` on and `loop_closure_odometry_from_readings` off
- **THEN** it is refused before loading: the loop closure would refuse the blind-edge setting and not run

### Requirement: The gyro bias is taken from the rests when the recording is loaded

With `gyro_bias_from_rests` on, the load SHALL find the rest at the start and at the end of the recording (blocks of
1 s whose gyro scatters under 2 deg/s on every axis and whose force scatters under 2.5 % of its size; at least 4 s in a
row; beginning within 3 s of the first sample or ending within 3 s of the last) and subtract from every gyro sample
the bias: the mean of each rest, linear between the rests' middles, constant outside them. With one rest its mean
SHALL be subtracted everywhere, and the log SHALL say that a drift during the walk is not followed. With no rest the
load SHALL fail, naming the setting, the still seconds it found, and that the recording can be processed with the
setting off. The log SHALL give each rest's times and mean.

#### Scenario: Two rests
- **WHEN** a made-up IMU signal rests 6 s, moves, and rests 6 s, with a gyro bias that drifts linearly from one rest to
  the other
- **THEN** the corrected gyro's mean in each rest is zero within the rests' own noise, and at the middle of the walk
  the subtracted bias is the mean of the two rests' means

#### Scenario: One rest
- **WHEN** the signal rests only at the start
- **THEN** the start rest's mean is subtracted from every sample, and the log says the bias is held constant

#### Scenario: No rest
- **WHEN** the signal never rests for 4 s at either end
- **THEN** the load fails with the message, and nothing is processed

#### Scenario: Recording 9 against the chain
- **WHEN** the rests of recording 9's IMU file are found by dMapper and by `tools/passage_chain.py`
- **THEN** the rests' times are equal and the means agree within 1e-9 rad/s

### Requirement: The stage runs after the loop closure and before the saving

With the stage on, `post_process` SHALL run the stage after the loop closure and on its trajectory, and the saving
SHALL write the map from the trajectory the stage leaves. The run SHALL report the stage to the progress port as its
own stage, with progress per update of the fit, and SHALL stop at a checkpoint at least once per update so that Pause
works. The stage durations line SHALL carry the stage's seconds. A run with `--from-snapshot` SHALL run the stage as a
full run does.

#### Scenario: A run with the stage on
- **WHEN** a recording with a blind stretch walked twice is processed with the stage on
- **THEN** the log shows the loop closure, then the stage, then the saving, and the saved trajectory is the stage's

#### Scenario: Paused during the fit
- **WHEN** the GUI's Pause is pressed while the fit runs
- **THEN** the run waits before the next update and goes on with Resume, and the result is the one of a run not paused

### Requirement: The stage does what the accepted Python chain does

The stage SHALL find the blind stretches and place them (the stations), list the portions, fit each portion to be
fitted in the order of the walk with the schedule of its settings (by default 4 updates per level taken whole, 12 at
the finest level with the cap per knot, 30 there with reversal damping), carry the walk beyond the range with the
handle, and read the witness, each as the Python part named in the design does, with the same constants. On the same
loop closure capture and the same start, each part's output SHALL agree with the Python part's within the tolerance
the design states for it; the tolerance of a whole fit SHALL be the one fixed from the Python fit's own floor.

#### Scenario: The stations on recording 9's capture
- **WHEN** the replay runs the stations on the gate's capture and `tools/passage_stations.py` runs on the same capture
  and start
- **THEN** the stretches (times, weak windows) are equal, the directions agree within 1e-9 and the placement within
  1e-6 m

#### Scenario: The portions
- **WHEN** both list the portions from those stations
- **THEN** the ranges agree within 1e-9 s and `to_fit` and the reasons are equal

#### Scenario: One update from a Python state
- **WHEN** the replay starts the fit at a state the Python fit exported in double precision while it ran, and runs one
  update, at the first update of every level and at three updates of the finest
- **THEN** the pairs are the same set but for pairs listed with their distance to the gate that decided them, each
  source's normal matrix and gradient on the common pairs agree within relative 1e-9, and the applied step agrees
  within 1e-6 m

#### Scenario: A whole fit
- **WHEN** the replay fits recording 9's portion from the same start as the Python reference
- **THEN** the final trajectories differ by no more than the tolerance fixed from the floor (sideways and height
  2 cm, turn 0.2 deg, along the passage 2 cm outside the blind stretch and, inside it, per stretch of 2 s the larger
  of 5 cm and 3 times the Python fit's own largest difference there), the Python fit's cost, in total and per term, at the
  stage's result is at most the largest of the Python runs' plus their spread, and the report gives the difference per stretch

#### Scenario: The carry and the witness
- **WHEN** both carry the walk beyond the range from the same fitted poses and read the witness
- **THEN** the poses agree within 1e-9 m and the witness rows within 1e-6 m, and the outcome is the same

### Requirement: A portion's result is published or the trajectory does not change

For each portion the stage SHALL end with one of `published`, `not fitted` (one pass, or its loop edges were used),
`refused` (more unknowns than `passage_fit_max_unknowns`), `stopped` (the fit's own stop, memory that could not be
allocated, or points of the portion or of its witness that could not be read) or `contradicted` (a judged direction
of the witness worse by the Python rule). A portion stopped before its fit ran (unreadable points, memory outside the
fit) SHALL leave none of its tables; a fit that stops by its own rule SHALL keep its knots and updates tables, and
never a pieces table.

The stations' placement SHALL be written to the windows only for the blind stretches of portions that are to be
fitted, once the stations have placed them, whatever those portions' outcomes afterwards; the stretches of a portion
that is `not fitted` SHALL stay as the loop closure left them. With no portion to be fitted the stage SHALL write
nothing and the loop closure's trajectory SHALL stand. Beyond that only `published` SHALL change the windows' poses:
the fitted range and the walk carried beyond it. A later portion SHALL start from the trajectory the one before left.

A portion that the stage's list would fit but whose blind stretches do not all lie in a range the loop closure
protected (its loop edges were used) SHALL be `not fitted`, with that reason. A recording without a blind stretch, or
stations that fail, SHALL leave the loop closure's trajectory, with one line saying so. An error inside the stage
SHALL leave the loop closure's trajectory and the run SHALL go on to the saving, with the error in the log and in the
results file; with `passage_fit_strict` on the CLI SHALL exit 1 instead.

#### Scenario: No blind stretch
- **WHEN** a walk whose every window is held by the scans is processed with the stage on
- **THEN** the log says that there is no blind stretch and nothing is fitted, and the saved trajectory is bit for bit
  the loop closure's

#### Scenario: A stretch walked once
- **WHEN** a walk passes its only blind stretch once
- **THEN** the portion is listed `not fitted` with the reason, and the saved trajectory is bit for bit the loop
  closure's

#### Scenario: A walk with both kinds
- **WHEN** a walk has one portion that passes its place twice and one that passes its place once
- **THEN** the first is fitted from a trajectory in which only its own stretches are placed by the stations, and the
  second's range differs from the loop closure's trajectory only by the rigid carry of the walk around it

#### Scenario: A portion whose loop edges were used
- **WHEN** the loop closure protected no range and the stage's list finds a portion that passes its place twice
- **THEN** the portion is `not fitted`, the reason says that its loop edges were used, and nothing is written for it

#### Scenario: A contradicted witness
- **WHEN** a made-up fit leaves a judged direction of the witness 5 cm and five sigmas further apart
- **THEN** the portion is `contradicted`, its numbers are in the report, and the poses are the stations'

#### Scenario: The first portion stops
- **WHEN** the first of two portions stops by the fit's rule
- **THEN** the second is fitted from the unchanged trajectory, and the report names the first with its reason

#### Scenario: A later portion's points cannot be read
- **WHEN** the first of two portions is published and the second's points cannot be read
- **THEN** the second is `stopped` with the reason, the saved trajectory keeps the first portion's fit, and only the
  first portion's tables are in the report

#### Scenario: The report fails after a portion was published
- **WHEN** a portion is published and the report cannot take its knots table
- **THEN** the portion is `stopped`, its poses are undone, and no pieces table of it is in the report

#### Scenario: Too large
- **WHEN** a portion has more unknowns than `passage_fit_max_unknowns`
- **THEN** it is `refused` before any fit, with its size and the limit in the report

### Requirement: The stage's result does not depend on threads, free memory or speed

For the same windows, points, IMU and settings the stage SHALL give the same poses bit for bit, whatever the number of
threads, the free memory and the machine's load. It SHALL NOT read the free memory to decide anything, and SHALL have
no time limit.

#### Scenario: One thread and many
- **WHEN** a fit's update on a made-up scene runs with a serial executor and with the parallel one
- **THEN** the normal matrix, the step and the poses are equal bit for bit

#### Scenario: Run twice
- **WHEN** the replay runs the stage twice on the same capture
- **THEN** every report file and the trajectory are identical

### Requirement: The stage reports what it did and what it could not do

Through its report port the stage SHALL give, and the run SHALL write into the output folder: the stretches with their
directions; the portions with `to_fit` and the reason; per portion its status, the witness per direction with its
numbers, the time and the peak memory; per fitted portion the knots (correction, sigma, held by the prior per axis),
the updates, and the carried pieces (shift, turn, lever, the warnings of the Python limits). The log SHALL carry one
line per stretch, portion, level and update, the motion reading per level, and one closing summary line; the results
JSON SHALL carry the portions' outcomes. A result whose witness is not judged along SHALL say so beside the status
and SHALL NOT be called supported. The columns SHALL be the Python files' columns.

#### Scenario: Recording 9's portion
- **WHEN** the stage has published recording 9's portion
- **THEN** the result row gives `published`, the witness per direction with displacement, sigma, pairs and voxels, the
  time and the peak memory, and the pieces file gives both carried pieces with their levers

#### Scenario: Held by the prior
- **WHEN** a stretch has no surface facing along the passage
- **THEN** the knots file marks its knots as held by the prior along, and the summary line counts them

### Requirement: The stage can be replayed from a loop closure capture

`dMapper --replay-passages <loop_closure_capture.bin> <recording folder> <params.toml> <output folder>` SHALL run the
loop closure's replay and then the stage, reading the points from the recording's cache and the IMU from the
recording folder, without the odometry, and SHALL write the trajectory and the stage's reports. It SHALL be able to
stop after the stations, after the portions or after the fit, and to start the fit from an exported state for one
update. A capture the loop closure's replay refuses SHALL be refused here with the same message.

#### Scenario: The replay against the run
- **WHEN** a run with the stage on wrote a loop closure capture, and the replay runs on it with the run's settings
- **THEN** the replay's trajectory is bit for bit the run's

#### Scenario: A missing cache
- **WHEN** the recording folder has no cache for the capture's windows
- **THEN** the replay exits 1 and names the missing file

### Requirement: Recording 9 through dMapper alone holds the limits

One run of dMapper on recording 9's raw files with `settings/livox-vertical-passages.toml` SHALL give a map that holds
the limits fixed by the user before that run (from stage D's table and the floor), read with stage D's measures
against the chain's accepted result. The same settings on Livox 3 and Livox 4 SHALL give no new failure, by the
definition fixed before those runs. The cost of the stage (time, peak memory) SHALL be reported beside the Python
chain's.

#### Scenario: Recording 9
- **WHEN** the run has finished and `tools/passage_check_rec9.py` and the trajectory comparison have read its result
- **THEN** every limit of the fixed table holds, or the row that does not is given to the user with its number before
  any verdict

#### Scenario: Livox 3 and Livox 4
- **WHEN** both recordings are processed with the passage settings file
- **THEN** the run check and the stage's outcomes are listed for each, and the user looks at the clouds before the
  stage is called usable on them

### Requirement: The gyro term's bias columns are the exact derivative

The revisit fit's gyro term SHALL give, for every bias knot, the derivative of each knot interval's rotation residual
with respect to that knot's bias as the gyro's rotation over the interval actually depends on it: per IMU step, the
bias's weight on that knot at that step, carried through the rotation of the remaining steps of the interval, and the
inverse left Jacobian of the residual. It SHALL use the gyro samples as the load scaled them.

#### Scenario: A turning walk
- **WHEN** the gyro term is built on a synthetic walk turning at 0.06 rad/s and more, with bias knots that differ
- **THEN** every bias column equals the central finite difference of the term's cost to a relative 1e-4 (or an
  absolute 1e-6 where the column is near zero)

#### Scenario: A straight walk
- **WHEN** the walk does not turn and the bias and the knots' rotations are zero
- **THEN** the bias columns equal the interval's length times the bias's weight, as before, to 1e-9

### Requirement: The stage reads its own values at full precision

The stage SHALL hand the stations' placement (times, offsets, sigmas, station views) and the witness's displacement
and sigma to the fit and to the judgement at the precision it computed them. It SHALL NOT round them to imitate a
printed file. A rounding that belongs to the method (a grid of candidate shifts, a histogram bin) SHALL be named in
the code where it is made.

#### Scenario: A station time between printed digits
- **WHEN** a station's time is 31.22804 s
- **THEN** the fit receives 31.22804 s, not 31.23 s

#### Scenario: The port check
- **WHEN** one update is run in the C++ and in the Python from the same state and the same inputs
- **THEN** the two steps agree within the port check's existing tolerance
