# verification-evidence Specification

## Purpose
Make map-verification evidence reproducible and prevent missing or mismatched
measurements from being presented as successful validation.

## Requirements

### Requirement: Diagnostic coverage is explicit
Reports SHALL distinguish diagnostic triggers from accuracy verdicts and SHALL
return nonzero for incomplete required evidence, including missing per-window
heading, speed or bias. Conditional uncertainty coverage SHALL be reported.

#### Scenario: Missing diagnostic lines
- **WHEN** a log contains window starts but lacks required measurements
- **THEN** the report labels them NOT MEASURED and does not return success

### Requirement: Trajectories match exactly within a named stage
Comparisons SHALL require finite positions and unique, matching timestamps and
counts. Odometry and final trajectories SHALL be selected explicitly and never
silently substituted. Unsupported or corrupt snapshots SHALL be rejected.

#### Scenario: Shifted or truncated trajectory
- **WHEN** a result has different timestamps or fewer poses than its reference
- **THEN** comparison fails without a displacement verdict

#### Scenario: Missing odometry snapshot
- **WHEN** odometry is requested but its snapshot is absent
- **THEN** comparison reports missing evidence rather than using final poses

### Requirement: Sweep reuse requires provenance and completion
Sweeps SHALL fingerprint input files, effective settings, executable and retained
outputs. Resume SHALL refuse absent or mismatching identity or unsuccessful runs.
Failed or incomplete members SHALL cause a nonzero aggregate exit. Sweeps SHALL
retain clouds and SHALL NOT overwrite unidentified output directories.

#### Scenario: Changed executable or output
- **WHEN** a resumed member differs from its recorded identity
- **THEN** reuse is refused and existing artifacts remain intact

#### Scenario: Subprocess failure
- **WHEN** a member process fails
- **THEN** the failure remains in the report and the sweep exits nonzero

### Requirement: A run states the limits it was judged with
Every run, replay and cancelled run SHALL log, once, the limits its window verdict used (bend, severe bend, speed, gyro
bias, share of bent windows, the chi-square median and 95th percentile, the information ratio that selects the weak
windows). The tool that judges a run from its log SHALL take its limits from that line and SHALL say in its output where
its limits came from: the run's log, its own defaults (a log without the line), or the command line. The tool's defaults
SHALL equal the program's, and a test SHALL fail when they differ or when the program's limits cannot be read.

#### Scenario: A log of a current build
- **WHEN** the tool judges a log that holds the limits line
- **THEN** it judges with those limits and its output says the limits are the run's own

#### Scenario: An older log
- **WHEN** the tool judges a log without the limits line
- **THEN** it judges with its defaults and its output says so

#### Scenario: The two sets drift apart
- **WHEN** a limit of the program's verdict is changed and the tool's default is not
- **THEN** the test that compares them fails and names the limit
