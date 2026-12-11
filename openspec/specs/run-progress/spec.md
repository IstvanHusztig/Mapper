# run-progress Specification

## Purpose
Defines how a processing run reports what it is doing: the stage and progress shown in the GUI,
pausing and resuming, and the messages written to the console. Reporting never changes the result.

## Requirements

### Requirement: GUI shows the current stage
While the GUI processes a recording, its run panel SHALL list every stage of that run in order, each as done, running
or to come: Loading, Odometry, Loop closure, Passage fit, Consistency and Saving, and any stage a later version of the
pipeline reports, without a change to the GUI.
- A finished stage SHALL show how long it took.
- During the odometry stage the panel SHALL show the windows done of the total, a progress bar, the elapsed time and
  the estimated finish time. A stage that reports its progress SHALL show a progress bar.
- For the other stages it SHALL show the stage's elapsed time, but no estimate.
- A stage that is switched off in the settings SHALL NOT be listed.

#### Scenario: One-click run with loop closure
- **WHEN** the user processes a folder with `use_loop_closure = true` and the passage fit and consistency off
- **THEN** the run panel lists Loading, Odometry, Loop closure and Saving, marks them running one after the other, and
  shows each finished stage's time

#### Scenario: Loading is visible
- **WHEN** the user has pressed Start processing and the data is still loading
- **THEN** the run panel shows Loading as running, and the GUI keeps redrawing when the stage's state changes

#### Scenario: Consistency switched off
- **WHEN** `use_consistency = false`
- **THEN** the run panel never lists "Consistency"

#### Scenario: Passage fit switched on
- **WHEN** the settings switch the passage fit on
- **THEN** the run panel lists "Passage fit" between Loop closure and Saving and shows its progress while it runs

### Requirement: Pause and resume
While a GUI run is in the loading or odometry stage, the user SHALL be able to pause it and resume it.
- A paused run SHALL stop at the next window boundary and stay stopped until resumed.
- After resuming, the run SHALL continue where it stopped.
- The saved result SHALL be identical to that of a run that was never paused.

#### Scenario: Pause during odometry
- **WHEN** the user presses Pause during the odometry stage, waits, and presses Resume
- **THEN** the percentage stops rising while paused, the run then finishes, and the saved result is identical to an unpaused run

### Requirement: Whole console messages
Each console message from a run SHALL be written as one complete line, even when several threads report at the same time.
- Informational and debug messages SHALL go to standard output.
- Warnings and errors SHALL go to standard error.

#### Scenario: Parallel loading
- **WHEN** a recording with many LAZ files is loaded with parallel loading
- **THEN** every per-file line (`total - filter = kept`) appears whole on its own line, and no two lines are mixed together

### Requirement: Logging stays on the console
A run SHALL NOT write its log messages to a file, and SHALL NOT add any file to the output folder because of logging or progress reporting.

#### Scenario: Output folder contents
- **WHEN** the CLI processes a recording
- **THEN** the output folder holds the same set of files as before this capability existed

### Requirement: Reporting does not change results
Progress reporting, pausing and log output SHALL NOT change what a run computes. A refactor that changes only how a run reports SHALL reproduce the `44_short` baseline bit for bit, and the full `44` baseline within the tolerance of `regression-baseline`.

#### Scenario: Baseline after the reporting change
- **WHEN** the CLI processes `44_short` and then `44` with `settings/l2-vertical.toml`
- **THEN** `tools/compare_baseline.py` reports `44_short` identical with its manifest, and `44` identical or within tolerance 1e-6 of the baseline folder

### Requirement: Silent events in the odometry are reported
When the odometry skips or changes something that the results don't show, it SHALL log a warning naming the window and the event. At the end of the run it SHALL log one summary line with a count for each kind. The events are:
- the sliding reference map is rebuilt;
- a window is dropped for too few points;
- a solver step is skipped;
- a step is applied to only part of a window's nodes ("big jump").

Reporting SHALL NOT change the results.

#### Scenario: The map rebuild fires on recording 44
- **WHEN** recording 44 is processed with `settings/l2-vertical.toml`
- **THEN** the log contains one map-rebuild line with its window number (window 586 at the time of writing), and the summary line counts one rebuild

#### Scenario: Results unchanged
- **WHEN** `44_short` is processed after the change
- **THEN** the point clouds and trajectories are bit-identical with `tools/baseline/44_short.manifest.json`

### Requirement: GUI log panel
The GUI SHALL show the messages of the current run in a log panel, each with its time and its level, the newest last,
and SHALL keep the view at the newest message unless the user has scrolled up. The panel SHALL offer a filter by level
(all, information, warnings, errors) and an action that copies the shown messages to the clipboard. It SHALL keep at
least the last 10,000 messages and say when older ones were dropped. Every message SHALL still go to the console, and
the panel SHALL NOT write a file.

#### Scenario: A warning during a run
- **WHEN** a run logs a warning
- **THEN** the log panel shows it with its time, marked as a warning, and the console has the same line

#### Scenario: Filter by warnings
- **WHEN** the user chooses the warnings filter
- **THEN** the panel shows only warnings, and choosing All shows every kept message again

#### Scenario: Copy
- **WHEN** the user presses Copy with the warnings filter on
- **THEN** the clipboard holds the shown warnings as text, one message per line
