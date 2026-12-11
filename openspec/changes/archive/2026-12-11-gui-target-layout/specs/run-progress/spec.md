# Spec Delta

## MODIFIED Requirements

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

## ADDED Requirements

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
