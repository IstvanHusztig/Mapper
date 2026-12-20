## ADDED Requirements

### Requirement: The odometry stage may solve its last windows a second time
The odometry stage SHALL be able to solve the windows from a named window to the end a second time, starting from the
window loop's state rebuilt from the first round's poses, and SHALL hand on the second round's windows. Progress, Pause
and the stage's duration SHALL cover both rounds, and a cancelled second round SHALL leave no mixture of the two rounds
in what is saved.

#### Scenario: Progress over two rounds
- **WHEN** a run solves windows n to the end a second time
- **THEN** the progress reporter shows the odometry stage until the second round ends, and the log names both rounds' durations

#### Scenario: Cancelled in the second round
- **WHEN** the run is cancelled during the second round
- **THEN** nothing is saved that holds windows of both rounds
