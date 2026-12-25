# blind-passage-reference Specification

## Purpose
The definition of a blind passage read from the recording alone, without a map, and the frozen reference outputs a
recorder that warns of one is checked against.

## Requirements

### Requirement: Map-free windows from the recording alone

The tool SHALL read a recording folder's point clouds in their own frame and times and SHALL use nothing a recorder
does not have live: no map, no odometry, no trajectory, no later window. Each window SHALL be judged from its own
points only. For each window it SHALL write its start and end time (on the recording's own time zero), the number of
points used, the number of surface pieces with a usable normal, the ratio (smallest over largest eigenvalue of the
pieces' normal scatter), the weak axis (the eigenvector of the smallest eigenvalue, in the recording's frame, sign
arbitrary) and why a window has no reading (too few points, too few pieces).

#### Scenario: A straight tube
- **WHEN** the tool reads a synthetic recording of a straight, smooth tube walked along its axis
- **THEN** every window with enough pieces has a ratio below the blind threshold and a weak axis within 5 degrees of
  the tube's axis

#### Scenario: A wall across the tube
- **WHEN** the same tube has a wall across it within the range limit
- **THEN** the windows that see that wall have a reading far above the bare tube's, and the smallest eigenvalue
  (the surface facing along) does not shrink as more of the tube comes into range

#### Scenario: Too few points
- **WHEN** a window holds fewer pieces than the least number the definition names
- **THEN** its row has no ratio and names the cause, and it neither starts nor ends a blind stretch

### Requirement: Events by hysteresis and persistence

The tool SHALL turn the windows into `blind_start` and `blind_end` events: a stretch starts when the chosen reading (the ratio, or the smallest eigenvalue) has stayed
below the start threshold for the persistence time and ends when it has stayed above the end threshold (higher than
the start threshold) for the persistence time. Each event SHALL carry its time (the first window of the persisting
run), the weak axis and ratio averaged over the run, and for `blind_end` the stretch's duration. A window without a
reading SHALL neither start nor end a stretch. The events SHALL depend only on windows up to the event's decision
time, so a live recorder can produce the same events.

The rule SHALL take a limit: a stretch whose warning has been shown for the limit (counted from the start's decision
time) ends there with a `blind_end` marked as ended by the limit, and no new stretch SHALL start until the reading
has stayed above the end threshold for the persistence time. With the limit at zero no stretch is ended by it.

#### Scenario: A warning the place cannot clear
- **WHEN** the reading stays below the start threshold for longer than the limit after the warning was shown
- **THEN** the stretch ends at the limit, marked as ended by it, and no further event is written while the reading
  stays low

#### Scenario: Armed again after the limit
- **WHEN** after a stretch ended by the limit the reading stays above the end threshold for the persistence time and
  later falls below the start threshold for the persistence time
- **THEN** a new stretch starts

#### Scenario: A short dip
- **WHEN** the ratio falls below the start threshold for less than the persistence time
- **THEN** no event is written

#### Scenario: Flicker inside a stretch
- **WHEN** inside a blind stretch the ratio rises above the start threshold but stays below the end threshold
- **THEN** the stretch continues without an event

### Requirement: Agreement with dMapper's own blind stretches

The tool SHALL, given a dMapper result of the same recording, report how its events agree with dMapper's blind
stretches and windows' readings: the share of each dMapper blind stretch's time covered by the tool's stretches, the
tool's blind time outside any dMapper blind stretch, the delay of each start and end, and the angle between the
tool's weak axis and dMapper's (in a common frame). The tool SHALL refuse the comparison, naming the cause, when the
two time axes cannot be matched.

#### Scenario: Times that do not match
- **WHEN** the dMapper result belongs to another recording (its times do not lie within the recording's)
- **THEN** the comparison is refused with that cause and no agreement is printed

### Requirement: Frozen reference outputs for the recorder

The definition (every parameter with its value) and, for each calibration recording, the per-window table and the
events SHALL be frozen together with the tool's commit and the recordings' identity, as the reference a port must
reproduce. Running the tool at that commit on those recordings SHALL reproduce the frozen outputs exactly.

#### Scenario: A port's check
- **WHEN** the tool is run again on a calibration recording with the frozen definition
- **THEN** its per-window table and events equal the frozen ones row for row
