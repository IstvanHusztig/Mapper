# Spec Delta

## ADDED Requirements

### Requirement: Loop edges that touch a blind stretch are not used

With `loop_closure_skip_blind_edges = true`, an accepted registration between two segments SHALL NOT become a loop edge
of the pose graph when any window of either segment lies in a weak run of the readings rule
(`loop_closure_odometry_from_readings`), or in a blind stretch as the passage stage finds it from the same readings
(weak windows joined over windows that are not weak for at most 10 s). Such an edge SHALL be logged with its segments and the weak run, counted in
the loop closure's summary, and listed in the replay's JSON as not used; it SHALL NOT count as a rejected
registration, so the registrations tried are the same with the setting on or off. The setting SHALL be refused without
`loop_closure_odometry_from_readings`. With the setting false the pose graph SHALL be the one before this change, bit
for bit.

#### Scenario: A loop through open places
- **WHEN** a walk closes a loop between two places where every window holds its travel, with the setting on
- **THEN** the loop edge is used and the result equals the one with the setting off

#### Scenario: An edge into a blind passage
- **WHEN** a registration is accepted between a segment in the open and a segment with a window in a weak run
- **THEN** it is not a loop edge of the graph, the log names it and the run, and the replay's JSON lists it

#### Scenario: An island inside a blind stretch
- **WHEN** a registration is accepted with a segment whose windows are not weak but lie between two weak runs of one
  blind stretch
- **THEN** it is not a loop edge of the graph, and the log names the stretch

#### Scenario: Recording 9's capture
- **WHEN** the loop closure is replayed on the passage chain's gate capture with the setting on
- **THEN** the pose graph's largest segment correction stays under the size limit, the walk's end moves by 1.4 m as the
  accepted passage fit has it, and the blind stretch stays where the odometry put it within 2 m

#### Scenario: The readings rule off
- **WHEN** the setting is on and `loop_closure_odometry_from_readings` is off
- **THEN** the loop closure does not run, an error names both settings, and a replay exits with 1

#### Scenario: A capture replayed with the setting changed
- **WHEN** a loop closure capture made with the setting off is replayed with it on
- **THEN** the replay runs (no registration is missing), and reports the edges not used
