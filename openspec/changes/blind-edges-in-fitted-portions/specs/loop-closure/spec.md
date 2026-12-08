# Spec Delta

## RENAMED Requirements

- FROM: `### Requirement: Loop edges that touch a blind stretch are not used`
- TO: `### Requirement: Loop edges inside a portion to be fitted are not used`

## MODIFIED Requirements

### Requirement: Loop edges inside a portion to be fitted are not used

With `loop_closure_skip_blind_edges = true`, the loop closure SHALL list the walk's portions from the trajectory it
starts from, by the passage stage's rule (the blind stretches found from the readings, grouped by place, each widened
by its margin; the whole walk as the bound), and SHALL call the range of every portion that passes its place more than
once a protected range. An accepted registration between two segments SHALL NOT become a loop edge of the pose graph
when a window of either segment lies in a weak run of the readings rule (`loop_closure_odometry_from_readings`) or in a
blind stretch, and that window lies in a protected range. Every other accepted registration SHALL be used as with the
setting off: a weak run outside every portion, and a portion that passes its place once, keep their edges. Such an
unused edge SHALL be logged with its segments, the weak run or stretch and the portion's range, counted in the loop
closure's summary, and listed in the replay's JSON as not used; the protected ranges SHALL be logged and listed too.
It SHALL NOT count as a rejected registration, so the registrations tried are the same with the setting on or off. The
setting SHALL be refused without `loop_closure_odometry_from_readings`. With the setting false the pose graph SHALL be
the one before this change, bit for bit. With the setting on and no protected range the pose graph SHALL equal the one
with the setting off.

#### Scenario: A loop through open places
- **WHEN** a walk closes a loop between two places where every window holds its travel, with the setting on
- **THEN** the loop edge is used and the result equals the one with the setting off

#### Scenario: An edge into a blind passage
- **WHEN** a registration is accepted between a segment in the open and a segment with a window in a weak run that lies
  in a portion passing its place twice (a passage walked out and back)
- **THEN** it is not a loop edge of the graph, the log names it, the run and the portion's range, and the replay's JSON
  lists it

#### Scenario: An island inside a blind stretch
- **WHEN** a registration is accepted with a segment whose windows are not weak but lie between two weak runs of one
  blind stretch of a portion to be fitted
- **THEN** it is not a loop edge of the graph, and the log names the stretch

#### Scenario: A stretch walked once
- **WHEN** a walk has one blind stretch that it passes once, and registrations are accepted into it
- **THEN** no range is protected, every such edge is used, and the result equals the one with the setting off

#### Scenario: A short weak run outside every portion
- **WHEN** a walk has a portion to be fitted and, elsewhere, a weak run too short to form a blind stretch, with an
  accepted registration into each
- **THEN** the edge into the portion is not used and the edge into the short run is used

#### Scenario: Recording 9's capture
- **WHEN** the loop closure is replayed on recording 9's capture with the setting on
- **THEN** the pose graph's largest segment correction stays under the size limit, the walk's end moves by 1.4 m as the
  accepted passage fit has it, and the blind stretch stays where the odometry put it within 2 m

#### Scenario: The readings rule off
- **WHEN** the setting is on and `loop_closure_odometry_from_readings` is off
- **THEN** the loop closure does not run, an error names both settings, and a replay exits with 1

#### Scenario: A capture replayed with the setting changed
- **WHEN** a loop closure capture made with the setting off is replayed with it on
- **THEN** the replay runs (no registration is missing), and reports the protected ranges and the edges not used

## ADDED Requirements

### Requirement: The capture carries the protected ranges
A loop closure capture written with `loop_closure_skip_blind_edges` on SHALL store the protected ranges of the run
(format 5), and a replay with the capture's own settings SHALL find the same ranges and give every node bit for bit. A
capture of an older format made with the setting on SHALL still be replayed: the replay SHALL say that the capture was
made before the rule changed, SHALL NOT claim or check identity with the capturing run, and SHALL report how far the
nodes move. A capture of an older format made with the setting off SHALL replay bit for bit as before.

#### Scenario: A capture of format 5
- **WHEN** a capture written with the setting on is replayed with its own settings
- **THEN** the protected ranges equal the stored ones and every node is identical to the capturing run's

#### Scenario: An older capture made with the setting on
- **WHEN** a format 4 capture made with the setting on is replayed with its own settings
- **THEN** the replay runs with the present rule, says why identity is not checked, and exits 0
