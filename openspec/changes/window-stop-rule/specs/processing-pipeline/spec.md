# Spec Delta

## ADDED Requirements

### Requirement: A window can stop iterating once it has settled
With `window_settled_step_m` above 0 the iterations of a window SHALL end once two consecutive applied steps were each below
it in all three of: the largest move of a node, the largest turn of a node taken as the arc at 10 m, and the change of the
window's end velocity times the window's duration. They SHALL end after `nr_iter` iterations at the latest. At 0, the
default, every result SHALL be bit-identical to a build without the setting. A negative value SHALL be refused before a run.

#### Scenario: Two small steps
- **WHEN** a step below the limit follows another one below it
- **THEN** the window stops and its stop reason is `converged`

#### Scenario: The velocity still moves
- **WHEN** the nodes' moves and turns are below the limit and the end velocity's change is not
- **THEN** the window goes on

#### Scenario: A step not applied or taken back
- **WHEN** such a step lies between two small ones
- **THEN** the window goes on

#### Scenario: Replay with the record's own settings
- **WHEN** windows recorded with the setting on are replayed with the same settings
- **THEN** each ends at its recorded iteration and comes out bit for bit

#### Scenario: Older files
- **WHEN** the setting is 0 and a snapshot, capture or record from before it existed is read
- **THEN** it is accepted as before

### Requirement: Table of every iteration
With `log_iteration_convergence` a run or replay SHALL write a table with one row per window and iteration: the step in
position, turn and end velocity, the damping, and the distance still to go to the window's final result in the same three and
along the travel direction. Results SHALL be bit-identical with and without it.

#### Scenario: The last iteration
- **WHEN** a window has ended
- **THEN** the row of its last iteration has no distance to go

#### Scenario: Off
- **WHEN** `log_iteration_convergence` is off
- **THEN** no table is written
