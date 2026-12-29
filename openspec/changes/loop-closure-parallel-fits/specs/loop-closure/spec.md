# Spec Delta

## ADDED Requirements

### Requirement: Fits computed at the same time give the result of fits computed one by one
The loop closure MAY compute several registrations at the same time. Its result SHALL NOT depend on how many are computed
at a time, on the number of cores or on the order in which they finish: the registrations consulted, their order, their
values, the loop edges, every node's pose, the candidate lines of the log and the loop closure capture SHALL be bit for
bit those of a loop closure that computes one registration after the other. A registration that was computed but that the
search did not ask for SHALL NOT appear in the log's candidate lines, the counts, the capture or the result.

#### Scenario: Several at a time or one by one
- **WHEN** the same windows go through the loop closure once with the registrations computed one by one and once with
  several at a time, finishing in another order
- **THEN** every node's pose, the candidate lines of the log and the capture are identical, bit for bit

#### Scenario: A floor above or below settled at the first try
- **WHEN** a segment's nearest cross-floor registration is accepted and further ones were already computed
- **THEN** the further ones are not logged, not counted, not captured and not used

#### Scenario: Pause and stop during the search
- **WHEN** a run is paused, or its tab is closed, while the loop closure searches for loops
- **THEN** it stops after the registrations being computed at that moment, and a run that is resumed gives the result of
  a run that was never paused

### Requirement: The time of the loop closure's parts in the log
A run whose loop closure registers points SHALL log one line with the seconds spent on reading the points, on the search
for loops and on what follows it, the number of registrations asked for and of those computed without being asked for,
and the summed computing time of the rough search, of the fine fit and of the rest of the registrations. What is done
only for a loop closure capture is not in the line. The line SHALL NOT change any result.

#### Scenario: A processed walk
- **WHEN** a recording is processed with the loop closure on and without a loop closure capture
- **THEN** its log holds the line once, and the three parts add up to the stage's duration within a second

#### Scenario: A replay from a capture
- **WHEN** a loop closure capture is replayed, which registers no points
- **THEN** no such line is written, and the files of the replay are those from before this change
