## ADDED Requirements

### Requirement: A loop edge beyond its time-support limit is not used

With `loop_closure_time_support_limit = true` (`[loop_closure]`, off by default, outside the odometry settings hash)
the loop closure SHALL, after the pruning and the match check, read every kept loop edge that has a source window in
a weak run of the readings rule at the times of its information along that run's axis (the time-support residual of
"Loop edges read at the times of their information"), and SHALL NOT use an edge whose residual is larger in size
than its limit `sigma_a * loop_closure_max_residual_m / loop_closure_edge_sigma_m`. One edge is taken out at a time,
the one with the largest residual relative to its limit; the pose graph is solved again and the remaining edges are
read again, until no edge is beyond its limit. An edge without information along the axis is kept. With the setting
off the loop closure SHALL give the result it gives today, bit for bit.

#### Scenario: An edge right at its first node and wrong where its information lies
- **WHEN** a kept edge's residual at its segment's first node is within the pruning's limit and its time-support
  residual along the weak run's axis is beyond its limit
- **THEN** the edge is not used, the pose graph is solved without it, and the log names the edge, its residual and
  its limit

#### Scenario: No edge beyond its limit
- **WHEN** every kept edge's time-support residual is within its limit, or no kept edge touches a weak run
- **THEN** the result is the same as with the setting off, bit for bit

#### Scenario: Taking one edge out brings another within its limit
- **WHEN** two edges are beyond their limits and, after the larger one is taken out and the graph solved again, the
  other is within its limit
- **THEN** only the first is not used

#### Scenario: The setting off
- **WHEN** `loop_closure_time_support_limit = false`
- **THEN** every output file of a run equals the one before this change, and the readings are reported as today

### Requirement: The time-support rule needs the readings and the per-window information

The loop closure SHALL refuse `loop_closure_time_support_limit` without `loop_closure_odometry_from_readings` (no
weak runs to read along), and a replay SHALL refuse it on a capture without the per-window information (format 1 or
2), naming the cause; nothing is registered or applied in either case.

#### Scenario: Without the readings rule
- **WHEN** the setting is on and `loop_closure_odometry_from_readings = false`
- **THEN** the loop closure does not run and the report's outcome names the refusal

#### Scenario: A capture without per-window information
- **WHEN** a capture of format 1 or 2 is replayed with the setting on
- **THEN** the replay exits 1 and names the missing information

### Requirement: The edges the time-support rule did not use are reported

The log, the loop closure report and the replay's JSON SHALL list every edge not used by the rule, in the order
taken out, each with its segments, whether it is cross-floor, the weak run, the residual and the limit it was read
with. The fine-time step, when on, SHALL read only the edges left.

#### Scenario: The replay's JSON
- **WHEN** a capture is replayed with the setting on and the rule takes one edge out
- **THEN** the JSON has `edges_not_used_time_support` with that edge, its residual and its limit, and the edge is
  absent from the fine-time step's table
