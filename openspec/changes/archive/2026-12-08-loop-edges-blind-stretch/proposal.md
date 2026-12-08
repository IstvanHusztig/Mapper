# Loop edges that touch a blind stretch are not used

## Why

On recording 9 the loop closure's pose graph moved the far part of the walk 15.45 m the wrong way (27.9 m from the
accepted passage fit) and was saved only by the size limit (`passage-fit-stage` task 1.3,
`experiments\passages\chain\portions\loop_closed_start.md`). The cause is in the edges: a loop edge with a segment in a
blind stretch matches tube against tube. Against the accepted fit such edges are wrong along the passage by 7.9 to
10.7 m in the median and 0.3 to 0.5 m in height, yet the graph holds each to 0.05 to 0.25 m along. The passage stage
(`passage-fit-stage`) runs after the loop closure and starts from its trajectory, so before the stage is judged on
recordings the loop closure must not hand it a walk that such edges have pulled (its task 7.0, the user's decision of
2026-12-06).

A prototype on recording 9's capture (`tools/loop_graph.py`, the scripts `edge_rule_prototype*.py` there) tried what
such an edge may still say. Letting it say nothing along the passage is not enough: with the odometry steps loosened
there, nothing holds the walk along it and it wanders by up to 26 m. Not using the edge at all gives a calm graph: the
largest segment correction is 1.41 m, the two ends of the walk close as the accepted fit has them (+1.40 m against
+1.43 m), the height stays the odometry's (0.06 m from the accepted fit, as the odometry's 0.05 m), and the blind
stretch stays where the odometry put it, which the passage stage then places.

## What Changes

- A new loop closure setting `loop_closure_skip_blind_edges` (off by default). On: an accepted registration between
  two segments is not used as a loop edge when a window of either segment belongs to a weak run of the readings rule.
  The edge is logged and listed as "not used: blind stretch"; it is not a rejected registration.
- It needs `loop_closure_odometry_from_readings` (the weak runs come from it); refused otherwise.
- `settings/livox-vertical-passages.toml` switches it on; the passage stage refuses to run without it
  (`settings_refusals`).
- The loop closure replay shows the rule's effect from a capture (the setting is a loop closure setting, so a replay
  with it changed is allowed).
- Not changed: the registrations, the readings rule, the match check, the fine-time step, the size limit. With the
  setting off every result is bit for bit as before.

## Capabilities

### Modified Capabilities

- `loop-closure`: one requirement added (edges that touch a blind stretch are not used, with the setting on).
- `passage-fit-stage` (the open change): one refusal added (the stage needs the setting).

## Impact

- Code: `src/application/loop_closure.{h,cpp}` (the back-end), `src/domain/odometry_config.h`,
  `src/infrastructure/toml_io.h`, `src/domain/settings_refusals.cpp`, `settings/livox-vertical-passages.toml`,
  the golden TOML files, the replay's JSON.
- Evidence so far is one recording. Livox 3 and Livox 4, where the readings rule and the match check were designed
  around a stall of seconds, are measured by replay of their captures before the setting is used on them.
- With the setting on, a loop through a blind passage is closed only by edges between open places; a passage that is
  blind from end to end and walked once in each direction is then held by the odometry and the passage stage alone.
