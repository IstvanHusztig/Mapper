# Design

## Context

- **The reading exists.** `close_loops` reports, for every kept edge with a source window in a weak run of the
  readings rule, a `LoopEdgeTimeSupportReading` (`src/application/loop_closure.h`): the residual at the source
  segment's first node, and the time-support residual `rho = sum_w s_w a . (x_w - K_i C x0_w)` over the source
  windows' middle nodes, weighted by where the registration's information along the run's axis lies
  (`LoopClosureTry::window_information`, capture format 3 and later). It is a report: it moves nothing.
- **The limit exists in the fine-time step** (`loop_fine_time`, rule 7 of
  `experiments/consistency/livox4_lever/fine_time/RULE.md`): `L = sigma_a * loop_closure_max_residual_m /
  loop_closure_edge_sigma_m`, `sigma_a = (u' W u)^(-1/2)` with `W` the translation block of the edge's information
  as the pose graph uses it. For a residual along the axis and nowhere else, `|rho| > L` is the pruning's
  weighted-residual test, made where the information is and not at the first node.
- **The case** (Livox 3, normal settings, noise-floor members thinning -1 mm and +1 mm,
  `experiments/passages/stage_runs/rec3_noise`): edge 91 => 100, weak run 587-601 and 585-601 (sigma 1.67 and
  2.12 m): first node -0.144 and -0.109 m, time support -0.495 and -0.502 m, limit 0.368 and 0.351 m. The reading
  stops the run's fine-time profile ("not applied (edge 91 => 100 contradicted)") and the edge stays. In the base
  member the same-floor registration 54 -> 100 is accepted and 91 => 100 is pruned (residual 0.63 m).
- **A segment is rigid in the pose graph**, so a slide inside the source segment's weak windows cannot be taken up
  by the graph: the edge is honoured at the first node and wrong at the windows that carry its information.
- The seven members have odometry snapshots and no loop closure captures.

## Goals / Non-Goals

**Goals:** the seven members of Livox 3's noise floor agree at the stairs within the robustness limit (0.3 m per
100 m of the 168.3 m route: 0.50 m), without harm on the other recordings; the rule decided on numbers from a
prototype before C++ is written.

**Non-Goals:** the registration's acceptance threshold; the fine-time step's rules 1-9; the passage stage; turning
the rule on in a settings file (the user's decision at the end).

## Decisions

### D1. The rule: take out, solve again, read again

After the pruning and the match check: read every kept edge with a time-support residual; among those with
`|rho| > L` take out the one with the largest `|rho| / L`; solve the pose graph again (the same solve as after a
pruned edge); repeat until none is beyond its limit or no edge with a reading is left. One at a time, because one
wrong edge pulls its neighbours' readings. The count of rounds is bounded by the number of kept edges.
*Alternatives:* reweight the edge by its reading (a second weighting scheme beside the information: rejected);
split the segment at the weak run so the graph can take up the slide (a change to the segments, which the capture
cannot replay: rejected for this change, noted for later); only stop the profile, as today (the measured case).

### D2. The reading is `rho before`, with no profile

The rule uses the residual after the loop closure and before any fine-time profile, so it does not depend on the
fine-time step being on (the passage settings refuse that step). The fine-time step, when on, runs afterwards and
reads the edges left.

### D3. Where an edge is kept although it cannot be confirmed

An edge without information along the axis (`along_axis` false) has no reading and is kept. An edge on a capture
without per-window information cannot be read: the rule is refused there (exit 1), not skipped.

### D4. The screening comes first, in Python

`tools/loop_graph.py` already solves dMapper's pose graph for given kept edges and writes a trajectory folder. The
prototype adds the reading (from the capture's per-window information) and the rule of D1. The captures come from
the seven snapshots (`--from-snapshot` with `capture_loop_closure = true`, the member's own settings; minutes each,
one after the other). Read per member, with the rule off and on:
- the edges the rule takes out (name, residual, limit, round);
- the stairs' wall (wall pairs piece 51 of `map_check/rec3_pairs.npz`, visit 216-218 s) and the count of pairs at or
  above 0.30 m;
- the largest position difference from the base member (`tools/trajectory_seams.py`), against 0.50 m;
- with the fine-time step by `tools/loop_fine_time.py`, since a profile no longer stopped may now be applied (in the
  two thinning members its largest offset is 2.5 m): the same three readings after it.

The other recordings, from captures that exist: Livox 4 (`stage_runs/rec4`) and recording 9 (`stage_runs/rec9`,
passage settings): how many edges the rule takes out and how far the trajectory moves. No verdict before the
user's look at the table.

### D5. Built only after the stop

The C++ rule in `close_loops`, with the setting `loop_closure_time_support_limit`, the report and the JSON, by the
back-end region agent in its worktree; tests on the synthetic loop recording (an edge made wrong inside its source
segment) and by replay. With the setting off every result stays bit-identical (the step checks). Confirmed by a
replay per member where the capture allows it and by one reprocessing from the snapshot per member.

## Risks / Trade-offs

- [The edge is right and the odometry inside the weak run is wrong: the rule drops the only constraint on the
  stretch] → then the stretch is held by the loosened odometry alone; the screening's stairs wall and seams show
  whether that is better or worse than the wrong pull, and the fine-time step may place it. If it is worse in a
  member, the numbers say so and the rule is not built.
- [The limit is tight for a wide weak run] → `sigma_a` holds the edge's other five components; the screening lists
  every edge taken out on three recordings, not only the stairs'.
- [One recording decides a rule again] → the counter-readings on Livox 4 and recording 9; the rule stays off by
  default and is recorded as validated on one recording.
- [More solves] → one pose graph solve per edge taken out (seconds).

## Migration Plan

The setting is off by default; nothing changes for existing parameter files. Rollback is the setting.

## Open Questions

- Whether the rule also reads an edge that touches a weak run only with its target's first node (the fine-time
  step's table has such rows). The screening lists them; the first prototype reads source edges only.
