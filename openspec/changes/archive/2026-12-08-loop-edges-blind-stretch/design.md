# Design

## Context

- The loop closure accepts a registration between two segments by its overlap, turns it into a loop edge weighted by
  the registration's information (scaled so that its best translation direction has `loop_closure_edge_sigma_m`),
  solves the pose graph, prunes by residual and, with the match check, tests each edge against the rest.
- With `loop_closure_odometry_from_readings` the windows' readings give the weak runs: consecutive windows in which the
  LiDAR does not hold the travel. The odometry steps there are loosened along the run's axis.
- Measured on recording 9 (the passage chain's gate capture; the accepted fit is the reference, not ground truth):

| Kept edges | n | error along, median / largest [m] | error in height, median [m] | sigma along in the graph, median [m] |
|---|---|---|---|---|
| both segments outside a weak run of 5 s or more | 20 | 0.01 / 14.63 | 0.01 | 0.10 |
| one segment in such a run | 17 | 7.86 / 19.21 | 0.31 | 0.13 |
| both segments in such a run | 35 | 10.69 / 18.04 | 0.49 | 0.15 |

  Five of the 20 "outside" edges touch a short weak run or lie next to one (two cross-floor edges 0.35 and 0.74 m off
  along, three cross-floor edges from segment 78, at 168.5 s between two blind stretches, 14.6 m off along and 0.55 m
  in height). The other 15, between the open start and end areas, are right within 1 cm.

## Goals / Non-Goals

**Goals**
- The loop closure does not pull a walk along a blind passage, or in height, by edges that cannot know it.
- The ends of a walk, and every loop through open places, close as before.
- The rule is seen in the log, the replay's JSON and by replay of an existing capture.

**Non-Goals**
- Placing the blind stretch. That is the passage stage's work (stations and fit).
- Repairing the registration in a tube, or the information scaling of loop edges in general (the scaling gives a weak
  direction only a few times the best direction's sigma: recorded in `docs/regions/back-end.md`, not changed here).
- A change of the readings rule, the match check or the fine-time step.

## Decisions

### D1. An edge that touches a weak run is not used

With `loop_closure_skip_blind_edges` on, an accepted registration (i, j) becomes no loop edge when any window of
segment i or of segment j lies in a weak run of the readings rule (the run's windows first to last, bridged windows
included, whatever the run's length).

The prototype on recording 9 (Python solve of the replay's kept edges; `edge_rule_prototype*.out`):

| What an edge touching a weak run may say | edges used | largest segment correction (limit 12.72 m) | from the accepted fit, largest | height from the accepted fit | at the walk's end, along |
|---|---|---|---|---|---|
| everything (today) | 72 | 15.45 m, discarded | 27.9 m | 0.55 m | +1.41 m |
| nothing along the run's axis | 72 | 25.8 m, discarded | 16.0 m | 0.55 m | +1.39 m |
| nothing along, nothing in height | 72 | 13.0 m, discarded | 16.7 m | 0.30 m | +1.39 m |
| only sideways | 72 | 7.8 m | 16.9 m | 0.24 m | +1.40 m |
| not used, runs of 5 s or more | 20 | 1.89 m | 15.2 m | 0.27 m | +1.40 m |
| not used, runs of 2 s or more | 18 | 1.75 m | 15.2 m | 0.19 m | +1.40 m |
| not used, runs of 0.5 s or more | 15 | 1.41 m | 15.6 m | 0.06 m | +1.40 m |
| **not used, every weak run** | 13 | 1.45 m | 15.6 m | 0.05 m | +1.40 m |
| the odometry, no loop closure | — | — | 17.0 m | 0.05 m | 0 (the accepted fit: +1.43 m) |

- *Why not "nothing along":* the readings rule loosens the odometry steps along the same axis (17 m per step in the
  long run), so with the edges silent there nothing holds the walk along the passage; rotation and lever couplings then
  move it by tens of metres.
- *Why no length threshold:* the edges that spoil the height on recording 9 touch weak runs of under 2 s (segment 78).
  With runs of 0.5 s and with every run the result is the same within 4 cm; "every weak run" needs no new constant.
- *The 15 m that remain from the accepted fit* are the blind stretch itself, which the odometry stalls in and no
  variant places: the stations and the fit do.
- *Alternative, tighten the odometry instead (the readings rule off):* gives the same calm graph on recording 9 only
  together with "not used"; alone it leaves the wrong edges pulling 9.3 m (measured). And it would take away the rule
  the Livox 4 map rests on.

### D1b. And an edge inside a blind stretch (the user, 2026-12-08, after the rule was built)

Built as D1 and replayed on recording 9's capture, the rule kept 14 edges, not the prototype's 13, and the pose graph
moved a segment 5.86 m (0.43 m in height from the odometry): the fourteenth is edge 6 -> 79, a false match between the
start area and a spot about 14 m into the passage (by the accepted fit). Its segment (windows 474-479, at 171 s) is an
island of windows that are not weak between two weak runs, inside the passage: it touches no weak run, and its place
along the passage is as unknown as its neighbours', the odometry having stalled before it. The prototype had not met
it because it filtered the edges left after the full graph's pruning, where the wrong edges had voted it out.

The rule is therefore extended, and the filter stays before the pruning: an accepted registration is not used when a
window of either segment lies in a weak run (D1) **or in a blind stretch as the passage stage defines it**
(`passage_blind_stretches`: weak windows with agreeing axes joined over windows that are not weak for at most 10 s, at
least 5 s of weak windows). The loop closure and the stage then mean the same by "blind": inside a stretch the stage
places the walk and no edge is trusted. On recording 9 (one stretch, windows 99-540) this leaves the 13 edges between
the open start and end areas, whatever the order of the pruning.

- *Alternative, prune in the full graph first and filter after (the prototype's order):* rejected. It lets edges that
  are not trusted vote on the others; that the vote removed a false edge here is no rule.
- *What it costs:* an open spot between two weak runs less than 10 s apart closes no loop.

### D2. Where in the code, and what is reported

In `close_loops`, where accepted registrations become loop edges: the weak runs are known there
(`loop_odometry_step_information`). An edge left out is logged (`loop edge i -> j not used: blind stretch (windows a-b
of the weak run c-d)`), counted in the loop closure's summary line, and listed in the replay's JSON under
`edges_not_used_blind`. It is not a rejected registration: slot selection (the further partners of a rejected revisit)
is unchanged, so with the setting off or on the same registrations are tried, and a capture replays with either value.

### D3. The setting and its refusals

`[loop_closure] loop_closure_skip_blind_edges`, bool, default false, outside the odometry settings hash, a loop closure
setting that a replay may change. Refused (as the match check is): on without `loop_closure_odometry_from_readings`.
`settings/livox-vertical-passages.toml` sets it; `settings_refusals` refuses `use_passage_fit` without it, for a run
and for the passage replay.

### D4. How it is judged

1. Unit tests on the synthetic loop: a loop through open places closes as before with the setting on; an edge with a
   segment in a made-up weak run is left out, logged and listed; the setting off is bit for bit today's graph.
2. Recording 9's capture by `--replay-loop-closure` with the setting on: the trajectory against the prototype's
   (`trajectory_seams.py`), the size limit not reached, the edges not used listed.
3. The passage stage from that trajectory (the passage replay on the same capture with the setting on): the stations
   and the portions against the Python's from the odometry's start, as numbers; the whole fit as task 6.3 does it.
   **Stop: numbers to the user.**
4. Livox 3 and Livox 4 captures by replay with the setting on against off: the edges left out, the trajectories'
   difference, the wall pairs (`wall_pairs.py measure` on the frozen sets). Numbers for the record; the setting is
   used on those recordings only together with the passage stage (group 7 of `passage-fit-stage`).

## Risks / Trade-offs

- **[A loop that only blind edges could close stays open]** → Named in the log and the summary line; the passage stage
  places the stretch. A walk whose only revisits are inside tubes is held by the odometry and the stage alone.
- **[One recording]** → The setting is off by default and on only in the passage settings file; step 4 measures the
  two Livox recordings before group 7's runs.
- **[The stage's reference changes]** → On recording 9 the loop closure then publishes (1.4 m at the ends) where today
  it leaves the odometry's trajectory. The port's comparison with the Python (task 6.3) is made before this change is
  switched on, on the same start as the Python; step 3 measures the stage from the new start.

## Migration Plan

Off by default: nothing changes for existing settings files, baselines or captures. The parameters file a run writes
gains one line (the manifests' reference for that file is renewed, as for the stage's settings).

## Open Questions

For the user:
1. The rule: "an edge that touches any weak run is not used" (proposed), or with a length threshold.
   **Decided by the user, 2026-12-07: any weak run** ("throw out any edge that is uncertain"): a missing edge leaves
   drift, a wrong one bends the map; one good edge closes a loop.
2. Whether the passage stage must refuse to run without the setting (proposed: yes).
   **Decided by the user, 2026-12-07: yes, refused.**
