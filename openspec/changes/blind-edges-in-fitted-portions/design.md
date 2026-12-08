# Design

## Context

See `proposal.md` for the motivation. The facts the design rests on (master dab4196, measured 2026-12-08 on the three
runs of `passage-fit-stage` 7.2 and 7.3; `experiments\passages\stage_runs\map_check\`):

1. **Where the unused edges lie** (`blind_edges_summary.py` on the loop closure replays' logs):

   | Recording | Edges not used | In a portion to be fitted | In a portion walked once | Outside every portion |
   |---|---|---|---|---|
   | 9 | 65 | 65 (span 63, margin 2) | 0 | 0 |
   | Livox 3 | 26 | 0 | 8 (span 2, margin 6) | 18 in 7 short weak runs |
   | Livox 4 | 34 | 11 (span 4, margin 7) | 0 | 23 in 14 short weak runs |

2. **What it costs on Livox 3** (wall pairs frozen on the normal-settings baseline, |gap| median / p90 / pairs at or
   above 0.30 m / largest): baseline 0.008 / 0.051 / 0 / 0.220; passage settings with every edge 0.008 / 0.051 / 0 /
   0.248; with the rule of today 0.016 / 0.062 / 0 / 0.226; the final result, with the stations' placement of the
   one-pass portion written, 0.020 / 0.065 / 4 / 0.422. On Livox 4 (set frozen on its own result): with the rule
   0.014 / 0.065 / 1 / 0.364, with every edge 0.014 / 0.063 / 5 / 0.404.
3. **Why the edges were dropped at all** (`docs/regions/back-end.md`, Known flaws): on recording 9 an edge with a
   segment in a weak run is right sideways and wrong along the passage by metres, and the graph follows it. There the
   passage fit replaces what the edges would have done. Nothing replaces them outside a fitted portion.
4. **The loop closure today** (`close_loops`, `loop_closure.cpp:1583-1616`): with the setting on it finds the blind
   stretches with `passage_blind_stretches(windows, PassageRule{})` and leaves out every accepted edge for which
   `loop_blind_touch` finds a window of a segment in a weak run or a stretch. It has the windows, no IMU, and must
   stay replayable from a capture without the recording.
5. **The stage today** (`run_passage_stage`, `passage_stage.cpp:1609-1650` and `1281-1285`): the stations place every
   stretch and give one trajectory; the portions are listed from that trajectory with the walk between the rests
   (`passage_list_portions`); the stations' trajectory is written as the base (R49); then each portion to be fitted is
   fitted. The portions' rule needs only the stretches' times, the walked line and the walk's bounds.

## Goals / Non-Goals

**Goals:**
- With the passage settings, a walk without a portion to be fitted gives the loop closure of the setting off, and the
  stage changes nothing.
- Recording 9 unchanged, bit for bit, so its gate stands and no fit is made again for it.
- One rule for "this stretch will be fitted", used by the loop closure and by the stage.

**Non-Goals:**
- What becomes of a stretch walked once beyond that (fine-time placement, a fit from sound views): the next change,
  decided on this one's numbers.
- The edges of a portion whose fit is later refused, stopped or contradicted: they stay unused, as today. That
  outcome is known only after the loop closure.
- Any change to the registration, the pruning, the match check or the edges' weights.

## Decisions

### D1. The protected ranges: the portions that pass their place more than once

With `loop_closure_skip_blind_edges`, `close_loops` computes, before it chooses edges:
the blind stretches (as today), a `PortionLine` from the windows' nodes as the loop closure got them, and
`passage_list_portions(stretches, line, walk)` with `walk` = the first to the last node's time. The range of every
portion with `to_fit` is a protected range, kept as window numbers (the first window that ends after the range's start
to the last that starts before its end). One function does this, in the domain beside the portions' rule, and both the
loop closure and the stage's check (D3) call it.

*Why the loop closure's own trajectory and not the stage's later one:* the edges are chosen before any later
trajectory exists. Inside a blind stretch the two trajectories differ little once its edges are left out, and whether a
walk passes a place twice is decided by metres (3 m in plan, 1.5 m in height, over a fifth of the path), not by the
decimetres the loop closure moves. A difference is caught by D3.
*Why the whole walk and not the walk between the rests:* the rests come from the IMU, which the loop closure and a
capture do not have. The rests only shorten a margin; a window at rest is never weak, so no edge's fate depends on
them. The fit's own ranges keep the rests, as today.
*Alternative rejected: solving the loop closure twice* (once without the edges, then the stage's list, then again with
the edges of the stretches not fitted). It decides from nearly the same trajectory, costs a second solve and a second
stations run, and still needs D3.

### D2. An edge is unused only where a range is protected

`loop_blind_touch` keeps its two kinds (weak run, blind stretch) and gains the protected ranges: the touch counts when
the touched windows (the segment's windows inside the run or stretch) overlap a protected range. With no protected
range no edge is left out, and the graph is the setting-off graph. The log and the replay's JSON name the range; the
summary's count stays.

*Changes the user's answer of 2026-12-07* ("an edge that touches any weak run is not used"). That answer was given on
recording 9 alone, where every weak run lies in the fitted portion; Context 1 and 2 show what it costs elsewhere.
**Confirmed by the user, 2026-12-08.**

### D3. The stage follows the loop closure's decision

`LoopClosureReport` carries the protected ranges; the pipeline and the passage replay hand them to the stage
(`PassageStageOptions`). After its own listing the stage checks each portion it would fit: if not all of its blind
stretches lie in a protected range, the portion is `not fitted` with the reason "its loop edges were used (one pass
on the trajectory before the loop closure)", and a warning is logged. The opposite case (a range was protected, the
stage's list finds one pass) needs no action: the edges were left out for nothing, the portion is `not fitted` as
today, and a warning says so. Without ranges handed in (the stage's tests, a caller that runs the stage alone) the
check is off.

### D4. The stations' placement only where a fit follows

- **Every portion to be fitted** (recording 9): as today, bit for bit: the stations' trajectory is the base.
- **No portion to be fitted** (Livox 3): the stage writes nothing; the loop closure's trajectory stands; the tables of
  the stations and the portions are still reported.
- **Both kinds in one walk:** the base is the stations' trajectory composed from the placements of the to-fit
  portions' stretches only. If the stations' code composes its trajectory stretch by stretch, the subset is composed;
  otherwise the stations run a second time without the other stretches. The portions' list (ranges, `to_fit`) stays
  the first one's. No recording has this case yet; it is tested on a made-up walk with two stretches.

*Narrows the user's decision of 2026-12-07 on R49* ("the stations' trajectory is the stage's base whether or not a
portion is published"): it stays so for portions that are to be fitted, whatever their outcome, which was R49's point
(one portion's witness must not switch the placement of other stretches). **Confirmed by the user, 2026-12-08.**

### D5. The capture's format 5

The loop closure capture stores the protected ranges when the setting is on. A replay computes them again from the
capture's windows and, with the capture's own settings, must find the stored ones and every node bit for bit. A
capture of format 4 or older made with the setting on was made with the rule of `loop-edges-blind-stretch`: it is
replayed with the present rule as a replay with other settings is (how far the nodes move, no identity, exit 0), with
one line saying why. Formats 1 to 4 made with the setting off replay bit for bit as before.

### D6. The review's R57 and R59, in the same function

- R57: a published portion's tables go to the report with the pieces table last, so that a report that fails on an
  earlier table can never leave a pieces table for a write that is undone. A test fails the report on the knots table.
- R59: a stopped portion's held knots are taken out of the summary's count.

### D7. What is measured, and the limits

All by replay from the three captures and snapshots of 2026-12-08; no full run of the odometry.

| Check | How | Limit |
|---|---|---|
| The setting off | the step checks | IDENTICAL |
| Recording 9, loop closure | `--replay-loop-closure` on `stage_runs\rec9`'s capture | every node bit for bit with the capturing run (the same 65 edges unused) |
| Recording 9, the stage | `--replay-passages` on that capture, stations and portions parts, then the whole fit once | every `passage_*.csv` and the trajectory byte for byte `stage_runs\rec9`'s |
| Livox 3, loop closure | `--replay-loop-closure` on `stage_runs\rec3`'s capture | no protected range; every node equal to `map_check\lc_noskip_rec3` (the setting-off replay) |
| Livox 3, the stage | `--replay-passages` | the portion `not fitted`, the trajectory the loop closure's; wall pairs on `rec3_pairs.npz`: median at most 9 mm, no pair at or above 0.30 m (the baseline: 8 mm, largest 0.22 m) |
| Livox 4 | both replays | the protected range and the edges not used (expected 11 of 34); wall pairs on `rec4_pairs.npz` and the stage's outcome: numbers to the user, no limit (no baseline) |
| Livox 3, the cloud | one `--from-snapshot` run (minutes) | the picture of the stairs beside the baseline, for the user's look |

## Risks / Trade-offs

- [An edge into a short weak run outside every portion is wrong along its axis] → that is the normal settings'
  behaviour, held by the pruning and the match check; this change only stops making it worse than them without a
  replacement. Recorded as the known flaw it already is.
- [The loop closure calls a walk one pass that the stage would fit] → D3: not fitted, with the reason; the map is the
  loop closure's, never a fit from a start the edges have pulled.
- [The loop closure protects a range the stage then does not fit] → today's behaviour there; a warning. If a
  recording shows it, the remedy is the two-solve alternative of D1.
- [Recording 9 does not come out bit for bit, because the portion listed from the odometry's trajectory has another
  range than the one the stage lists] → then some of the 65 edges fall outside the range; the gate's first row shows
  it at once, and the design comes back before anything else is built.
- [The mixed case is only tested on a made-up walk] → recorded; the first cave recording with a side passage walked
  once is its test.

## Migration Plan

The setting is off by default and in every shipped file but `settings/livox-vertical-passages.toml`; nothing changes
for a normal run. Rollback is a revert of the merge. The captures of 2026-12-08 stay usable (D5).

## Open Questions

None that changes the tasks. After the numbers: whether a stretch walked once should get the fine-time placement
(refused with the stage on today), which decides `blind-stretch-zigzag`.
