# Design

(Rewritten 2026-11-28: recording 9 is the only recording; earlier evidence is withdrawn.)

## Context

- **The recording.** `raw data/livox/9`: a narrow underground corridor, walked out and back by hand with the Livox
  Mid-360S, the sensor turned and tilted as a person does, no set routine; about 230 s; rests at 6.0 s (12 s) and
  227.0 s (8 s). Its dMapper run with loop closure, the readings rule and the fine-time placement (consistency off) is
  `experiments\consistency\livox4_lever\fine_time\livox9_r100`, with `odometry_snapshot.bin` and
  `loop_closure_capture.bin`.
- **What exists in the code.** Every solved window carries readings (`Window::readings`: information ratio, weak
  axis, at rest, placed move, duration). The loop closure's readings rule groups weak windows into runs along a weak
  axis and loosens their odometry steps; the fine-time step (`src/application/loop_fine_time.{h,cpp}`) finds surfaces
  across a run's axis and moves nodes along it. The windows' points with their times are in the `PointStore`; the
  odometry snapshot reruns everything after the odometry in about a minute. On `narrow-experiment`: the gait reading
  (`src/domain/gait.{h,cpp}`) and the standing hold as first built.
- **The prototype** `tools/passage_stations.py` (33 tests) is the reference the C++ must reproduce.
- **Rules that apply.** Handheld only; caves are the target, so no rule may name a floor, a wall, a level or a passage
  direction, nor assume a straight passage or an out-and-back walk. A weight is a claim about an error. Off by
  default and bit-identical when off. A stage that cannot decide says so and changes nothing. Runs and agents on the
  user's go.

## Goals / Non-Goals

**Goals:**
- A blind stretch whose scans saw faces across its direction is placed along that direction by those faces, with the
  remaining uncertainty said to the loop closure.
- A wrong join is refused and reported, not applied.
- Every refused join and every stretch without a station is reported.

**Non-Goals:**
- Heights, tilt, the bend: the fit's (`revisit-joint-fit`).
- A right map inside the odometry's own pass.
- Any use of the step rate in a term.

## Decisions

### D1 Where the stations enter: a stage after the odometry, before the loop closure

`post_process` gets a first step (setting `use_passage_stations`, category `[passage_stations]`, outside the odometry
settings hash): it reads the windows as the odometry left them and their points, moves nodes along weak directions,
and writes each window's remaining along-direction uncertainty into its readings. The loop closure then runs on the
placed windows; its capture records them as it finds them. A `--from-snapshot` run repeats the stage without the
odometry.

- *Alternative: stations as a term inside the window loop.* The association would have to be made online against a
  prediction metres off, and every trial would cost a full odometry run.
- *Alternative: extend the fine-time step.* It needs the pose graph's pins at both ends; here the pins are missing.

### D2 A blind stretch and its direction

A maximal sequence of windows weak by their readings with weak axes within 20 degrees of one another, joined across
gaps shorter than 2 s, at least 5 s long; its direction is the mean weak axis of that stretch, so a bend ends one
stretch and begins another. The windows of 5 s before and after are its margins.

### D3 Faces across the direction

Per window, from its points (with their times) and the nodes' rotations interpolated to each point's time, with the
lever arm applied, positions not used: local planes on 5 cm voxels whose normal is within 30 degrees of the direction
and whose support spans at least 0.3 m both ways; a face observation per slice of at most 0.2 s (signed distance,
extent, side, time); the rays down the middle of the passage say whether a face stops the view, is seen through, or
covers. No lower distance limit.

### D4 Stations: views joined into a map of faces

Views (groups of epochs) are joined into one map of faces. A join by a shift along the direction is accepted when:

- at least two faces agree within 0.10 m;
- nothing contradicts it: a blocking or closing face hides another view's face only if it lies between the sensor
  and that face and the seen face's sightlines (its own returns scaled to the hiding face's plane) fall at least
  `sight_share` 0.5 into the hiding face's filled cells (`sight_cell_m` 0.15, grown by one cell, less the cells where
  rays were seen passing); its size alone hides nothing;
- no other shift within the walker's reach has two agreeing faces.

A view of one closing wall joins only when it is the one possible pairing. Otherwise the join is refused and reported
with its reason and its competing shifts. A station's sigma comes from its faces' agreement and the sensor's motion
inside the view, floored at 0.05 m.

- *Alternative: hiding by size alone* (the earlier rule). On recording 9 it refused the view at 154 s because of a
  side opening's wall and left a 3.49 m error along.

### D5 Placement of the stretch

The place along the direction at the nodes' times, solved per stretch: stations as measurements with their sigmas, a
constant speed between, no travel while at rest, the margins' own positions with the readings' sigma. Nodes move only
along the direction; height, across and rotation stay. Each window's sigma along the direction goes into its readings.
A stretch placed without a station is reported with its sigma; a stretch with fewer than two stations (margins count)
is left as it was and logged `no stations`.

### D6 The standing hold

Built first with one pin per node (its claim grows with the node count). The natural walk has few stops, so whether it
is corrected (one bounded measurement per window, sigmas from the sensor's motion at rests), kept off, or removed is
decided at the user's look at recording 9 through dMapper (task 5.2). It does not reach `master` uncorrected.

### D7 The prototype

`tools/passage_stations.py` on recording 9's saved faces and its run: rounds 1 to 3 and the line-of-sight rule (task
2.8). Its numbers are in `experiments\passages\rec9\results_stations.md`. The rule is frozen in
`experiments\passages\stations\RULE.md` on the user's go after the review (task 2.7).

### D8 Criteria (fixed here; on the prototype and again on the built stage)

All on recording 9 unless named:

- **S1 joins**: 20 joins; the view at 154 s joined, placed at 26.76 m with sigma 0.30 m; no join refused by a face
  outside the line of sight.
- **S2 reports**: every refused join with its reason; every stretch placed without a station with its sigma (the
  largest 1.99 m at 60 to 85 s, 1.55 m at 137.75 to 153.75 s on the prototype).
- **S3 left out**: each station withheld in turn, its place predicted within its stated sigma times 2.5; reported as
  it comes out.
- **S4 robustness**: `sight_share` and `sight_cell_m` varied one at a time, and the join order reversed: which joins
  hold, which go, and none moves a view by more than its sigma.
- **S5 made-up cases** (tests): a side opening's wall does not refuse a join; a wall with a doorway hides behind its
  solid part only; a passage without faces gives no station and no move; identical doors at even spacing give refused
  joins and no move; a bend gives two stretches.
- **S6 no false join**: Livox 3 and Livox 4 get no join.
- **S7 the C++ against the prototype**: the same joins, placements within 0.05 m, the same refused joins and stretches
  without a station; repeatable bit for bit; with the stage off every guard IDENTICAL.
- **S8 the map**: the user's look at recording 9 through dMapper with the stage on. Heights and the bend are not
  judged here.

## Risks / Trade-offs

- [A wrong join moves a stretch by metres] → two agreeing faces, competing shifts, the line-of-sight test; refused
  means no move; every refusal logged.
- [The rule's constants rest on one recording of one corridor] → S4; said in the plan; a cave recording is the test
  that counts.
- [Between stations a steady walk is assumed, so a stretch can stay about a metre off] → reported with its sigma
  (S2); the fit measures it.
- [No faces: a smooth tube, a cave without flat rock] → no station, reported.

## Open Questions

- Whether dMapper's own loop closure pulls the passes together in height once they are placed right along (measured
  at task 5.1; it decides how much of the fit has to go into C++).
- The standing hold (D6).
