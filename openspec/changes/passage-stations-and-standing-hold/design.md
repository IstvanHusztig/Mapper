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

The acceptance above is revised by D9 (task 2.9 found it decided by single verdicts).

### D5 Placement of the stretch

The place along the direction at the nodes' times, solved per stretch: stations as measurements with their sigmas, a
constant speed between, no travel while at rest, the margins' own positions with the readings' sigma. Nodes move only
along the direction; height, across and rotation stay. Each window's sigma along the direction goes into its readings.
A stretch placed without a station is reported with its sigma; a stretch with fewer than two stations (margins count)
is left as it was and logged `no stations`.

After task 2.12 (2026-11-29): a single view pins nothing. On Livox 3 one true-looking join (two views 2 s apart,
+1.71 m, 1 sigma from its place) moved the stretch by 5.07 m, because the map chosen as the main one was a single
view (chosen by its epochs) and the walk after it was carried at the speed measured inside that view (0.15 m/s).
The correction (task 2.14): only a map of two or more joined views carries a walk, and the speed of the carry
comes only from spans between joined views; where no station spans a walk the stretch is not moved.

The heading (2026-11-29, the user's top view of recording 9 on the stations' trajectory: the passes open into a
V): the odometry turns by about 3 degrees near the far end (115-125 s; `rec9\pass_yaw_slices.py`: the walls at
85.2-86.1 deg before, 88.5-89.6 deg after and on the way back), and the stations keep the odometry's rotations, as
decided above. The corridor of recording 9 is straight (the user): on this recording, and only as a check, every
slice's walls must show one angle. Who corrects the heading is measured before the stage is built (task 2.15):
the stations' trajectory is put into recording 9's odometry snapshot and dMapper runs its loop closure and
consistency from it, which so far only saw passes 17 m apart along the corridor. If the V closes, the stage is
built as planned; if it stays, the fit comes before the stage.

### D6 The standing hold

Built first with one pin per node (its claim grows with the node count). The natural walk has few stops, so whether it
is corrected (one bounded measurement per window, sigmas from the sensor's motion at rests), kept off, or removed is
decided at the user's look at recording 9 through dMapper (task 5.2). It does not reach `master` uncorrected.

### D7 The prototype

`tools/passage_stations.py` on recording 9's saved faces and its run: rounds 1 to 3 and the line-of-sight rule (task
2.8). Its numbers are in `experiments\passages\rec9\results_stations.md`. The rule is frozen in
`experiments\passages\stations\RULE.md` on the user's go after the review (task 2.7), which follows D9's round
(tasks 2.10, 2.13, 2.11 and 2.12).

### D8 Criteria (fixed here; on the prototype and again on the built stage)

All on recording 9 unless named:

- **S1 joins**: 20 joins; the view at 154 s joined, placed at 26.76 m with sigma 0.30 m; no join refused by a face
  outside the line of sight. After D9: S10 takes the place of the count and of the 154 s view's line.
- **S2 reports**: every refused join with its reason; every stretch placed without a station with its sigma (the
  largest 1.99 m at 60 to 85 s, 1.55 m at 137.75 to 153.75 s on the prototype).
- **S3 left out**: each station withheld in turn, its place predicted within its stated sigma times 2.5; reported as
  it comes out.
- **S4 robustness**: every constant of the join's rule (`sight_share`, `sight_cell_m`, `place_veto_sigma`) varied
  one at a time, and the join order reversed: no view is joined at another place than in the base (more than
  0.15 m from it); a view that changes between joined and candidate is listed, and the placement's move there stays
  within the sigma the view has as a candidate. (Restated on 2026-11-29 with the user, after the rerun on the
  complete search: a change between joined and candidate is the safe kind and cannot be avoided by any constant.
  First wording: none moves a view by more than its sigma; task 2.9 exceeded it in 5 of 7 variants, by up to
  3.14 m, the rerun in 1 of 7, by 0.31 m.)
- **S5 made-up cases** (tests): a side opening's wall does not refuse a join; a wall with a doorway hides behind its
  solid part only; a passage without faces gives no station and no move; identical doors at even spacing give refused
  joins and no move; a bend gives two stretches.
- **S6 no false join**: Livox 3 and Livox 4 get no false join, and no node moves where no station spans the
  stretch. (Restated on 2026-11-29 with the user. First wording: they get no join; with the complete search Livox
  3 has one join that looks true, two views 2 s apart, and task 2.12 failed on the 5.07 m move the placement made
  of it.)
- **S7 the C++ against the prototype**: the same joins, placements within 0.05 m, the same refused joins and stretches
  without a station; repeatable bit for bit; with the stage off every guard IDENTICAL.
- **S8 the map**: the user's look at recording 9 through dMapper with the stage on. Heights and the bend are not
  judged here.
- **S9 the lead** (D9 as proposed after task 2.13): every join reports that it had no competing shift and its
  place against the placement at the moment; a pair that is ambiguous or vetoed by the place is reported as a
  candidate with its competing shifts (faces, contradictions with share and sample count, place in metres and
  sigma) and moves no node.
- **S10 the two thin joins** (D9): the views of 153.75-155.25 s and 161.75-163.75 s are either joined at their
  present places within 0.10 m (shifts +26.62 and +21.0 m against the first view) or reported as candidates;
  never joined elsewhere. The other 18 joins: kept at their places within 0.10 m, or each change listed with its
  lead.
- **S11 made-up cases of D9** (tests): identical doors at even spacing are refused; the same doors with one
  distinct wall closing the passage are joined on the true shift, never another; a shift with three chance faces
  does not win over the true shift with two; a chance match of two faces far from its place is vetoed; a
  duplicated view adds no evidence; a missing outline is told from a seen obstruction in the report.
- **S12 the existing tests**: a test of the prototype that has to change goes to the user first.

### D9 A join is taken on a lead, not on single verdicts

Task 2.9 on recording 9 (`rec9\results_stations.md`, `rec9\robust\candidates.txt`): the corridor repeats itself
(faces at like spacings), so for the map of the 154 s view 18 shifts within reach bring two or more faces into
agreement, four of them three faces against the taken shift's two. The taken shift (+26.62 m: a face at +1.83 m
and the wall closing the start) is the only one without a contradiction at `sight_share` 0.5 because each of its
five nearest competitors is refused by exactly one face found in a sightline; at 0.6 all six stand and at 0.4 the
view of 161.75 s has five. That the place is right has a second witness: the measure along on the fit that did not
hold this join read +3.42 m at 154 s (`rec9\results_fit.md`, task 2.32); the join gives +3.49 m.

The decision: a join is taken only when its best shift leads the next by a margin of evidence; every join reports
its lead; below the margin the shift is reported as a candidate with its competing shifts and moves no node. A
false join is worse than none: it states a wrong place with a small sigma, where no join states a large sigma.

What counts as evidence is measured before it is built (task 2.10): for every join of recording 9 at the moment
before it is made, and every competing shift with two or more agreeing faces within reach, how far each of these
separates the taken shift from the others:

- **distinct faces**: a face that looks like several others in the map (what the rays down the middle say of it,
  its size in the section, its side) counts by how many it could be; a wall closing the passage counts fully;
- **the line of sight as a share**: how much of a seen face's sightlines a face of the other map fills, as a
  number, in place of the verdict at `sight_share`;
- **the place without the join**: the placement's own place and sigma at the view's time from everything else;
- **the likeness of matched faces**: their outlines in their plane, not only their distance;
- **the view's own returns at each candidate shift** against the returns of the views already joined, with the
  height and the place across left free (the stations do not correct them): a witness that uses no face.

Only evidence that separates goes into the rule (the stop after 2.10); the margin is set there from the table, and
S4 is then run on every constant the rule has. Nothing names a floor, a wall, a level or a passage direction.

- *Alternative: another value of `sight_share` or `sight_cell_m`.* Not a fix: 0.4 loses one of the two views, 0.6
  the other; the verdict stays single.
- *Alternative: freeze with the weakness stated and build the stage.* Defensible (the reviewer, 2026-11-29); not
  taken, because the stage would be built on an acceptance that is expected to change, and the thin join is the
  one that removed the 3.49 m error.
- *Possible outcome*: the stations alone cannot decide the view at 154 s. Then it is a candidate, the stretch
  keeps a stated sigma of about 3.4 m there, and the fit places it.

**After task 2.10 (2026-11-29).** A first rule from its table (the line-of-sight shares and the place summed, a
margin of 2, a place gate of 3 sigma) was proposed at the stop, reviewed by Codex
(`experiments\passages\codex_lead_rule_review_answer.md`) and withdrawn before it was written:

- the place had been predicted with joins made later; with only the earlier ones the taken shift is best in 5 of
  the 8, and one accepted join (115.25 s) lies 4.02 sigma from its prediction, so the placement's sigma is too
  small while few stations exist;
- the search for shifts misses some (a shift on which two faces agree only between two starts): D4 with a complete
  search would have refused the join of 193.25 s;
- a line-of-sight share changes with the views a map holds, and without its ray count it can rest on a few rays;
- only the 154 s join has a check from outside the stations (+3.42 m and about +3.35 m against +3.49 m); eight
  joins picked by D4 cannot set a margin.

What stands: a shift below the bar is a candidate and moves no node. What the bar is waits for task 2.13 (the
evidence as it stood at each decision, in two rounds: the joins with no other shift at all, then every other pair
against that fixed map). The corridor of recording 9 repeats itself at like spacings, which a cave does not: a
strict rule (a join only where no other shift exists) is the first candidate, a scoring rule tuned here the last.

**After task 2.13 (2026-11-29; proposed, pending the robustness rerun `rec9\robust13.py`).** Its numbers
(`rec9\results_stations.md`): "no other shift" alone made one false join in 15 (two small maps, a chance match of
two faces with no rival because the maps are small); the place at the moment cannot accept a join (true joins lie
up to 4.4 sigma from it while few stations exist, the false one 7.0) but it can refuse one; the order of joining
matters (D4's order, most faces first, did not make the false join; the other order made it). No score separates:
the rule keeps D4 and adds what fails safe.

1. The joins as D4 makes them, in its order, with the complete search for shifts (task 2.13).
2. A veto by the place: a join is not made when the placement with the joins made so far puts its shift more than
   `place_veto_sigma` 5 sigma away; it becomes a candidate. On recording 9 no join of D4 is refused (largest 4.0).
   A veto can lose a join, it cannot make one.
3. Every pair that is refused, ambiguous or vetoed is reported as a candidate with its competing shifts (their
   faces, contradictions with share and sample count, place in metres and sigma) and moves no node.
4. No score, no margin: the lead of a join is that no other shift without a contradiction exists (D4), and S9 reads
   "every join reports that it had no competing shift; every candidate its competing shifts".

Expected on recording 9: 19 joins within 0.16 m of their places; the views of 153.75 and 161.75 s candidates
(+39.61 m, 3 faces, against +35.70 m), their stretch stated with about 3 m sigma and left to the fit. That the place
D4 gave the 154 s view before is right has a third witness (round 1 ties it to the 115.25 s view within 0.01 m of
it, and that map has one shift without a contradiction into the main map); the rule does not chase it.

Whether D4's line-of-sight verdict needs more (S4 failed in task 2.9 on the two views that are now candidates) is
read from the rerun of S3 and S4 on the tool as it is. Codex's further steps (frozen labels, a comparison of
policies) are not taken for this rule; its made-up cases go into the tests of S11 with the rule.

## Risks / Trade-offs

- [A wrong join moves a stretch by metres] → two agreeing faces, competing shifts, the line-of-sight test, and the
  lead of D9; refused or candidate means no move; every one logged.
- [The rule's constants rest on one recording of one corridor] → S4; said in the plan; a cave recording is the test
  that counts.
- [Between stations a steady walk is assumed, so a stretch can stay about a metre off] → reported with its sigma
  (S2); the fit measures it.
- [No faces: a smooth tube, a cave without flat rock] → no station, reported.

## Open Questions

- Whether dMapper's own loop closure pulls the passes together in height once they are placed right along (measured
  at task 5.1; it decides how much of the fit has to go into C++).
- The standing hold (D6).
- The spec asks for three agreeing faces (or two where one is seen from both sides); the prototype takes two
  (`min_faces`). Proposed with the rule after task 2.13: two faces, or the one wall closing the passage; a chance
  match of two faces is guarded by D4's order (most faces first) and the veto by the place, not by a third face.
