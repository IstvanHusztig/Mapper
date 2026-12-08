# Design

(Rewritten 2026-11-28: recording 9 is the only recording, the user's decision. The decisions keep their numbers; the
evidence of earlier recordings is withdrawn, and where a decision rested on it alone it says so.)

## Context

- **The recording.** `raw data/livox/9`: a narrow underground corridor walked out and back once by hand, about 232 s,
  the sensor turned and tilted as a person does, rests only at the start (6.0 s, 12 s long) and the end (227.0 s, 8 s).
  Its run (`fine_time\livox9_r100`) stalls: the end lies 17.5 m from the start.
- **Data.** The cache holds every point in the frame of its node (xyz, t, node), a node per IMU sample (500 Hz); the
  loop closure capture holds the nodes' poses; the IMU file the gyro and the accelerometer. A point's world place for
  any trajectory is `pose[node] * xyz`: every ray can be placed again at its own time, without a cloud and without
  dMapper.
- **The start.** The stations (`tools/passage_stations.py`, with the line-of-sight rule) give the sensor's place along
  the passage at the station views with a sigma, and a constant-speed carry between them.
- **Rules.** Everything must carry to caves (ground not flat, rocks, debris, no straight passage): no rule may name a
  floor, a wall, a passage direction or a level. No prescribed walk. Python with numpy (scipy allowed); the tests run
  without recorded data.

## Goals / Non-Goals

**Goals:**

- Instruments that measure, for any trajectory, the disagreement between views of the same surface, the position
  along per view, and the motion against the accelerometer, with coverage and statuses.
- A joint fit in which all visits move, constrained by surfaces, gyro, accelerometer and the stations, that keeps and
  reports what the data do not hold.
- Known answers on made-up scenes, and criteria on recording 9 fixed by the user (D8, D27).

**Non-Goals:**

- No production stage, no C++, no settings.
- No absolute accuracy claim: the measures are agreement between views of this recording.

## Decisions

### D1 One tool, the instruments first

`tools/revisit_fit.py` (`check`, `motion`, `fit`) and `tools/along_check.py` share no fitting code with what they
judge: the fit is judged by instruments that do not depend on it. A fit's own residuals cannot pick the true profile.

### D2 Views, patches, pairs (no map, no reference)

- A **patch** is the points of one voxel within one knot interval: centroid, normal oriented toward the sensor,
  scatter along the normal, extent, count, time; kept only if planar and supported in two directions. One patch per
  voxel and block, so a long dwell is not thousands of votes. The finest voxel is 0.15 m (point density).
- A **pair** is two block patches in the same or a neighbouring voxel whose times differ by at least `min_gap_s`, with
  normals within `normal_deg` and a distance along the confirmed normal within the level's gate; both sides move.
  A pair counts only if other views of the same pass confirm its plane. Weight: scatter with a floor, a redescending
  kernel, a cap of one per block patch over its pairs; a pair is dropped when two candidates are about equally near.
- No map is estimated and no view is held: the fit is symmetric in the visits.
- Levels: voxel 0.6, 0.3, 0.15 m with gates 1.5, 0.4, 0.1 m; patches formed again at each outer iteration.

### D3 The unknowns: a correction on knots

A small rotation and a translation on knots every `knot_s` (0.2 s), linear between knots, applied in the world frame
at each node's time, on the start trajectory (the stations'). Dense normal matrix in numpy.

### D4 Inertial terms

The gyro between knots against the integrated gyro less a bias (sigma from the angle random walk, with a floor); the
accelerometer between knots (D15). Roll and pitch need a gauge where nothing else holds them.

### D5 Stations and priors

At station views the correction along has a prior of zero with the station's sigma; outside, along has a smoothness
prior. Height, across and rotation: a random walk between knots. Gauge: translation and heading fixed softly at one
knot, named in the output. The passage direction enters only as the direction of the stations' measurement.

### D6 What the fit reports

Per knot: the correction and its sigma in all six directions, and the directions the pairs do not hold, flagged
"held by the prior". Outputs: a trajectory folder, `revisit_fit.csv`, `revisit_pairs.csv`, the log.

### D7 The yardstick (`check`) and the holdout

For a trajectory and a time range: block patches at the finest level; pairs by separation class (same pass 0.3 to
5 s; another visit at least 12 s); signed distances by the pair's normal against gravity and the travel (vertical,
along, sideways): signed median, median size, p90, with counts; per 2 s step of the earlier view's time. A class with
fewer than `min_pairs` patches is NOT MEASURED. `--hold T0 T1` withholds views from the fit and measures them after.
It measures agreement between views, not accuracy.

### D8 Criteria

The criteria are on recording 9: R18 to R27 (D17, D21, D27) and R29. The criteria R1 to R16 and R28, written for earlier
recordings, are withdrawn.

### D9 Made-up scenes for the tests

A generator in the test file: rough ground, a step, an optional second layer, side walls with or without features,
two visits with planted pose errors, rays per node with noise, gyro and accelerometer from the true motion with a
bias, made off the voxel grid. Cases: planted errors recovered; the answer independent of the visits' order and the
gauge; a featureless tube keeps along at the prior with a large sigma; two layers give no correction; a long dwell
changes nothing; a withheld displaced block is reported; `check` gives planted offsets with the right sign and class.

### D10 A coarse tie along the travel before the levels

Windows of 2 s, their vertical-facing patches slid along the window's direction by up to 6 m and matched to earlier
views; a slide scores the share of patches that agree on one offset along gravity (free per 0.2 s block). A tie is
three or more windows in a row agreeing within 0.3 m, one of them clear. Ties are applied to the start and enter the
fit like stations. Only gravity and the travel are named. Limit: a row of like steps one spacing apart can be tied one
spacing off; the margin against the next slide is the guard.

### D11 What one view saw through, another may not fill

A surface of one view may not lie where another view saw through. Built in the tie stage: seen-through voxels per set
of views, contradictions of a slide, impossible slides, ties from bounds. Replaced in the fit by D12 and D13, and as a
measure by D22.

### D12 A tie is a measurement between two visits

A tie is one row between two groups of knots: along a unit direction, the views of times A lie m metres from where
they are against the views of times B, with a sigma; neither side is the reference. Every measurement prior is written
against the original start, through every round; one optimisation. The start may be warped as an initial guess only.
(Task 2.11; waits for the decision at 2.29.)

### D13 Contradictions are counted where they are

Contradicted voxels gathered into places, each with its own curve over the slides and its opportunity counts; a place
bounds when its curve falls within a narrow interval; rays from the optical centre; unknown space stays unknown; after
the levels have brought the heights together. (Task 2.12; built first as a measure of its own, D22.)

### D14 Faults of the fit, each with its test

One normal for a pair's residual and derivative; the weak modes found across the knots of a chain and the pairs freed
of them exactly; gravity only where the sensor itself is still; the corrected tests (intact visits swapped, the step
test against the stations' targets, `--no-gyro`, time stamps of a trajectory folder, total corrections in the knot
table).

### D15 The accelerometer between knots, at all times

A slow bend that all visits share is held by nothing else: pairs agree locally whatever the bend, and the gyro trades
it against its bias. A tilt error of 1 degree is a false horizontal acceleration of 0.17 m/s2: 0.34 m after 2 s.

- **The check (`motion`, any trajectory):** for windows of T = 1, 2 and 5 s, the second difference of the IMU's
  position against the doubly integrated specific force rotated by the trajectory's attitude, plus gravity; in cm and
  as tilt, per stretch, with an offset and a time-shift guard. Known answers: a planted 1 degree bend reads 1 within
  0.1; a level walk, a true incline, a turn about a pivot off the IMU and a sustained real acceleration read 0.
- **The term:** rows between knots T apart (`force_window_s` 2 s), with an accelerometer offset of three unknowns.
- **The gyro bias drifts:** values every 10 s with a random walk, read at the recording's rests.
- Amended by D18 and D19.

### D16 The fit says how far it is from settled, and how uncertain far places are

The sigma of relative height and tilt between far places from the final normal equations, with each source removed in
turn; levels repeated until the largest update is under 2 mm and 0.01 degrees, at most 30 times, else NOT SETTLED; the
followed returns' moves; the jump list; the pairs gated again with the fitted residual. Amended by D20.

### D17 The start's prior is decided by measurement

The fit is run with the start's prior on and made negligible; if the result agrees within the limits, the prior no
longer decides. Read on D23's portion of recording 9.

- **R18:** the check on the result with the fit's own offset: under 0.3 degrees in every 5 s stretch (consistency).
- **R19:** every level settled, or reported as not settled; the followed returns' largest single move and excursion
  over the last four updates under 1 cm.
- **R20:** the sigma of the far places' height with the priors removed: at most 5 cm, else stated as uncertain.
- **R21:** with the term withheld in alternating blocks of 10 s, the check on those blocks: under 0.3 degrees per 5 s
  in every horizontal direction the pairs hold.

### D18 The accelerometer term's weight

Disjoint windows, 2T apart on the global knot grid, each weighing one reading with its sigma (the user's choice A):
actual against stated sigma 0.91 to 1.09 on made-up walks. `force_sigma_mps2` 0.02 m/s2 is a setting, not a
measurement; R21 tests it. Coverage tested on made-up walks made apart from the fit's model. What the term does not
see (a displacement zero at the windows' times) is left to the pairs. The derivative includes the offset and both
nodes' knot weights. Amended by D28: the windows overlap and are weighted with their correlation.

### D19 The check, the time guard, rests and gaps

One window rule for the term and the check; a declared offset (the fit's own, or given), the check's own labelled and
judging nothing; the term withheld in time blocks; the time guard with three outcomes (on, off as beyond, NOT
MEASURED); a rest only where the trajectory does not turn; unbroken spans cut at every sample gap and range end.

### D20 The fit's report, corrected

The sigma of far places at the final poses without the damping, FREE where nothing measures; settling by the rule of
D24; jumps from the rows' own residuals, pairs followed by their returns; candidates through confirmation.

### D21 Recording 9 is the reference: a person's walk

The user's decisions (2026-11-28): recording 9 is the reference ("a human will never be systematic like a machine");
no field routine ("no one will do that in a cave every time"); the fit must later run on portions only (D23).

- Its exploratory fit (`rec9\fit9_explore`, 14-222 s, four iterations per level, 32 minutes) brought the passes
  together in height: 18.0 / 13.0 / 4.1 cm before (4-20, 22-31, 33.5-40 m), 0.1 / 0.2 / 0.2 cm after.
- Withdrawn at 2.23's stop (D26): that the passes' agreement in height places every view along the passage.

Criteria on recording 9 (limits fixed by the user at D27):
- **R22 (frozen first):** the split of the passes; the floor returns per 0.5 m bin and pass; the three stairs'
  profiles per pass; the two strips with ghosts (17-20 m and 28-31.5 m); the gyro spans; one well-seen place; each
  place's opportunity for D22; the position along (`rec9\along\along_check.csv`).
- **R23 (the passes agree):** floor, stairs and position along (D27).
- **R24 (free space; after D22's scene):** at every frozen place with opportunity in both directions, the
  contradictions per opportunity within the range of the well-seen place; a place without opportunity listed as not
  judged.
- **R25 (a portion's joins, D23):** across each join the rotation agrees with the gyro as inside, no step in
  position, surfaces on both sides agree; poses outside the portion do not change.
- **R26 (settled):** R19 on the portion.
- **R27 (choices without information):** the grid shifted by half a cell, the portion's boundary moved by 2 s, the
  start's prior on and negligible: the frozen measures stay within R23's limits.
- R18 and R21 read on the portion; a stretch above the limit listed with its times.
- **R29 (the straight corridor, recording 9 only, a check and never a rule):** the corridor is straight (the user,
  2026-11-29), so the walls show one angle in every 10 s slice (`rec9\pass_yaw_slices.py`). Reported as the
  spread over the slices: the odometry and the stations 4.4 deg (a turn of about 3 deg near the far end), the
  exploratory fit 2.4 deg (both passes agree and share a bend; that fit never settled). The limit is set with the
  settled fit's numbers; nothing in the fit may assume a passage is straight.

### D22 Free space as a measure of its own

For any trajectory, without a fit: the contradictions of the map as it stands, per place. Rays from the optical
centre at the pose of their node; unknown stays unknown; the walker masked; grazing and mixed edges rejected and
counted; occupied by two sweeps; both directions between disjoint view blocks; reported per place with its
opportunity. It cannot say which view to move. Known answers on a scene made per firing, apart from the fit's
generator, before it is trusted; the tolerances fixed there. Into the fit only on the user's decision.

### D23 A fit of places, not of a recording

> 2026-12-05: replaced by `passage-fit-portions` (design D1-D10). R25: the poses outside a portion move rigidly with
> the fitted walk (the user, 2026-12-04), the gyro across a join kept as "the pose across each end is the start's";
> the surfaces across a join replaced by the witness. D23's anchors were not built; a failed boundary is reported, not
> grown. R27 stays open. See that design's table "Earlier requirements".

A place is seeded where the readings are weak, where D22 contradicts, or where it is given; its portion is every time
whose returns end in the place or whose rays cross it, on every visit. Knots inside move; views from a sound part
observe. Each end is tied to the trajectory around it as a measurement (anchors, not clamps). A join is judged (R25);
ends that disagree grow the portion or are reported. The tool names the times that see a place. The first portion:
the far end with the raised part, about 108-152 s (D27).

### D24 The step rule is chosen by a measurement

On recording 9 all five levels used their four iterations; the translation cap bound 17 of 20 updates. From a saved
state with the matches frozen: no step, the full, capped, half and quarter steps; the actual cost per source against
the prediction; the matches found again once. Its readings choose among: more iterations, backtracking, the matching,
a direction nothing holds, a limit per knot.

### D25 Faults of the fit seen on recording 9, each with its test

The rests were not read (limits now 2.0 deg/s gyro scatter, 0.025 force share, the trajectory turning less than 1
degree per second); the poses outside the range carried rigidly with the step at each end reported; pairs of another
visit counted per leg; the fit's state saved in full; the check's largest stretches listed with their times;
`--hold` withholds patches, not accelerometer rows (an option of its own, task 2.20).

### D26 The position along is measured, and the stations say what they did not place

On recording 9's way back a view of 153.5-155.5 s lay 3.4 m toward the start: the stations had refused its join
because a side opening's wall counted as hiding the far faces, and the fit cannot repair 3.4 m (its gates reach
1.5 m). Decisions: hidden means in the sightline (in the stations' change); the stations report refused joins and
bridged stretches; the fit reports a start whose sigma along exceeds its reach; a measure of the position along per
view (`tools/along_check.py`) with six statuses and known answers (planted 0, 0.5, 1.6, 3.4 m; a repeating pattern;
featureless; empty; beyond the search; a shift within a moment; the visits swapped, density changed, grid shifted).
The first portion of D23 is chosen where the measures still fail.

### D27 The limits fixed, and what the measure along can and cannot say (2026-11-28)

The corrected stations give 20 joins (the view at 154 s placed +3.49 m, sigma 1.74 to 0.30 m). The fit from them
(`rec9\fit9_d26`): the ghosts and the doubled stair gone (the user: "yes except the bent it looks better").

- **The measure along on real data:** a resolved shift is a disagreement with the reference, not the block's error;
  valid only on trajectories whose visits agree across the axis (fitted ones; the stations' are not); a repeating
  passage can give a resolved repeat. A resolved zero is supported; a resolved shift away from zero needs a second
  witness.
- **The new fit:** resolved within 0.08 m at 0-4 m, the middle stair on both passes and the end; not resolved on the
  long floor at 5-20 m; not resolved with signs of a remaining error at the raised part and the far end, and where the
  stations still bridge (137.75-153.75 s, sigma 1.55 m).
- **The bend:** the floor rises 0.7 degrees at 33.5-40 m; the accelerometer check +0.97 degrees at 124-129 s and
  +1.08 at 139-144 s. Cause not established (not settled, the rests, the error along at the raised part).
- **The limits, fixed by the user:** R23 floor, per stretch median at most 1 cm and p90 at most 3 cm; R23 stairs,
  edges within 0.15 m; R23 along, every resolved block within 0.15 m, each stair resolved on both passes, every
  unresolved block listed; R21, no 5 s stretch over 0.3 degrees; R26, under 1 cm.
- **The order:** 2.25, 2.20, 2.26, 2.27, 2.28, then 2.24 and 2.29.

### D28 The accelerometer windows overlap, their noise correlated (2026-11-29, task 2.34)

The far end of recording 9 rose 0.4 to 0.9 degrees against the accelerometer after the fit, and four times the weight
did not level it. The cause (`rec9\phase_check.py`): the accelerometer check read at the phase of the term's windows
gives 0.05 degrees rms, read on the joints between them 0.78 (the far end +1.37; the start -0.12). Each disjoint
window (D18) reads the place at three times T apart, two neighbours share one of them, and nothing reads the change
of velocity across the joint: the fit paid the rows with a zigzag of the place along the passage, the direction the
pairs hold least, instead of the attitude.

- **The term:** windows T apart (centres on knot ids 0 mod n), each overlapping each neighbour by half. Their noise is
  correlated by the kernels' overlap over the shared samples (about 1/4 for the triangle), white noise per sample;
  in a run of overlapping windows the covariance is tridiagonal with the stated variances on the diagonal, and the
  rows are whitened with the inverse of its Cholesky factor, so each sample's force is weighed once.
- **What it does not change:** `force_sigma_mps2` stays 0.02 (the 0.005 run was a probe); D18's coverage tests (stated
  against actual sigma on made-up walks) still decide whether the weight is honest.
- **Test:** the out-and-back walk with a drifting gyro bias and the place held weakly along the walk (0.5 m; across
  and up 1 cm): disjoint windows left 0.47 degrees of tilt, the overlapping ones 0.19 (held strongly: 0.17 and 0.10).
- **Judged on recording 9 by the report card,** with the pass rule fixed before the run: the far floor within 0.3
  degrees on both passes, the check at the far end within 0.3 degrees at every phase, the stairs, the end pose and
  the walk still passing.
- Amends D18 (disjoint windows withdrawn).

### D29 Settling: levels run until they settle, with reversal damping (2026-11-30, task 2.34c)

Measured (task 2.34c, parts 1-3): on recording 9, 12 more updates at the finest level after the 4 of `fit_overlap`
moved the walk by up to 44 cm and improved the report card (2 fails to 1: the speed check passes, the wall angle spread
1.74 to 1.18 degrees). The moves were steady progress: one rigid swing of everything beyond 12 m along (0.66 degrees,
residual 0.1 cm; it was the 150-260 knots over the cap in updates 1-7) and slides along of a few seconds each (68-70 s
+13 cm, 77-80 s +14 to +20, 148-151 s up to +40, 175-187 s +17, 133 and 141 s -14 and -15). The gyro, accelerometer,
stations and priors land on the step's prediction; only the pairs miss it, as they are chosen anew each update. On the
made-up passage (no free-space round, as recording 9's runs; three seeds, the last level continued for at most 30
updates after a first fit of 3 per level) the last level reverses itself instead: 50 of 68 updates point against the
last one (cosine -0.4 to -1.0), updates stay at 0.3-1.9 cm, two of three seeds do not settle in 30, and the cap was
never active. More updates alone cannot end that; the result depends on where the fit stops. (A first reading,
update by update with the free-space round on, restarted that round from the coarsest level each time; its two
15 cm jumps were that, not the settling.)

- **More updates:** each level runs until it settles, at most `max_iterations` (30, as D16).
- **Reversal damping** (the name chosen by the user, 2026-11-30; related to Rprop and the bold driver of
  neural-network training, but on the whole update and its direction, not per unknown and not on the cost, which is
  not comparable between updates while the pairs change): the update's direction (translations, and rotations as the
  lengths that make `settle_deg` equal `settle_m`) is compared with the last update applied at the same level; against it (cosine
  below 0) the step's factor halves, otherwise it doubles back to at most 1. The factor multiplies the step after the
  cap; it starts at 1 on each level. Steady progress is not slowed; a back-and-forth closes in on its middle.
- **Honest report:** a level is settled when its applied update is under the settling limits, as before; the update
  it wanted (after the cap, before the factor) and the factor are reported with it, so a level stopped by the factor
  says so ("settled by damping, wanted ...").
- **Rejected:** a cap per knot (the large wanted moves were one rigid swing; clipping knots one by one would bend it;
  after update 7 the whole update was divided by only 1.1-1.5); a hold on a direction nothing measures (the moved
  directions are measured and improved the result; up never wanted more than 0.4 cm); a step that must lower the cost
  (the pair cost is not comparable between updates while the pairs change; kept for the case the factor fails).
- **Not explained:** the made-up passage's error of about 1 cm at the middle of its back-and-forth (the matching, not
  the settling).
- **Test:** the made-up passage resumed at the last level settles within 30 updates, with an error to the truth no
  larger than before; the factor by hand (alternating steps halve it, steady steps keep 1). Measured with it: the
  three seeds settle in 2, 1 and 12 updates (two by damping), errors 8.5, 9.7, 10.7 mm (without: 8.5, 10.5, 11.7).
- **Also changes the levels before the last:** the first fit with 3 updates per level moved from 6.6/12.0/5.3 mm to
  6.6/10.0/15.5 mm on the three seeds; the coarse levels are not judged here (recording 9's run resumes at the last).
- **Judged on recording 9** by continuing `fit_settle` at the last level until it settles: does it settle, how many
  updates, by damping or not, and the report card against `fit_settle`.
- Amends D16 and D24 (the step rule chosen).

### D30 Recording 9's fit walks; readings come before any further rule (2026-11-30, task 2.34c points 6, 8-11)

Measured (point 6, `rec9\bias\fit_d29`, 30 updates at the finest level from `fit_settle`, 52 min): NOT SETTLED, the
last update 4.07 cm and 0.039 degrees at factor 1. One update of 30 pointed against the one before (update 4, halved);
no knot was over the cap in updates 13, 14, 29 and 30. The cost before the update fell from 56086 to 53182 (pairs 53015
to 50306), not in every update. Against `fit_settle` the walk moved by up to 1.004 m (148.8 s), nearly all of it along
the passage (sideways under 3 cm, up under 1 cm at the times read): +13 cm from about 80 s to 185 s, +44 cm at 125 s,
+0.99 m at 149 s (a bump over 148-151 s), +32 to +40 cm at 170-175 s. The side-wall recess, 0.7 to 1.4 m apart between
the way out and the way back in every result before (`fit_settle`: back 27.85-28.39 m, out 28.59-29.32 m), reads
28.57-29.33 m back and 28.70-29.44 m out. Report card 1 of 17 fail before and after (wall angle spread 1.18 to 1.12 degrees); the phase
check's bend along over the whole fit +-15.3 to +-10.5 cm, at 124-149 s still -18.5 to -32.5 cm. In the whole fit
before (`fit_overlap`, 4 updates per level) no level had settled: the last updates 41.98, 33.33, 21.12, 10.00 and
5.00 cm against caps of 50, 33.33, 33.33, 10 and 5 cm.

Read: at the finest level recording 9 does not go back and forth, it walks, 5 cm per update at most, and reversal
damping had nothing to damp (the made-up passage of D29 behaves otherwise). D29 is neither confirmed nor contradicted
on recording 9 and stays as it is. Reviewed with Codex (`experiments\passages\codex_settling_plan_prompt.md`,
`..._answer.md`), which changed the plan and corrected two readings:

- **What the merged recess shows:** the two visits agree there, which is what the fit minimises; no view was withheld
  and `four_places.py` measures each cloud in its own frame. It is agreement, not placement. The pace through the
  recess, uneven before and even after, is no evidence, and in a cave, where the true pace is uneven, such a reading
  does not exist.
- **The spot near 61 s** is not a move that returns: a knot in 60-62 s led an active cap in nine updates (six times
  60.8 s, the same sign; updates 25 and 26 asked +5.8 and -6.2 cm at that knot), and the walk ended 3.9 cm from
  `fit_settle` at 60.8 s and 5.1 cm the other way at 61.4 s. A kink within a second; its cause is not known.
- **One small update is not rest.** A fit can pass through a small update in a cycle, and the whole-walk direction of
  D29 does not see a local back-and-forth while the rest walks.

Decided:

- **Readings first, no result changed** (point 8): per update every knot's wanted and applied move with its sign,
  saved; the cost before and after the update on the same pairs (the comparable cost D29 did not have: the actual
  drop against the predicted one); per stretch of the walk over a window of updates, the net move against the
  distance travelled, read as at rest, back and forth, or still moving, with time and direction; and the recess's and
  the stairs' returns fixed once and measured in one frame for any trajectory (applied to `fit_overlap`, `fit_settle`,
  `fit_d29`). The settling rule itself is unchanged until it is judged with these.
- **Two runs with the readings** (points 9, 10): the finest level continued from `fit_d29`, and the whole fit from the
  start with every level run until it settles (at most 30 updates each). A coarse level that ends unsettled hands
  on with what it left written down. Where the two end is compared over the whole walk in one frame, by stretch; it
  measures the dependence on this one change of schedule, and agreement does not show the result is right (both can
  rest on the same wrong match).
- **Decided after them** (point 11, Fable): a settling rule over several updates with the three outcomes per stretch;
  a damping of one local direction inside the joint solve, only if the spot near 61 s is shown to oscillate
  reproducibly; and a fit with the recess's returns withheld from the pairs, which says whether the correction near
  149 s is placed by the other measurements or only pulled together by the recess itself.
- **Kept:** the whole update scaled by its largest move (as D29: a cap per knot bends a rigid swing).
- **Waits for a cave recording:** a stretch with stops, lurches and crawling, a start shifted both ways along its
  weak direction, a third visit or a survey tie. Nothing chosen here may rest on a passage axis or a steady pace.

### D31 Two schedules, two results: what points 8-10 show, and what is decided (2026-11-30, task 2.34c point 11)

Read by Fable from `bias/fit_d30_fine` (point 9: `fit_d29` plus 30 updates at level 5) and `bias/fit_d30_all` (point
10: the whole fit, 30 updates per level), checked by the conclusion reviewer (two of the first reading's points were
corrected: marked below).

- **The rule of one update under 0.2 cm fires at no level** within 30 updates. Levels 1 and 3 end in a cycle: at level
  1 every update still gains 2-14 % on its own pairs, the new pairing gives it back, and the cost at the start of an
  update is flat from about update 15 (7244-8989, one outlier). Level 2's cost still fell in updates 11-20, level 4's
  slowly to the end. Level 5 is mostly quiet (rms step 0.3-0.4 cm in updates 11-30); a few knots move centimetres.
- **Level 5's cost per 1000 pairs:** `fit_d29` 6.071 -> 5.734 over its 30 updates (falling to the end, the step at the
  cap in most updates: limited by the cap, not at a floor); point 9 5.723 -> 5.765 (no gain in 30 more); point 10
  5.665 -> 5.633. The drop on the same pairs per update is 0-5 per mille of the cost.
- **The two end results differ** by up to 0.7 m near 64 s, almost all along the travel; at 12.5-14.5 m along the walked
  line both passes (out at 65-68 s, back at 171-173 s) are shifted by 25-50 cm between the results (at 12.0 m not
  alike: 51 and 24.5 cm). Over 57-70 s the two states entered level 5 about 36 cm apart and left it 36 cm apart: the
  0.1 m gate does not pull that far. Between 100 and 160 s they converged, about 23 -> 9 cm (the first reading called
  the opposed moves there a disagreement: corrected). That the visits agree with each other in both results is not
  shown by the time-to-place mapping (it holds by its construction: corrected); it rests on the pairs' cost and the
  frozen returns only.
- **The spot near 61 s:** at the knot at 60.8 s point 9 reverses 15 times in 30 updates, often by exactly the cap of
  5 cm (path 78 cm, net 4 cm); point 10's level 5 moves it at most 0.3 cm per update after update 10, 40-50 cm away,
  with its own sigma along of 1.0 cm (median, 57-70 s; point 9's file holds `fit_d29`'s 6.8 cm, not recomputed) and a
  cost per pair 2.3 % lower at the end.
- **More updates at level 5 improved no check:** wall-angle spread 1.12 -> 1.69 deg (point 10: 1.04; limit 1.0), recess
  gap on the frozen returns +1.7 -> +3.4 cm (point 10: +3.2), the stairs' gaps within about 1 cm of each other in the
  three results (themselves -8 to -9 cm at the 20.2 m tread +0.02 and -28 to -31 cm at the two top treads).
- **Not shown:** which result is right at 12-15 m (the report card's travel over 43.75-59.75 s: reference +5.65 m,
  point 9 +5.86, point 10 +5.48; the fit's own sigma is smaller than the difference of its two results, so it is
  overconfident there), and whether the difference comes from the schedule or from a place the pairs leave open. That
  four updates per coarse level leave places farther off than the finest gate reaches, which more updates at level 5
  cannot repair, is suggested (the spot near 61 s), not proven: it needs a third schedule or an independent reading.

**Decided:**
- **A level ends when it has stopped gaining over several updates**, logged as ended without rest, with the stretches
  that were still moving or going back and forth; "settled" keeps its meaning (the applied update under `settle_m`
  and `settle_deg`). A design choice, not a result of the data; prototyped first on the recorded series of the three
  runs (no fit), then built, then one fit against point 10.
- **No local damping at the spot near 61 s:** point 10 holds it quietly without one; the cycle in point 9 belongs to
  the state it inherited.
- **The fit with the recess's returns withheld stays wanted** (D30), after the level-end rule.
- **An independent reading along the travel over 55-70 s** (the range to far surfaces by time, as the report card's
  travel reference) is tried before any fit: it can say which result is right at 12-15 m.
- Unchanged: nothing may rest on a passage axis or a steady pace (D30); one recording of one corridor.

### D32 A pair of light switches drawn twice: the passes disagree along where the walls are smooth (2026-11-30, task 2.34c point 14)

Codex's review of D31 (`experiments\passages\codex_settling_result_answer.md`, scripts and figures in
`codex_review\settling_result\`), and the user's confirmation.

- **The witness.** A pair of light switches on the left wall going from the start to the far end (Codex's frame
  calls it the right wall), about 15 m from the start: the user looked at the real wall (two switches, each about
  10 cm wide, about 6 cm apart, the only pair in that stretch). The scan draws the pair as one box about 20 cm wide,
  once per pass and at two places (`rec9/wall_picture.py`, `bias/wall_13_17_d29.png`: at 15.6-15.8 m on the way to
  the far end, seen at 68-76 s, and at 14.95-15.1 m on the return, seen at 165-175 s); each pass records plain wall,
  densely, where the other pass draws the box, and an edge of the same wall near 17 m lies at one place in both. On
  the same returns the two copies are 65.6 cm apart along in `fit_d29`, 59.8 cm in point 9 and 88.1 cm in point 10.
- **What hid it.** At 12.5-14.5 m the walls and the floor of the two passes agree within 1-5 mm across (median; the
  ceiling about 8 cm at the 90th percentile) in both long results, while both passes' returns shift together by 27-36
  cm along between the results. Broad surfaces say nothing along; the fit's pairs are satisfied by them. So "the two
  results agree within about 10 cm along in most places" (D31) is the agreement of two runs, not the map's error.
- **The whole length** is 37.44-37.54 m against 37.72-37.77 m by the ranges to both end walls; the far wall seen from
  the start and seen from the turn lies 25-27 cm apart in the fits (40 cm at the stations' start).
- **The long schedule is not better along:** the switch is farther apart (88 against 60-66 cm), and over 57-70 s its
  motion fits the accelerometer worse (0.84 against 0.65 m/s2 on half-second windows).
- **The recess** came together at level 3 (+3.8 cm by update 15) while another place still had 81 cm to move: one
  witness is not a yardstick; witnesses have to be spread along the walk.
- **Corrections to D31:** at the knot at 60.8 s the two results are 11 cm apart (69.8 cm at 63.8 s); only one of its
  moves is exactly the 5 cm cap; point 9's sigma is recomputed (646 of 1041 values differ from `fit_d29`'s), and its
  "along" at that knot is the local travel direction, which there nearly crosses the corridor; the 23 -> 9 cm between
  100 and 160 s is the 3-D rms (along about 5.0 -> 3.2 cm).

**Decided:** a yardstick along comes before any further fit: a handful of small fixed features spread along the walk
(the light switch, the recess, the end walls, others found the same way), their returns frozen once, each scored per
pass on every saved result (no fit). The next fit is chosen by it (Codex prefers a fit with one feature withheld over
a repeat with the voxel grid shifted). The step rule, the 30 updates per level and the stations stay as they are
until then. A small feature is what a cave offers too (no wall, floor or axis is named); a smooth stretch without any
stays unjudged and is reported so.

### D33 The settling work is closed: a fixed budget, a yardstick along, a stretch without relief reported (2026-11-30, task 2.34c points 15-16)

- **The yardstick along** (`rec9/along_witness.py`, point 15): per 2 m of the passage and surface, the one shift at
  which the return's small relief matches the walk's. Known answer: the switches read -66 cm on `fit_d29`; planted
  fault: the return moved 30 cm reads 22-32 cm in all 141 windows judged both times. On six saved results: the bulk of
  every fitted map agrees along within about 2 cm; one stretch at about 12-16 m, smooth but for the switches, lies
  44-102 cm apart in every fit and at a different place in each (-102 to +96 cm): nothing in the fit holds it (its
  patches are flat pieces of 15 cm; a switch 5 cm proud does not exist for it).
- **Its two weaknesses** (found against a known case): it reads what most of a window says, so a slide of a few
  seconds is outvoted (the recess doubled by 1.1 m in `fit_overlap` came out "unjudged" on its wall and 0 on the other
  surfaces); weak matches give stray readings on the floor, the stairs (repeating steps) and the room at the far end.
- **The user's decision (option A):** the fit is not changed for such a stretch; it is reported as not held along.
  "It's a cave: important is the size, not necessarily counting formations." The error is local (both ends of the
  stretch agree, so the rest of the map and its length are not touched) and sits where there is almost nothing to
  draw. Small relief as measurements in the fit (option B: 1-2 days, two fits, the risk of a false match as with the
  coarse tie) is not built.
- **Closed with it:** the schedule is `fit_d29`'s (4 updates at levels 1-4, 30 at level 5, about 1.5 h; the 3 h
  schedule bought nothing, the 30 at the finest level brought the recess together); no settling rule (a fixed number
  of updates, the result judged by the yardstick; "settled" stays a reading in the log); the reversal damping (D29)
  stays; no local damping; the fit with the recess's returns withheld is dropped (the switches answered its question:
  agreement between the passes is not placement where the surfaces are smooth).
- **Next:** the yardstick read per moment of the walk (so that a short slide is caught: the known case is
  `fit_overlap`'s recess), with tests on made-up scenes, as part of the report card; then the user's look and the
  acceptance of the prototype.
- **What counts for a cave (the user):** the size. Open on that side: the whole travel is 37.44-37.54 m against
  37.72-37.77 m by the ranges to both end walls (about 0.6 % short), not explained; across and in height the passes
  agree within about 1 cm.

### D34 Known weaknesses on recording 9: recorded, not fixed (2026-11-30)

The user: "we don't need to fix everything now, just record weaknesses where it's hard to find a solution; next will
come real cave scans also." What the map is for (the user): a contour drawn from the 3D map is the cave's 2D map;
the walls' precision and the objects people orient by come first, other features count second. Each weakness below is
measured on one corridor; whether it matters is read again on a cave recording.

| Weakness | Measured (recording 9, `fit_d29` unless said) | What it does to the 2D map | Why it is hard |
|---|---|---|---|
| A stretch without relief is not held along | at 12-16 m the passes lie 44-102 cm apart along in every fit, at a different place in each; one pair of light switches drawn twice (D32, D33) | an object for orienting in such a stretch may be up to about 1 m off along, or drawn twice; the walls are not affected, the ends of the stretch agree | the fit's patches are flat pieces of 15 cm; small relief as measurements risks false matches (the coarse tie moved the map by 4.5 m) |
| The outline is slightly bowed | the centre line of the straight corridor leaves a straight line by 3.5-3.7 cm rms, from +6 cm at the start through -4 cm at 13-17 m to +4 cm at the far end; the walls' direction is about 0.8 deg off over the first 10 m and within 0.5 deg after (`rec9/wall_shape.py`, `bias/wall_shape.png`); both passes alike within 0.3 cm (median), so the two walks bend together; the same in the 3 h result | about 10 cm of bow over 40 m (0.25 %) | both passes agree, so no measurement between visits sees it; only the gyro and the start hold a common bend |
| The length is short | 37.44-37.54 m against 37.72-37.77 m by the ranges to both end walls: about 0.6 % (D32) | the scale along | not explained; the ranges to far faces disagree among themselves by 20-40 cm (task 2.34c point 13) |
| The fit does not come to rest | no level reaches the 2 mm rule; two schedules differ by up to 0.7 m along in the stretch without relief (D31) | none beyond the first row | pairs are matched again at every update; the result is judged by the yardstick, with a fixed number of updates |
| The fit's own sigma is too small along | at most 10 cm where two of its own results differ by 0.7 m (D31, D32) | a stated uncertainty along cannot be trusted | it is conditional on one matching and one linearisation |
| The yardstick along leaves much unjudged and misses one known case | read per moment (`rec9/along_moments.py`, task 2.34c point 17): on `fit_d29` 68 % of the moments agree within 4 cm, 1 % are off, 31 % are unjudged (smooth stretches, the stairs' repeating steps, the turn, weak matches); planted slides of 15-110 cm lasting 2-3 s are read with their size, 60 cm for 1.5 s is not; the recess doubled by 1.1 m in `fit_overlap` reads as a weak match at zero (unjudged), not as off, and why is not understood; the limit for a firm agreement (0.35) was set on that one case | about a third of the walk has no statement along; a short slide can stay unreported | one straight axis and four flat surfaces: for a cave it has to be rebuilt on the walked line and the rock's own relief |
| The ceiling agrees less than the walls | about 8 cm at the 90th percentile between the passes at 12.5-14.5 m (Codex, D32) | none in plan | not examined |
| The cost | about 2 h and 7.5 GB of memory for 3.5 minutes of recording (18-21 GB before D35) | a cave of hundreds of metres needs portions (D23) | not built |
| A moment that starts far off is placed by a slow creep | the coarse levels leave the recess moment of the return (146-151 s) 1.1-1.6 m off in every run; the fine level moves it 2-5 cm per update; with one divisor for the update (before D35) the chain's own inputs ended it 0.4-1.5 m off and drew the recess and the far stair twice, while the accepted inputs ended it in place (D35) | a short moment, and the objects seen in it, can be drawn up to metres off along or twice; no automatic check flagged it (report card 0 of 17 fail with the recess 1.5 m off) | the coarse levels' wall pairs pull this moment the wrong way and the accelerometer rows see only even seconds (Codex's review, not yet confirmed); the per-knot cap (D35) is measured on this one moment of one recording. **2026-12-02 (D36):** both causes confirmed and changed (the accelerometer every T/2, the start's prior along from the stations' sigma); the coarse stage now leaves the recess +4 cm from both starts (-122 cm at the start) and the later stages keep it within 3-4 cm; shown on one recording |
| The walk out near the first stair | 38.9-42.5 s lie 16-26 cm along from `fit_d29` in the chain's result with D35 (largest 0.39 m at 40.6 s); the accepted inputs place it within 12 cm | not seen in the stair's sections | it comes from the coarse stage; not examined. **2026-12-02 (D36):** within 1 cm of `fit_d29` from both starts at 38-43 s; not explained further |

Not weaknesses, as far as measured: across the passage and in height the two passes agree within about 1 cm (walls
0.3 cm median, 0.8 cm at the 90th percentile over the whole corridor; floor 2-5 mm); wherever the passage has relief
the passes agree along within about 2 cm; the corridor's width comes out 117-121 cm in every result.

### D35 The chain's fit: the accepted schedule, a cap per knot at the fine level, memory, a table per term (2026-12-01)

The chain's first run from scratch (`chain/scan_chain.py` on recording 9, `chain/full_rec9`) drew the recess on the
return 1.1 m off and the far stair twice; the report card passed. Found and changed, in order:

- **The schedule.** `fit_overlap` and `fit_settle` were made before D29 existed in the code (their logs: no update
  shortened); only `fit_d29`'s 30 updates had the reversal rule. The chain shortened updates at every level (level 1:
  50, 25, 23, 23 cm against 50, 49, 46, 42). The rule's setting `reversal_damping` (default on); the chain runs the
  accepted three stages: 4 per level and 12 at level 5 with it off, then 30 with it on.
- **Code or inputs.** Today's code with that schedule on the accepted run's inputs reproduces `fit_d29` (largest
  difference 6 cm; the recess within 2 cm): the code is not the difference; the chain's own odometry and stations are.
- **The cap.** An update beyond the cap was divided as a whole by its worst knot. At the recess moment the fine
  stages of the chain's run lost about 79 cm of the move the fit asked for to a divisor set by a knot elsewhere (29 of
  42 updates; `chain/bench/cap_fixed.py`), the same inputs over 70 s of walk about 30 cm: a longer walk brakes a
  slow moment more. `local_cap_s` (default 0 = one divisor): per knot the largest of its neighbours' excess, falling
  linearly to none over this many seconds within a chain, so no knot exceeds the cap and the divisor has no step.
  With 1 s at the fine level only, the chain's inputs place the recess moment within 5 cm (the recess drawn at
  28.75-29.49 m out and 28.58-29.34 m back; `fit_d29` 28.70-29.44 and 28.57-29.33 m), the far stair as `fit_d29` (tread spread 0.15-0.16 m), the walls as
  before (0.7-0.8 cm at the 90th percentile). At every level it made the recess worse (146-149 s 0.9-1.6 m off after
  the coarse stage): there the one divisor holds back the coarse wall pairs' wrong-way pulls. Default of the chain:
  `--local-cap-s 1` at the fine level.
- **Memory.** `pair_rows` gave all ~9 million rows of a level to `Rows` at once, so the chunked sums never ran; they
  are built in pieces of `Rows.chunk`: an update takes 7.5 GB instead of 17-21 GB.
- **A table per term** (`term_table`, default on; it changes no result, tested): the update solved is N^-1 (the sum
  of the terms' gradients), so each term's share is N^-1 (its gradient); `revisit_terms.csv` holds per update, 2 s
  stretch and term (the pairs in five classes, gyro, accelerometer, stations, priors, the start's prior) the share
  along the travel, sideways and up, and the turn (its length: shares of opposite turns do not cancel there), with the
  multiplier the stretch's update was taken with. It showed the cause above: at the recess every term asked the right
  way and the divisor took the move away.
- **Not used:** `stay_from_stations` (the start's prior along the stations' direction as loose as their stated sigma,
  1.4-1.6 m in that bridge, instead of 0.3 m), written and tested when the coarse stage was the suspect; the coarse
  stage turned out not to be the difference. Off.

Not decided by this: Codex's review of 2026-12-01 lists defects of the pair search (a line where the gate is a
cylinder), of the pair rows (each end projected with its own knot's held directions; a rigid shift responds), of the
support span (a pair's own time counts), of the gyro bias in turns, and the accelerometer rows' even-second phase; to
be fixed one by one with a test each. Done so far: the support span counts only the other views (a pair confirmed
its own plane). Tried and set aside: searching the 27 voxels around each sample on the line (all the gates admit)
made the fit about 2.5 x slower and two tests worse (the recovered gyro bias 0.39-0.41 deg against 0.3; an update's
cost on the same pairs 0.029-0.035 off its prediction against 0.014-0.022 allowed); the old search finds mostly
counterparts nearly along the normal, the wider one also those up to 0.75 voxel aside, which on bent or edged surfaces
are less exact: the search and `tangent_share` are to be decided together, with the pair rows' projection (Codex's
first finding). The chain's result is not better than `fit_d29`: equal at the recess, the stairs
and the walls, 16-26 cm along at the walk out near 40 s (D34).

### D36 The accelerometer read every T/2; the start believed along only as far as the stations state it (2026-12-02)

Change `passage-bridge-placed-first` (its design D1-D6, tasks groups 1-4). Two causes of the slow creep at the recess
(D34) were measured on 2026-12-02, and both are changed:

- **The accelerometer saw only even seconds.** `force_rows` kept a window only at knots that are multiples of T/ks, so
  windows lay 2 s apart and a displacement that is zero at those times was never read. Recording 9 at 149 s: 0.75 m/s2
  at the odd phase after the coarse stage of the chain's run, while the even rows stayed under 0.2 (the inertial agent,
  `experiments/regions/inertial/2026-12-02-accelerometer-phase/`). The windows are now centred every T/2 and whitened
  with the full covariance of their overlapping kernels (correlation 0.72 / 0.25 / 0.03 at T/2, T, 3T/2, derived from
  the triangle kernel), with an independent part of 0.004 m/s2 of each window's stated 0.02 (`force_independent_mps2`):
  without it the covariance is nearly singular (cond 2.65e8 over 232 s; the alternating sum of the kernels vanishes
  inside a run) and whitening would amplify unmodelled error; with it cond 73, the whitened rows reach 37 windows, one
  `force_rows` call 1.9 s instead of 11.9 s. The 0.004 is twice the window-to-window part of the residuals on the axes
  the pairs hold in recording 9's accepted fits (at most 0.002; `chain/bench/accel_correlation.py`). D18's sigma is
  unchanged; a constant tilt is held as before (0.0309 against 0.0317 deg); a planted 1.2 m bump over 2 s between the
  even seconds reads 0.600 m/s2 instead of 0.000. (The back-end agent, branch
  `region/back-end/2026-12-02-accel-phase`, commits b996067, c2aaa1d; evidence
  `experiments/regions/back-end/2026-12-02-accel-phase-and-pair-jacobian/`.)
- **The start's prior along cancelled the accelerometer inside the stations' bridge.** It held every knot at 0.3 m
  along in the motions the pairs do not hold, also where the start itself was 1.2 m off. `stay_from_stations = 1`
  takes the prior's sigma along the stations' direction from their stated sigma (never below `stay_sigma_m`; across
  and in height unchanged). The fit's default stays off (the user, 2026-12-02); the chain sets it for every stage
  (`scan_chain.py`). The guard scene of a featureless tube still holds with it on (0.29 cm along against 0.30 off,
  limit 3 cm; 5908e75).
- **A reading per level** (`motion_reading`, 9d0f689): after the start and each level, the largest speed over a knot
  interval and the largest accelerometer mismatch at the centres and midway, with times, in the log and in
  `revisit_levels.csv`; no rule acts on it, and the fit is bit-identical with and without it.

Result on recording 9, from both starts (the user's limits of `passage-bridge-placed-first` D4, confirmed before the
runs; code 5908e75; `chain/full_rec9` for the chain's inputs, `rec9/bias/accel_stay_full` for the accepted ones):

| | chain's inputs | accepted inputs | limit / `fit_d29` |
|---|---|---|---|
| recess gap after coarse / settle / fit [cm] | +4 / +3 / +4 (start -122) | +4 / +3 / +4 (start -122) | within 20 after coarse |
| speed over 0.2 s at 146-152 s after coarse | 1.16 m/s | 1.16 m/s | at most 1.75 |
| recess out / back [m] | 28.84-29.58 / 28.76-29.49 | 28.84-29.58 / 28.76-29.49 | 28.70-29.44 / 28.57-29.33 |
| recess edges apart between the passes | 0.08 / 0.09 m | 0.08 / 0.09 m | 0.13 / 0.11 m |
| stairs at 3 / 20 / 32 m (unshifted difference) | 0.002 / 0.004 / 0.004 m | 0.002 / 0.004 / 0.004 m | pass |
| report card | 1 of 17 fail (wall angle spread 1.27 deg) | 1 of 17 fail (1.20 deg) | 1 of 17 (1.12 deg) |
| 50-76 s along against `fit_d29` | up to 1.03 m behind at 68 s | up to 0.91 m behind at 68 s | (D34, first row) |
| walk out near the first stair, 38-43 s | within 1 cm | within 1 cm | |

With the accelerometer change alone (no `stay_from_stations`) the coarse stage on the accepted inputs left the recess
-111 / -95 cm off (`passage-bridge-placed-first` task 2.1). At the recess and the far stair the map lies about 0.15 m
further along than `fit_d29`; the stretch without relief at about 11-15 m along (50-76 s) lies up to 0.9-1.0 m
behind `fit_d29`, on both starts alike (the accelerometer change alone: 0.26 m). The user looked at both runs' pictures
and the section through that stretch (`section_50_76s.png`): "it looks good" (2026-12-02); the stretch is accepted as
it is (D34's first row stays). The fit's last level still does not settle (last update 2.76-3.04 cm).

Shown on recording 9 from two starts; one recording. Not taken: the exact pair rows (branch
`region/back-end/2026-12-02-accel-phase-and-pair-jacobian`, db69e92): a pair's rows projected each end with its own
knot's held motions, so a common shift changed its predicted distance by 0.08-0.18 per metre (the lidar-matching
agent, `experiments/regions/lidar-matching/2026-12-02-pair-derivative/`); with exact rows four guard tests fail
(a featureless tube moves 5.2 cm along, two layers 11.6 cm), because the pairs' normal noise then pushes motions they do
not hold. Parked as an open question (`docs/regions/back-end.md`).

## Risks / Trade-offs

- [One recording of one corridor] -> the constants are named in one `Rule`; the tests fix behaviour on made-up scenes;
  a cave recording is the test that counts.
- [The measure along calls a repeat or a misleveled match resolved] -> fitted trajectories only; a resolved shift away
  from zero needs a second witness.
- [Measures of agreement pass while a view lies metres off along] -> the measure along; the stations list what they
  did not place; the fit reports a start beyond its reach.
- [A portion's anchors carry the surroundings' error into the place] -> anchors with their sigma, R25, portions grow.
- [Free space is blind or noisy where rays graze] -> rejected evidence counted; no opportunity means not judged.
- [The limits were set after the exploratory fit was seen] -> fixed by the user before the fit's code changes again.
- [Fits that agree share one model] -> R21's held-out blocks and the user's look; agreement alone decides nothing.
- [Settling makes a fit long] -> the time reported; precision before speed; portions (D23).
- [The prototype looks like a production stage] -> non-goal; the production form is the user's decision.

## Open Questions

- The cause of the bend (D27).
- Whether free space goes into the fit as ties (D13): after D22 is read on recording 9.
- Whether the coarse search must compare views a few seconds apart (D26).
- The production form: a second odometry pass or a batch fit after it; the user decides.
