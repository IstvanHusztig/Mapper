# Design

## Context

See proposal.md for the motivation. What shapes the approach:

- Data per recording: the cache holds every point in the frame of its node (`loop_fine_time.CACHE_POINT`: xyz, t, node),
  a node per IMU sample (500 Hz); the loop closure capture holds the nodes' poses as the odometry left them
  (`loop_graph.read_capture`); `gait.load_imu` reads gyro and accelerometer. So a point's world place for any trajectory
  is `pose[node] * xyz`: every ray can be placed again at its own time, without a cloud and without dMapper.
- The stations (`tools/passage_stations.py`, round 3) give the sensor's place along the passage at the station views
  with a sigma, and a constant-speed carry between them, which can be a metre off where the walker slows (stairs).
- The review's findings (`codex_height_review_answer.md`) are the cases to pass: no reference pass; no single height
  per place; layers apart; tilt measured on surfaces, not on a step edge; a holdout that can show a local failure.
- The user: recording 6 is the reference recording; everything must carry to caves (ground not flat, rocks, debris,
  no straight passage). So no rule may name a floor, a wall, a passage direction or a level.
- Tools are Python with numpy (scipy is used by other tools and allowed); the tests run without recorded data.

## Goals / Non-Goals

**Goals:**

- A yardstick that gives, for any trajectory, the disagreement between views of the same surface by direction and by
  separation in time, with coverage and for withheld blocks.
- A joint fit in which both visits move, constrained by surfaces, gyro, gravity at still moments and the stations,
  that keeps and reports what the data do not hold.
- Known answers on made-up scenes, and criteria on recording 6 fixed before fitting.

**Non-Goals:**

- No production stage, no C++, no settings. The result informs the second odometry pass; it does not replace it.
- No absolute accuracy claim: the measures are agreement between views of this recording.
- No ray-through-opening reasoning (a ray through a grate's gap), no map of free space: layers are kept apart by patch
  geometry only.
- No accelerometer term while walking in the first version (D4 says when it is added).
- Loops with more than two visits are not excluded by the design, but only out-and-back is tested.

## Decisions

### D1 One tool, two commands; the yardstick first

`tools/revisit_fit.py check` and `fit` share the patch code. `check` is built and used first: the run's trajectory, the
stations' and `height6`'s are measured on recording 6 before any fit exists, so the fit is judged by an instrument that
does not depend on it. Alternative: only a fit with its own residuals; rejected, the review showed a low residual
cannot pick the true profile.

### D2 Views, patches, pairs (no map, no reference)

- A **patch** is the points of one voxel (side `voxel_m`) within one knot interval (a block): centroid, normal
  oriented toward the sensor, scatter along the normal, extent, count, time. Kept only if planar (scatter along the
  normal below `planar_m`) and supported in two directions; a voxel holding two surfaces is not planar and gives no
  patch, surfaces in different voxels stay different patches. One patch per voxel and block, so a long dwell is not
  thousands of votes. (As built in group 1: the points are grouped per voxel and block directly, which gives the same
  moments as merging 0.1 s views.)
- The finest voxel is 0.15 m, not the 0.1 m first planned: the cache holds about 54,000 points per second, and at
  0.1 m and 0.2 s only 37 % of the groups reach 6 points (0.15 m: 58 %, holding 91 % of the points; measured on piece
  M, `revisit_fit/density.py`).
- A **pair** is two block patches in the same or a neighbouring voxel whose times differ by at least `min_gap_s`
  (0.3 s), with normals within `normal_deg` and a distance along the mean normal within the level's gate. Its residual
  is that distance; both sides move in the Jacobian. Weight: the patches' scatter with a floor, a robust kernel, and a
  cap so that each block patch carries a total weight of one over its pairs.
- No map is estimated and no view is held: the fit is symmetric in the visits by construction. Alternative: fit each
  view to a map of all others held fixed per iteration; rejected, it converges slowly exactly in the long-wavelength
  shapes the review found weakly held, and it hides them behind small residuals.
- Levels: voxel 0.6, 0.3, 0.15 m with gates 1.5, 0.4, 0.1 m; patches are formed again at each outer iteration with the
  correction interpolated to each point's time (a view is not assumed rigid beyond the trajectory's own motion).

### D3 The unknowns: a correction on knots

The fitted trajectory is the start trajectory with a correction: a small rotation and a translation on knots every
`knot_s` (0.2 s), linear between knots, applied in the world frame at each node's time. The start trajectory is the
stations' placed trajectory. Plus one gyro bias per fitted piece. The normal matrix is dense in numpy (a piece: about
100 knots; the whole stretch: about 500 knots, 3000 unknowns).

### D4 Inertial terms

- **Gyro between knots:** the rotation from knot k to k+1 of the fitted trajectory against the integrated gyro (minus
  the bias unknown), sigma from the settings' angle random walk over the interval (`gyro_arw_*` of the run's parameter
  file) with a floor. First task: measure how far the run's own rotations depart from the integrated gyro on the
  piece; the number goes into the results, the term is used either way.
- **Gravity at still moments:** where the gait reading says standing or the readings say at rest for at least 1 s, the
  mean accelerometer direction is a measurement of roll and pitch (sigma `still_tilt_deg`, 0.3). Between still
  moments the gyro and the shared surfaces carry the tilt.
- **Not in the first version:** the accelerometer while walking (velocity change over 1 s against the fitted
  positions). It is added only if, after the first fit, tread interiors in single views still disagree in slope between
  visits by more than 1 degree with support in two independent surfaces (the review's test for an attitude error).

### D5 Stations and priors

- At station views the correction along the stretch's direction has a prior of zero with the station's sigma (the
  stations stay measurements, not constraints). Outside station views, along has only a smoothness prior (second
  difference, the stage's `walk_acc_mps2`), so a riser or a frame seen in both visits can move it.
- Height, across and rotation: a random walk between knots (`step_sigma_m`, `step_sigma_deg`), wide enough for the
  measured drift (1 m over 30 s).
- Gauge: translation and heading are fixed softly at one knot, a still station view if the piece has one, else the
  first knot; the output names the gauge. Tilt has no gauge: gravity gives it.
- The passage direction enters only as the direction of the stations' measurement. Nothing else uses a direction, a
  floor or a level.

### D6 What the fit reports

Per knot: the correction and its sigma along the travel, sideways, vertical and in roll, pitch, heading, from the
inverse of the normal matrix; and which of these directions the pairs do not hold (the pairs' own information below
`weak_ratio` of the prior's): those are flagged "held by the prior". Outputs: a trajectory folder (as
`loop_fine_time.write_trajectory`, for `cloud_from_trajectory.py` and `wall_pairs.py`), `revisit_fit.csv` (knots),
`revisit_pairs.csv` (per level: pairs, residual quantiles by direction class), the log.

### D7 The yardstick (`check`) and the holdout

- For a trajectory and a time range: block patches as in D2 at the finest level; pairs by separation class (same pass:
  0.3 to 5 s apart; another visit: at least 12 s apart, the fine-time rule's separation); the signed distances grouped
  by the pair's normal against gravity and the local travel direction: vertical (within 35 degrees of gravity),
  along (within 35 degrees of the travel), sideways (within 35 degrees of the third axis). Per class: the signed
  median, the median size and the p90, with the number of patches; pooled, and per 2 s step of the earlier view's time
  with the path length there (time steps, not places: the trajectories that are compared put a view at different
  places). Per step also one displacement vector fitted to all its distances, in the axes that patches face. A class
  with fewer than `min_pairs` patches is NOT MEASURED.
- `--hold T0 T1` (repeatable): with `fit`, those views give no pairs to the fit; afterwards their patches are measured
  against all other views. With `check` alone, the held views are measured against the rest for the given trajectory.
- Thickness: per voxel seen in both visits, the scatter along the normal of all its points, by class.
- It measures agreement between views, not accuracy; the report says so (as `wall_pairs.py` does).

### D8 Criteria on recording 6, fixed before fitting

Piece M: the middle stair with stop 2, way out 43.5-56 s, way back 86-94 s. Reference lines from `check` on the run's,
the stations' and `height6`'s trajectories are recorded first.

- **R1 holdout:** the block withheld from the fit, then measured against another visit with `check`, per direction
  class that is measured: median size at most 3 cm and p90 at most 10 cm. Blocks: way out 51-54 s and way back
  90-91 s, each in its own fit. Reference by the same measure (`revisit_fit/results.md`, pinned before any fit):
  `height6` refitted without the block: way out vertical 12.2 / 41.0 cm, along 20.5 / 54.4 cm, sideways 0.7 / 2.3 cm;
  way back vertical 13.6 / 41.3 cm, sideways 0.9 / 4.4 cm, along NOT MEASURED. (The review's own numbers for the same
  holdouts, on the floor strip: 26.8 / 43.1 and 8.9 / 28.1 cm.) A class that is NOT MEASURED is reported as such and
  does not count as passed.
- **R2 thickness and edges:** tread interiors (the footprints of `codex_review/height/treads.py`), both visits pooled:
  scatter along the normal at most 2.5 cm; the riser's place along from each visit alone within 5 cm of the other.
- **R3 known answer:** the middle step's height 0.49 m within 3 cm (single-view measurement of the review).
- **R4 no reference:** the gauge moved to the way back's end, and the visits given in reverse order: relative places
  within 2 cm and 0.2 degrees.
- **R5 sensitivity:** voxel 0.15 and 0.2 m, knots 0.2 and 0.4 s, station sigma doubled, prior sigmas doubled: R1 to R3
  hold in each, the step height and the riser's place spread at most 3 cm.
- **R6 honesty of weak directions:** knots without along-facing pairs are flagged and their along sigma is at least
  half the prior's.
- **R7 two starts:** from the stations' trajectory and from `height6`'s: the same result within 2 cm.
- **R8 the user's look** at the piece's cloud and section.

Stop rule: if R1 to R4 fail on piece M, the change stops there with the numbers and what `check` and D4's tread test
say about the cause; no tuning of gates to pass. If they hold: the whole stretch (all three stairs and the far turn),
R1 to R3 per stair with its own withheld blocks, R8; then the decision on the second pass is the user's.

### D9 Made-up scenes for the tests

A generator in the test file: a passage with rough ground (random bumps), a step, optional second layer, side walls
with or without features along, two visits with planted pose errors on the second and on the first, rays as points per
node with noise, gyro and accelerometer from the true motion with a bias. Cases: the planted errors recovered; the
answer independent of the visits' order and of the gauge; a featureless tube keeps along at the prior with a large
sigma; two layers whose counts flip give no correction (the review's 6/4 against 4/6 case); a dwell ten times longer
changes the answer by less than 1 cm; a withheld block displaced by 0.3 m is reported as such; `check` gives planted
offsets with the right sign and class and NOT MEASURED without coverage.

### D10 A coarse tie along the travel before the levels (added 2026-11-26, after the first look)

The first look on recording 6's middle stair (`revisit_fit/results.md`) showed the way back's stair 2.4 to 2.8 m further
along than the way out's in the stations' placement: outside every gate, and few patches face the travel. A measurement
(`revisit_fit/along_tie.py`) showed that the shape of the ground ties the passes over such a distance. So, before the
levels:

- Windows of `tie_window_s` (2 s), stepped by 1 s. A window's vertical-facing patches (within 35 degrees of gravity) are
  slid along the window's own direction of travel by -`tie_reach_m` to +`tie_reach_m` (6 m) in 0.1 m steps and matched
  to patches seen at least `visit_gap_s` earlier (same place across the normal, normals agreeing, any distance up to
  1.35 m along the normal: a height fold is not known yet).
- Score of a slide: the share of the window's patches that find a counterpart and agree on one offset along gravity
  within 3 cm (of all its patches: counted only among those with a counterpart, a slide to where the earlier visit saw
  little wins with a few featureless patches), the offset free per 0.2 s block (the run's height can break inside a window). Tried and rejected: all
  patches counted (side walls agree at any slide); one offset per window (no slide fits where the height breaks).
- A tie is three or more windows in a row whose best slides agree within 0.3 m, at least one of them clear (a score of
  `tie_min_purity` and a lead of `tie_margin` over the best score 0.5 m or more away); its slide is their median, its
  time their middle. (First built as "every window clear, two in a row": on the middle stair five windows in a row
  agree on 2.6 to 2.9 m but only one is clear on its own; what makes it believable is the agreement.) A single window
  is no tie; flat ground has no clear window; a best slide at the end of the search is no vote.
- The ties are applied to the start trajectory (linear in time between ties and station views, along the travel) and
  enter the fit like stations (a prior of zero with `tie_sigma_m` at their time).
- Only gravity and the travel are named: ground with any shape qualifies, a floor is not assumed. A limit to state: a
  row of like steps one spacing apart can be tied one spacing off; the margin against the next best slide is the guard.

### D11 What one view saw through, another may not fill (planned 2026-11-26, after the whole-corridor look)

The user's look at the whole-corridor cloud (`revisit_fit/results.md`): very good, but at the raised part before the
far wall a false plane lies over the stair. Measured: the steps are drawn by the way out (62-66 s, their top riser at
33.45 m); the views from on top of the raised part (72-77 s, the far turn and the first seconds back) put the upper
floor's end at 32.9 m: 0.5 m of floor hangs over the steps. No pair of patches says so: the risers face the start and
are seen on the way out only, and from on top only the floor is seen, which matches itself at any place along. The tie
of D10 is blind to it for the same reason, and for a second one: it compares a window only with views at least 12 s
earlier, and here the same place is seen again after 6 to 12 s (a turn-around).

What does say so is the free space. The way out's rays reach the treads through the very space where the later views
put floor; and, slid too far the other way, the later views' rays to the lower floor (they graze the edge) would pass
through the floor the way out saw beyond the top riser. So the place along is bounded from both sides by a rule that
names no stair: **a surface of one view may not lie where another view saw through.** A ledge, a boulder's rim, the lip
of a pit are the same case; a real overhang is not a contradiction (nobody sees through it).

- **Seen through:** per set of views, the voxels (the finest size) that at least `through_min_rays` rays cross on
  their way to an end at least `through_margin_m` (0.3 m) further on, and in which, and next to which, the same views
  have no patch (a ray skimming along its own floor crosses the floor's voxels: those are not free).
- **Contradictions of a slide:** a window's patches that fall into voxels the earlier views saw through, plus the
  earlier views' patches that fall into voxels the window saw through, with the window (its patches and its free
  voxels) slid along its travel as in D10.
- **In the tie stage (D10):** a slide with `tie_conflict_min` contradictions or more is impossible, as a shift that
  hides a seen wall is for the stations. Among the possible slides the purity ranks as before. Where the purity has no
  clear best (flat ground on both sides) but the possible slides of three windows in a row form one interval no wider
  than `tie_bound_m`, its middle is a tie, with half its width as the sigma: a tie from bounds alone.
- **Earlier views:** for the tie stage, views at least `tie_gap_s` (4 s) before the window, not `visit_gap_s` (12 s):
  a turn-around revisits a place within seconds, and the stations' placement can break right there.
- **Not in this step:** contradictions inside the fit's levels (as residuals). The tie holds the place along through
  the levels like a station; whether the levels then keep it is measured, and only if they do not, a further step is
  proposed.
- **Measured before it is built (the first task):** on recording 6, the contradictions against the slide for the
  windows 72-78 s (against 60-70 s), for the middle and the first stair (where D10's ties are +2.6 and +0.8 m: the
  bounds must contain them) and for a flat stretch (no bound). The rule is built only if the raised part shows an
  interval that excludes the present place.
- **Which side is right** stays open: the bound ties the two passes to one another; against the stations either may be
  the one that is off (D10 has the same limit).

Criteria added to D8, fixed now:
- **R9:** at the raised part, the end of the upper floor in the views from on top within 0.15 m of the top riser of the
  way out (the measure of `revisit_fit/edge_raised.py`; now 0.5 m), and no contradiction count above the noise there.
- **R10:** the middle and the first stair as before (their ties within 0.1 m, their agreement numbers no worse).
- **R11:** made-up scenes: a ledge seen from below on one pass and from on top on the other, the second 0.5 m off
  along, is tied within 0.15 m; a featureless passage and a real overhang (a shelf seen from below) give no tie.
- **R12:** the user's look at the raised part.

## Risks / Trade-offs

- [The start is too far off for the pairs (1 m in height on the way back)] -> coarse-to-fine levels; R7 tests two
  starts; a level that finds fewer pairs than `min_pairs` in a class stops the fit with that message instead of fitting
  what is left.
- [Free space is noisy: rays that skim a surface, stray returns, a person walking by, glass] -> a count of rays and
  a margin before a voxel is free, the views' own patches and their neighbours excluded, a minimum of contradictions
  before a slide is impossible, three windows in a row; the measurement of D11's first task shows the noise level
  before any threshold is trusted.
- [Tracing rays in Python is slow] -> only the rays that end near the window's place, sampled along their last metres;
  the piece first; the time is reported.
- [Along is held by few surfaces (one riser)] -> D6 flags it; R6; the stations stay the measurement elsewhere. A wrong
  along between stairs is expected to remain and is reported as uncertainty, not fixed.
- [Patches mix layers at coarse levels] -> the planar test at every level, the robust kernel, and the final level's
  10 cm gate; the two-layer test case.
- [The gyro term fights a real rotation error of the run] -> it is the measurement; the run's departure from the gyro
  is reported first (D4), and a large one is a finding about the odometry, not something to tune away.
- [Python speed on the whole stretch (about 20 million points)] -> views and patches are numpy group operations; the
  piece first; if the whole stretch takes more than 15 minutes, the finest level runs on the stairs' ranges only and
  the rest at 0.2 m, stated in the results.
- [Overfitting the rule to one recording] -> the constants are named in one `Rule`; the tests fix behaviour on made-up
  scenes; recording 5 is run once at the end as a check without tuning (its stations are fragile: reported, not judged).
- [The prototype looks like a production stage] -> non-goal; the results section ends with what the second pass has to
  do that this fit cannot (changed poses changing the odometry's own matching).

## Open Questions

- Whether the accelerometer while walking is needed (D4 decides by measurement).
- Whether the production form is the second odometry pass alone or a batch fit like this after it: decided after the
  whole-stretch result, by the user.
