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
- The user: recording 6 is the reference recording (since 2026-11-28 recording 9, a person's walk of the same
  corridor: D21); everything must carry to caves (ground not flat, rocks, debris, no straight passage). So no rule
  may name a floor, a wall, a passage direction or a level.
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
  (2026-11-27: needed for another reason, a slow bend shared by both visits; planned as D15, which also replaces the
  gravity at still moments.)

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

### D12 A tie is a measurement between two visits (planned 2026-11-26, after the review of the fit)

The review (`codex_revisit_fit_answer.md`) showed that a tie, as built in D10 and D11, hardly reaches the fit: it is
applied as a displacement of the trajectory at one time, pulled back to zero at every station row near it (a 0.4 m tie
moved the later views by more than 0.2 m for 0.05 s), and then held as "no further correction along the passage" at
that one time. The two visits it relates, its direction and its interval are lost; a second round even resets the
stations' targets to the first round's result.

- **The factor:** a tie says: along the unit direction e, the views of the times A lie m metres from where they are
  against the views of the times B, with a sigma. In the fit it is one row between two groups of knots: the mean
  position of A's knots minus the mean position of B's knots, along e, has changed by m against the original start
  (weights: each side's contributing patches per knot). Neither side is the reference; the stations, the priors and
  the other pairs decide how the change is shared.
- **Targets stay with the original start.** Every prior that is a measurement (a station's place along, a tie's change)
  is written against the positions of the original start trajectory, whatever start the levels run from, and through
  every round. There is one set of unknowns and one optimisation: later stages add factors and continue; nothing is
  restarted from a moved trajectory with zero targets.
- **The start may still be warped** before the levels so that the pairs find one another (the middle stair lay 2.7 m
  off, beyond every gate): the later side of each tie is moved by its m, fading over `tie_fade_s` (3 s) to both
  sides in time. This is an initial guess only and is said so in the log; the factor carries the measurement.
- **D10's ties** (the purity of sliding windows) become such factors, with B the earlier views their counterparts came
  from. Their voting stays as built, with two corrections from the review: the slide axis is not the main direction of
  what the window sees (at a stop that is the viewing footprint) but the direction in which the pairs between the two
  sets of views hold the least (their weakest translation, D2's information), so a tie measures exactly what the pairs
  cannot; and a window whose purity is the same at every slide (one inclined plane) is no vote.
- **Which visit is right** is still not known from a tie; the stations and the priors place the pair of visits.

### D13 Contradictions are counted where they are (replaces D11's window-wide count)

The review reproduced the window-wide curve at the raised part: 1,423 contradictions at the present place, of which
1,284 lie about 6.8 m before the stair (earlier views of 55 to 65 s), and 74 at the stair itself, which go to zero
at -0.3 to -0.5 m. One count per window lets a far fault outvote the place in question. (Since 2026-11-28 the count
is built first as a measure of its own, D22; its use inside the fit, below, waits for that.)

- **Places:** the contradicted voxels of a window at the present place are gathered into places (connected through
  neighbouring voxels; a place needs `place_min_cells` distinct voxels and views from `place_min_views` distinct
  blocks on each side). Each place has its own curve over the slides: the later views' patches in the place's
  neighbourhood that fall into space the earlier views saw through, and the reverse.
- **A place bounds** if its curve falls to `place_fall` (20 %) of its value at the present place within an interval no
  wider than `tie_bound_m`, away from the ends of the search; the tie is the interval's middle with half its width
  (at least 0.1 m) as sigma, between the later views that saw the place and the earlier views that saw it (their
  times), along the weak direction of D12.
- **Opportunity, not raw counts:** every count is reported with the number of patches that could have contradicted
  (the patches in the neighbourhood) and the number of distinct voxels; two places at one window may give two ties.
- **Rays:** from the sensor's optical origin (the lever arm of the run's parameter file; the node origin is 51 mm
  off), stepped through every voxel they cross; a voxel is occupied by any end point of the views (all of them, not
  every second); space behind a surface the views did not see through stays unknown, neither free nor occupied.
- **When:** after the levels have brought the heights together (free space compared with the visits 1 m apart in
  height is nonsense), as added factors, then the fine levels continue (D12: one optimisation).
- A real overhang, a grazing ray and a true opening each get their own made-up scene, with rays cut at their first
  intersection from sensor poses that can exist (the review found the first overhang scene impossible: most of its
  rays passed through the shelf).

### D14 Faults of the fit found by the review, each with its test

- The residual of a pair and its derivative use one normal (now the two-patch normal and the confirmed one: up to
  23 mm apart on single pairs).
- A motion the pairs do not hold must not move at all: the per-knot projector leaks (the featureless tube slides
  14 cm although every knot is flagged; the two-layer scene's 8.7 cm is the same leak along the passage, not a jump
  between layers). The weak modes are found across the knots of a chain together and the pairs' rows are freed of
  them exactly; the prior alone moves those modes. The two skipped tests are the criteria.
- Gravity at "standing": only where the sensor itself is still (turn rate and acceleration spread under stated
  limits; at the far turn it turned at 30 degrees per second while the walker stood), one measurement per interval,
  its sigma from the spread.
- The travel of a sensor that stands or moves vertically, used for classes and reports only after D12, is not carried
  over from the last motion without a flag.
- Tests corrected: the order of the visits is tested by swapping intact visits (the mirrored version broke node
  ownership: 3.7 mm with intact visits); the step-between-stations test compares final poses with the stations'
  targets; `fit --no-gyro` really fits without the gyro; a trajectory folder's time stamps are checked against the
  capture; the knot table gives the total correction against the original start.

Criteria (added to D8; R9 to R12 of D11 stay, with these changes):
- **R9** per half of the passage's width, not pooled: the end of the upper floor from on top within 0.15 m of the top
  riser on both halves, or the half without evidence reported as such.
- **R13:** ties found from alternating 0.2 s blocks (two disjoint halves of the returns of both visits) agree within
  0.15 m with one another and with the tie from all returns.
- **R14:** an injected tie of 0.40 m between two visits of a made-up passage changes their relative place by 0.40 m
  within 3 cm, and the stations' places stay within their sigma.
- **R15:** the far wall seen together with the upper floor's edge in single bursts (8.47 m apart in the median, the
  review's witness) keeps that distance within 5 cm in the fitted cloud.
- **R16:** the first and the middle stair no worse than in `fit_all` by `check`, and their ties within 0.1 m.

### D15 The accelerometer between knots, at all times (planned 2026-11-27, after the review of the tilt)

After task 2.10 the far half of the corridor rose (`fit_all6` +40 cm, `fit_all7` +28 cm at the far end against
`fit_all`). The review (`codex_tilt_review_answer.md`, its scripts in `codex_review\tilt\`) found no single culprit:
removing the start's prior brings the far end back (-0.1 cm), the old residual alone to +7.6 cm, the old gravity rows
alone to -54 cm with the floor pairs at the raised step switched to other surfaces (a 33 cm jump within 0.2 s at
65 s). The cause under all three: a slow bend in pitch that both visits share is held by nothing. The pairs agree
locally whatever the bend (a 1 degree bend costs 290 against 2.75 million without the cancellation between a pair's two
ends), every one of the 194 far knots counts pitch as held, the gyro can trade it against its bias (the two fits' biases
alone integrate to 1.08 of the 1.70 degrees), gravity is read at four stops, and the fit stops at its iteration count
while still moving. Two readings of the review point at the remedy: gravity over the far turn asks `fit_all7` for
-2.11 degrees and `fit_all` for -0.41; the gyro at rest read +0.081 deg/s on x before the walk and +0.034 after it,
while the fit holds one constant bias.

A tilt error of 1 degree is a false horizontal acceleration of 0.17 m/s2: 0.34 m of position after 2 s. The
trajectory's own motion against the accelerometer holds the tilt at every time, not only at rest, without naming any
surface or direction (dMapper's odometry has this term; the offline fit left it out, D4).

- **The check first (no fit, any trajectory):** for windows of T = 1, 2 and 5 s, the second difference of the IMU's
  position, p(t+T) - 2 p(t) + p(t-T), against the doubly integrated specific force of the raw samples, each rotated by
  the trajectory's attitude at its time, plus gravity (its size from the recording's rest). Reported per window in cm
  and as tilt (the horizontal part over g T^2), per stretch of the walk, with a constant accelerometer offset in the
  body frame fitted and stated, and with the IMU's samples shifted by -20 to +20 ms (the mismatch must be least near 0:
  the guard for the time stamps). Whether the node frame is the IMU's (dMapper shifts the points by the lever arm) is
  confirmed from the run's parameter file first. Known answers on made-up motion: a planted bend of 1 degree reads 1
  within 0.1; a level walk, a walk on a true incline, a turn about a pivot 0.3 m from the IMU and a sustained real
  acceleration (the truth moves with it) each read 0 within 0.1. It is run on the start, `fit_all`, `fit_all6`,
  `fit_all7` and the review's five refits before anything is built: it says which far half the accelerometer agrees
  with, and how noisy the reading is while walking. **If it cannot tell 0.2 degrees over 5 s, the term is not built.**
- **The term:** one row triple per knot j with the knots T before and after it (T = `force_window_s`, chosen from the
  check), the same difference as a residual of the corrected positions and attitudes (the attitudes of every knot
  inside the window enter through the rotated force), with an accelerometer offset of three unknowns (prior from the
  check and the settings). Its sigma is the check's measured spread where the trajectories agree, never below what the
  settings' noise density integrates to. The rows integrate raw samples: halving the knot interval must not change the
  reported sigma of the tilt (a test).
- **It replaces the gravity at still moments** (`still_stretches` and its rule fields go): a still stretch is the case
  where the positions do not change, and a sensor turning in the hand needs no rule, the hand's motion is in the
  positions.
- **The gyro bias drifts:** values every `bias_knot_s` (10 s), linear between, tied by a random walk whose size comes
  from the recording's rest intervals before and after the walk (reported; dMapper's own setting as the floor). The
  fitted bias at both ends is reported against those rest readings.
- **Where it does not hold:** time stamps that fail the guard, or no IMU: the term is off, the result says so, and the
  tilt between rests is reported as carried by the gyro alone. A constant accelerometer offset looks like a constant
  tilt and separates only when the heading changes; the bend is held either way.
- Amended by D18 (the window's weight, the derivative), D19 (the check, the guard, rests, gaps).

### D16 The fit says how far it is from settled, and how uncertain far places are

- **Relative height and tilt between far places:** from the final normal equations of all knots together (the
  off-diagonal terms kept, the biases free): the sigma of the height and of the tilt of each stop and each 5 s of the
  walk against the gauge knot, and the same with each source removed in turn (pairs, gyro, accelerometer, stations and
  ties, the start's prior). The per-knot flags of D6 stay as what they are, local.
- **Settled or not:** a level is repeated until its largest update is under `settle_m` (2 mm) and `settle_deg` (0.01),
  at most `max_iterations` (30) times; a level that ends at the limit is reported as not settled, with the largest
  update left. The displacement of a fixed sample of returns over the last four updates is reported.
- **Jumps:** a change of the correction between neighbouring knots beyond three sigmas of the step prior is listed with
  its time and size (the 33 cm at 65 s), and with the share of its pairs whose counterparts changed at that level.
- **One residual for choosing and fitting:** after the planes are confirmed, the pairs pass the gates again with the
  residual the fit minimises (the review: the choice still ranked the two-patch residual).
- Amended by D20 after the review of the built D16 (what is observable, updates that reverse, jumps, candidates).

### D17 The start's prior is decided by measurement

The prior of D14 holds each knot at the start within 0.3 m and 2 degrees in the motions its pairs do not hold. The
start is good at short relative motion, not at absolute place (1 m low on the way back), and the review showed the
prior acting through the coarse levels, where it changes which surfaces are matched next (first-solve updates differ by
up to 49 cm along and 21 cm vertically with and without it).

- With D15 and D16 in, the whole corridor is fitted with the prior and with it made negligible. If the far end agrees
  within 5 cm and the slope at 22-30 m within 0.1 degrees, the prior no longer decides and stays (the featureless tube
  needs it).
- If not, it becomes relative: in the motions a knot's pairs do not hold, its correction follows its neighbouring
  knots (the step prior, tightened in those motions only), and only a chain with no held knot in a motion keeps one
  absolute row for it, flagged as placed by the start. The tube and two-layer tests are the criteria for either form.

Criteria (added to D8; fixed before the fits of D15):
- **R17:** the far half does not depend on choices that carry no information: the prior on and negligible, the
  accelerometer's sigma halved and doubled, the two-patch and the confirmed residual: the far end (the review's fixed
  returns at 35-37 m) within 5 cm and the slope at 22-30 m within 0.1 degrees across them (today 20 to 80 cm).
- **R18** (amended with D19): the check on the result with the fit's own offset, on windows inside the range: under
  0.3 degrees in every 5 s stretch (the limit fixed by the user on 2026-11-27 from the check's noise). It says that
  the fit did what the term asked, not that the tilt is right: that is R21.
- **R19** (amended with D20): every level settled, settled with halved steps (stated, with the full step left) or
  reported as not settled; of the followed returns, the largest single move and the largest excursion over the last
  four updates under 1 cm.
- **R20** (amended with D20): the sigma of the far turn's height against stop 2 with the start's prior and the other
  priors removed together, the gauge kept, on what the measurements determine: at most 5 cm; above it the result
  states the far part's height as uncertain by that much, and a height reported FREE is not measured.
- **R21** (new with D19, fixed before the fits): with the term withheld in alternating blocks of 10 s, the check on
  those blocks, from windows that share no sample with the term's and with that fit's offset: under 0.3 degrees per
  5 s stretch in every horizontal direction that the pairs hold there (D6's flags). In a direction they do not hold
  (the place along a featureless passage) the check cannot tell a tilt from a position error: reported, not judged.
- R16 stays (the first and the middle stair no worse than in `fit_all`).

### D18 The accelerometer term's weight (planned 2026-11-27, after the review of D15 and D16)

The review of the built D15 and D16 (`codex_d15_d16_review_answer.md`, its scripts in `codex_review\d15_d16\`; no
corridor fit, the production normal equations evaluated at the tied start and at `fit_all7`'s poses) held task 2.17.
The turn at the far end gives the term real leverage on the shared bend, and at its weight the term decides that bend
alone: for a 1 degree bend of the far half the accelerometer rows cost 2237, the pairs 290 and the start's prior
0.002. Two fits can then agree while the model they share is wrong, so agreement between fits (R17) is not accuracy.

- **Overlap:** a window is the force's mean under a triangle of half length T, and windows at every knot overlap.
  For white input the triangle's equivalent independent interval for a slow signal is 3T/2 (the 490 windows of
  recording 6 hold 33 independent means; D15's rows counted 98).
- **Disjoint windows** (the user's choice A, 2026-11-27, after task 2.19's first measurement): the weight knot_s /
  (3T/2) is right only for a constant signal; on the made-up walks below it stated the tilt's sigma 1.4 to 2.3 times
  too large (actual / stated 0.43 to 0.72). The windows lie 2T apart on the global knot grid (centres at knot ids n
  mod 2n), share no sample, and each weighs one reading with its sigma: actual / stated 0.91 to 1.09 in every mode
  tried (a place, a 10 s mean, far against near, a constant, a ramp), at 5 to 30 % more actual error than overlapping
  windows (0.074 against 0.070 deg at a place, 0.054 against 0.049 far against near) and five times fewer rows.
  Rejected: overlapping windows with a looser criterion (every sigma pessimistic), and overlapping windows with their
  correlation treated exactly (most accurate under white noise only; real noise is not white). The positions enter
  only at each window's three times, T apart: a displacement that is zero on that grid is unseen, and the pairs hold
  it.
- **Sigma:** `force_sigma_mps2` stays 0.02 m/s2 and is no longer called measured: one trajectory cannot identify it.
  On `fit_all` the mismatch of windows wholly inside stop 2 scatters by 0.004 / 0.007 / 0.001 m/s2 (along the
  corridor, across, up); while walking by 0.087 / 0.026 / 0.003, correlated over seconds (along: 0.68 at 1 s, 0.47
  at 4 s), which holds that trajectory's own position error, the part the fit moves. R17's halved and doubled sigma
  bracket the number; R21 tests it on the recording.
- **Coverage:** on made-up walks made apart from the fit's model (continuous motion; the IMU and the nodes sampled on
  their own clocks; positions observed sparsely with their sigma, not held at every knot), with white accelerometer
  noise at the stated sigma: over repeated trials the scatter of the recovered tilt and height about the truth
  agrees with the reported sigma (ratio 0.7 to 1.4), at knots of 0.2 and 0.1 s and with the windows shifted by half
  a knot. The same with noise correlated over 4 s is recorded as the known under-statement, with its factor. The
  walks: one that turns round, one that returns at a fixed heading; planted: an offset, a shared incline, a slow
  bend from a gyro bias.
- **What the term does not see:** a displacement at 1 / T (0.5 Hz) leaves every window unchanged, and with disjoint
  windows so does any displacement that is zero at the windows' times. Stated; a test shows it is left to the pairs.
- **Derivative:** the rotated force includes the offset (the measured force less b), and an interval's attitude takes
  its two nodes' knot weights (was the midpoint's). A finite difference with a nonzero offset, a changing attitude
  and a correction that is not zero (the review: 0.96 % off at a plausible offset, 5e-10 with both changes).

### D19 The check, the time guard, rests and gaps

- **One window rule:** the term and the check take their windows from one function: every sample of a window inside
  one range (half open) and inside one unbroken span of samples. (The check read one pose beyond the range's end:
  0.42 degrees on one window of `fit_all`.)
- **A declared offset:** the check reports the mismatch raw and with an offset that is given: the fit's own (written
  with the fit's result) or one from the command line. The offset the check fits for itself is printed as such and
  judges nothing (a planted tilt of 1 degree on a walk at a fixed heading read 0.000 with it).
- **Stretches the term did not use (R21):** the term can be withheld in time blocks (given, or alternating blocks of
  `holdout_s`, 10 s): a window that touches a held block gives no row. The check is then read on the windows wholly
  inside the held blocks, with that fit's offset. That is the term's test on a recording; the check on stretches the
  term used (R18) is consistency.
- **Time guard, three outcomes:** the least inside the search and within `force_guard_ms`: the term is on. The least
  beyond it, or at the edge of the search with the mismatch still falling: off, stated as beyond. The mismatch flat
  within 2 %: NOT MEASURED, on, stated. (A planted shift of 20 or 32 ms switched the term on.)
- **A rest is where the trajectory does not turn** (after task 2.17): a quiet stretch is a reading of the gyro bias
  only if the start trajectory's net rotation over it is under `rest_turn_deg` (0.2); otherwise it is dropped and
  listed (a steady 2 deg/s about gravity was read as a rest and as a bias of 1.73 deg/s).
- **Unbroken spans** (after task 2.17): the chains of knots are cut at every gap between samples beyond
  `FORCE_GAP_S` and at every end of a range; the gyro rows, the term, the correction between knots, the spreading of
  the ties, the path length and the places use those spans (an inner gap of 110 ms gave 9.9 degrees of rotation from
  one sample; two ranges 190 ms apart were joined). A gauge whose chain has no window of the term keeps its roll and
  pitch.

### D20 The fit's report, corrected

- **Sigma of far places:** the system is built once more at the final poses (the pairs found again, no update), and
  the numerical damping is left out of it (a height whose only measurement was removed read 44.72 m from the
  damping). A contrast is reported only where the measurements determine it: one with a part in the null space of
  the information (the unknowns scaled to comparable units) is FREE, and a negative variance is an error, not zero.
  The gauge is a source of its own and is never removed. Every "source removed" figure is conditional on the pairs,
  their weights and the ties as chosen with all sources (the start's prior takes its directions from the pairs). R20
  reads the far turn against stop 2 with the start's prior and the other priors removed together (at the tied start
  5.76 cm, against 3.18 with the start's prior alone removed). Where the travel has no direction the tilt is given in
  two horizontal components.
- **Settling** (the step rule is now chosen by D24's test; what follows is one candidate): an update that reverses
  the one before (cosine under -0.5 over the knots' corrections) halves the step for the rest of the level, and the
  factor is reported (levels 1, 3 and 4 of a made-up scene alternated for all 30 iterations, cosine -0.9996). A level ends when the applied update and the changes of the bias and of the offset
  are under their limits; one that ended with halved steps says so, with the size of the full step left. Per followed
  return, over the last four updates and after the last one: the largest single move and the largest excursion (the
  first-to-last distance read 0 for heights of 0, +4, 0, +4, 0 cm).
- **Jumps** (after task 2.17): the rows whose own residual exceeds three of their sigmas (gyro, step prior, the
  walker's acceleration, stations and ties), each with the size of the correction's change. Pairs are followed by
  their returns (a patch is the earlier patch that holds most of its returns): kept, lost, new and rematched, between
  a level's first associations and its final ones (a rigid shift by one voxel read 81 % changed, a dropout of 90 %
  read 0 %; 85 of 508 rotation steps of `fit_all` crossed D16's limit, 5 the gyro's own).
- **Candidates through confirmation** (after task 2.17): every candidate within the gates goes through the plane's
  confirmation; the nearest per patch and block, the ambiguity test and the distance and in-plane gates all use the
  confirmed normal (the review's five-patch case; on the archived fits every pair of the two steps survived D16's
  order).

### D21 Recording 9 is the reference: a person's walk (planned 2026-11-28, after the brainstorm and the plan's review)

Two reviews (`codex_brainstorm_answer.md`, `codex_plan_rec9_review_answer.md`; their scripts in
`codex_review\brainstorm\` and `codex_review\plan_rec9\`) and a second recording of the same corridor changed what this
change works on. No whole-corridor fit was run by the reviews.

- **What recording 6 does not hold.** Its exploratory fit with D18 (`fit_explore_d18`, four iterations per level)
  levelled the floor at 22-30 m (+0.07 / +0.09 degrees), and at the raised part the upper floor's reach over the top
  riser grew: 0.53 m in `fit_all`, 0.76 in `fit_all7`, 0.93 with D18 (fixed returns). No view links that edge from
  both sides (the end face has no approach returns at 60-70 s); free space points 0.4 m one way from one pair of view
  blocks and at nothing from another. Its two rests differ by 0.9 degrees in the body's direction of gravity: they
  read the gyro bias and almost nothing of the accelerometer's offset.
- **Recording 9** (`raw data\livox\9`, 232 s): the same corridor out and back once, the sensor turned and tilted as a
  person does (about 3,560 degrees of turning against 710, tilts to 37 degrees against 23), rests only at the start
  and the end (0.2 degrees apart). The run stalls as before (the end 17.5 m from the start). The stations find 18
  joins (3 on recording 6) and close the walk. The exploratory fit (`passages\rec9\fit9_explore`, 14-222 s, four
  iterations per level, 32 minutes) brings the passes together: on floor returns chosen on the stations' trajectory
  and kept, the passes differ by 18.0 / 13.0 / 4.1 cm before (4-20, 22-31, 33.5-40 m; median over 0.5 m bins) and by
  0.1 / 0.2 / 0.2 cm after; the 90th percentile over 82 bins falls from 45.8 to 1.8 cm; the slopes are 0.1 to 0.3
  degrees (stations 1 to 2.6). Left: one bin of 50 cm at 20.0-20.5 m (the passes put the middle stair's edge
  differently), ghosts on the way back at 17-20 m and 28-31.5 m, no level settled, the accelerometer check at 1.4
  degrees in 154-164 s.
- **The user's decisions (2026-11-28):** recording 9 is the reference ("a human will never be systematic like a
  machine"); recording 6 stays as a second check for sparse views. No field routine: a prescribed walk was rejected
  ("no one will do that in a cave every time"). The fit is costly and must later run on portions of a trajectory
  only (D23).
- **Withdrawn at 2.23's stop (D26):** that the passes' agreement in height shows where each view lies along the
  passage. On the way back a view of 153.5-155.5 s lies 3.4 m toward the start.
- **Not concluded:** that the turning caused the gain between the two recordings. Two walks give no control: the
  joins, the dwell, the sightlines and the start all differ. Within recording 9 the stations and the fit share one
  walk, so the gain there is the fit's.
- **What stops:** whole-corridor fits to find a local fault; a step rule chosen from counts of capped updates; the
  fit's own offset read as a test of the term; asking the walker for a route.
- Task 2.17's three fits of recording 6 are withdrawn. D17's question (does the start's prior decide) is read on the
  portion of D23, with the prior on and negligible; R17's other variants wait for a claim of precision.

Criteria on recording 9 (added to D8; the limits were proposals; the user fixed them at task 2.23's close, D27):
- **R22 (frozen first):** the split of the passes (136.872 s on the stations' trajectory); the floor returns per
  0.5 m bin and pass chosen on the stations' trajectory (the review's `audit.py`); the profiles of the three stairs
  per pass; the two strips with ghosts (way back, 17-20 m and 28-31.5 m); the gyro spans (14-60, 170-191 and
  191-201 s); one well-seen place that no fit should change; each place's opportunity for D22. Recorded with the
  stations' and the exploratory fit's values.
- **R23 (the passes agree):** on the frozen floor returns the median over bins of the passes' difference at most
  1 cm in each stretch, the 90th percentile at most 3 cm. The stairs are not pooled: each stair's two profiles are
  shown, and their edges agree within 0.15 m. D26 adds the position along: the frozen witnesses and the per-moment
  series, every resolved shift at most 0.15 m, every unresolved moment listed.
- **R24 (free space; after D22's scene):** at every frozen place with opportunity in both directions, the
  contradictions per opportunity lie within the range of the well-seen place. A place without opportunity is listed
  as not judged, never as clean. The strip at 28-31.5 m is the first case (56 rays of 144-146 s through the other
  pass's floor in the exploratory fit).
- **R25 (a portion's joins, D23):** across each join the rotation agrees with the gyro as inside the portion (the
  largest half-second span no larger than inside: 0.655 degrees there, 6.4 at an end that is not carried), there is
  no step in position, and surfaces seen on both sides of the join agree as inside. Poses outside the portion do not
  change.
- **R26 (settled):** R19 on the portion: every level's status, and of the followed returns the largest single move
  and the largest excursion over the last four updates under 1 cm.
- **R27 (choices without information):** the voxel grid shifted by half a cell, the portion's boundary moved by 2 s,
  the start's prior on and negligible: the frozen measures stay within R23's limits.
- **R28 (recording 6, once):** the portion holding recording 6's raised part, its existing data, the same code and
  constants: the stairs no worse than in `fit_all` (R16) and the upper floor's reach over the top riser no larger
  than `fit_all`'s 0.53 m. A place the views do not link is reported as not held, not placed.
- R18 and R21 (0.3 degrees) are kept and read on the portion; a stretch above the limit is listed with its times as
  unresolved, not averaged away. R20's centimetres need D20's sigma without the damping: until that is built the far
  height's uncertainty is reported as not measured.

### D22 Free space as a measure of its own

D13 counts, inside the fit, where a slide puts surfaces into space another view saw through. The measures of
agreement (`check`, `wall_pairs.py`) need a surface that both views saw; at a feature seen from one side only they
report nothing wrong (the raised part of recording 6: 0.93 m, found only by a measure made for that one stair). So
the count becomes a command of its own first: for any trajectory, without a fit and without a slide, the
contradictions of the map as it stands, per place. No rule names a floor, a riser or a direction.

- **Rays:** each return from the optical centre (the lever arm) at the pose of its own node, to its end point. Every
  voxel the ray crosses up to a margin before its end (the range noise, the beam's width at that range, the pose's
  uncertainty) is seen through by that return's view block.
- **Unknown stays unknown:** the space behind the first reliable return, space no ray sampled, and each ray's last
  margin are neither free nor occupied.
- **The walker:** returns nearer than `through_near_m` are the walker's hands or body. They are masked, and a masked
  return gives no free path.
- **Grazing and mixed edges:** a ray that meets an occupied voxel's surface under less than `through_graze_deg`, or
  that ends at an edge in depth, is no evidence. What each filter rejects is counted per place, so a place judged
  from few rays shows as such (the strip at 17-20 m: no eligible crossing at 20 degrees).
- **Occupied:** a voxel holds a surface for a view block where end points of at least two sweeps of that block, a
  stated time apart, fall into it. One sweep votes once per voxel.
- **Both directions** between disjoint view blocks (another visit by D2's gap; opposite legs reported apart): the
  first's surfaces in the second's free space, and the reverse.
- **Reported per place** (the contradicted voxels gathered as in D13, and places given by a box): the conflicts, the
  occupied voxels that could have been contradicted, the free path tested, the distinct voxels, the distinct blocks
  on each side, the evidence lost to each filter. A place with no opportunity is printed as such.
- **What it cannot say:** which view to move; anything about a feature hidden from both views; a distortion both
  passes share.
- **Known answers before it is trusted.** A scene made per firing, apart from the fit's generator: rays cast at
  their own times through an analytic scene (a ledge with its tread, an occluder in front, a surface no ray reaches,
  a view at a shallow angle, a second place left unchanged) from a sensor that moves and turns, with a lever arm and
  a blocker of a walker's size that moves with it. At the truth: no conflict at the unchanged place, and no
  opportunity in hidden or masked space. One visit displaced by a known signed amount, so that its surfaces enter the
  other's seen-through space: the conflicts rise at that place in the direction that can be seen, and return when it
  is undone; a displacement deeper into shadow stays unknown. The visits swapped, the voxel grid shifted by half a
  cell, one sweep given twice: the same answer. The origin frozen over a sweep while the sensor turns, against the
  origin per return: the frozen one fails.
- The tolerances (margins, the grazing angle, the support) are fixed on that scene, and the coverage on recording 9
  is recorded, before the counts of the real map are looked at.
- **Into the fit** (D13's bounds and ties, tasks 2.11 to 2.13): deferred until the measure has passed its scene and
  been read at recording 9's frozen places; then decided with the user.

### D23 A fit of places, not of a recording

The fit of recording 9 took 32 minutes for 208 s, and most of a cave will not need it. Recording 6's fit of the
middle stair's times alone left the stair doubled, because other times saw the stair too. So a portion is a place,
with everything that saw it.

- **A place** is seeded where the run's readings are weak (the stations' blind stretch), where D22 contradicts, or
  where it is given. **Its portion** is every time whose returns end in the place or whose rays cross it, on every
  visit, with the support the terms need (the knots' interpolation, the gyro's intervals, whole accelerometer
  windows). Times apart are groups; no factor reaches across a real gap (D19's unbroken spans).
- **Two kinds of views.** Knots inside the portion move. Views that see the place from a sound part of the route
  keep their poses and give their patches as fixed observations.
- **Anchors, not clamps.** Each end is tied to the trajectory around it as a measurement, in the directions and with
  the sigmas the surroundings hold (D6). An end that is itself misplaced, held fixed, doubles the stair or bends the
  inside. One gauge across the visits.
- **A join is judged** (R25): position, orientation, the change of linear and angular velocity, a coherent bias, and
  the surfaces seen on both sides of it.
- **Ends that disagree:** the portion grows to the next anchors that are held, overlapping portions are fitted as
  one, or the direction is reported as unresolved.
- **A rigid carry** of everything outside (as `extend_and_cloud9.py` does for the look at a whole walk) is for
  display. In a local repair it would move sound geometry.
- **The tool names the times that see a place.** A fit that leaves some of them out says which. The control: a
  made-up stair fitted without one of its viewing intervals stays doubled and is reported; with it, single.
- **Reported:** the place's coverage, the knots touched, the run time, and that nothing outside moved.
- **The first portion** was planned as recording 9's raised part; D26 chooses it after the stations' rerun, where the
  measures still fail (the candidate: 142-162 s, both stairs of the way back).
- In dMapper the weak runs of the loop closure's readings rule would seed the places. Not in this change.

### D24 The step rule is chosen by a measurement (amends D20's settling)

On recording 9 all five levels used their four iterations. The translation cap bound 17 of 20 updates (per level 2,
4, 3, 4, 4 of 4) and the rotation cap the other two. Recording 6 had 15 of 20 with forty times fewer pairs facing
the travel, so a shortage of pairs does not explain it. At the last level four updates of 5 cm moved the followed
returns by a net 17 cm at the 90th percentile: that can be steady travel one way, not a reversal. The saved tables
hold no signed step, so they cannot choose a rule.

- **The test,** on D23's first portion, from a saved state (D25 saves it). The matches are frozen: the returns'
  memberships, the pairs, the confirmed normals, the weights, the weak directions, the priors. Trial steps: none, the
  solved step in full, the capped one, half, a quarter, with pose, bias and offset scaled together. For each, the
  returns are placed again and the actual cost per source is set against the predicted decrease. Then the matches
  are found again once and the same fixed returns are measured. Recorded: the signed step per knot, the knot that
  set the cap, the global scale, the largest single move of a return and the excursion.
- **Its readings:**
  - the steps keep one direction and the cost falls: more iterations, nothing else;
  - the full step raises the cost with frozen matches and a shorter one lowers it: backtracking on the actual cost;
  - the cost falls with frozen matches and progress reverses only after matching again: the matching (which
    switches have no support), not the step;
  - the cost is flat over large moves: a direction nothing holds, reported (D6), not iterated;
  - one knot's cap throttles knots that are well held: a limit per knot, with descent and the joins checked after.
- D20's rule (a reversing update halves the step) is one candidate among these, not the decision. A level that ends
  because its shortened steps became small is not settled: R26 judges the returns' excursion.

### D25 Faults of the fit seen on recording 9, each with its test

- **The rests were not read.** The fit logged no rest for the gyro bias, though the recording rests 12.5 s at the
  start and 9 s at the end (`imu_health.py`): the limits (`rest_gyro_scatter_deg_s`, `rest_force_share`) were set on
  recording 6's rests. The bias was held by the first knot's prior and the random walk alone. The rest test is
  audited against `imu_health.py`'s rests and against the start trajectory's net rotation (D19), with the gauge's
  choice by the gait reading. Test: a made-up rest with a hand's tremor is read; a slow steady turn is not.
- **The end of the range.** The written trajectory equals the start outside the fitted range, so one node interval
  carries the whole correction (6.38 degrees and 38.9 cm at 222 s). Until D23's joins: the poses outside the range
  are carried rigidly with the first and the last fitted node, the folder says so, and the largest step across each
  end is reported.
- **"Another visit" counts views of the same leg** 12 s apart. Pairs between opposite legs are also counted apart,
  as distinct patches, voxels and view blocks per place (the 964,960 pairs facing the travel at the last level are
  not that many measurements).
- **The state of a fit is saved in full:** the poses, the bias knots, the offset at full precision, the gauge, and
  on request the final matches, so that its last system can be built again (D24, and D19's declared offset).
- **The check after a fit** lists its largest stretches with their times (154-164 s: +1.38 and -1.44 degrees), not
  only the maximum.
- **`--hold` withholds patches, not accelerometer rows:** D19's withheld blocks are an option of their own.

### D26 The position along is measured, and the stations say what they did not place (planned 2026-11-28, after task 2.23's stop)

At 2.23's stop the frozen set looked right and the map was not: on the way back of recording 9 a second, smaller copy
of the middle stair stands 3.4 m toward the start, and the ghosts at 17-20 m and 28-31.5 m are the same error. A review
(`codex_along_check_answer.md`, scripts in `codex_review\along_check\`) and a literature search
(`research_along_measures.md`) were read; the main readings were checked against the saved files (`revisit_fit\results.md`,
section "The error along on recording 9's way back").

- **What it is.** A shift along the corridor, not a tilt or a range scale: at 153.5-155.5 s three risers of the middle
  stair lie 3.34, 3.35 and 3.35 m toward the start, and three faces 22-30 m away lie 3.44-3.54 m off. It grows from
  about 0 at 142 s to 3.3-3.4 m at 152-156 s and is gone at 160 s; 150-152 s and 166-170 s are unresolved. The cache's
  returns agree with the raw file (times, positions, nodes); a time shift of 20 ms moves them 3.7 cm at most.
- **Why.** The stations' ties go from 137.75 s straight to 161.75 s: the view of 153.75-155.25 s was never joined, and
  the placement bridged 24 s (its own sigma at 154 s: 1.74 m). Its match was refused because a face at +1.27 m was
  flagged as hiding what lies behind it. That face is the wall of a side opening, 1.4-3.2 m sideways of the sensor,
  outside the passage's section; none of the 216 saved rays that end beyond it crossed its plane inside its outline.
  The rule (`passage_stations.groups_of`) tests a face's size (60 % of the passage's width and height), not whether
  it stands in the sightline. The fit could not repair 3.4 m: its pair gates reach 1.5 m, its coarse search compares
  views 12 s or more apart, and a long flat floor agrees in height after sliding metres along itself.
- **What the measures missed.** The floor between the passes (0.2 cm) and the stair-shape measure (0.00 m) see height,
  not the position along. The per-moment measure built at 2.23 is withdrawn: it cut each moment's returns to the place
  before trying a shift, so the misplaced edge was dropped first (a planted 0.8 m is found, a planted 3.4 m gives no
  row), and its sharp answers near -4 m were false matches (-5.0 to -5.65 m with a search of 8 m).

Decisions:
- **Hidden means in the sightline** (in `passage-stations-and-standing-hold`, where the stations' rule lives). A face
  hides another view's face only where that view's sightlines to it pass through the places the face's own returns
  fill; where rays were seen passing it, it hides nothing there; its size alone hides nothing. No rule names a floor,
  a wall or a passage's shape. Tests: a side opening whose wall faces along the passage does not refuse the join; a
  wall across the passage with a doorway hides what is behind its solid part and not what is behind the doorway.
  Controls: recordings 6 and 5 again from their saved faces; every join that appears or goes is listed, because the
  old rule also kept false matches out, and each new join is shown.
- **The stations report what they did not place:** every refused join with its reason (the face that hid, the
  contradiction, the runner-up) and every stretch bridged without a measurement, with its sigma.
- **The fit says when a start is beyond its reach.** Where the start's stated sigma along is larger than the coarsest
  gate (1.5 m), that stretch is reported as not captured, not fitted in silence. Whether the coarse search must also
  compare views a few seconds apart is decided by measurement after the stations' rerun, not now.
- **A measure of the position along, per view** (Codex's form; it replaces the withdrawn one). The query's returns are
  fixed by identity and time block before any shift is tried; candidate references are taken over the whole stated
  uncertainty, so an observation that starts outside the place but could move into it is kept; the query and its own
  scan support are excluded, and reference blocks must agree with one another on distinct features, one held apart
  for validation. Translations and rotations are searched coarsely, then refined; the correction is reported along
  the directions the geometry holds weakly (from the 3-D geometry or the odometry's information), with tilt and
  sideways errors profiled, not forced into a shift along. Every moment asked for gets a row with one status:
  resolved with an interval, no overlap, no feature, several candidates, search edge reached, motion changes within
  the moment. An unresolved row carries its candidates and support, never a correction; zero is a measurement only
  where held-out returns could have seen a meaningful shift. A width from 90 % of the best score is not an interval.
- **Known answers before it is trusted:** planted shifts of 0, 0.5, 1.6 and 3.4 m found within their interval; a
  repeating pattern (1.6 m period) reported as several candidates; a featureless stretch as no feature; an empty query
  as no overlap; a shift beyond the search as search edge reached; a shift that changes within a moment as such; an
  error shared by part of the reference not read as zero. The visits swapped, the scan density changed, the voxel
  origin shifted: the same answer. Thresholds are fixed there, before recording 9 is scored.
- **Free space stays a separate check** (D22, task 2.24), counted in both directions: it can refuse a placement, but
  shadowed or grazing rays often leave many shifts equally possible.
- **R22 and R23 gain the position along.** Frozen witnesses: the three risers and the three far faces of 153.5-155.5 s
  and their near views at 160-164 s; the per-moment series of 140-170 s on the way back; steady moments of the way out
  as controls that must show no shift. Proposed limit, fixed by the user at 2.23: every resolved shift at most 0.15 m
  from zero, every unresolved moment listed, none counted as right.
- **The first portion** of D23 is chosen after the stations' rerun, where the measures still fail; the candidate is
  142-162 s, both stairs of the way back, with the views at 137 s and 161.75-163.75 s and the way out's views as
  observations, in place of the raised part alone.
- **What D21 keeps and loses.** Recording 9 stays the reference; the passes' agreement in height and the user's look
  stand. The inference that agreeing floor profiles place every view along the passage is withdrawn: a pass can match a
  tread's height to millimetres while one visit draws the stair 3.4 m away.

### D27 The limits fixed, and what the measure along can and cannot say (2026-11-28, at task 2.23's close)

Task 2.30 corrected the stations' "hidden" rule (recording 9: 18 to 20 joins; the view at 154 s placed +3.49 m, sigma
1.74 to 0.30 m; recordings 6, 5 and Livox 3 unchanged, Livox 4 still without a join). Task 2.31 fitted recording 9
from those stations (`rec9\fit9_d26`): the ghosts and the doubled stair are gone (the user's look: "yes except the
bent it looks better"). Task 2.32 built the measure (`tools/along_check.py`) and read all four trajectories.

- **The measure on real data.** At 148-154 s of the old fit it gives +3.16, +3.60 and +3.42 m (the review: 3.1 to
  3.5 m), on the new fit -0.02 to +0.02 m at 152-158 s. Half of the blocks are not resolved. Three limits:
  - A resolved shift is a disagreement between a block and its reference, not the block's error: the old fit's
    -3.4 m at 110-112 s (way out) is the mirror of the way back's error; all four trajectories put the sensor at the
    same place there.
  - It needs a trajectory whose visits agree across the axis within its profile (0.1 m, 1 degree). On the stations'
    trajectories, whose way back lies 0.3 to 0.4 m higher, its resolved values are false (-5.2 m at 40 s, where the
    stations and the fits place the sensor within 0.35 m of one another). It is read on fitted trajectories only.
  - Where a passage repeats (recording 9 at 5-20 m, every 4 to 5 m) it can take a repeat for the answer and call it
    resolved: the old fit's -5.42 m at 170 s is probably one (the sensor's place is the same in both fits; the new
    fit's block is not resolved). One probable case among 96 resolved blocks of the two fits.
  So: a resolved zero is supported (no block of the known wrong stretch came out as zero); a resolved shift away from
  zero needs a second witness before anything is moved because of it.
- **The new fit, read with it.** Resolved within 0.08 m: 0-4 m with the first stair, the middle stair on both passes,
  the end (51 blocks). Not resolved, nothing to measure with: the long floor at 5-20 m on both passes (42-78 s,
  166-188 s). Not resolved, with signs of a remaining error: the raised part and the far end (at 146 s the block's
  halves differ by 1.1 m, at 112-114 s by 1.1 to 1.4 m), the stretch the stations still bridge (137.75-153.75 s,
  sigma 1.55 m).
- **The bend is seen by the accelerometer check:** +0.97 degrees at 124-129 s and +1.08 at 139-144 s, at the far end
  where the floor rises 0.7 degrees on both passes (the earlier fit: 0.14). R21's 0.3 degrees is the criterion that
  catches it. Its cause is not established: the fit not settled (four iterations per level, the last update 5 cm),
  the rests not read (D25), or the error along that remains at the raised part.
- **The limits, fixed by the user (2026-11-28).** On a fitted trajectory of recording 9:
  - R23, floor: per stretch the median of the passes' difference at most 1 cm, the 90th percentile at most 3 cm
    (the new fit: 0.1 / 1.8 / 0.3 cm; fails at 22-31 m);
  - R23, stairs: the edges of each stair agree within 0.15 m (0.00 m at all three);
  - R23, along: every resolved block within 0.15 m of zero (largest 0.08 m); each stair resolved on both passes
    (the first and the middle are; the raised part is not); every block not resolved is listed, none counted as
    right;
  - R21: no 5 s stretch of the accelerometer check over 0.3 degrees (10 of 42 are; largest 1.08);
  - R26: the followed returns move less than 1 cm over the last four updates (5 cm);
  - R24, R25 and R27 as written; they cannot be read yet.
- **The order of the work** (the user, 2026-11-28): 2.25, 2.20, 2.26, 2.27, 2.28, then 2.24 (free space) and 2.29.
  The measure along covers what free space was wanted for first.
- **D23's first portion** is the far end with the raised part: the views of about 108-152 s (the way out's approach
  and the way back's first 15 s), where the measure along is not resolved and the accelerometer check fails.

## Risks / Trade-offs

- [The measure along calls a repeat or a misleveled match resolved (D27)] -> read on fitted trajectories only; a
  resolved shift away from zero needs a second witness; the coverage per place is part of R23.
- [Measures of agreement pass while a view lies metres off along the passage (D26)] -> a measure of the position
  along per view with explicit statuses and its known answers; the stations list what they did not place; the fit
  reports a start beyond its reach.
- [The corrected "hidden" rule lets false matches through that the size rule kept out] -> recordings 6 and 5 again
  from their saved faces, every new join listed and shown; the doorway scene.
- [A portion's anchors carry the surroundings' error into the place] -> anchors are measurements with their sigma,
  the joins are judged (R25), and ends that disagree grow the portion or are reported.
- [The free-space measure is blind or noisy where rays graze (the strip at 17-20 m)] -> the rejected evidence is
  counted, and a place without opportunity is not judged.
- [Recording 9 is one walk, and the gain over recording 6 has no control] -> R28 on recording 6; nothing is claimed
  about turning; other recordings are a later change.
- [The limits R23 to R27 are set after the exploratory fit was seen] -> they are fixed by the user before the fit's
  code changes again, and the exploratory fit's values are recorded beside them.
- [The start is too far off for the pairs (1 m in height on the way back)] -> coarse-to-fine levels; R7 tests two
  starts; a level that finds fewer pairs than `min_pairs` in a class stops the fit with that message instead of fitting
  what is left.
- [Free space is noisy: rays that skim a surface, stray returns, a person walking by, glass] -> a count of rays and
  a margin before a voxel is free, the views' own patches and their neighbours excluded, a minimum of contradictions
  before a slide is impossible, three windows in a row; the measurement of D11's first task shows the noise level
  before any threshold is trusted.
- [Tracing rays in Python is slow] -> only the rays that end near the window's place, sampled along their last metres;
  the piece first; the time is reported.
- [A tie that is wrong pulls two visits apart with the weight of a measurement] -> a tie needs agreeing neighbours
  (D10) or a bounding place with support on both sides (D13); R13's disjoint halves; a tie whose row ends with a
  residual beyond three sigmas is reported, and the fit is repeated without it for comparison.
- [The work grows: four stages of ties, rounds, projectors] -> the faults of D14 are fixed first and the whole-corridor
  fit is repeated before D12 and D13 are built, so that each step's effect is seen alone.
- [The accelerometer while walking is too noisy, or the time stamps are off by more than a few ms] -> the check of
  D15 measures both before the term is built; below 0.2 degrees over 5 s it is not built and the bend is reported as
  not held.
- [Settling every level makes a whole-corridor fit longer (about 45 s per update, up to 30 per level)] -> the time is
  reported; precision before speed.
- [The accelerometer term hides a wrong match instead of exposing it] -> D16's jump list and the pairs' residuals by
  class are reported with the term on, and R16 keeps the stairs.
- [Fits that agree share one model: agreement is not accuracy] -> R21's held-out blocks, R16's stairs, the section
  the user knows as level, and the user's look; R17 alone decides nothing.
- [Halved steps make an alternating level look settled] -> the factor and the full step left are reported, and R19
  measures the returns' moves, not the update's size.
- [The check cannot tell a tilt from a position error along a passage nothing holds] -> R21 judges only directions
  the pairs hold; the other is reported.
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

- Whether the accelerometer while walking is needed: yes (the review of the tilt, D15); how well it holds the tilt is D15's first measurement.
- Whether the production form is the second odometry pass alone or a batch fit like this after it: decided after the
  whole-stretch result, by the user.
- Whether free space goes back into the fit as ties (D13): after D22's measure has been read on recording 9.
- Whether the fit's coarse search must compare views a few seconds apart (D26): after the stations' rerun.
- Whether a short routine at the start and the end of a walk (the sensor tipped four ways at rest) is worth asking
  for: it would read the accelerometer's offset directly; recording 9 was made without it, and this change does not
  need it.
