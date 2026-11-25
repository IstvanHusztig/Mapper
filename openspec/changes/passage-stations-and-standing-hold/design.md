# Design

## Context

Evidence and its files are in proposal.md; the numbers quoted here are from
`C:\Users\User\Downloads\dLidar\experiments\passages\` (`gait/`, `gravity_audit/`, `wall_stations/`, `combined/`, and
the two reviews `codex_answer.md`, `codex_review_answer.md` with their scripts in `codex_review/`). What shapes the
approach:

- **What exists in the code.** Every solved window carries readings (`Window::readings`: information ratio, weak axis,
  at rest, placed move, duration). The loop closure's readings rule groups weak windows into runs along a weak axis
  and loosens their odometry steps; the fine-time step (`src/application/loop_fine_time.{h,cpp}`) already finds
  surfaces across a run's axis in the windows' points, scores offsets along the axis and moves nodes along it
  (positions only), with a capture and a replay. The windows' points with their times are in the `PointStore`. The
  odometry snapshot lets everything after the odometry be rerun in about a minute. On `narrow-experiment`: the gait
  reading (`src/domain/gait.{h,cpp}`) and the standing hold as first built.
- **What the prototypes did by hand** and the stage must do by rule: one straight axis for the whole recording; the
  far wall as "the farthest face"; walk boundaries and station values typed in; rotations from the node at or after a
  point; no lever arm; faces only beyond 6 m.
- **What the reviews measured against that**: an alias (33.105 m against 35.33 m, residual 1.8 cm) and a mirror
  pairing (58.7 m); 23 false faces at the finder's own cut-off; a side wall passing as a face on width and height
  alone (normal 88.5 degrees off the axis); the end station moving 0.4 m with another attitude source; local axes in
  rooms differing by up to 67 degrees from a pooled one; four faces matching between the start and the end of
  recording 6 within 0.026 m and between the entries of recordings 5 and 6 within 0.024 m.
- **Rules that apply.** Handheld only; caves are the target, so nothing may assume a straight corridor, flat walls or
  an out-and-back walk. A weight is a claim about an error. Off by default and bit-identical when off. A stage that
  cannot decide says so and changes nothing. Runs and agents on the user's go. Code on `narrow-experiment`.

## Goals / Non-Goals

**Goals:**
- A blind stretch whose scans saw faces across its direction is placed along that direction by those faces, with the
  uncertainty that remains said to the loop closure.
- A wrong face match is refused or reported, not applied.
- A stop is held as one bounded fact per window, with sigmas measured from the sensor's motion at stops.
- Each rule measured on the recordings before it is built, and judged by criteria fixed here.

**Non-Goals:**
- A right map inside the odometry's own pass (follow-up: a second pass with the placed travel as a prior).
- Placing a stretch that has no station: it is carried and reported, not repaired.
- Any use of the step rate in a term.

## Decisions

### D1 Where the stations enter: a stage after the odometry, before the loop closure

`post_process` gets a first step, `place_blind_stretches` (setting `use_passage_stations`, category
`[passage_stations]`, outside the odometry settings hash like the loop closure's): it reads the windows as the odometry
left them and their points, moves nodes along weak directions, and writes each window's remaining along-direction
uncertainty into its readings. The loop closure then runs on the placed windows; its capture records them as it finds
them, so its replay is unaffected. A `--from-snapshot` run repeats the stage without the odometry.

- *Alternative: stations as a term inside the window loop.* The better end state, because the odometry's map of the
  stretch would be right. Rejected as the first step: the association would have to be made online against a
  prediction that is metres off after a blind walk, and every trial would cost a full odometry run. The stage proves
  the finder and the matching at a minute per trial; the follow-up feeds its result back as a prior.
- *Alternative: keep the scan matching's own information of far faces* (the degeneracy projection removes the whole
  weak direction, the far wall's part with it). It helps only while the prediction is within a map cell of the truth,
  which is where no help is needed. Kept as a measurement for the follow-up (task 5.3).
- *Alternative: extend the fine-time step.* It needs the pose graph's pins at both ends and looks a bounded offset
  away; here the pins are what is missing. Its patch and curve code is reused where it fits (D3).

### D2 A blind stretch and its direction

A blind stretch is a maximal sequence of windows that are weak by their readings (the readings rule's limit) with
weak axes within 20 degrees of one another, joined across gaps of non-weak windows shorter than 2 s (a stop with a
look along the passage must stay inside its stretch), and at least 5 s long. Its direction is the mean weak axis,
horizontal part, recomputed per stretch: a bend ends one stretch and begins another. The windows of 5 s before and
after belong to it as margins: the well-held ends are stations in their own right (D4).

- *Alternative: the principal direction of long rays (the prototype).* It is one axis for a recording and fails in
  rooms (review: up to 67 degrees off). The readings' weak axis is what the scan matching itself could not see along.

### D3 Faces across the direction

Per window of a stretch, from its points (sensor frame, with their times) and the nodes' rotations interpolated to the
point's time, with the lever arm applied, positions not used:

1. Rays are turned into the odometry frame about the sensor's own position at their time (unknown along the
   direction; taken as constant inside one slice of at most 0.2 s, shorter than a step).
2. Local planes: 5 cm voxels, a plane through each voxel's neighbours; kept when its normal is within 30 degrees of
   the direction, it is planar (the eigenvalue limits of the review's check), and its supporting voxels span at least
   0.3 m along both in-plane directions.
3. A face observation: the kept patches of one slice that share a signed distance along the direction within 0.15 m,
   with their count, median distance, extent, side (ahead or behind), and the time. No lower distance limit: a face
   2 m ahead is as good as one at 40 m.
4. A face track: observations in consecutive slices whose distance changes by less than a walker can move (2.5 m/s);
   a track's distance against time is the sensor's motion along the direction while the face is in view.

The limits are those of the prototype and the review's checks; the prototype of this change (D7) measures them
again on both recordings and freezes them.

### D4 Stations: matching faces as sets, with every competing shift

The unknowns of a stretch are one-dimensional: the sensor's place `x(t)` along the direction and each face's place
`f`. One observation says `f - x(t) = d`. Two epochs (tracks' times, or the well-held margins, whose `x` the odometry
holds) are tied when they see the same faces: every pair of observations proposes a shift `x2 - x1`; a shift is scored
by the faces it brings into agreement within 0.10 m, weighted by their extent, and by the faces that should then have
been seen and were not (inside the field of view, nearer than the farthest face seen, and missing).

- A shift is accepted when at least three faces agree, or two where one is seen from both sides (ahead from one
  epoch, behind from the other, as the start wall at the far turn), and no other shift within the walker's reach
  (elapsed time times 2.5 m/s) scores within the margin fixed by the prototype. Otherwise the pair is **ambiguous**:
  logged with its competing shifts, and not used.
- Accepted ties are chained: epochs become stations in one frame per stretch; a chain's closure (stop 1 to stop 2 to
  the far turn against stop 1 to the far turn directly) must agree within 0.15 m or the weakest tie is dropped and
  reported.
- A station's sigma is not the rays' scatter: it is the residual spread of its faces across its ties, plus the
  sensor's motion inside the epoch (the track's own range), floored at 0.05 m.

The review's named cases are the tests: the 33.105 m alias and the 58.7 m mirror must be refused or reported; the
four-face match between the start and the end of recording 6 must be accepted; a passage with identical doors at
even spacing must come out ambiguous.

- *Alternative: the farthest face is the end wall.* The prototype's rule; a side branch or a door frame breaks it.
- *Alternative: use the odometry's positions to pick the match.* They are what is being corrected.

### D5 Placement of the stretch

`x(t)` at the nodes' times, solved as a chain along the direction (a small linear least squares per stretch):

- stations as measurements with their sigmas, a track's distances as measurements while its face is in view;
- between the nodes a walk at constant speed: the change of speed from node to node is zero with a sigma that lets a
  walker start and stop within a second (measured in the prototype on the tracks);
- in windows the gait reading calls standing: no travel beyond the reach (D6's bound, the same numbers);
- the margins' own positions as measurements with the readings' sigma.

The nodes are moved along the direction by `x(t)` minus their own along-direction position; across it, in height and
in rotation they stay. Each window's posterior sigma along the direction is written into its readings; the readings
rule takes it for the windows of placed stretches. A stretch end with no station after it (or before it) is solved
all the same, the speed prior carrying it from the last pinned walk, and is logged `not pinned` with its sigma.

A stretch with fewer than two stations (margins count) is left as the odometry had it and logged `no stations`.

- *Alternative: the step rate's shape between stations.* Measured: 0.24 to 0.39 m rms different from a constant
  speed, no measure at hand that tells which is right, and its errors move by up to a metre with a boundary. Left out.
- *Alternative: the accelerometer between stations.* Measured: metres off over 20 s even with both ends given.

### D6 The standing hold, corrected

In a window whose gait reading is standing:

- **Place**: one measurement per window: the mean position of its nodes against the anchor (where the standing
  began). Free inside `standing_reach_m`; beyond it the excess is measured as zero with `standing_reach_sigma_m`.
  Halving or doubling the nodes of a window changes nothing; a stop of twenty windows asserts no more about the hand
  than a stop of two.
- **Velocity**: start and end velocity measured as zero with `standing_velocity_sigma_mps`, unless the window is at
  rest (unchanged). The sigma, and the reach, are set from the sensor's real motion at the stops of recordings 5 and
  6, which the face tracks give (the second stop moved 0.37 m within a second), and from the windows of the earlier
  recordings the review found moving at up to 0.55 m/s while reading standing.
- The term's row in the per-term table; a refused setting when a sigma is not positive and finite; the gait state
  and the anchor in the window capture (a new format; a capture without them replays with the hold off and exits 1
  with it on); a window without accelerometer makes the readings whose spans touch it unknown, not the whole run.

- *Alternative: keep one pin per node with a larger sigma.* The claim would still grow with the node count.
- *Alternative: a correlated arm state carried through the stop.* The honest model of a hand; more unknowns and
  nothing to measure it with yet. The bound claims less and is enough to stop a slide.

### D7 Prototype first (no dMapper run)

`tools/passage_stations.py`, on the raw files and the existing snapshots and captures (pure Python with numpy):

1. The blind stretches and their directions from the readings of the existing runs of recordings 5 and 6, and of the
   two earlier recordings (D2). Reported: the stretches, their directions against the prototype's axis.
2. The faces (D3) on those stretches: against the catalogue of `wall_stations/` (the 108 long detections), the direct
   views at the far turns, and without the 23 cut-off artefacts.
3. The stations (D4): accepted ties, ambiguous pairs, the named alias and mirror, the chain closures.
4. The placement (D5) with the gait reading: positions at the stations, each station left out in turn, the stretch
   ends without a station; the cloud of recording 6 placed by it, for the user's look.
5. The sensor's motion at the stops from the tracks (for D6's sigmas).
6. The same on the two earlier recordings as controls: what is found in rooms and how far it would move anything.

Results and proposed limits go to the user; on the go they are frozen in `experiments/passages/stations/RULE.md`.

### D8 Criteria (fixed here)

On the prototype and again on the built stage:

- **P1 faces**: every long detection of the catalogue is found within 0.05 m; the far wall is found directly at both
  far turns; no face within 0.5 m of any range limit of the finder.
- **P2 stations of recording 6**: stop 2 at 15.66 m, the far turn at 35.33 m, the end at -0.10 m from stop 1, each
  within 0.15 m; the alias and the mirror refused or reported; the start-to-end tie accepted.
- **P3 left out**: with one station of recording 6 withheld, its place is predicted within its stated sigma times
  2.5; reported as it comes out, with the sigma.
- **P4 recording 5**: the way out 38.9 m within 0.3 m; the way back, which has no station after the far turn in the
  prototype's catalogue, reported `not pinned` with a sigma that covers its error against the entry's four faces if
  the built finder sees them at the end, and against nothing otherwise.
- **P5 abstain**: a synthetic passage without faces gives no station and no move; one with identical doors at even
  spacing gives ambiguous pairs and no move from the doors alone; a synthetic bend gives two stretches.
- **P6 rooms**: the two earlier recordings with the stage on: the stretches found, the moves made (largest, where),
  position differences to their shipped results; a reading for the user's look, no pass limit claimed.
- **P7 the hold**: on recording 6 the travel through each stop stays under `standing_reach_m` plus 0.15 m; doubling
  the nodes of a synthetic stop changes the stop's posterior by less than 1 %; with the setting off every guard is
  IDENTICAL.
- **P8 the map**: the user's look at the clouds of recordings 5 and 6 with the stage on, beside
  `combined/scan6_stations.laz`. Height and the position across the passage come from the odometry and are not
  judged here.

## Risks / Trade-offs

- [A wrong tie moves a stretch by metres] → sets of faces, competing shifts, chain closures; ambiguous means no
  move; every tie logged with its runner-up.
- [The odometry's map of the stretch stays wrong, so height and the across position are those of a folded map] → said
  in P8 and the proposal; the second pass is the follow-up.
- [Attitude error moves a far face (0.4 m at 40 m is 0.6 degrees)] → rotations interpolated, the lever arm applied, a
  station's sigma from its faces' agreement across ties, far faces weighted by extent.
- [No faces: a smooth tube, a cave without flat rock] → no station, the stretch as the odometry had it, reported.
  What a cave offers in the place of flat faces is a question for cave data, not answered here.
- [A stop inside a stretch splits it] → gaps under 2 s joined (D2); the prototype reports the stretches so this is
  seen.
- [The hold's bound lets the odometry drift inside the reach] → up to the reach per stop, then held; P7.
- [Two formats change (capture)] → older files load; a setting that needs what a file lacks is refused.

## Open Questions

- Whether the built finder sees faces while passing them at close range often enough to pin stretch ends (the review
  found candidates on both recordings and contradictory matches on recording 6): measured in D7.2, decided after.
- The margin between the best and the second shift (D4): from the prototype.
- How a recording with a sweeping carry changes the stations' rate: needs such a recording.
