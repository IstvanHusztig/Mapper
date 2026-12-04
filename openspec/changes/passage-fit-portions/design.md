# Design

## Context

See `proposal.md` for the motivation. What shapes the approach:

- **Today's chain** (`tools/passage_chain.py`): rests, IMU copy, odometry, capture, stations, fit, cloud, measures. The
  fit runs on one range, the walk between the rests (14.0-221.5 s on recording 9). The nodes outside are carried rigidly
  with the first and the last fitted node. The start of the fit is the odometry's trajectory with the stations' moves
  along the passage; the loop closure's own result is not used (on recording 9 its pose graph is discarded).
- **The stations already find the blind stretches** from the capture's readings (`blind_stretches`: windows with an
  information ratio below 0.05, axes within 20 degrees, joined over at most 10 s of windows that are not weak, at least
  5 s). They place each stretch over its own times plus 5 s on either side, and carry everything after a stretch with
  the stretch's last move. Recording 9 has one stretch, 36.3-195.4 s; the placement covers 31.23-200.43 s.
- **The fit** (`tools/revisit_fit.py`) already takes several ranges (`--range` more than once; knots form one chain per
  range). It reads only the points inside its ranges, has one gauge knot, one direction for the stations' measurements,
  and a dense solve of about 6 unknowns per knot.
- **The accelerometer windows** exist only for knots that have 2 s of their own chain on either side
  (`force_window_s`), so the first and last 2 s of a range have no window of their own.
- **Earlier decisions that bind:** portions, not the whole walk (`revisit-joint-fit` D21, D23); no field routine beyond
  a short rest at both ends (D21); nothing may name a floor, a wall or one passage axis for the whole walk; the accepted
  schedule, settings and pre-step stay (`rec9\results_fit.md` section 3, item 4); precision before speed, the cost
  reported.
- **Names:** "R25" here is criterion R25 of `revisit-joint-fit`'s design (a portion's joins). The code-review tracker
  has its own R25 (the reflectivity grid's memory); the two are unrelated.

### The readings this design rests on

From `chain\gate_rec9` (the accepted result, 2026-12-04), no new run; scripts and outputs in
`experiments\passages\chain\portions\` (`join_reading`, `rigid_reading`):

| | before the stretch, 14-31.3 s | after the stretch, 200.4-221.5 s |
|---|---|---|
| Walked there | 1.5 m | 3.7 m |
| The accepted fit's move against its start | 2.7 cm | 34.7 cm, along the passage |
| Its rigid turn | 0.32 deg | 0.42 deg |
| Left after the best rigid motion, positions | 0.5 cm rms, 1.2 cm largest | 1.0 cm rms, 4.7 cm largest |
| Left after it, rotations | 0.19 deg median, 0.46 largest | 0.32 deg median, 0.68 largest |

- The stations state a sigma of 0.39 m along at the stretch's end (200.4 s). The fit's 0.32 m between the two sound
  parts is inside it.
- Inside the stretch the accepted fit moved the walk by 34 cm (median) and up to 1.63 m.

Read: the accepted fit treats the sound walk at both ends as rigid pieces within about 1 cm, and it moves the piece
after the stretch as a whole. A portion's fit has to be able to do the second, or recording 9's return would end 0.32 m
from the accepted place.

## Goals / Non-Goals

**Goals:**
- The chain finds the portions itself and says which times each covers, before any fit.
- A portion's fit moves only what is blind; what is sound keeps its shape.
- The joins are continuous by construction and judged by measurement.
- The cost of a fit is bounded by the portion and its surroundings, not by the walk.
- On recording 9 the portion's result holds the limits of D9, fixed here before any run.

**Non-Goals:**
- No change to the stations' placement, the fit's terms, its schedule or its constants.
- No rule without rests: the short rest at both ends stays the allowed routine (D21); with one rest the chain is weaker
  and says so, as today.
- No use of an accepted loop closure's trajectory as the start, and no anchoring of a far part by it. That is stage A's
  design question (A.1), named in D3.
- No splitting of one blind stretch into several fits.
- No C++.

## Decisions

### D1. A portion is the stations' blind stretch with a margin, grouped by place

- **The stretches** are the stations' (`blind_stretches`), unchanged. The stations write them to a file
  (`stretches.csv`: times, direction, weak windows, the placement file), and the chain reads that file. One definition
  serves the stations, the chain and the fit.
- **The margin:** 5 s of the walk on either side of each stretch (`portion_margin_s`), cut at the walk between the rests
  (the chain's present fit range).
  - It must exceed the accelerometer window's half length (2 s), so that every blind knot has its windows on both sides.
    With 5 s, three more seconds of sound walk have complete inertial rows before the join.
  - It is the stations' own margin, so their placement and stated sigma cover the whole range.
- **A sound piece shorter than 10 s** between two ranges (`portion_min_sound_s`) is taken into the range: it is too
  short to be a rigid piece of its own.
- **Grouping:** two stretches are one portion when their walked lines run within 3 m of each other in plan and 1.5 m in
  height over at least a fifth of the shorter one (`same_place_m`, `same_place_height_m`, `same_place_share`), read on
  the fit's start. A portion then has one range per stretch. A wrong grouping costs time, not correctness: stretches
  that share no surface give no pairs between them.
- **Recording 9:** one portion with one range, 31.3-200.4 s (169 s of the 207.5 s fitted today).

Alternatives considered:
- *The loop closure's own weak runs* (12 on recording 9, with gaps of a few windows): the stations already join them,
  and the fit's start and sigma come from the stations.
- *A place smaller than a stretch* (D23's first idea, "the far end with the raised part, 108-152 s"): its joins would
  lie inside the blind walk, where nothing sound holds them.
- *D23's place by sight* (every time whose rays cross the place): on recording 9 every view sees down the corridor, so
  the portion would be the whole walk again. Sight is used for the observers instead (D4).

### D2. What moves: knots inside the ranges, sound parts as rigid pieces

Decided by the user, 2026-12-04: sound parts as rigid pieces that may move (this decision), not the outside fixed.

The walk outside a portion's ranges is cut at the ranges' ends into sound parts. In the portion's fit:

- **Inside a range** the correction is on knots every `knot_s`, with every term as today.
- **A sound part keeps its shape.** It has one rigid motion (six unknowns, a "part knot"), about its node at the join.
  Everything in the part moves with it, including other portions' stretches that lie inside it, as they stand.
- **The reference:** the place and the heading of the first sound part are fixed (the gauge, with today's sigmas). Its
  roll and pitch are held by the accelerometer through the join, as the gauge knot's are today. Where a range starts at
  the beginning of the walk, the gauge is chosen as today.
- **The start's prior** applies to a part knot as to any knot: in the motions the pairs do not hold, the start is
  believed within `stay_sigma_m` and `stay_sigma_deg`, and along the stations' direction only as well as the stations
  state it at the join (`stay_from_stations`).
- **The stations' direction** is the portion's own (from its stretches' rows of `stretches.csv`), not one direction
  fitted to every move of the walk.

Why rigid pieces and not "outside unchanged" (R25 as written): the readings above. In the chain nothing but the blind
stretch ties the walk after it to the walk before it, so holding both would force the stretch's length to the stations'
value at 1 mm, against their own stated 0.39 m. The accepted result moved that piece by 0.32 m.

Why not keep knots in the sound parts: the unknowns and the points would grow with the walk again, and the accepted fit
used that freedom only for about 1 cm.

**R25, amended by this design:** across each join the rotation agrees with the gyro as inside; no step in position or
rotation beyond D3's limit; the surfaces on both sides agree; **a sound part's shape does not change**; its motion is
reported.

### D3. A join is a measurement, and its step has a limit

- **The join:** the last knot of a range and the part knot beside it are tied by a measurement that they move alike at
  the join node, with `join_sigma_m` 0.001 m and `join_sigma_deg` 0.01 deg (the gauge's values). A part between two
  ranges of a portion is tied at both ends.
- **The written trajectory** carries each part with its part knot exactly, so the measurement's residual is the step
  the trajectory would show at the join.
- **The limit:** a step beyond three sigma (3 mm or 0.03 deg, in excess of the start's own step there) means the two
  sides could not be brought together. That portion's result is then not written: its start stands, and the chain says
  which join failed and by how much.
- **What is reported per join and part,** in the fit's log, a `revisit_joins.csv` and the chain's summary:
  - the step at the join;
  - the gyro's disagreement over the 0.5 s spans that straddle the join, against the largest inside the range;
  - the distance between the surfaces seen from either side of the join (pairs across it), against the inside's median;
  - the part's motion: the move at the join, the turn, and the largest move of any node of the part (the turn's lever);
  - the part's own agreement with the accelerometer before and after its motion (a tilt carried into a sound part
    shows here);
  - **a warning** when a part's motion exceeds `part_move_warn_m` 1.0 m or `part_turn_warn_deg` 1.5 deg (about three
    times recording 9's 0.35 m and 0.42 deg). It is a warning, not a refusal: on one corridor no general limit can
    be set.

**Stage A's question, named here and not solved:** a far part that an accepted loop closure ties to the reference has a
placement of its own. Carrying it with the portion would override that. It needs a measurement on the part's motion
with the pose graph's sigma (an anchor in D23's sense). The part knot is where that measurement will attach.

Alternatives considered:
- *A hard equality at the join:* a conflict between the two sides would bend the inside silently. As a measurement it
  shows as a step, and the limit refuses it.
- *Blending a step away over the margin:* it hides the disagreement the report is for.

### D4. Observers: sound views that see the portion's place

- **Which views:** the views of sound parts within 20 s of a join of the portion (`observer_s`), and the views of any
  other time whose position lies within 5 m of the portion's walked line (`observer_m`: a later visit that passes the
  passage's mouth). Both inside the walk between the rests, as today's fit.
- **What they do:** their patches give pairs with the portion's patches, and with observers of another part. Two views
  of the same part give no pair (the part is rigid). An observer moves only with its part knot.
- **Why:** the surfaces on both sides of a join are tied by them, and a carried part is placed against the others by
  what both see (on recording 9: the start of the walk, seen on the way out and on the return).
- **Recording 9:** every view of 14.0-31.3 s and 200.4-220.4 s observes; the fit reads nearly the same points as today.

Alternative considered: every sound view whose returns fall in the place the portion sees. In a room beside a passage
that is every view of the room, so the cost would follow the walk again.

### D5. The schedule and the settings per portion are the accepted ones

Each portion runs the three stages of the accepted schedule (4 updates per level; 12 at the finest level with the
per-knot cap; 30 there with reversal damping), with `stay_from_stations`, the coarse tie and free space off. Nothing is
tuned for portions. A part knot takes the same cap and the same damping as a knot.

### D6. Several portions: the shorter span first, each from the last result

- Portions are fitted one after another, the one whose times span the least first (a passage inside a longer round
  before the round), equal spans in the order of the walk.
- Each fit starts from the trajectory the one before left and writes the whole trajectory.
- A portion whose fit stops (the start too far off, no pairs, a join beyond its limit, too large) keeps its start; the
  chain goes on with the next and names the portion and the reason in the summary. Today a stopped fit stops the chain.

Alternative considered: all portions in one solve. It is the more complete form, but its memory is the sum of all
portions' pairs; the pair rows are what fills the memory today. It is kept in mind for stage A, after D7's numbers.

### D7. The cost: measured first, then a sparse solve by size

- **Measured** on recording 9's saved state, with no result changed: per update at the coarsest and the finest level,
  the time of placing, the patches, the pair search, the confirmed normals, the pair rows, the other sources, the
  solve, the term table and the cost on the same pairs; the peak memory and what holds it.
- **A sparse solve** (`scipy.sparse.linalg`) on the same normal matrix, compared with the dense one: the same update
  within 1e-8 of its size; the time of both; the factor's fill.
- **Proposed rule, decided by the user on those numbers:** dense up to `dense_max_unknowns` (12,000; recording 9 has
  about 6,300, so its result stays bit for bit), sparse above. The covariance at the end follows the same rule.
- **A refusal instead of a crash:** before a portion's fit the chain estimates its memory from the seconds of views it
  will read (recording 9: 7.5 GB for 207.5 s, 0.036 GB per second, times 1.3) and refuses the portion when the free
  memory is less. It keeps the start and says so. `--force-memory` overrides, as today.

### D8. In the chain: an option until the gate

- `--portions` runs steps 1 to 5 as today, then a new step `portions` (the list of portions, written to
  `portions.csv` and the log, with each portion's ranges, parts, observers and estimated memory), then the fit per
  portion (`fit_p<n>_coarse`, `_settle`, the final one), then the cloud and the measures on the last trajectory.
- Without it the chain is unchanged and gives the accepted result bit for bit (the tests of stage C hold).
- The stamps cover the portions' list, so a kept fit made for other portions stops the chain, as other inputs do.
- The whole-walk fit stays as the reference to compare with. The default is the user's decision at the gate.

### D9. The gate on recording 9, its limits fixed before any run

The limits below were confirmed by the user on 2026-12-04, before any portion fit ran. R27's two extra runs are decided
after the gate's numbers.

One run of the chain with `--portions` on recording 9, the odometry, capture and stations kept from `chain\gate_rec9`
(so only the fit, the cloud and the measures are new: about 2 h, 10 GB free). The result is compared with
`chain\gate_rec9`.

| | Accepted (`gate_rec9`) | Limit |
|---|---|---|
| The recess, each pass | out 28.84-29.58 m, back 28.76-29.49 m | each edge within 0.15 m of the accepted one |
| The recess between the passes | edges 0.08 / 0.09 m apart | within 0.13 / 0.11 m (`fit_d29`'s, as stage C) |
| The stairs at 3, 20, 32 m | pass (0.002 / 0.005 / 0.004 m unshifted) | pass on the report card |
| The walls between the passes | 0.3 cm median, 0.8 cm at the 90th percentile | within 0.2 cm of the accepted (as stage C) |
| The report card | 1 of 17 fail (wall angle spread 1.27 deg) | no other check fails; the spread at most 1.3 deg |
| The yardstick along per moment | 157 agree, 4 off, 70 unjudged of 231 | at least 150 agree, at most 6 off |
| The trajectory against the accepted one | — | within 0.20 m outside 50-76 s; inside it reported only (the stretch not held along, D34) |
| The joins (D3) | — | each step within 3 mm and 0.03 deg; the gyro across each join no worse than the largest inside; the surfaces across each join no worse than the inside's median |
| The sound parts' shape | — | relative poses inside each part unchanged within 1e-6 m and 1e-6 deg |
| The part after the stretch | moved 0.35 m along the passage, turned 0.42 deg (0.32 m against the part before) | its move against the part before within 0.10 m and 0.3 deg of the accepted |
| The motion reading | speed at most 1.75 m/s | at most 1.75 m/s (`passage-bridge-placed-first` D4) |

- The limits along (0.15 m) are the user's of `revisit-joint-fit` D27; the ones "as stage C" are those of
  `passage-chain-tool` D6.
- 50-76 s is the stretch without relief: two accepted fits differ there by up to 1 m (D34, accepted by the user).
- A limit missed goes to the user as a number, with no verdict. Then the user's look at the same pictures as at stage
  C's gate (`four_places`, `stairs_sections`, `wall_shape`, `along_moments`).
- **R27, optional, the user's decision:** a second run with the margin at 3 s and at 7 s (the boundary moved by 2 s,
  about 2 h each); the table above must hold for both.

## Risks / Trade-offs

- **[Rigid sound parts lose the last centimetre]** The accepted fit moved single nodes of the sound parts by up to
  4.7 cm against a rigid motion. → The gate's limits are on the map's measures, not on equality; the difference is
  reported per part.
- **[A turn at a join levers over a long part]** 0.3 deg at the join moves a point 100 m further on by 0.5 m. In the
  chain that is what the dead reckoning through the blind stretch gives anyway. → The largest move of any node of a
  part is reported and warned about; the part's agreement with the accelerometer is read before and after; the anchor
  of D3 is stage A's.
- **[Recording 9 tests little of the cost]** Its portion is 81 % of the walk, and the observers bring the rest. → The
  cost per second of portion is measured (D7); the saving shows only on a longer recording, and the summary says so.
- **[One stretch, one corridor]** Grouping, a part between two ranges, and two portions exist only in made-up scenes
  until a cave recording. → Each has its test; the summary names what a recording did not exercise.
- **[The stations place two stretches of one passage separately]** If they leave the two passes further apart than the
  coarsest gate (1.5 m), the fit stops and says so. → Not changed here; recorded as a known limit.
- **[A join limit of 3 mm refuses a good fit]** → The limit is a setting; a refusal names the join and the step, and
  the user decides.
- **[The gate's limits are set after the accepted result was seen]** → They are fixed here, before any portion fit
  runs, and they reuse limits the user has already fixed.

## Open Questions

- Whether the rests' own views should observe (they see the start well, standing still); today the fit leaves them out.
- How one blind stretch too long for one fit is split, if D7's numbers show the need.
- Whether portions become the chain's default: the user, at the gate.
