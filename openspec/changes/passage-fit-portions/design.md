# Design

Revised twice on 2026-12-04:
- after the conclusion reviewer's reading (the "part knot", one rigid motion per sound part as an unknown, was dropped);
- after a second review by Codex (`experiments\passages\codex_portions_design_prompt.md`, `..._answer.md`, its readings
  in `experiments\passages\codex_review\portions_design\`). It found three parts broken, all in what recording 9 does
  not exercise: the tie of a sound room between two ranges, portions fitted one after another when they share a place,
  and the stations' measurements after an earlier portion has moved the start.

The user's direction for this revision (2026-12-04): "i just want that design is robust and precise, in this sense you
have my go". The rule that follows, and that every decision below is held to: **what the chain cannot fit soundly it
leaves at its start, and says so.** What changed is listed at the end.

## Context

See `proposal.md` for the motivation. What shapes the approach:

- **Today's chain** (`tools/passage_chain.py`): rests, IMU copy, odometry, capture, stations, fit, cloud, measures. The
  fit runs on one range, the walk between the rests (14.0-221.5 s on recording 9). The start of the fit is the
  odometry's trajectory with the stations' moves along the passage; the loop closure's own result is not used (on
  recording 9 its pose graph is discarded).
- **The stations already find the blind stretches** from the capture's readings (`blind_stretches`: windows with an
  information ratio below 0.05, axes within 20 degrees of each other, joined over at most 10 s of windows that are not
  weak, at least 5 s). They place each stretch along its own direction, over its own times plus 5 s on either side, and
  carry everything after a stretch with the stretch's last move. Recording 9 has one stretch, 36.3-195.4 s; the
  placement covers 31.23-200.43 s. A passage that bends by more than 20 degrees is several stretches.
- **The fit** (`tools/revisit_fit.py`) takes ranges, reads only the points inside them, and has one gauge knot and a
  dense solve of about 6 unknowns per knot. Three facts of its code bind this design (checked after Codex's reading):
  - **One direction for everything.** `stations_of` takes one direction from all moves between the run and the start;
    `prior_rows` uses it for the steps of the correction across and in height, for the walker's acceleration along,
    for the stations' rows, for the gauge and for the stay.
  - **The stations' rows measure the correction along as zero about the start** (`u . d`, with the placement's sigma).
    They are only right when the start is the stations' own placement of that stretch.
  - **The ends are carried twice, with one node's full rotation.** `carry_outside` in the fit carries with the nearest
    corrected node; `carry_ends` in the chain carries again, from the stations' trajectory, with the first and the last
    fitted node. The saved state cannot tell which start it belongs to.
- **The accelerometer windows** exist only for knots that have 2 s of their own range on either side
  (`force_window_s`), so the first and last 2 s of a range have no window of their own.
- **Earlier decisions that bind:** portions, not the whole walk (`revisit-joint-fit` D21, D23); no field routine beyond
  a short rest at both ends (D21); nothing may name a floor, a wall or one passage axis for the whole walk; the accepted
  schedule, settings and pre-step stay (`rec9\results_fit.md` section 3, item 4); precision before speed, the cost
  reported.
- **Names:** "R25" here is criterion R25 of `revisit-joint-fit`'s design (a portion's joins). The code-review tracker
  has its own R25 (the reflectivity grid's memory); the two are unrelated.

### The readings this design rests on

All from `chain\gate_rec9` (the accepted result, 2026-12-04), no new fit. Scripts and outputs:
`experiments\passages\chain\portions\` (`join_reading`, `rigid_reading`, `handle_reading`) and Codex's
`codex_review\portions_design\portions_readings`.

**1. The accepted fit moved the sound walk at both ends as pieces.**

| | before the stretch, 14-31.3 s | after the stretch, 200.4-221.5 s |
|---|---|---|
| Extent of the walk there (bounding box) | 1.5 m | 3.7 m (9.7 m walked, 1.2 m from end to end) |
| The accepted fit's move against its start | 2.7 cm | 34.7 cm, along the passage |
| Positions left after the best rigid motion | 0.5 cm rms, 1.2 cm largest | 1.0 cm rms, 4.7 cm largest |
| Rotations changed node by node | 0.19 deg median, 0.46 largest | 0.32 deg median, 0.68 largest |

**2. The move of the walk after the stretch is a plain shift.** In steps of 3 s from 200 to 221 s the correction's move
is x +2.9 to +4.3 cm, y +34.1 to +35.1 cm, z +1.1 to +2.9 cm: steady.

**3. The rotations the fit added there are noise, not a turn of the piece** (`handle_reading`):

| The walk beyond carried with | its rotation's spread over 21 possible ends (vertical / tilt) | at 100 m that moves a point by |
|---|---|---|
| one end node (today) | 0.15 / 0.24 deg | 26 / 42 cm |
| the mean of the last 2 s | 0.15 / 0.23 deg | 25 / 41 cm |
| the mean of the last 5 s | 0.10 / 0.19 deg | 18 / 34 cm |
| the mean of the last 10 s | 0.05 / 0.09 deg | 9 / 16 cm |

**4. A shift alone reproduces the accepted walk after the stretch as well as any carry with a rotation.** The accepted
positions up to 221.5 s, carried from a cut, largest difference:

| Cut (the margin it stands for) | one node, full rotation | mean of 5 s, full rotation | mean of 5 s, vertical turn only | mean of 5 s, no turn |
|---|---|---|---|---|
| 200.4 s (5 s) | 6.4 cm | 5.5 cm | 5.5 cm | 5.5 cm |
| 205.4 s (10 s) | 3.4 cm | 2.6 cm | 2.5 cm | 2.5 cm |
| 215.4 s (20 s) | 1.9 cm | 1.4 cm | 1.3 cm | 1.3 cm |

**5. The loop closure's own registration of the walk's end against its start agrees** (Codex's reading of the kept edge
0→106 in the capture, an independent measurement):
- it asks for a move of (+0.112, +1.403, +0.016) m; the stations give (+0.088, +1.077, 0), the fit adds
  (+0.034, +0.315, +0.008): the disagreement in position drops from 32.7 cm to 1.7 cm;
- in rotation the same edge agreed with the start to 0.054 deg, and with the fit to 0.201 deg: the fit made it worse.

**6.** The stations state a sigma of 0.39 m along at the stretch's end (200.4 s); the 0.35 m is inside it. Inside the
stretch the accepted fit moved the walk by 34 cm (median) and up to 1.63 m.

Read:
- A portion's fit has to be able to move the walk after a stretch as a whole, or recording 9's return would end 0.35 m
  from the accepted place.
- What a blind stretch loses is the place along it. The attitude across it was right to 0.05 deg in the start. So the
  walk beyond is moved by a shift, and its attitude is left as the odometry gave it.
- The rotations the fit adds at single nodes of the sound walk must not be carried over a long piece.

## Goals / Non-Goals

**Goals:**
- The chain finds the portions itself and says which times each covers, before any fit.
- A portion is one fit of the accepted kind on one range; nothing in it is a new kind of measurement.
- The walk beyond a portion keeps its shape and its attitude; no step where the fit ends.
- A result is written only when a check on views the fit never saw does not contradict it.
- The cost of a fit is bounded by the portion, not by the walk; a portion too large is refused, not crashed.
- On recording 9 the portion's result holds the limits of D10, fixed here before any run.

**Non-Goals** (each is also in "Recorded weaknesses", with what stage A has to add):
- No tie of a sound piece between two ranges, and no portion with more than one range.
- No common solve over several portions, and no use of the loop closure's accepted edges.
- No grouping by the surfaces the scans actually see.
- No later sound visit of a portion's place inside its fit.
- No splitting of one blind stretch into several fits.
- No change to the stations' placement, the fit's terms, its schedule or its constants.
- No rule without rests: the short rest at both ends stays the allowed routine (D21).
- No C++.

## Decisions

### D1. A portion is one range: the blind stretches of one place, everything between them, and 20 s on either side

- **The stretches** are the stations' (`blind_stretches`), unchanged. The stations write them to `stretches.csv`: per
  stretch its first and last time, the direction they applied (at full precision), the number of weak windows and its
  placement file. The chain and the fit read that file. A recording without a stretch and a stations step that failed
  or left no file are told apart: the first gets no fit and a line that says so, the second stops the chain.
- **The same place:** two stretches belong together when their walked lines run within 3 m of each other in plan and
  1.5 m in height over at least a fifth of the shorter one's path (`same_place_m`, `same_place_height_m`,
  `same_place_share`), read on the fit's start. The share is taken over path length, not over time, so a pause does not
  count as a place.
- **One range per portion:** from the first stretch of the place minus the margin to its last stretch plus the margin.
  What lies between two visits (a room, another passage) is inside the range and is fitted with it.
- **The margin:** 20 s of the walk on either side (`portion_margin_s`), cut at the walk between the rests.
  - It holds the handle of D3 (10 s) and the accelerometer windows at the stretch's ends (2 s).
  - Its views see the stretch's place from the sound side and tie the two sides together.
  - It is a setting; D10 runs recording 9 with 20 s and with 5 s.
- **Ranges that overlap, touch or leave less than 10 s between them are one portion** (`portion_min_sound_s`). So the
  portions of a walk are disjoint in time, each with one range, with sound walk between them. Visits in the order A, B,
  A, B become one portion: what shares evidence is in one solve.
- **A portion is fitted only when its range passes a place twice:** at least a fifth of its stretches' path has another
  part of the range's walk within the same distances, at least 12 s away in time (the fit's `visit_gap_s`). A stretch
  walked once has nothing the revisit fit could use along; fitting it would only add the fit's node-by-node noise. It
  is listed as "one pass: not fitted", and the stations' placement stands.
- **Recording 9:** one portion, 16.3-215.4 s (199 s of the 207.5 s fitted today); its stretch passes its place twice.

What a wrong grouping costs:
- *Grouped though no surface is shared* (parallel galleries with rock between, two levels): a larger range than needed.
  That is the accepted whole-walk fit on a shorter walk, so it costs time and memory, and may be refused for memory.
  It does not cost correctness beyond what the whole-walk fit risks today.
- *Not grouped though the place is shared* (the start leaves the two visits more than 3 m apart, or a wide gallery):
  each stretch is listed as one pass and not fitted, or fitted alone if it passes itself. The two visits stay as the
  start has them. The fit's coarsest gate is 1.5 m, so visits further apart than that are beyond the fit in any case.
  Recorded as a weakness.

Alternatives considered:
- *One range per stretch, the room between as a rigid piece tied by its shape* (the second version's D3): Codex showed
  that the tie's residual does not show a wrong room (it splits between the tie and the passage), and that the sigma
  proposed would refuse the accepted result (a 10 s piece of it reads 10 sigma in rotation). No test on real data
  exists for it.
- *The loop closure's own weak runs* (12 on recording 9): the stations already join them.
- *A place smaller than a stretch* (D23's first idea): its ends would lie inside the blind walk.
- *D23's place by sight* (every time whose rays cross the place): on recording 9 that is the whole walk.

### D2. A portion's fit is the whole-walk fit on its range, with each stretch's own direction

- **Inside the range** the correction is on knots every `knot_s`, with every term, prior and cap as in the whole-walk
  fit. The settings are written out, not inherited: `stay_from_stations=1`, `tie_reach_m=0`, `free_space_round=0`.
- **The schedule** is the accepted one, per portion: 4 updates per level taken whole; 12 at the finest level with
  `local_cap_s=1`; 30 there with reversal damping. Nothing is tuned for portions.
- **The direction is per knot.** A range can hold stretches of several directions (a bend, two passages). Each knot
  takes the direction of the stretch it lies in; a knot outside every stretch takes that of the stretch nearest in
  time. Every use of the direction in the fit follows the knot: the steps across and in height, the walker's
  acceleration along, the stations' rows, the gauge, the stay, the step limits and the jump list.
- **The stations' rows** are those of the portion's stretches (`--stretch`), each along its own stretch's direction.
  Outside the placement's times the stay along takes the sigma of the placement row nearest in time, as today; that is
  now stated, not left to the code.
- **The gauge** is chosen as today (a still moment inside the range, else the first knot).
- **The gyro bias knots and the accelerometer offset** are the portion's own, as they are the whole walk's today.
- **Without `--stretch`** the fit takes its one direction as today, and the whole-walk chain is unchanged bit for bit.
  A range that covers the whole walk with its one stretch named gives the whole-walk fit's result within a stated small
  tolerance, not bit for bit: the direction then comes from the stations' file, not from the moves.

Why the rows stay valid from one portion to the next: D3 carries the walk beyond a portion by a shift without a turn,
and D1 makes the ranges disjoint. So a later portion's start is the stations' own placement of its stretches, shifted
as a whole. Its shape, its directions and what the stations measured are untouched.

### D3. The walk beyond a range is carried by a shift, from the mean of the last 10 s

Decided by the user, 2026-12-04: the walk outside a portion moves as rigid pieces; it is not held fixed. This revision
narrows the rigid motion to a shift (readings 2 to 5).

- **The handle:** the fitted nodes of the last `end_handle_s` (10 s) of the range, and of the first 10 s at its start;
  the margin's length where the margin is shorter. The piece's shift is the mean of the correction's move over the
  handle.
- **No turn is carried.** The piece keeps the attitude the start gave it.
- **The blend:** over the last `end_blend_s` (2 s) of the range the written correction goes evenly in time from the
  fit's own to the piece's (the shift, no turn), and reaches it at the last fitted node. These are the 2 s without an
  accelerometer window of their own. So the pose of the first carried node relative to the last fitted node is the
  start's own: no step in position or attitude, and the gyro across the end reads as in the start.
- **One trajectory.** The fit writes the whole walk, composed. The chain does not carry the ends a second time. The
  saved state, the cloud, the measures and the next portion all read that one trajectory, and the saved state names its
  start (a key of the start's file), its range and its stretches.
- **What is reported per piece** (the fit's log, `revisit_pieces.csv`, the chain's summary):
  - the shift;
  - the turn that was not carried: the mean of the correction's rotation over the handle, about the vertical and in
    tilt, each with its spread, and what the vertical one would move the piece's farthest node by;
  - the pose across each end of the range against the start's (all six components, not sizes);
  - **a warning** when the shift exceeds `piece_move_warn_m` (1.0 m), or when the turn not carried would move the
    farthest node by more than `piece_turn_warn_m` (0.10 m). A warning, not a refusal.

**R25, amended:** the fit ends inside the sound walk; the pose across each end of a range is the start's own; the walk
beyond keeps its shape and attitude and moves by a shift; every piece's shift, and the turn not carried, are reported.

Why not "poses outside do not change" (R25 as written): nothing but the blind stretch ties the walk after it to the
walk before it; holding both would force the stretch's length to the stations' value, against their own stated 0.39 m.

Alternatives considered:
- *One end node with its full rotation* (today's `carry_ends`, the second version): reading 3; and reading 5 says the
  rotation it would carry is not real.
- *The mean turn about the vertical carried too:* 9 cm at 100 m of noise for a turn that reading 5 does not support. If
  a recording shows a real heading error across a stretch, the report's "turn not carried" shows it, and the cure is
  stage A's (the loop closure's edges in a common solve).

### D4. A room between two visits is inside the range

A passage walked in and out with a sound room between is one range (D1): the room is fitted like everything else, by
the accepted method. There is no tie and no sigma to choose. The price is the room's time in the fit's cost: a room
too long for the memory makes the portion too large, and it is refused with its numbers (D8); the stations' placement
stands there. Recorded as a weakness.

### D5. Several portions: in the order of the walk, each from the last result

- Portions are disjoint in time (D1). They are fitted in the order of the walk, each from the trajectory the one before
  left.
- A later portion does not change an earlier one: it shifts the walk beyond its own range as a whole (D3).
- A portion's three stages are published together or not at all. A portion that stops (the start too far off, no
  pairs), is refused (too large, D8) or is contradicted by its witness (D6) keeps its start; the chain goes on with the
  next and names the portion and the reason in the summary. Today a stopped fit stops the chain.
- Each portion's stamp covers the trajectory it started from, its range and stretches, and whether the one before was
  published.

Alternative considered: all portions in one solve with shared ends. It is the complete form, and stage A's design
question.

### D6. The witness: views the fit never saw decide whether a result is published

A fit can agree with itself and still put the walk beyond in the wrong place. The check uses the sound walk just
outside the range, which takes no part in the fit:

- **The witness views:** up to `witness_s` (20 s) of the walk before the range and after it, cut at the rests and at
  the next portion.
- **The reading:** `revisit_fit.py check` on those two pieces, once on the start and once on the result: how far the
  later views lie from the earlier ones (the other visit), per direction, with the number of pairs.
- **Three outcomes:**
  - *not judged*: the two sides share too few surfaces (fewer than the tool's `min_pairs`), as in a passage walked
    through. The result is published and marked "not judged".
  - *supported*: the two sides agree after the fit as well as before, or better.
  - *contradicted*: in some direction they lie further apart after the fit than before, by more than
    `witness_worse_m` (0.03 m). The portion is not published: its start stands, and the summary gives the numbers.
- On recording 9 with the 20 s margin the witness views are short (14.0-16.3 s and 215.4-221.5 s); with the 5 s margin
  they are 14.0-31.3 s and 200.4-221.5 s. Whether they are judged is a number of the gate.

Not a part of this check: two sound visits far from every portion that the portions' shifts move against each other.
That is what the cloud, the measures and the user's look show today, and what the loop closure's edges hold in stage A.

### D7. In the chain: an option until the gate

- `--portions` runs steps 1 to 5 as today, then a step `portions` (the list, written to `portions.csv` and the log:
  each portion's range, stretches, whether it passes a place twice, its estimated memory), then per portion the fit
  (`fit_p<n>_coarse`, `_settle`, the final one) and its witness, then the cloud and the measures on the last published
  trajectory.
- Without it the chain is unchanged and gives the accepted result bit for bit (the tests of stage C hold).
- The whole-walk fit stays as the reference. The default is the user's decision at the gate.

### D8. The cost: measured first; a portion too large is refused before and inside the fit

- **Measured** on recording 9's saved runs, with no result changed: one update at the coarsest level (the original
  start, level 1's first update) and one at the finest (a saved stage boundary and its recorded next update, so the
  result can be compared). Per update: the time of placing, the patches, the pair search, the confirmed normals, the
  pair rows, the other sources, the solve, the term table; the peak memory and what holds it. The covariance at the
  end apart.
- **A sparse solve** (`scipy.sparse.linalg`) on the same normal matrix: the same update within 1e-8 of its size, both
  times, the factor's fill. Pairs tie distant times, so the fill depends on the walk; one recording does not settle it.
- **Proposed rule, decided by the user on those numbers:** dense up to `dense_max_unknowns` (12,000), sparse above.
  Recording 9's whole walk has about 6,300 unknowns and its portion about 6,000: both stay dense. Above the size the
  covariance at the end is not the full inverse (4.6 GB at 12,000 unknowns with its copies) but only the blocks the
  report needs, by solves.
- **Two guards, so that a portion too large is a refusal and not a crash:**
  - before the fit, the chain's estimate from the seconds of views (recording 9: 7.5 GB for 207.5 s, 0.036 GB per
    second, times 1.3) against the free memory;
  - inside the fit, before the pair rows and before the normal matrix are allocated, their size from the actual number
    of pairs and unknowns against the free memory. The fit then stops with the numbers, nothing written.
  `--force-memory` overrides the first, as today.
- **Said openly:** a refusal bounds the memory; it does not make a long stretch fit. This stage does not show that a
  30-minute cave walk is covered.

### D9. Two small measures the gate needs

- `tools/trajectory_seams.py` gets time windows on the chain's clock (the stamps as they are, not seconds from the
  first pose): the largest 3-D distance inside given times and outside them, with the number of nodes compared.
- The motion reading for the gate is taken on the written trajectory. The fit's own reading (before the carry) stays in
  its log: its largest speed of the accepted run, 1.69 m/s, is read across the fit's end, where it mixes fitted and
  start poses.

### D10. The gate on recording 9, its limits fixed before any run

Two runs of the chain with `--portions` on recording 9, about 2 h and 10 GB each, each on the user's go:
- **margin 20 s** (the range 16.3-215.4 s): the result against the accepted one;
- **margin 5 s** (the range 31.3-200.4 s): the same table. This run tests where a fit ends: 21 s of walk after the
  stretch are carried by the shift, and the witness has 17 and 21 s of views.

The odometry and the capture are kept from `chain\gate_rec9`. The stations are run again in the new work folder (they
must write `stretches.csv`); their placement and trajectory must be identical to `gate_rec9`'s before any fit starts.

| | Accepted (`gate_rec9`) | Limit |
|---|---|---|
| The recess, each pass | out 28.84-29.58 m, back 28.76-29.49 m | each edge within 0.15 m of the accepted one |
| The recess between the passes | edges 0.08 / 0.09 m apart | within 0.13 / 0.11 m (`fit_d29`'s, as stage C) |
| The stairs at 3, 20, 32 m | pass (0.002 / 0.005 / 0.004 m unshifted) | pass on the report card |
| The walls between the passes | 0.3 cm median, 0.8 cm at the 90th percentile | within 0.2 cm of the accepted (as stage C) |
| The report card | 17 checks measured, 1 fails (wall angle spread 1.27 deg) | all 17 measured; no other fails; the spread at most 1.5 deg |
| The yardstick along per moment | 157 agree, 4 off, 70 unjudged of 231 | at least 150 agree, at most 6 off; the moments that change class listed |
| The trajectory against the accepted one | n/a | within 0.20 m outside 50-76 s; inside it reported only (D34) |
| The walk after the stretch, 200.4-221.5 s | moved 0.35 m along against its start | within 0.10 m of the accepted trajectory; fitted and carried nodes given apart |
| Where the fit ends | n/a | the pose across each end equals the start's within 1e-9 (m, and the rotation matrix's entries) |
| The turn not carried | n/a | reported; it would move the farthest node by less than 0.10 m |
| The witness | n/a | not contradicted; judged or not is reported |
| The speed of the written trajectory | largest 1.33 m/s (at 172.1 s) | at most 1.75 m/s (`passage-bridge-placed-first` D4) |

- The limits along (0.15 m) are the user's of `revisit-joint-fit` D27; the ones "as stage C" are those of
  `passage-chain-tool` D6. The recess and wall numbers are given to the millimetre, since the recess has only 2 to
  5 cm of room.
- 50-76 s is the stretch without relief: two accepted fits differ there by up to 1 m (D34, accepted by the user). The
  0.20 m outside it is a tolerance for reproducing the accepted result, not a measured run-to-run spread: the accepted
  gate run itself lies 0.32 m from the earlier `fit_d29` outside 50-76 s.
- A limit missed goes to the user as a number, with no verdict. Then the user's look at the same pictures as at stage
  C's gate (`four_places`, `stairs_sections`, `wall_shape`, `along_moments`).
- **What this gate does not show:** more than one portion, a range with two directions, a room between two visits, a
  refusal for memory, a contradicted witness. Those exist only in made-up scenes until a second recording.

## Risks / Trade-offs

- **[A real heading error across a blind stretch is not carried to the walk beyond]** The shift has no turn. → The turn
  not carried is reported with what it would move; recording 9 supports no turn (reading 5); the cure is stage A's.
- **[The blend changes the last 2 s of the fitted walk]** By the difference between the fit's own correction there and
  the piece's: about 1 to 2 cm and 0.2 deg on recording 9. → Those 2 s have no accelerometer window of their own; the
  size is reported per end.
- **[Recording 9 tests little of the cost and of several portions]** Its portion is 96 % of the walk. → The 5 s run
  tests the end; the cost per second is measured; the summary names what a recording did not exercise.
- **[The witness can be short or blind]** A passage walked through has no common surfaces on its two sides. → "Not
  judged" is an outcome of its own and is printed beside the result; it is never counted as support.
- **[The grouping is by the walked lines]** → Wrong on the generous side costs time; a miss leaves the start. Both are
  in D1; seen surfaces are stage A's.
- **[A room between two visits can make a portion too large]** → Refused with its numbers; recorded.
- **[The stations place two stretches of one place separately]** If they leave the two visits further apart than the
  coarsest gate (1.5 m), the fit stops and says so. → Not changed here; recorded.
- **[The gate's limits are set after the accepted result was seen]** → They are fixed here, before any portion fit
  runs, and they reuse limits the user has already fixed.

## Recorded weaknesses, and what stage A has to add

| What the Python stage does not do | What happens meanwhile | Stage A |
|---|---|---|
| A common solve over portions, with the loop closure's accepted edges | Portions are disjoint and fitted in order; a walk that closes a loop is not held closed by the fit | Shared ends and the edges in one system |
| Grouping by the surfaces the scans see | By the walked lines (3 m, 1.5 m) | Surfaces seen from both visits, with a margin over other matches |
| A later sound visit of a portion's place inside its fit | A stretch walked once is not fitted | Bounded observations from sound views |
| A room too long for one fit between two visits | The portion is refused; the stations' placement stands | The room as shared ends, not as fitted knots |
| One blind stretch too long for one fit | Refused | A split with shared ends |
| A real turn across a stretch carried to the walk beyond | Reported, not carried | The edges hold the heading |
| A passage that is blind along the vertical (a shaft) | The stations' direction is level; such a stretch is not supported | A direction in three dimensions |
| The agreement of two sound visits far from every portion | The cloud, the measures, the user's look | The loop closure |

## Earlier requirements: what this design replaces, and what stays open

| Earlier | Here |
|---|---|
| R25: poses outside a portion do not change | Replaced (the user, 2026-12-04): the walk beyond moves as a whole; narrowed here to a shift |
| R25: the gyro agrees across a join | Kept in another form: the pose across each end is the start's own (D3) |
| R25: the surfaces agree across a join | Replaced by the witness (D6), on views outside the fit |
| D23: sound views and anchors as measurements in the fit | Not built: the margin's views are fitted as today; the witness uses sound views outside the fit |
| D23: a failed boundary is grown or reported | Reported (a contradicted witness, a warning); not grown |
| R27: the boundary moved by 2 s, the grid by half a cell, the prior on and negligible | Not run here. The 5 s and 20 s margins answer how far the fit reaches, which is another question. Open |
| D27: the floor per stretch, the stairs' coverage, the tilt over 5 s | Not repeated: the gate uses stage C's measures. Open for the next recording |
| `results_fit.md` task 3.1, parts 2-4: the loop-closed start, Livox 3 and 4, a passage that is not straight | Stage A (A.1, A.4, A.5) |

The user confirms this table together with D10's limits (task 5.1).

## Open Questions

- Whether portions become the chain's default: the user, at the gate.
- The sparse rule of D8: the user, on its numbers.

## What the reviews changed (2026-12-04)

- **First review:** the "part knot", the observers, the join tied at 1 mm and "bit for bit" for the reference part
  were dropped; the margin went from 5 s to 20 s and is fitted as today.
- **Second review (Codex):**
  - the tie of a sound piece between two ranges is gone: one range per portion, the room inside it (D1, D4);
  - portions are disjoint and are not fitted against each other; what shares a place is one portion (D1, D5);
  - the direction is per knot and per stretch, and the stations' rows stay valid because the carry is a shift (D2);
  - the walk beyond is carried by a shift from the mean of 10 s, with no turn, and written once (D3);
  - a held-out check decides whether a result is published (D6);
  - a stretch walked once is not fitted (D1);
  - the memory is guarded twice, and the covariance at the end is bounded (D8);
  - the gate has a second run with the 5 s margin; the speed is read on the written trajectory; the end's pose is
    compared in full (D9, D10);
  - what is put off, and what earlier requirement is replaced, is written down (the two tables above).
