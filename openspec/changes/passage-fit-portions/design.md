# Design

Revised 2026-12-04 after the conclusion reviewer's reading. The first version gave every sound part one rigid motion as
an unknown of the fit ("part knot"). The review showed that this does not fit the fit's code (a view's rotation is about
its own sensor; the start's prior and the held directions are per knot), that the accepted fit is rigid there in
position only, and that a join tied at 1 mm could not be shown to refuse. D2 to D4 and D9 are rewritten; what changed is
listed at the end.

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
  and a dense solve of about 6 unknowns per knot. Nodes outside the ranges are carried with the nearest fitted node, so a
  piece between two ranges would be cut in its middle.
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
| Positions left after the best rigid motion | 0.5 cm rms, 1.2 cm largest | 1.0 cm rms, 4.7 cm largest |
| Rotations changed node by node | 0.19 deg median, 0.46 largest | 0.32 deg median, 0.68 largest |

- **In position** the accepted fit moved the sound walk at both ends as rigid pieces within about 1 cm, and the piece
  after the stretch as a whole by 0.32 m against the piece before.
- **In rotation it did not:** the attitudes changed node by node by 0.2-0.3 degrees (median), with a different axis at
  each node. A rigid piece cannot do that. (The pieces' "rigid turn" from the positions, 0.32 and 0.42 degrees, is not a
  reliable number: the pieces are short and nearly straight.)
- **The 0.35 m has independent support:** the loop closure registered the end of the walk against its start with a
  correction of 1.40 m (`capture.log`), the stations moved the end by 1.08 m, and the fit added 0.35 m; the report
  card's end-pose check passes with it. The direction of the 1.40 m was not compared.
- The stations state a sigma of 0.39 m along at the stretch's end (200.4 s); the 0.32 m is inside it.
- Inside the stretch the accepted fit moved the walk by 34 cm (median) and up to 1.63 m.

Read: a portion's fit has to be able to move the walk after a stretch as a whole, or recording 9's return would end
0.32 m from the accepted place. And the sound walk close to a stretch is not left alone by the accepted fit: it is
re-leveled node by node.

## Goals / Non-Goals

**Goals:**
- The chain finds the portions itself and says which times each covers, before any fit.
- A portion's fit reaches a stated time into the sound walk and no further; beyond it the walk keeps its shape.
- No step in the written trajectory where the fit ends.
- The cost of a fit is bounded by the portion, not by the walk.
- On recording 9 the portion's result holds the limits of D9, fixed here before any run.

**Non-Goals:**
- No change to the stations' placement, the fit's terms, its schedule or its constants.
- No rule without rests: the short rest at both ends stays the allowed routine (D21); with one rest the chain is weaker
  and says so, as today.
- No use of an accepted loop closure's trajectory as the start, and no anchoring of a far piece by it. That is stage A's
  design question (A.1), named in D3.
- No splitting of one blind stretch into several fits.
- A later sound visit that passes a portion's place does not take part in its fit (recorded as a limit).
- R27's two other variations (the voxel grid shifted by half a cell; the start's prior on and negligible) belong to the
  fit itself and are not repeated here. Only the boundary's variation is (D9).
- No C++.

## Decisions

### D1. A portion is the stations' blind stretch with 20 s of the sound walk on either side

- **The stretches** are the stations' (`blind_stretches`), unchanged. The stations write them to a file
  (`stretches.csv`: times, direction, weak windows, the placement file), and the chain reads that file. One definition
  serves the stations, the chain and the fit.
- **The margin:** 20 s of the walk on either side of each stretch (`portion_margin_s`), cut at the walk between the
  rests (the chain's present fit range). The margin is fitted with the stretch, exactly as the whole-walk fit fits it.
  - It must exceed the accelerometer window's half length (2 s), so that every blind knot has its windows on both
    sides.
  - Its views see the stretch's place from the sound side. They tie the two sides together, and on an out-and-back walk
    they tie the walk after the stretch to the walk before it (on recording 9: the start of the corridor, seen on the
    way out and on the return).
  - Why 20 s: at a walking pace it is 10 to 20 m of sound walk, enough to see the passage's mouth from several places.
    It is a setting; D9 varies it.
- **Ranges that touch are one range.** A sound piece shorter than 10 s between two ranges (`portion_min_sound_s`) is
  taken into the range. So two stretches less than 50 s apart share one range.
- **Grouping:** two stretches are one portion when their walked lines run within 3 m of each other in plan and 1.5 m in
  height over at least a fifth of the shorter one (`same_place_m`, `same_place_height_m`, `same_place_share`), read on
  the fit's start. A portion then has one range per stretch. A wrong grouping costs time, not correctness: stretches
  that share no surface give no pairs between them.
- **Recording 9:** one portion with one range, 16.3-215.4 s: 199 s of the 207.5 s fitted today.

Alternatives considered:
- *The loop closure's own weak runs* (12 on recording 9, with gaps of a few windows): the stations already join them,
  and the fit's start and sigma come from the stations.
- *A place smaller than a stretch* (D23's first idea, "the far end with the raised part, 108-152 s"): its ends would
  lie inside the blind walk, where nothing sound holds them.
- *D23's place by sight* (every time whose rays cross the place): on recording 9 every view sees down the corridor, so
  the portion would be the whole walk.
- *A margin of 5 s with the sound walk beyond it as rigid pieces inside the fit* (this design's first version): see the
  note at the top.

### D2. What moves: the ranges are fitted as today, the walk beyond is carried rigidly

Decided by the user, 2026-12-04: the walk outside a portion moves as rigid pieces; it is not held fixed.

- **Inside a range** the correction is on knots every `knot_s`, with every term, prior and cap as in the whole-walk fit.
  Nothing in the fit's terms is new.
- **The gauge** is chosen as today (a still moment inside the ranges, else the first knot). With stations it holds the
  place across the passage, the height and the heading; along the passage the stations' rows hold the place.
- **A piece before the first range or after the last** is carried rigidly with the range's end knot, as the chain does
  today at 14.0 and 221.5 s. Its shape does not change.
- **A piece between two ranges** is the subject of D3.
- **The stations' direction and rows** are the portion's own (its stretches' rows of `stretches.csv` and their
  placement files), not one direction fitted to every move of the walk.

**R25, amended by this design:** the fit ends inside the sound walk; no step in position or rotation where it ends; a
piece beyond a range keeps its shape and moves as a whole; a piece between two ranges bends by no more than D3 allows;
every piece's motion is reported.

Why not "poses outside do not change" (R25 as written): the readings above. In the chain nothing but the blind stretch
ties the walk after it to the walk before it; holding both would force the stretch's length to the stations' value,
against their own stated 0.39 m. The accepted result moved that piece by 0.32 m.

### D3. A sound piece between two ranges: tied with its own uncertainty, and limited

A passage walked out and back with a sound room between gives two ranges and the room as a piece between them. Both
ranges' ends meet the same piece, so its shape is a measurement between them.

- **The tie:** the last knot of the range before the piece and the first knot of the range after it are tied by the
  piece's shape in the start: the relative pose of its two end nodes. Its sigma grows with the piece's duration:
  `piece_sigma_m_sqrt_s` 0.005 m and `piece_sigma_deg_sqrt_s` 0.02 deg per root second (a room of 60 s: 3.9 cm and
  0.15 deg). These are what the sound walk's own shape is believed to; recording 9 gives 1.0 cm over 21 s for the
  position, and the gyro's noise is 0.0224 deg per root second. Provisional: one recording.
- **The written trajectory:** the piece is carried rigidly with the knot before it, and the tie's residual (what is
  left at the knot after it) is spread evenly in time over the piece. So there is no step at either end, and the piece
  bends by at most the residual.
- **The limit:** a residual beyond three sigma means the two passes of the passage cannot agree while the piece keeps
  its shape. That portion's result is then not written: its start stands, and the chain names the piece and the
  residual.
- **What is reported per piece,** in the fit's log, `revisit_pieces.csv` and the chain's summary:
  - the motion of the piece at its join: the move, the turn, and the largest move of any of its nodes (the turn's
    lever);
  - for a piece between two ranges: the tie's residual in metres, degrees and sigmas;
  - the step of the written trajectory at each end of every range, against the start's own step there (it must be
    zero within rounding);
  - **a warning** when a piece's motion exceeds `piece_move_warn_m` 1.0 m or `piece_turn_warn_deg` 1.5 deg, or when its
    lever moves a node by more than 1.0 m. A warning, not a refusal: on one corridor no general limit can be set.

**Stage A's question, named here and not solved:** a far piece that an accepted loop closure ties to the rest of the
walk has a placement of its own. Carrying it with the portion's end would override that. It needs a measurement on the
piece's motion with the pose graph's sigma (an anchor in D23's sense), of the same kind as the tie above.

Alternatives considered:
- *A tie at 1 mm:* the pairs outweigh it or bend around it; a real conflict would not show as a residual.
- *The piece carried with the nearest fitted node* (today's code): a step in the middle of the room.

### D4. The schedule and the settings per portion are the accepted ones

Each portion runs the three stages of the accepted schedule (4 updates per level; 12 at the finest level with the
per-knot cap; 30 there with reversal damping), with `stay_from_stations`, the coarse tie and free space off. Nothing is
tuned for portions.

### D5. Several portions: the shorter span first, each from the last result

- Portions are fitted one after another, the one whose times span the least first (a passage inside a longer round
  before the round), equal spans in the order of the walk.
- Each fit starts from the trajectory the one before left and writes the whole trajectory. A piece that contains
  another portion's stretch is carried with that stretch as it stands.
- A portion whose fit stops (the start too far off, no pairs, a piece beyond its limit, too large) keeps its start; the
  chain goes on with the next and names the portion and the reason in the summary. Today a stopped fit stops the chain.

Alternative considered: all portions in one solve. It is the more complete form, but its memory is the sum of all
portions' pairs; the pair rows are what fills the memory today. It is kept in mind for stage A, after D6's numbers.

### D6. The cost: measured first, then a sparse solve by size

- **Measured** on recording 9's saved state, with no result changed: per update at the coarsest and the finest level,
  the time of placing, the patches, the pair search, the confirmed normals, the pair rows, the other sources, the
  solve, the term table and the cost on the same pairs; the peak memory and what holds it.
- **A sparse solve** (`scipy.sparse.linalg`) on the same normal matrix, compared with the dense one: the same update
  within 1e-8 of its size; the time of both; the factor's fill.
- **Proposed rule, decided by the user on those numbers:** dense up to `dense_max_unknowns` (12,000), sparse above. The
  whole-walk fit of recording 9 has about 6,300 unknowns and its portion about 6,000, so both stay on the dense solve
  and the whole-walk result stays bit for bit. The covariance at the end follows the same rule.
- **A refusal instead of a crash:** before a portion's fit the chain estimates its memory from the seconds of views it
  will read (recording 9: 7.5 GB for 207.5 s, 0.036 GB per second, times 1.3) and refuses the portion when the free
  memory is less. It keeps the start and says so. `--force-memory` overrides, as today.

### D7. In the chain: an option until the gate

- `--portions` runs steps 1 to 5 as today, then a new step `portions` (the list of portions, written to
  `portions.csv` and the log, with each portion's ranges, pieces and estimated memory), then the fit per portion
  (`fit_p<n>_coarse`, `_settle`, the final one), then the cloud and the measures on the last trajectory.
- Without it the chain is unchanged and gives the accepted result bit for bit (the tests of stage C hold).
- The stamps cover the portions' list, so a kept fit made for other portions stops the chain, as other inputs do.
- The whole-walk fit stays as the reference to compare with. The default is the user's decision at the gate.

### D8. Two small measures the gate needs

- `tools/trajectory_seams.py` gets time windows: the largest difference inside given times, and outside given times.
  Today it prints only the overall largest, so "within 0.20 m outside 50-76 s" could not be read.
- The pieces' report of D3 gives the motion of each carried piece; nothing else is needed for the gate's rows.

### D9. The gate on recording 9, its limits fixed before any run

First confirmed by the user on 2026-12-04; revised the same day after the review (the rows marked "revised"), to be
confirmed again before the run.

One run of the chain with `--portions` on recording 9, the odometry, capture and stations kept from `chain\gate_rec9`
(so only the fit, the cloud and the measures are new: about 2 h, 10 GB free). The result is compared with
`chain\gate_rec9`.

| | Accepted (`gate_rec9`) | Limit |
|---|---|---|
| The recess, each pass | out 28.84-29.58 m, back 28.76-29.49 m | each edge within 0.15 m of the accepted one |
| The recess between the passes | edges 0.08 / 0.09 m apart | within 0.13 / 0.11 m (`fit_d29`'s, as stage C) |
| The stairs at 3, 20, 32 m | pass (0.002 / 0.005 / 0.004 m unshifted) | pass on the report card |
| The walls between the passes | 0.3 cm median, 0.8 cm at the 90th percentile | within 0.2 cm of the accepted (as stage C) |
| The report card (revised) | 1 of 17 fail (wall angle spread 1.27 deg; 1.12-1.27 over the accepted results) | no other check fails; the spread at most 1.5 deg |
| The yardstick along per moment | 157 agree, 4 off, 70 unjudged of 231 | at least 150 agree, at most 6 off |
| The trajectory against the accepted one | — | within 0.20 m outside 50-76 s; inside it reported only (the stretch not held along, D34) |
| The walk after the stretch, 200.4-221.5 s (revised) | moved 0.35 m along the passage against its start | within 0.10 m of the accepted trajectory there |
| Where the fit ends, 16.3 and 215.4 s (revised) | — | the written trajectory's step equals the start's own within 1e-6 m and 1e-6 deg |
| The motion reading | largest speed 1.69 m/s (at the range's end) | at most 1.75 m/s (`passage-bridge-placed-first` D4) |

- The limits along (0.15 m) are the user's of `revisit-joint-fit` D27; the ones "as stage C" are those of
  `passage-chain-tool` D6.
- 50-76 s is the stretch without relief: two accepted fits differ there by up to 1 m (D34, accepted by the user).
- Dropped from the first version: a limit on a piece's turn (it cannot be read reliably on pieces this short), and the
  gyro and the surfaces across a join (the fit now ends inside the sound walk, where neither is a separate question).
- A limit missed goes to the user as a number, with no verdict. Then the user's look at the same pictures as at stage
  C's gate (`four_places`, `stairs_sections`, `wall_shape`, `along_moments`).
- **What this gate does not show:** recording 9's portion is 96 % of the fitted walk, so the run says little about
  where a fit ends. That is shown by the made-up scenes, and by the next line.
- **The boundary varied (R27), the user's decision after the gate's numbers:** the run again with the margin at 5 s
  (the range 31.3-200.4 s, so the walk after the stretch is carried with one knot) and at 10 s, about 2 h each; the
  table must hold for both.

## Risks / Trade-offs

- **[A turn at a range's end levers over a long piece]** 0.3 deg there moves a point 100 m further on by 0.5 m, and the
  accepted fit changes single attitudes by 0.2-0.5 deg. In the chain that is what the dead reckoning through the blind
  stretch gives anyway. → The largest move of any node of a piece is reported and warned about; the anchor of D3 is
  stage A's.
- **[Recording 9 tests little of the cost and of the ends]** Its portion is 96 % of the walk. → The cost per second of
  portion is measured (D6); the boundary is varied (D9); the saving shows only on a longer recording, and the summary
  says so.
- **[One stretch, one corridor]** Grouping, a piece between two ranges, and two portions exist only in made-up scenes
  until a cave recording. → Each has its test; the summary names what a recording did not exercise.
- **[The piece's sigma is set from one recording]** Too small refuses a good fit, too large lets a room bend. → It is a
  setting; a refusal names the piece and the residual in sigmas, and the user decides.
- **[The stations place two stretches of one passage separately]** If they leave the two passes further apart than the
  coarsest gate (1.5 m), the fit stops and says so. → Not changed here; recorded as a known limit.
- **[The margin lets the fit bend sound walk]** → It does so today over the whole walk, by about 1 cm in position; the
  margin is a setting and is varied at the gate.
- **[The gate's limits are set after the accepted result was seen]** → They are fixed here, before any portion fit
  runs, and they reuse limits the user has already fixed.

## Open Questions

- How one blind stretch too long for one fit is split, if D6's numbers show the need.
- Whether portions become the chain's default: the user, at the gate.

## What the review changed (2026-12-04)

- **Dropped:** the "part knot" (one rigid motion per sound part as an unknown), the observers as a separate kind of
  view, the join tied at 1 mm, the reference part held "bit for bit".
- **Instead:** the margin is 20 s and is fitted as the whole-walk fit fits it (D1); the walk beyond is carried with the
  range's end knot as today (D2); only a piece between two ranges needs something new, a tie with a stated sigma (D3).
- **The gate:** three rows revised, three dropped (D9); the seams tool gets time windows (D8).
- **Said openly:** the accepted fit is rigid in the sound walk in position only; recording 9's gate says little about
  where a fit ends.
