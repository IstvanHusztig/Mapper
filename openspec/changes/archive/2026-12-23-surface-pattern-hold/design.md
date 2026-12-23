# Design

## Context

**Measured** (2026-12-20; prototype `walls.py` and its outputs `fo.txt`, `l3.txt`, `l4.txt`, `e3.txt`, `e4.txt`,
`e9.txt`, `l3f.txt`, `l4f.txt`, `r9a-c.txt`; cells of 10 cm in space, a cell's mean raw reflectivity minus the mean of
the occupied cells in the 7 x 7 x 7 around it; a scan of 0.4 s against the 2.9 s before it; a planted shift of up to
0.3 m per axis; search 0.5 m; error along travel / sideways / up, median):

| recording, section | surfaces | answers counted | error [cm] | wrong by > 10 cm, or within 5 cm along |
|---|---|---|---|---|
| forest 300-380 s | sensor height +-0.6 m (trunks, bushes) | clear 25 of 38 | 1.2 / 1.2 / 1.1 | 1 |
| forest 300-380 s | floor | clear 31 of 38 | 0.8 / 0.7 / 1.1 | 0 |
| forest 300-380 s | all | clear 30 of 38 | 0.6 / 1.0 / 0.9 | 0 |
| forest, values shuffled | sensor height | clear 1 of 38 | 32 / 35 / 17 | 1 |
| Livox 3 60-140 s | sensor height (walls) | clear 12 of 35 | 5.2 / 3.9 / 2.1 | 4 |
| Livox 3 60-140 s | all | clear 8 of 35 | 1.4 / 1.0 / 0.9 | 0 |
| Livox 4 60-140 s | sensor height (walls) | clear 11 of 33 | 3.8 / 1.7 / 3.0 | 6 |
| Livox 4 60-140 s | all | clear 7 of 33 | 3.9 / 1.4 / 1.4 | 2 |
| Livox 3 60-120 s | all | peak >= 0.35: 13 of 16 | 1.3 / 1.2 / 1.1 | within 5 cm along: 11 |
| Livox 4 60-120 s | all | peak >= 0.35: 15 of 18 | 2.2 / 1.8 / 1.2 | within 5 cm along: 11 |
| recording 9 100-205 s | all | peak >= 0.35: 33 of 43 | 4.4 / 1.3 / 1.2 | within 5 cm along: 19 |
| Livox 4 60-120 s | all | peak 0.15-0.35: 3 of 18 | 17.6 / 7.4 / 9.1 | within 5 cm along: 0 |
| recording 9 100-205 s | all | peak 0.15-0.35: 10 of 43 | 18.5 / 3.1 / 1.7 | within 5 cm along: 4 |

What these tests are, and are not:

- The scan and its reference are placed by the same saved trajectory, and only a rigid shift is planted. The test has
  no error of the trajectory itself, no turn, and no wrong shape of the scan. Scans slower than 0.15 m in 0.4 s were
  left out.
- 16 to 43 answers per row. Too few for a statement about rare wrong answers.
- The rows "peak >= 0.35" include answers at the edge of the search (the output's heading says they do not).
- Recording 9, sensor-height surfaces only: "second 0.00". Away from the peak fewer than 400 common cells were left,
  so the clear test compared the peak against nothing: 11 "clear", 7 of them wrong by over 10 cm.
- 5 cm cells (`l3f.txt`, `l4f.txt`): fewer clear (0 of 13 and 3 of 15, all surfaces). But the search stays 5 cells
  unless it was set otherwise, which is 0.25 m against shifts planted up to 0.3 m, and the sections are shorter. Where
  it was clear on Livox 4 the error was smaller (0.8 / 0.5 / 0.2 cm, 3 answers). So "5 cm is no better" is not shown;
  it is not tested fairly yet.
- Livox 4's saved result has no `raw_intensity` field; `intensity` was used. Whether that is the raw value is checked
  before the next measurement.
- On the forest every surface together is as good as the floor alone, not better (30 against 31 of 38). The gain of
  "all" shows in the buildings.

**Read from the floor version's logs** (`experiments/odometry_check/stop_rule/forest/gp.log`, `gp_full.log`):

- The shift at the guess, clear matches: weak section (windows 63-230) median 4.5 cm, 99 % under 0.22 m, largest
  0.31 m; whole forest run median 1.2 cm, 99 % under 0.15 m, largest 0.50 m. A search of 0.5 m is too tight.
- The shift read again at the result is a median 96 % of the shift at the guess (10 % of the windows: under 75 %).
  The hold moves a window by a few per cent of what it measured.
- Whole forest: a clear match in 1570 of 1763 measured windows. Of the 193 others, 172 had no shift with 600 common
  floor cells, and 21 had a peak below 0.35.

**What the code offers:** the floor version's places in the loop (`measure_ground_pattern` in `prepare_window`,
`keep_ground_reference` in `finish_window` and `rebuild_window_loop`), its term beside the origin fix
(`add_ground_pattern_hold`), its values in `WindowNoiseModel`, its source in the per-term table and `--term-scale`.
The NDT term's two parts are separate rows of the per-term table (`ndt_normal`, `ndt_in_plane`).

**Constraints:** off by default and bit-identical when off; a weight is a claim about an error; no assumption about a
place's shape or size (no cave recording exists; recording 9 is a passage, not a cave); nothing fitted to one sensor
unit; hand-held; precision before speed, the time cost reported.

## Goals / Non-Goals

**Goals:**
- Every surface with a pattern holds the window, in every direction the pattern measures, also up and down.
- The measurement states its own uncertainty per direction. No yes/no limit decides whether it counts.
- A place without pattern changes nothing.

**Non-Goals:**
- A slow drift. The reference is the last 3 s of dMapper's own placement, so the hold measures the speed, not the
  place. The forest's 1.9 m of height over 387 m stays the loop closure's (`loop-height-drift`).
- The NDT term's in-plane part (D6). The loop closure between two visits.

## Decisions

### D1 A search over shifts, read as a whole; no term per point (the recommendation)

Three candidates were weighed.

**(a) Search, then read the score surface.** The correlation is computed for every shift in a box. The surface says
where the best fit is, how fast the fit falls off in each direction, whether there is a second place as good, and how
far the peak stands above chance.
- For: it sees the whole box, so a guess 0.3-0.5 m off (measured) is found. A doubled or broad peak is visible and
  widens the claim. Chance has a known level, taken from the same surface. One measurement per window at the guess:
  the term stays linear, replay stays simple. The floor version's places in the code are reused.
- Against: many shifts (cost, D9). Precision limited by the cell (measured 0.6-1.3 cm where the pattern is good). It
  finds a shift only, no turn.

**(b) A photometric term per cell**, with the pattern's gradient and the pose Jacobian, like the NDT term.
- For: no search. Information per direction comes with the Jacobians. Every node is held, turns included.
- Against, each with what is measured:
  - *The basin.* A gradient is valid within about the pattern's own grain, one or two cells. In the forest's weak
    section one window in ten had a shift above 0.15 m at the guess, the largest 0.31 m. Those are the windows this
    change exists for.
  - *Noisy gradients claim information.* A cell holds about two points. The gradient of such a picture is mostly
    noise, and noise in a Jacobian adds weight (J^T J grows). This is the illness the NDT's in-plane part already
    has: in a blind direction it claims 0.09-0.2 mm and pulls the wrong way (`docs/regions/lidar-matching.md`, open
    question). A second term of that kind is the wrong medicine.
  - *It cannot see a second peak.* It settles in the nearest one, silently.
  - It is evaluated at every iteration and every node: more code in the solve, and more cost there.

**(c) Both: search, then refine with (b).** Right only if the lattice's precision turns out to be what limits the
map. Today the errors to remove are metres (R73); the search gives centimetres. It doubles the code for a gain not
shown to be needed.

**Decision: (a).** (c) stays the named next step if falsifier 2 below is met.

**What would prove this wrong:**
1. *The surface cannot tell how sure it is.* Gate P1 fails: with one set of constants for all recordings, answers
   wrong by many claimed sigmas stay above 3 %. Then no reading of this surface gives a weight, and the measurement
   stays a reading for the report only.
2. *The lattice is too coarse.* The honest sigma stays at 3 cm or more where the pattern is good, and the replays show
   the hold losing against the other terms because of it. Then (c).
3. *The error is a bias, not scatter.* Gate P4 fails with raw and with normalized values: a pattern that travels with
   the sensor (range, angle, a wet surface's shine). No form of the method works then without a model of the response.
4. *Errors add up through the shared reference.* P1 passes and the chain test P5 fails. Then the reference must be
   built differently; the estimator is not the problem.
5. *The search was not needed.* The peak's half-width is above the largest guess error on every recording. Then (b)
   would have had its basin, and its cost and precision are weighed again. The prototype reports the half-width.

### D2 The picture: cells in space, every point within range

All of the window's points within `surface_pattern_max_range_m` (10) of their node, placed with the window's poses.
Cells of `surface_pattern_cell_m` (0.10) on the world's lattice. A cell's value: the mean recorded reflectivity of its
points minus the mean of the occupied cells in the 7 x 7 x 7 around it. No surface is found or named: a rock face and a
bush are cells like a wall. The floor is part of it.

The grid is cut 12.8 m around the window's middle in all three directions; what lies beyond takes no part.

Cell size: 10 cm as measured. 5 cm is tested fairly in the prototype (same search range in metres, same sections);
the size that passes the gates with the lower error is taken.

**Points near the scanner are left out** (the user, 2026-12-22): nothing nearer than `surface_pattern_min_range_m` (1.7).
The Mid-360S reports everything under 1.55-1.65 m about five times too dark (forest and Livox 4, the fitted response's
tables); the edge of that zone moves along with the scanner and was matched as a pattern. Recording 9's blind stretch:
answers over 10 cm off 52 % -> 15 %. The distance belongs to the sensor, so it is a setting.

### D3 From correlation to likelihood: how high is chance

For every shift `d` in the box: `rho(d)`, the normalized correlation over the cells both pictures have, and `n(d)`,
their count.

- If the two pictures were unrelated, `n rho^2 / V` would scatter like a chi-square of one degree, where `V` says how
  many cells count as one independent value (neighbouring cells are alike; the local mean ties them too).
- `V` is read from the same surface: most shifts in the box are wrong shifts, so
  `V = median over the box of n(d) rho(d)^2 / 0.455`. No constant, nothing per sensor. A broad or repeating pattern
  raises `V` by itself and so widens the claim. (A second estimate from the pictures' own autocorrelations is computed
  in the prototype as a cross-check.)
- `L(d) = n(d) / (2 V) * -ln(1 - rho+(d)^2)`, with `rho+ = max(rho, 0)`: how much better "the window is the reference
  moved by d" explains the values than "they are unrelated".

No smallest count of common cells: a shift with few common cells has a small `L` by itself.

Rough check against the measured split (the value of `V` is a guess, about 20): 2 500 common cells and a peak of 0.25
give `L` = 4; 0.35 gives 8; 0.5 gives 18. Chance alone reaches about 6-7 somewhere in a box of some thousand shifts.
That is where the prototype found the line between poor and good answers (0.35). The honest quantity is `L` against
chance, not the peak's height.

### D4 From likelihood to a place and its information: three parts, none a switch

1. **Where.** The best shift, moved to a part of a cell by a quadratic through `L` at its 26 neighbours.
2. **How sure, per direction.** A covariance of three parts:
   - *within the best cell:* the inverse curvature of that quadratic, at most the cell's own spread (cell^2 / 12 per
     axis);
   - *between cells:* the spread of `exp(L)` over the whole box. A second peak or a ridge (stripes along a passage
     wall: no information along the passage) shows up here;
   - *a floor* `surface_pattern_floor_sigma_m` (guess 1.5 cm; set by gate P1) for what the picture cannot know: the
     reference's own placement, the scan's shape.
   The information is the inverse of this covariance minus the information of the box itself (a flat surface gives
   exactly the box's spread, so exactly nothing is left). Negative parts are set to zero.
3. **How real.** `E` = the mean of `exp(L)` over the box: the odds that some shift in the box is a real match, against
   chance, counting that many shifts were tried. The information is multiplied by `q = E / (E + E0)`. `E0` is one
   number for all recordings, set on shuffled pictures (gate P2). Far above chance `q` is 1; at chance it is near 0;
   between, the hold counts in part. This replaces the "clear" test.

**The edge of the box:** the mass of `exp(L)` in the three outermost layers counts for less, down to nothing in the
outermost (the true peak may lie outside). The information is multiplied by the share left.

**Numeric zero:** information weaker than sigma 1 m in a direction is set to 0. At that point its weight is 1 against
thousands for the weakest other term, so the cut moves nothing.

The prototype also computes the two simpler forms (curvature only; spread only) on the same answers. The form that
passes P1 on all recordings is built; if a simpler one passes equally, the simpler one.

**Replaced after the prototype (2026-12-22, agreed with the user): the rival rule.** `exp(L)` is so peaked that a second
place almost as good counted for nothing: roof beams 0.75 m apart and a bare passage were answered 40-150 cm wrong with
a claim of 3-4 cm. The part *between cells* is now the spread of the rivals about the best place: a place counts by
`sqrt(L / L_best)`, not at all under 0.60, fully from 0.85, smoothly between; the best place's own neighbours are left
out. The place itself is unchanged. Constants fixed on Livox 4 before the test on all four recordings.

Measured with both rules (planted test, along travel; `experiments/surface_pattern/two_rules_*.txt`):

| recording | beyond 3 claimed sigmas | over 10 cm off, claiming 5 cm or better | claims 3 cm or better |
|---|---|---|---|
| forest 300-380 s | 0.0 -> 0.0 % | 0 -> 0 | 97 -> 98 % |
| Livox 3 60-140 s | 1.7 -> 0.0 % | 5 -> 0 | 88 -> 48 % |
| Livox 4 60-140 s | 15.8 -> 0.0 % | 33 -> 0 | 59 -> 32 % |
| recording 9 103-204 s | 31.8 -> 0.5 % | 54 -> 0 | 21 -> 11 % |

P1's tail holds everywhere, sideways and up too; the claim is too cautious (median (e/s)^2 0.01-0.15). P3: the forest
passes, the others miss their 50 % by 2 points. P5, the pattern alone (guess sigma 0.10 m): forest 300-380 s ends 0.62 m
from the saved path (limit 1.0); 30-82 s from three speeds 53.6 / 54.5 / 54.0 m (band 48-53: missed by 0.6-1.5 m), the
ends at most 0.92 m apart (limit 1.0). The user's decision on these numbers (2026-12-22): build it on its own branch.

**Added while building (2026-12-22): places between the cells.** The search moves the window by whole cells, so a true
place between two cells scores lower than one on a cell, and the best place could be the wrong one of two. Every place
that reaches 0.30 of the best is now scored again with the window moved by half a cell in each direction (eight
readings), and the best of all counts. The claim along a direction `u` is `sqrt(u^T (I + 1/(1 m)^2)^-1 u)`: 1 m where
nothing is claimed, never infinite. The planted test again, four recordings (`between_*.txt`): beyond 3 claimed sigmas
0-0.3 %, over 10 cm off while claiming 5 cm or better none on any of them (recording 9 had one, sideways); somewhat
fewer very sharp claims (3 cm or better along travel: Livox 3 48 -> 35 %, forest 98 -> 95 %). The C++ gives the
Python's answers on 24 exported scans (6e-5 mm, 0.0016 % of the information; `port/`). `measure`, `judge` and `chain`
of `tools/surface_pattern.py` still read without this step; `export` has it.

### D5 The term

Measured once per window, at the guess. Target for the window's middle node: its guessed position plus the measured
shift, in the world. Three residuals on that node with the 3 x 3 information of D4. Linear; no new unknown; the same
place in the equations as the floor version's (`add_surface_pattern_hold`, beside the origin fix); target and
information in `WindowNoiseModel`; source `surface_pattern` in the per-term table and in `--term-scale`.

A window at rest (the rest test of `imu_always_on`), without a reference, or with no information left gets no term.

What changes against the floor version: where the pattern is good the claim becomes 1.5-2 cm in place of 4 cm, a
weight 4 to 7 times higher. In the forest's weak section that is about 7-12 % of the stiffness along the path in place
of 2 % (the floor version's 150 against the velocity prior's 8 000 in the per-term table; an estimate). The hold then
acts in about 4 s where the floor version needs about 20 s (a rough calculation from these shares), and a wrong answer
pulls as much harder. That is why P1's
tail and the chain test P5 come before any C++. Whether a tenth of the stiffness is enough is what R1 measures; the
velocity prior's own weight is the noise budget's question and is not changed here.

The pull is bounded: the target is never further from the guess than the box.

### D6 The same points as the NDT term: what is counted twice, and who wins

- **Along a surface** the NDT's normal part measures nothing and the pattern does. No double counting there. This is
  the direction the change is for.
- **Across a surface** the correlation itself knows no shape (it is taken over common cells only; shuffled values give
  nothing). Shape enters through the count: a shift across a thin surface loses the common cells. So the pattern
  claims a little across surfaces, at most the cell's size (sigma 1.5-3 cm, weight up to about 4 000 per axis), where
  the NDT has 5e5 or more. Counted twice, but under 1 %. Gate R2 measures it.
- **The NDT's in-plane part** claims along the surface, from shape noise, and in a passage stall it holds 67-84 % of
  the NDT's weight along travel and pulls back by 33-43 mm per window (Livox 4, windows 288-292). There the hold may
  be right and still lose. This change does not touch the NDT term. It measures the two side by side in the per-term
  table (R3). If the hold measures and the stall stays, that is the evidence for a later change (the in-plane part
  giving way where the pattern measures), decided on its own.

### D7 Raw or normalized reflectivity

The raw value depends on range and angle, and the window sees a cell from another place than the reference did. The
local mean takes out the slow part. What is left can be a pattern that travels with the sensor; it would pull towards
"standing still".

The fitted response (`reflectivity-fitted-response`) removes it at the source, but it needs normals and a table that
exist only at saving. The saved results hold both values (`raw_intensity`, `intensity`). So the prototype runs every
test with both, and reports the signed error along travel (P4). Raw stays unless normalized passes a gate that raw
fails, or raises P3's share by 10 points. Then bringing the response into the odometry is its own decision with its own
cost.

### D8 The reference is dMapper's own placement

The last `surface_pattern_reference_windows` (8, about 3 s) finished windows at their solved poses.

- **Errors of neighbouring windows are alike:** two windows in a row share seven of eight reference windows. The solve
  treats each hold as fresh. This is the same convention as the NDT term against its own map.
- **A held window becomes reference.** Its error is handed on in part. A rough calculation says the average over eight
  windows damps it (a bias of 5 mm per window gives about 1 mm of drift per window). Not measured.
- So the **chain test** (P5) is a gate of its own: scans placed one after the other by the pattern alone, each against
  the chain's own last eight. It contains exactly these two effects, which the planted test does not.

### D9 Cost and memory (estimates; measured before any decision)

- Box: 0.8 m in all three directions, 17^3 = 4 913 shifts. (From the measured guess errors: largest 0.50 m; the full
  weight then reaches to 0.5 m. No direction is preferred: up and down is searched like the others.)
- Work: shifts x the window's cells. Floor version: 961 x about 4 200 = 4.0e6, measured about 56 ms per window (30.6
  against 24.9 s on 101 windows; whether that timing held one match per window or two is not known). Here: 4 913 x
  1 600-7 100 common cells (prototype) = 0.8e7-3.5e7, 2 to 9 times the floor version: 0.1-0.5 s per window on one
  core at the same cost per cell, against a window's 0.25 s today. A 3D grid of 84 MB does not fit the cache as the
  floor's picture did; up to twice that is a guess.
- The shifts are independent: they can be spread over the cores with the result unchanged (each shift's sums in a
  fixed order). If the cost is still more than the user accepts: a first pass with 20 cm cells over the box, then
  10 cm cells where the mass is; about 30 times less work, more code. Not built unless needed.
- Memory: the reference grid 256^3 cells x 5 bytes = 84 MB; the reference points 8 x 20 000 x 16 bytes = 2.6 MB.

### D10 State, replay, record, readings

- The reference points (place and value) of the last eight windows live in `WindowLoopCarry`, filled in
  `finish_window`, rebuilt by `rebuild_window_loop` from the recorded poses. `--replay-from` with the record's
  settings gives every window bit for bit. A window capture does not hold the reference: `--replay` of one made with
  the setting on is refused, naming `--replay-from` (as the floor version).
- Results do not depend on the thread count.
- **The reading:** every measured window's readings carry the claimed sigma along its weak axis
  (`pattern_sigma_weak_m`; none without a measurement). It replaces `floor_measured` (record schema 5, snapshot and
  loop closure capture formats; older files read as "none"). With the per-term table on, the feature row carries the
  shift, the three sigmas, `q`, `V`, the peak and the common cells, at the guess and at the result.
- **The fine-time rule** (`loop-height-drift`) reads "the floor pattern measured at least 80 % of the weak windows".
  First step: it reads `pattern_sigma_weak_m` at most 0.10 m as "measured", so the rule itself is unchanged. This is
  one yes/no limit that stays for now. Its continuous form (the pattern's sigma goes into the size of the weak run
  that `loop_odometry_step_information` computes, and the rule's own 1.0 m limit decides) is the back-end's step, with
  its own numbers (tasks 5).
- Settings `[surface_pattern]`: `use_surface_pattern` (false), `surface_pattern_cell_m` (0.10),
  `surface_pattern_max_range_m` (10), `surface_pattern_reference_windows` (8), `surface_pattern_search_m` (0.8),
  `surface_pattern_floor_sigma_m`. All inside the odometry settings hash, reach "mixed" as the floor's.

### D11 It replaces the floor version

The picture of all surfaces contains the floor, and on the forest it measures as well as the floor alone. Two holds on
the same points would count the floor twice. So:

- On the feature branch both exist until the gates are judged (the floor version is the comparison). With both
  settings on a run is refused.
- At the merge: if the gates are met, `ground_pattern.*`, `ground_pattern_step.*`, `[ground_pattern]`, the term, the
  source, the reading and the tests are removed in the same merge, and the Livox settings switch to
  `use_surface_pattern` with new baselines. If they are not met, this change's code is not merged.
- What "met" means for the swap: gate R1 (the forest's weak section at least as good as the floor version).

### D12 Gates (set here, before any measurement)

**Independent checks, per recording:**
- *Forest:* the steps, 49 m over 30-82 s (band 48-53). Available.
- *Livox 4:* (1) the steps: `tools/gait.py` gives the rate; the step length must be calibrated on walking the scans
  hold, on the same recording. Not done yet for Livox 4; if its 10 s blocks scatter more than +-6 % (the forest's
  0.61-0.69 m), the steps are no check there. (2) The passage at 100-110 s, "about 10 m" (knowledge file, 2026-11-18);
  where the 10 m comes from is not written there and is found before it is used. (3) Wall pairs between visits:
  agreement, not accuracy.
- *Recording 9* (a passage, not a cave): (1) the stations and the published passage fit place its blind stretches
  from surfaces across the passage and from the second pass; neither reads the pattern. (2) The steps, as for Livox 4.

**P - Python, saved data, known answer.** At least 300 answers per recording (scan starts every 0.4 s, shifts planted
up to 0.6 m per axis; a second set planted 1.2 m off, outside the box). Forest 300-380 s, Livox 3 60-140 s, Livox 4
60-140 s, recording 9 100-205 s. One set of constants for all four.
- **P1 honest:** per recording and per direction (along, sideways, up), over the answers with `q` >= 0.5: the median
  of (error / claimed sigma)^2 between 0.25 and 0.80 (0.455 if exact); errors beyond 3 claimed sigmas in at most 3 %.
- **P2 nothing from nothing:** shuffled values, and shifts planted outside the box: the information they are given is
  at most 1 % of what the true pictures get on the same scans.
- **P3 worth having:** a claimed sigma along travel of 3 cm or better in at least 75 % of the forest's scans and in at
  least 50 % on one of the other three. Recording 9's share is reported without a limit; there P1 must show the claim
  is wide where the answers are poor (19 of 33 within 5 cm).
- **P4 no bias:** the mean signed error along travel under 1 cm and within two standard errors of zero.
- **P5 chain:** forest 300-380 s (the trees hold the saved path): the chain's end within 1.0 m of the saved one and
  within three of its own claimed sigmas. Forest 30-82 s: the chain's length inside 48-53 m, and started 20 % too
  fast and 20 % too slow the ends at most 1.0 m apart.
- **P6 reported:** raw against normalized (D7); 5 cm against 10 cm (D2); the peak's half-width (falsifier 5); cell
  visits per window (D9).

**R - C++, replays from the record.**
- **R1 forest, windows 60-230:** 30-82 s inside 48-53 m; the four variants (damping 5.0 / 5.5, stop rule on / off)
  end at most 1.0 m apart (floor version 0.8 m; without any hold 9.9 and 49 m). Reported: the share of the shift left
  at the result (floor version 96 %).
- **R2 a well-seen section** (forest 300-380 s and Livox 3 100-130 s): the path moves at most 5 mm from the setting
  off; the hold's weight across surfaces under 5 % of the NDT's (per-term table).
- **R3 Livox 4, 100-110 s and windows 288-292:** reported, no limit: the claimed sigma along travel, the hold's weight
  against `ndt_in_plane`, the passage's length (6.04 m today).
- **R4:** `--replay-from` with the record's settings bit for bit; the setting off: every guard IDENTICAL.
- **R5:** time per window, measured.

**Measured in C++ (2026-12-22, replays from the record; `experiments/surface_pattern/cpp/`).** `xN`: the hold's weight
scaled N times by `--term-scale`.

| section | no pattern | floor version | surfaces x1 | surfaces x5 |
|---|---|---|---|---|
| R1 forest 30-82 s (steps 48-53 m) | - | 50.86 m | 34.14 m, missed (with the fault, see below) | 51.22 m |
| R2 Livox 3 100-128 s, largest move from no pattern (limit 5 mm) | 0 | 0.2 mm | 1.1 mm | 0.6 mm |
| R3 Livox 4 100-110 s, length ("about 10 m") | 9.64 m | 9.63 m | 9.68 m | 9.67 m |

Before the places between the cells R1 was 37.06 m (x1), 51.92 m (x5) and 52.39 m (x20).

**The cause was a fault, found by a crosscheck on 2026-12-22 (my explanation of the night before, a hold too weak
against the carried velocity, was wrong as the main cause).** The readings between the cells counted the best place's
own flank, 1.5 cells away, as a rival two cells away. It widened a right claim, most of all when the speed was slightly
wrong and the 8 windows before were smeared: then the hold let go just when it was needed. Repaired in the C++ and the
Python (equal on 24 scans); a place between the cells within 1.5 cells of the best one is no rival.

| after the repair | 8 windows before | 3 windows before |
|---|---|---|
| R1 forest 30-82 s, four variants (steps 48-53 m) | 51.54-52.02 m, ends at most **0.56 m** apart | 51.38-51.83 m, 0.75 m |
| claim along travel with the speed wrong by 0 / 0.10 / 0.25 / 0.50 m/s | 2.5 / 2.4 / 12.9 / 40.9 cm (before the repair 3.8 / 10.6 / 16.8 / 37.5) | 2.3 / 2.1 / 2.8 / 26.5 cm |

R2 again: Livox 3 100-128 s moves at most 1.1 mm (limit 5), with 8 or 3 windows. R3: Livox 4 100-110 s 9.68 m, 3.8 cm
from the path without a pattern (3.2 cm with 3 windows).

The planted test again (`flank_*.txt`): beyond 3 claimed sigmas 0-0.3 %, over 10 cm off while claiming 5 cm or better
none on the four recordings. **R1 is passed at the hold's own weight.** The smear test (`smear_test.py`) is a gate from
now on, beside the planted one, whose reference is never smeared.

The floor version against the steps per 10 s (`cpp/steps_blocks.py`; the user's question whether it is flawed):
30-40 s it goes 11.3 m where the steps allow 9.7-11.0, 40-50 s 7.5 m where the surfaces give 8.6 (the steps are not clear
there); its total of 50.86 m hides both. The replays are judged per 10 s, not by the total alone.

Left as they are, known (crosscheck): even at its full claim the hold has 3-6 % of the stiffness along travel; the
carried velocity claims to be more exact than it is (its end velocity 6 claimed sigmas off in the failed replay).

**Full runs of 2026-12-22** (`experiments/surface_pattern/full/`; Livox 4 left out by the user). Livox 3 within 6 mm of
the floor version. Recording 9: the same map as without a pattern (0.37 m at most, repeats scatter 0.36 m); its largest
loop correction rose from 0.8 to 3.2 m. Forest: 51.7 m on 30-82 s, the walk after it turned by about 3 degrees against
the floor version (10.4 m at the far end), 2-3 degrees closer to the raw gyro (bias from the rests; no proof). Time
+10 to +18 %, rough.

**The street sign (the user's mark, forest 113-121 s): one pole, three copies.** Measured on the pole's own returns
(`experiments/surface_pattern/sign/pole2.py`), cm along the walk against 121 s:

| replay of windows 300-345 | 113 s | 116 s | 117-120 s |
|---|---|---|---|
| all surfaces, as run (the floor version: -55, 2, 0-4) | -48 | 7 | 0-1 |
| weight of the start-velocity prior x 0.1 | 2 | 3 | 1-3 |
| the same x 0.01 | 2 | 4 | 1-3 |
| weight of the surface pattern x 10 | 1 | 20 | 1-6 |
| `imu_accel_floor_sigma_mps2` 0.1 -> 0.3 | -51 | 10 | 0-2 |

- The walker stops, turns about 170 degrees on the spot and back (confirmed by the user). **The whole surroundings are
  doubled by 0.50 m, not the sign alone** (`two_looks.py`: 71 % of the points fit with the shift, 11 % without).
- **When** (`slip_time.py`): the path is right until 113.8 s and 0.45-0.5 m off from 115.8 s on. In between nothing above
  the ground overlaps with the scans before; the accelerometer carries the path alone and slips.
- **Corrected:** I first wrote that the velocity's too small claim is the cause. The raw accelerometer agrees with the path
  as run to 4 cm/s until 116.3 s (`acc.py`); the replay with the weaker prior repairs the pole by a jump of 0.47 m/s at
  115.0 s, when the scans pull again. So the weaker prior only lets the scans pull the path back. Why the accelerometer
  slips there is not known (an offset fixed to the sensor would change its direction with the turn; not tested).
- **The weaker prior everywhere fails the gates:** forest 30-82 s 43.6 and 44.2 m (48-53; two variants, the others stopped),
  Livox 3 up to 28 mm (limit 5), Livox 4 9.70 m but up to 0.24 m from the path without a pattern.
- The third copy comes from the fine-time step (windows 304-319, up to 0.50 m): it applies a move when the held-out score
  is better at all; here 0.4517 -> 0.4456 m, which is no match. Not yet confirmed by a run without the step.
- Open: after a section without hold the scans see the surroundings from before it again and could say how far the path
  slipped; nothing uses that in the odometry.

**F - full runs** (on the user's go).
- **Forest:** 30-82 s inside 48-53 m before the loop closure; the loop closure's result not discarded; `verify-run`;
  the map for the user's look.
- **Livox 4:** its weak sections against the steps if they qualify; wall pairs no worse than its base beyond the noise
  floor; `verify-run`.
- **Recording 9** (`livox-vertical-passages.toml`): the blind stretches' length as the odometry leaves them, against
  the stations; stage D's limits still met.
- **Livox 3:** difference from its baseline (`trajectory_seams.py`), wall pairs.

**D-needed. Dropped by the user on 2026-12-22: the match is always on, nothing switches it off by itself.** The text of
2026-12-20 for the record: only where it is needed. The match is computed only in windows the scans' shape holds
weakly: an information ratio at the guess below a limit. Every window's points still go into the reference, so the
pattern is there when a weak section begins. The limit leaves room above the loop closure's 0.05: around 1:15 in the forest
the windows lie at 0.04-0.06 and a limit there would switch from window to window. The measurement needs no limit of its
own; this one only saves time, so always on is the reference it is checked against.

## Risks / Trade-offs

- [A wrong answer with a small claimed sigma pulls a window, which then becomes reference] -> P1's tail, P2, the chain
  test; the pull bounded by the box.
- [A place without pattern: bare or wet rock, even mud, water] -> `q` near 0, no term, counted in the summary. How
  often a cave has pattern is not known and not assumed.
- [A pattern that repeats: tiles, bricks, planks] -> equal peaks widen the claim between them; a period wider than the
  box leaves one peak, and the guess decides which. Named, not solved.
- [Moving things: the dog, the walker's legs, leaves in wind] -> a small share of the cells; they lower the peak and
  so the claim. A large moving thing close by is not tested.
- [A turn between window and reference] -> not searched. The gyro holds a turn over 3 s to a fraction of a degree;
  0.5 degrees would be 9 cm at 10 m and blur the far cells: the peak falls, the claim widens.
- [The hold loses against the NDT's in-plane part in a passage] -> measured (R3), not solved here (D6).
- [Cost] -> measured before the decision; the fallback is named (D9).
- [The fine-time rule keeps a yes/no limit for now] -> D10; its continuous form is task 5.
- [Tested on three places] -> a forest, two buildings, one passage. Nothing follows for a cave.

## Open Questions

- Should the guess itself be moved by the measured shift before the iterations?
- A reference that reaches further back (kept scans every few metres) would turn the speed measurement into a place
  measurement over a longer section. After this change is judged.
- Is one node enough, or should a long window be measured in two halves?
