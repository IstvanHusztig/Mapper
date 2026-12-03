# Design

## Context

See proposal.md for the motivation. What shapes the approach:

- **The bridge.** The stations hold the two ends of 137.75-153.75 s (displacement -11.10 +- 0.08 m) and nothing inside;
  the interior of the start is a constant-speed carry. At 147-149 s it lies 1.1-1.3 m from the accepted path, with the
  accepted inputs and with the chain's alike (`chain/bench/start_148.py`). The stations state a sigma of 1.3-1.6 m
  there; the fit drops station rows above 0.25 m, so nothing of the stations acts inside the bridge.
- **The start disagrees with the IMU there.** Accelerometer mismatch of the start about 0.15 m/s2 rms, of a good path
  0.03-0.06.
- **What holds the wrong start.** The start's prior (0.3 m in the motions the pairs do not hold) pulls against the
  accelerometer: over the span run's coarse stage the accelerometer moved the 148-150 s stretch -83 cm (the right way)
  and the start's prior +70 cm (`revisit_terms.csv`). On the accepted inputs the recess gap stays near -90 cm through
  all of level 1, before any wrong match.
- **The wrong match.** At level 2 (gate 1 m) the recess face (0.64 m deep) is paired with the plain wall beside it
  (0.43 m), and those pairs ask for +60 cm along in one update (Codex; lidar-matching's read-only check: with the exact
  pair derivative still +63.5 cm).
- **What is built.** Back-end branch `region/back-end/2026-12-02-accel-phase` (worktree region-a, not merged):
  `b996067` accelerometer windows every half window with the kernels' covariance; `c2aaa1d` an independent part
  `force_independent_mps2 = 0.004` (cond 2.65e8 -> 73; tilt sigma 0.0311 -> 0.0309 deg; a 2 s bump of 1.2 m costs 4879
  instead of 0). Two existing tests that describe the old layout fail on it. `stay_from_stations` exists on master's
  line since `c940c4c`, tested on made-up scenes, never run on the recording.
- **Runs so far with the branch** (coarse stage, recess gap return minus way out, start -122 cm): chain inputs +4 cm,
  top speed at the recess 1.16 m/s; accepted inputs -95 cm, 1.84 m/s (old code: -111 to -140 cm, 2.8-3.9 m/s). The full
  chain run from the chain inputs: recess edges 0.07 / 0.09 m between the passes (`fit_d29` 0.13 / 0.11), stairs pass,
  walls 1.11 deg, report card 1 of 17.
- **A search was tried before.** The fit's coarse ties along the travel (D10-D13 of `revisit-joint-fit`) are switched
  off in the chain (`tie_reach_m=0`): a false match moved the map by 4.5 m (D34).
- **Rules that apply.** The back-end region owns the fit; an agent edits it on a branch in a worktree; the orchestrator
  runs every fit, one at a time, after the user's go for that run. Results are numbers first; the user judges the map.
  Nothing may name a floor, a wall, a passage direction or a steady pace (caves).

## Goals / Non-Goals

**Goals:**

- The recess of the return is placed by the coarse stage from both starts, by a mechanism that is stated before the run.
- Every step is judged from two starts with measures that do not take `fit_d29` as the truth.
- The search is designed and built only if the inertial placement is shown not to be enough.

**Non-Goals:**

- The exact pair derivative (Codex's first finding): parked with its open question, a change of its own.
- Stopping the wrong match itself at level 2 (the levels' table, the pairs' gates).
- The map's length along (the recess and the stairs lie about 0.2 m further along than in `fit_d29` in the new run).
- Blind stretches much longer than this one (see D5), the production form, C++.

## Decisions

### D1 The inertial measurements place the bridge first; the search is conditional

Order: (a) the accelerometer at both phases (built), (b) the start believed along only as far as the stations state it,
(c) judged from both starts; only if the recess does not close from both, (d) the search.

Why not the search first: it is the more general tool, but it costs a design, a build and its own weights, and a search
along a passage has failed here once by a false match of 4.5 m. (a) and (b) are in the code, cost two coarse runs of
40 min, and act on a cause that is measured: the start's prior cancels the accelerometer inside the bridge.
Rough size, not a measurement: with both ends known, the accelerometer at its stated weight holds the interior of a
16 s stretch to about 0.1-0.2 m (a tilt error of 0.03 deg alone gives about 0.16 m at the middle); the start is 1.2 m
off. Close to right, level 2 sees the recess where it is.

Alternative considered: a level before level 1 without pairs (gyro, accelerometer, stations, priors only). Cleaner as a
"placement first", but a new mode of the fit; kept as the next thing to try inside task group 1 only if (b) moves the
bridge the right way and the pairs of level 1 still hold it back.

### D2 The accelerometer rows: every half window, kernel covariance plus an independent part

As built on the branch. The independent part (0.004 m/s2 of the stated 0.02) is read from recording 9's accepted fits:
the residuals' window-to-window part is at most 0.002 m/s2 on the axes the pairs hold
(`chain/bench/accel_correlation.py`); twice that is taken. It is a regularised weighting: the triangle window's response
is zero at 1/T, the Nyquist frequency of windows T/2 apart, and the kernels alone would let whitening amplify
unmodelled error by up to the square root of 2.65e8.

Alternatives: velocity unknowns at the knots with the accelerometer integrated between knots (no overlap, banded): it
brings walking vibration and timing errors at 0.2 s into the term, far above 0.02 m/s2, which the long windows keep
out. Dropping the near-null directions by a threshold: the same effect as the independent part, less principled.

This tightens the requirement "Inertial constraints" of `revisit-joint-fit`'s delta (its scenario "Overlapping
windows"): to be reconciled when that change is archived.

### D3 The start's prior along follows the stations' stated sigma

`stay_from_stations = 1`: per knot, the start's prior along the stations' direction takes the largest stated sigma of
the placement views within half a knot step (the nearest view where none lies within), never below `stay_sigma_m`;
across and in height nothing changes; it acts, as before, only in the motions the pairs do not hold at the knot.

Why this and not a looser prior everywhere: the prior exists because a passage without relief slid along on the pairs'
noise; where the stations placed the sensor well it stays 0.3 m. The stations' own sigma is the one stated measure of
how well the start is known along.

Known consequence: on recording 9 the stations' sigma is above 0.3 m for most of the return (median per 10 s
0.30-1.36 m from 110 s on), so the prior loosens there too, not only in the bridge. The stretch without relief at
12-16 m is the place to watch (D34: the passes lie 44-102 cm apart along there in every fit). The whole-walk reading
(`chain/bench/whole_walk.py`) and the yardstick along are read for it in every run of this change.

This touches the requirement "Weak directions keep their prior and say so" of `revisit-joint-fit`'s delta: the prior
kept is the stations' where they state one.

### D4 Judged from two starts, with measures that do not depend on the accepted map

Starts: the accepted inputs (`rec9/bias`: `H_two_rest_g_lc`, `rec9_two_rest`, `stations_two_rest_g`) and the chain's own
(`chain/full_rec9`). Measures, per update of the coarse stage (`chain/bench/coarse_read.py`): the recess gap from the
fixed returns of the recess's back wall (Codex's measure), the largest speed over 0.2 s at 146-152 s, the accelerometer
mismatch at 146-152 s each second; over the whole walk `whole_walk.py`.

Limits confirmed by the user on 2026-12-02, before the first run of this change (not tuned on a result): after the coarse
stage, from both starts, the recess gap within 20 cm of zero and the largest speed over 0.2 s at 146-152 s at most
1.75 m/s (the inertial agent's reading: the accepted path has 1.16, the bumps 1.8-3.9). For a full run: the recess
edges no further apart between the passes than in `fit_d29` (0.13 / 0.11 m), the stairs pass, no new failure on the
report card, and the user's look at the pictures.

Two starts are still one recording. The result is reported as "shown on recording 9 from two starts", and the
weakness table keeps its row until a second recording.

### D5 The search, if it is needed (design frozen only then)

Sketch, to be decided on Fable before any build, with a read-only prototype on the saved states first:

- **What moves:** a smooth profile of offsets along the locally weak direction, zero at the stretch's placed ends (the
  back-end's fine-time placement does this in C++ for a weak run; prototype `tools/loop_fine_time.py`). In a cave the
  direction is the one the pairs do not hold at the knots (the fit already computes it), not a corridor axis.
- **The score:** the stretch's views against surfaces across the travel that visits at least `visit_gap_s` away saw,
  over a range of offsets wider than the start's error (at least +-2 m here).
- **Guards against the false match of D34:** one placement must beat every other by a stated margin; a surface withheld
  from the scoring (one lip of the recess) must agree; shifting the start by 0.17 m must give the same placement.
  Otherwise the stretch is left and the competing placements are reported.
- **Why it is still needed for caves:** the inertial placement's error grows fast with the stretch's length (roughly
  with its square for a tilt error): good for 15-20 s, not for a minute.

### D6 A reading per level, no rule

After each level: the largest speed over a knot interval and the largest accelerometer mismatch at the windows' centres
and midway, with their times, in the log and in `revisit_levels.csv`. No limit stops the fit: an absolute limit fires
on the start itself (the inertial agent: the start's largest odd-phase reading is 23.9 sigma). It is the instrument
that would have shown the bump at level 2 on the day it arose.

### D7 Who does what, and on which model

- Edits of the fit: the back-end agent, on its branch in worktree region-a (Opus medium by its definition); it changes
  no existing assertion without the user's decision.
- Runs: the orchestrator, one at a time, each after the user's go that names it; a coarse stage about 40 min, a full
  chain run about 2 h, 7.5 GB.
- Reading results and running: Opus medium. Judging a result and the search's design (D5): Fable high, asked for
  before the step, and used for that step only.

## Risks / Trade-offs

- [A looser start along lets a stretch without relief slide] -> the accelerometer now reads every second; the guard
  tests of the featureless tube must still pass with the setting on; 12-16 m is read in every run (D3).
- [The independent part and the stations' sigma are settings read on one recording] -> both are fixed before the runs
  that judge them; recorded as settings with a measured origin, not constants.
- [Two starts of one recording agree and a cave does not] -> the weakness row stays; the per-level reading and the
  two-start rule carry to the next recording.
- [The pairs still win at level 2 with a looser start] -> then D1's alternative (a level without pairs), then D5.
- [The search repeats the 4.5 m false match] -> D5's three guards; it never moves a stretch on a narrow margin.
- [Results change with the machine's load or with the order of sums] -> none known for the fit; every run names the
  commit of the fit it used (`fit_code.txt`).

## Open Questions

- `drop` of the whitened accelerometer rows from 1e-9 to 1e-6 (changes the normal matrix by 3.9e-8 relative, about
  30 % fewer entries): a speed question, after this change.
- Which length along is right (the new run against `fit_d29`): a check against the ranges to both end walls, outside
  this change.
