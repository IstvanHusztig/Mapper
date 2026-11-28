# Tasks

All code on the branch `narrow-experiment`; nothing goes to master before the user says so. Python only: no dMapper
run, no agent, no build. Experiment folder: `C:\Users\User\Downloads\dLidar\experiments\passages\revisit_fit\`
(results in `results.md` there). Numbers before verdicts; the user judges the clouds. Each group starts on the user's
go. Building: Opus, high effort; the conclusions of groups 3 and 5: Fable.

## 1. The patches and the yardstick (design D2, D7; about 2 hours)

- [x] 1.1 `tools/revisit_fit.py`: the `Rule` constants; reading a capture, the cache and a trajectory folder; views,
      patches (planar test, oriented normal, two-direction support), block patches per knot interval and visit; pairs
      by separation class. Tests on made-up points: a plane gives one patch per voxel with the right normal; a voxel
      with two surfaces gives none; a view is never paired with itself or within the gap.
- [x] 1.2 `check`: the report by separation class and direction (vertical, along the travel, sideways) per 2 m of path
      with coverage, NOT MEASURED below `min_pairs`, thickness per voxel, `--hold`. Tests: a planted offset comes out
      with its sign and class; no along-facing surface gives NOT MEASURED; a displaced withheld block is reported.
- [x] 1.3 The generator of made-up passages in `tests/test_revisit_fit.py` (design D9): rough ground, a step, an
      optional second layer, walls with or without features along, two visits, planted errors, gyro and accelerometer
      with a bias. Done when the tests of 1.1 and 1.2 use it and pass.
- [x] 1.4 Reference lines on recording 6, piece M (way out 43.5-56 s, way back 86-94 s), with `check` on the run's
      trajectory, the stations' (round 3) and `height6`'s, each also with the review's withheld blocks (51-54 s,
      90-91 s); and how far the run's rotations depart from the integrated gyro on the piece. Done when the three
      tables are in `results.md` and the withheld numbers of `height6` are of the review's size (26.8 and 8.9 cm
      medians): the yardstick sees what the review saw. **Stop: the tables to the user.**

- Group 1 result (2026-11-26, `revisit_fit/results.md`): 10 tests; on piece M the yardstick gives the way back's ground
      71 to 82 cm under the way out's for the run's and the stations' trajectories, 1.0 cm (p90 11 cm) for `height6`
      with 28 cm (p90 70 cm) left along the travel, all of it at the stair; `height6` refitted without the review's
      blocks: 12.2 / 41.0 cm and 13.6 / 41.3 cm (the review: 26.8 / 43.1 and 8.9 / 28.1 cm on the floor strip); the
      run's rotations follow the gyro to 0.1-0.2 degrees per 0.5 s. Changed against the plan: the finest voxel 0.15 m
      (point density), rows by the earlier view's time, R1 measured per direction class (design updated).

## 2. The joint fit (design D2 to D6; about half a day)

- Group 2, work in progress (2026-11-26, stopped on the user's word; nothing of 2.1 to 2.5 is ticked): `fit` is built
      (knots, pairs with both sides moving, the cap, the gyro with a bias, gravity at still knots, stations, priors,
      gauge, sigmas and flags, outputs, the command). Of its 10 tests 6 pass (errors planted on both visits, the start
      too far off, a tilt of the whole trajectory with a still moment, a gyro bias, a long dwell, the outputs) and 4
      are skipped as work in progress with their numbers: the featureless tube (along moves 14 cm), the step edge
      between stations (8.6 cm left, limit 5), the order of the visits (0.37 m apart: check the test's mirrored data
      first), two layers on a standing sensor (8.7 cm). All four are about a direction no surface holds.
      Found on the way and built in (to go into design D2 to D5 when the group closes): roll and pitch need a gauge
      where no still moment gives gravity; the kernel redescends and its width follows the level's gate; a pair is
      dropped when two candidates are about equally near; flatness is absolute (2.5 cm) at every voxel size and the
      point count grows with the voxel's face; a pair counts only if at least two other views of the same pass,
      spread over time, confirm its plane (a sliver at the moving edge of the view passes as a face across the
      travel); the pairs' direction comes from that confirmed plane; per knot the held motions of the translation
      (less what the normals' noise would give) and of the rotation are found separately and the pairs act only in
      them; an absolute "stay" on every step instead of a damping relative to each unknown; the level-to-level pair
      count stop was wrong (counts of different voxel sizes do not compare) and is replaced by "counterparts only
      outside the gate" (stop at coarse gates, report at fine ones); the made-up scenes lie off the voxel grid.
      A limit to state: faces across the travel closer together than the gate can be matched one spacing off.
      Not yet done: 2.5 (README, instruments), the spec's stop requirement reworded, any run on recording 6.

- [ ] 2.1 The correction on knots and its application per point time; the pair residual with both sides in the
      Jacobian, the weights, the cap per block patch, the robust kernel; the levels with their gates; the stop when a
      class loses its pairs. Tests: planted errors on both visits of the stepped rough passage recovered; the start
      beyond the coarsest gate stops with the message and writes nothing.
- [ ] 2.2 The gyro term with one bias per piece, the still-moment tilt term, the report of the start's departure from
      the gyro. Tests: a planted constant pitch error with a still interval is removed within 0.3 degrees; a planted
      gyro bias is recovered.
- [ ] 2.3 The stations as measurements along, the smoothness prior along, the random-walk priors, the gauge and its
      naming. Tests: a step edge between two stations moves the second visit back while station views stay within
      their sigma; visits swapped and the gauge at the other end give the same relative geometry.
- [ ] 2.4 Sigmas per knot and the "held by the prior" flags; the outputs (trajectory folder, `revisit_fit.csv`,
      `revisit_pairs.csv`, log). Tests: the featureless tube keeps along at the prior with a large sigma and flags;
      the two-layer scene gives no correction; the dwell case; the output scenario of the spec.
- [x] 2.6 The coarse tie along the travel (design D10): windows, slides, the purity score with an offset per block,
      votes and ties, their use on the start and as priors. Tests: a stepped passage with the second visit 2 m off along
      is tied within 0.15 m; flat ground gives no tie; a fit from that start recovers the planted error.
- 2.6 result (2026-11-26, `revisit_fit/results.md`): 3 tests; on recording 6's middle stair a tie of +2.70 m (five
      windows in a row), and with it the fit gives vertical 0.3 / 1.0 cm, along 2.1 / 41.9 cm (158 patches), sideways
      0.3 / 1.4 cm between the visits; one stair in the side view. The planned third test (a fit from a start 2 m off)
      is covered by the recording's run, not yet by a made-up case.
- [x] 2.7 Measurement for D11, no change to `fit` (Python, minutes; `revisit_fit/` in the experiment folder): the voxels
      seen through per set of views, and the contradictions against the slide for the raised part (72-78 s against
      60-70 s), the middle stair, the first stair and a flat stretch. Done when the four curves and the noise level are
      in `results.md`. **Stop: the curves to the user; D11 is built only if the raised part shows an interval that
      excludes the present place.**
- 2.7 result (2026-11-26, `revisit_fit/results.md`): at the raised part 420 contradictions at the present place, least
      144 at -0.3 m, the interval -0.5 to -0.3 m (the measured overhang is 0.5 m): the condition for building holds. At
      the two stairs tied by D10 sharp V's with the least within 0.1 to 0.3 m of the present place; the floor between
      the stairs also has a least (9 against 33) at +0.2 to +0.3 m.
- [x] 2.8 D11 in the tie stage: seen-through voxels, contradictions of a slide, impossible slides, ties from bounds,
      `tie_gap_s`. Tests (R11): a ledge seen from below and from on top with the second pass 0.5 m off; a featureless
      passage; a real overhang; D10's tests unchanged.
- 2.8 result (2026-11-26): built in the tie stage (`window_axis`, `earlier_views`, `seen_through`, `conflict_curve`,
      `bound_of`); 6 tie tests pass (3 new: a ledge seen from below and from on top, the second pass 0.5 m off, tied at
      0.50 m; a featureless passage: no tie; a real overhang: no false tie). Against the plan: the slide axis is the
      main horizontal direction of what the window sees (the travel is undefined at a turn-around); earlier views are
      another visit (12 s) or a turn-around (opposite travel, 4 s); the possible slides lie within max(3, 25 % of the
      least, 5 % of the curve's rise) of the least, and a bound needs the curve to rise 30 above its least. The test
      scenes gained occlusion at the step's edge (without it a ray from on top went through its own floor).
- 2.9 stopped (2026-11-26, the user: "if this not works stop here, and create a prompt for codex"): D11 before a fit
      gave nonsense (heights still 1 m off), in a second round it gives sensible small ties elsewhere but does not bound
      the raised part (contradictions high at every slide during the far turn); earlier views are now the other
      direction only (a stop's look back gave a false 2.1 m). Codex prompt `codex_revisit_fit_prompt.md`.
- 2.9 is replaced by 2.13 (the review: D11's window-wide count and the way a tie is applied are replaced by D13 and D12).
- [ ] 2.5 `tools/README.md` entry; the section in `checks/instruments.toml` (known answers: the made-up scenes;
      smallest effect: from the planted-offset tests; planted fault: the displaced withheld block; range of validity:
      two visits, handheld, patches of 0.1 m; guards: `min_pairs`, the level stop). The tool tests run in
      `tools/step_checks.py`'s Python test step. Done when `python -m unittest tests.test_revisit_fit` passes and the
      change validates.

## 2b. After the review of the fit (design D12 to D14; each task on the user's go; building: Opus high)

- [x] 2.10 D14, the faults with their tests: one normal for a pair's residual and derivative; the chain-wide weak modes
      (the featureless tube and the two-layer scene pass, their skips removed); gravity only where the sensor is still;
      the corrected tests (intact visits swapped, the step test against the stations' targets, `--no-gyro`, time stamps
      of a trajectory folder, total corrections in the knot table). Then the whole-corridor fit of recording 6 again,
      first round only: `check` and the three stairs against `fit_all`. **Stop: the numbers to the user.**
  2.10's result (2026-11-26/27, `revisit_fit\results.md`): 27 tests pass; the whole corridor is worse than `fit_all`:
  the far half rises (`fit_all6` +40 cm, `fit_all7` +28 cm at the far end). Two causes found and undone (the slide
  axis of the shape tie, a stillness limit that left no gravity reading); the rest reviewed
  (`codex_tilt_review_answer.md`) and planned as D15 to D17, tasks 2.14 to 2.18, **which come before 2.11**.
  2.11 to 2.13 wait (2026-11-28, D22): free space is built first as a measure of its own (task 2.24); whether it goes
  into the fit, and with it these three tasks, is decided with the user at 2.29's stop.
- [ ] 2.11 D12: the tie factor between two groups of knots, targets against the original start (stations too), one
      optimisation through the stages, the start's warp as a guess only; D10's ties as factors, their axis from the
      pairs' weakest translation, no vote from a flat purity. Tests: R14 (an injected 0.40 m tie); a station's place
      kept; the middle-stair case as before.
- [ ] 2.12 D13: rays from the optical origin through every voxel, occupancy from all end points, unknown space;
      places, their curves with opportunity counts, bounds, ties between the views that saw the place. Tests: a ledge
      seen from below and from on top; a real overhang, a grazing ray and a true opening with rays cut at their first
      intersection; a far fault that does not outvote a near place.
- [ ] 2.13 Recording 6, the whole corridor: R9 (per half), R13, R15, R16, the side views of the three stairs, the
      cloud of the whole recording (R12). **Stop: the user's look.**

## 2c. After the review of the tilt (design D15 to D17; before 2.11; each task on the user's go)

- [x] 2.14 D15's check, no fit (Opus high; about 1 hour, runs in minutes): `check` gains the mismatch between a
      trajectory's motion and the accelerometer for windows of 1, 2 and 5 s (cm and tilt, per stretch, the fitted
      offset, the time-shift guard); the node frame against the IMU confirmed; tests with the known answers (a planted
      1 degree bend, level, a true incline, a turn about an offset pivot, a sustained real acceleration). Run on the
      start, `fit_all`, `fit_all6`, `fit_all7` and the review's refits (`codex_review\tilt\*.npz`); the gyro at rest
      before and after the walk. **Stop: the numbers to the user; R18's limit and `force_window_s` are fixed here, or
      the term is not built.**
  2.14's result (2026-11-27, `revisit_fit\results.md`): `motion` command, 10 known-answer tests (37 pass). The
  accelerometer agrees best with `fit_all` (rise rms 0.45 deg, largest -0.80), `fit_all7` +1.46, the refit without the
  start prior +2.75 at the far turn; noise of one +-2 s window 0.12 deg; the fits' pitch differences are read back
  within 0.1 deg in the median. The gyro at rest: y -0.749 before and -0.743 after the walk, the fits' constant
  -0.763 / -0.686 / -0.720. The time-shift guard is NOT MEASURED on this recording. Waiting for the user:
  `force_window_s` (proposed 2 s), R18's limit (proposed 0.3 deg), the bias prior from the rest readings.
- [x] 2.15 D15's term (Opus high; half a day): the accelerometer rows between knots with the offset unknown; the gyro
      bias on its own knots with a random walk; `still_stretches` and its rule fields removed. Tests: the 2 degree
      tilt scenario without a still moment; a turn about an offset pivot; a sustained acceleration; a true incline
      kept; a biased gyro on an out-and-back walk with one rest; the knot interval halved (the same tilt sigma); the
      27 existing tests.
  2.15's result (2026-11-27, `revisit_fit\results.md`): the user's decision on 2.14: the term built, `force_window_s`
  2 s, R18's limit 0.3 deg, the bias from the rests. `force_rows`, `gyro_rows` (bias knots every 10 s, random walk at
  least 0.005 deg/s/sqrt(s)), `gyro_rests` (the bias within 0.01 deg/s where read), the guard off beyond 10 ms. Offset
  prior centred on 0 (not on the check's offset of the start, which takes up the start's tilt where the heading does not
  change). An old fault fixed: a gyro row across the gap between two ranges (not in the whole-corridor fits). Six new
  tests (tilt under 0.05 deg inside the walk where the gyro and one rest leave 0.5 to 0.8); the two fit scenes that
  never turned could not tell a constant tilt from the offset (0.51, 0.313 deg against 0.3): by the user's choice they
  turn round at the far end, limits unchanged. All 42 tests pass.
- [x] 2.16 D16 (Opus high; about 2 hours): the sigma of relative height and tilt between far places, per source
      removed; levels repeated until settled or reported; the jump list; the pairs gated again with the fitted
      residual. Tests: a made-up bend the pairs cannot see is reported with a large sigma when the accelerometer is
      off and a small one when on; a level cut short says not settled; a finite difference of the residual with the
      pairs frozen.
  2.16's result (2026-11-27, `revisit_fit\results.md`): the rows kept per source (pairs, gyro, accelerometer, stations
  and ties, other priors, the start's prior); `place_sigmas`: the height, tilt and roll sigma of one place per 5 s and
  every stop against the gauge and against the stop before (R20 reads the far turn against stop 2), with each source
  removed; the gauge's own tilt against gravity reported; `max_iterations` 30 with `settle_m` 2 mm / `settle_deg` 0.01,
  a level cut off is NOT SETTLED; 2000 returns followed over the last four updates (R19); the jump list (beyond three
  sigmas of the step prior or the gyro, the level where it grew, the share of its pairs that changed counterpart); the
  pairs gated again along the confirmed normal. Files `revisit_levels.csv`, `revisit_jumps.csv`, `revisit_sigma.csv`.
  Four tests (a bend no pair sees: 0.21 deg with the accelerometer, over 1 deg without and with it removed; a walk that
  never turns: the gauge's tilt 0.29 against 0.08 deg turned; a level cut short; the derivative against a finite
  difference: slope 0.984-1.003, scatter per pair 4.5-6.6 % from the patch model). 46 tests pass. A fit can now take up
  to 30 iterations per level instead of 4.
  The built D15 and D16 were reviewed (`codex_d15_d16_review_answer.md`, 2026-11-27): task 2.17 held. Planned as D18
  to D20, section 2d: **2.19 to 2.21 come before 2.17, and 2.22 between 2.17 and 2.18** (the user's choice A).
  2.17 and 2.18 withdrawn (2026-11-28, D21; the user's decision that recording 9 is the reference): 2.17 was three
  whole-corridor fits of recording 6 (the start's prior on, negligible, and the term withheld in blocks), 2.18 the
  criteria R17 to R21 and R16 on the whole corridor with the user's look. Their questions move to recording 9: the
  prior and the withheld blocks are read on the portion (2.20, 2.26, 2.28), the acceptance and the look are 2.29.
  Before the withdrawal, on the user's go, one exploratory fit of recording 6 ran with 2.19's term
  (`fit_explore_d18`, four iterations per level; `revisit_fit\results.md`): the floor at 22-30 m level, the raised
  part's overhang larger (0.93 m against `fit_all`'s 0.53).

## 2d. After the review of D15 and D16 (design D18 to D20; each task on the user's go)

- [x] 2.19 D18 (Opus high; about 3 hours): a window weighs knot_s / (3T/2); the derivative with the offset and the
      nodes' knot weights; made-up walks made apart from the fit's model (own clocks, sparse position observations; one
      that turns round and one at a fixed heading; an offset, a shared incline, a slow bias bend planted). Tests:
      coverage over repeated trials (white noise: ratio 0.7 to 1.4 at knots of 0.2 and 0.1 s and with shifted
      windows; noise correlated over 4 s: its factor recorded); the blind 0.5 Hz; the finite difference with a nonzero
      offset and correction; the 46 existing tests.
  2.19's result (2026-11-27, `revisit_fit\results.md`): the weight knot_s / (3T/2) stated the tilt's sigma 1.4 to 2.3
  times too large (actual / stated 0.43 to 0.72); by the user's choice A the windows are disjoint, 2T apart on the
  global knot grid, each of weight one: actual / stated tilt 0.86 to 0.87 turning (knots of 0.2 and 0.1 s, windows
  shifted), 1.10 at a fixed heading, heights 1.05; noise correlated over 4 s understated by a factor of 1.15. The
  derivative exact (offset, both node attitudes, the rotation's interpolation and update): a central difference within
  1e-5 with an offset and corrections of 2 deg. `Inertial.unit` (the accelerometer's unit may be stated). The
  positions enter at the windows' three times only: what is zero on that grid is unseen (tested). Three older tests
  restated from fixed limits to the honest sigma (the drifting bias: 0.169 deg against 0.238 stated). 51 tests pass.
  2.20 to 2.22 re-cut on 2026-11-28 (D21, D24, D25; the plan's review kept 2.20 whole: recording 9's two rests share
  one pose and cannot stand in for these checks). Order with section 2e: 2.23, 2.24, 2.25, 2.20, 2.26, 2.27, 2.28
  (with 2.22), 2.29; 2.21 only on a claim of precision.
- [ ] 2.20 D19, first part (Opus high; about 3 hours; after 2.25): one window rule for the term and the check; the
      check with a declared offset (the fit writes its own), its own fitted one labelled; the term withheld in blocks
      (an option of its own: `--hold` withholds patches only); the guard's three outcomes. Tests: a planted 1 degree
      tilt at a fixed heading is read with the declared offset; tracks alike inside the range and different outside
      read alike; a held block gives no row and the check is read there; planted shifts of 8, 20 and +-32 ms; a flat
      record.
- [ ] 2.21 D20's sigma of far places (Opus high; about 2 hours; only if a far height is to be stated in centimetres,
      on the user's go; until then that uncertainty is reported as not measured): at the final poses without the
      damping, FREE where nothing measures, the gauge apart, all priors removed for R20, two tilt components where
      the travel has no direction. Tests: one height contrast beside a free heading and an unmeasured height; its
      only measurement removed. (Its settling part moved to 2.27 and 2.28.)
- [ ] 2.22 D19 and D20, the rest (Opus high; about 3 hours; with 2.28): unbroken spans for every term, the gauge's
      tilt kept where no window is; the jump list from the rows' own residuals, pairs followed by their returns;
      candidates through confirmation. Tests: an inner gap of 110 ms, two ranges 190 ms apart, two chains of 3 s; a
      rigid shift by one voxel, a dropout of 90 %, a turn the gyro agrees with; the five-patch case; the derivative
      on the patches of a step. (The rests moved to 2.25.)

## 2e. After recording 9 and the plan's review (design D21 to D25; each task on the user's go)

  Done before this section was written, each on the user's go (2026-11-28; `passages\rec9\`, `revisit_fit\results.md`):
  recording 9 checked (`imu_health.py`: PASS), the run (`fine_time\livox9_r100`, the end 17.5 m from the start), the
  stations (`stations\rec9\r3_9`, 18 joins), the exploratory fit (`rec9\fit9_explore`, 14-222 s, four iterations per
  level, 32 minutes), the floor per pass (`rec9\floor9.txt`), the cloud (`rec9\scan9_corridor_fit.laz`). The user's
  look: "stairs and overall got better"; recording 9 is the reference.

- [x] 2.23 R22, the comparison set of recording 9 frozen (Opus medium; about 1 hour; Python in the experiment folder,
      no change to the tool): the split of the passes, the floor returns per bin and pass kept by identity, the three
      stairs' profiles per pass, the two strips with ghosts, the gyro spans, one well-seen place; each with its value
      on the stations' and on the exploratory fit's trajectory. **Stop: the user fixes the limits of R23 to R27.**
      Measured 2026-11-28 (`rec9\freeze_r22.py`, `rec9\r22\`); at the stop the error along of D26 was found and the
      per-moment measure withdrawn. It closes after 2.30 to 2.32, with D26's witnesses and series folded into the set
      (Fable high for the limits). Closed 2026-11-28: the limits fixed by the user (design D27); the series along is
      `rec9\along\along_check.csv`; the withdrawn measure taken out of `freeze_r22.py` (kept in
      `freeze_r22_with_moments.py`).
- [ ] 2.24 D22, the free-space measure (Opus high; about a day): a command of its own for any trajectory (rays per
      return from the optical centre, unknown space, the walker masked, grazing and mixed edges rejected and counted,
      support from two sweeps, both directions, per place with its opportunity). Tests on the scene made per firing:
      the truth is clean and hidden space has no opportunity; a planted signed displacement is found at its place and
      gone when undone; a displacement into shadow stays unknown; the visits swapped, the grid shifted, a sweep given
      twice; the origin frozen over a sweep fails. Tolerances fixed there. Then read, no fit: recording 9's frozen
      places on the stations' and the exploratory fit's trajectory; recording 6's raised part on `fit_all` and
      `fit_explore_d18` beside the one-off riser measure (0.53 and 0.93 m). **Stop: the numbers to the user.**
- [x] 2.25 D25 (Opus high; about 3 hours): the rest test audited (why recording 9's two rests gave no reading; rests
      only where the trajectory does not turn, D19) and corrected; the poses outside the range carried, with the step
      across each end reported; pairs between opposite legs counted apart as distinct patches, voxels and view
      blocks; the fit's state saved in full; the check's largest stretches listed with their times. Tests: a rest
      with a hand's tremor is read; a steady 2 deg/s about gravity and a rest at 60 degrees of pitch; a saved state
      rebuilds the last system to rounding; no step at a range's end beyond the gyro's.
      Done 2026-11-28: the rest test read no rest on recording 9 because its rests scatter more than recording 6's
      (gyro 0.85 deg/s against the limit 0.8, force 0.015 against 0.0112); now gyro 2.0 deg/s, force 0.025 and the
      trajectory turning less than 1 deg per second (the odometry's own trajectory turns 0.3-0.4 deg/s at recording
      9's end rest): recording 9 reads 6.0 s (12 s) and 227.0 s (8 s), recording 6 its two as before. The nodes
      outside the corrected ones are carried rigidly, the step across each end reported against the start's; the
      pairs of another visit counted per leg with their patches, voxels and 2 s views; `revisit_state.npz` (and
      `--save-matches`) builds the trajectory and the last pair rows again; the check lists every stretch beyond
      0.3 deg with its time. 7 new tests, 57 pass. Not done here: D25's `--hold` for accelerometer rows.
- [ ] 2.26 D23, the fit of a place (Opus high; about a day): the times that see a place (returns ending in it and rays
      crossing it), named; knots that move and outside views that only observe; anchors as measurements with the
      surroundings' sigmas; the join's report (R25); ends that disagree grow the portion or are reported. Tests: the
      made-up stair fitted without one of its viewing intervals stays doubled and says which interval is missing,
      with it single; a misplaced end held as an anchor does not bend the inside beyond its sigma; nothing outside
      moves. Then the first portion of recording 9 (D27: the far end with the raised part, about 108-152 s) set up,
      not yet judged.
- [ ] 2.27 D24's test on that portion (Opus high; about 2 hours; the conclusion on Fable): the matches frozen; no
      step, the full, the capped, half and quarter steps; the actual cost per source against the prediction; the
      matches found again once; the signed steps, the knot that set the cap, the returns' largest move and
      excursion. **Stop: the numbers to the user; the step rule is chosen.**
- [ ] 2.28 The chosen rule built, with the returns' largest single move and excursion (from 2.21) and 2.22 (Opus high;
      its size is known after 2.27). The portion fitted until settled: R25, R26, R27, R18 and R21 on it, the prior
      on and negligible (D17). Then recording 6's raised part once, unchanged constants (R28). **Stop: the numbers
      to the user. A regression or a loss of coverage holds 2.29.**
- [ ] 2.29 The acceptance on recording 9 (in place of 2.17 and 2.18; Opus medium for the runs, the conclusion on
      Fable): the portions named beforehand, fitted; the assembled trajectory and the cloud of the whole recording;
      the table R22 to R28 with every place not judged and every stretch unresolved; the side views against the
      stations and the exploratory fit; the run time against its 32 minutes. **Stop: the user's look.** Then, with
      the user: 2.11 to 2.13 (free space into the fit), groups 3 and 4 (written for recording 6: kept or withdrawn),
      group 5.

## 2f. After task 2.23's stop: the position along (design D26; each task on the user's go)

  Order: 2.30, 2.31, 2.32, then 2.23 closes. Then, by D27 (the user, 2026-11-28): 2.25, 2.20, 2.26, 2.27, 2.28,
  2.24, 2.29. D23's first portion (2.26) is the far end with the raised part, about 108-152 s.

- [x] 2.30 The stations' "hidden" rule and report (`passage-stations-and-standing-hold` task 2.8; Opus high; about 3
      hours, the reruns from saved faces not yet timed): a face hides only where another view's sightlines pass
      through the places its own returns fill; refused joins with their reason and bridged stretches with their sigma
      reported. Tests: a side opening's wall does not refuse a join; a wall with a doorway hides behind its solid part
      only. Then the stations again on recordings 9, 6 and 5 from their saved faces: every join that appears or goes,
      the bridged stretches, and D26's witnesses on the new trajectory. **Stop: the numbers to the user.**
      Done 2026-11-28 (`stations\results.md` "Hidden means in the sightline", `stations\sight\`): recording 9
      18 -> 20 joins (the view at 154 s joined; its placement +3.49 m, sigma 1.74 -> 0.30 m; 190-197 s +0.2 m);
      recordings 6, 5 and Livox 3 unchanged, Livox 4 still without a join; 6 new tests, 33 pass.
- [x] 2.31 One exploratory fit of recording 9 from the corrected stations (Opus medium; about 45 minutes of machine
      time; the fit's code and constants unchanged, so the start alone differs), with the start's stretches beyond
      the fit's reach reported: the frozen table against `fit9_explore`, the side views, the cloud with the ends
      carried. A whole-corridor fit once, by exception to D21: it shows soonest whether the doubled stair goes.
      **Stop: the user's look.** Done 2026-11-28 (`rec9\fit9_d26`, results.md "Task 2.31"): ghosts and the doubled
      stair gone, the floor rises 0.7 deg at 33.5-40 m; the user: "yes except the bent it looks better".
- [x] 2.32 D26's measure of the position along (Opus high; about a day; Python, a command of its own): returns fixed
      by identity, references over the whole uncertainty and checked against one another, coarse then refined
      search, the six statuses, the correction along the weak directions. Tests: planted 0, 0.5, 1.6 and 3.4 m found;
      a 1.6 m period gives several candidates; featureless gives no feature; an empty query no overlap; a shift beyond
      the search the edge; a shift changing within a moment says so; an error shared by part of the reference is not
      read as zero; visits swapped, density changed, voxel origin shifted give the same answer. Thresholds fixed there;
      then read on the stations' and fits' trajectories (old and new) for 140-170 s and the way out's controls.
      **Stop: the numbers to the user; 2.23's limits fixed (Fable high).** Done 2026-11-28 (`tools/along_check.py`,
      10 tests; results.md "Task 2.32"; what it can and cannot say: design D27).

## 3. Recording 6, piece M (design D8; minutes per run)

- [ ] 3.1 The fit of piece M from the stations' trajectory; R1 (both withheld blocks, each in its own fit), R2, R3
      with `check` and the review's tread footprints; the knot table's weak directions (R6). Numbers into
      `results.md` next to the reference lines of 1.4.
- [ ] 3.2 R4 (gauge at the way back's end; visits reversed), R5 (voxel 0.15 and 0.2 m, knots, station sigma, prior sigmas, one at a
      time), R7 (start from `height6`'s trajectory). Done when the table of variants is in `results.md`.
- [ ] 3.3 The D4 test for an attitude error: tread interiors in single views, slope difference between visits after
      the fit, on two independent surfaces. Done when the numbers say whether the walking accelerometer term is needed;
      if yes, it is a new task agreed with the user, not added silently.
- [ ] 3.4 The piece's cloud (`tools/cloud_from_trajectory.py`, cut to the piece's times) and a section image along the
      passage for the user (R8). **Stop: the numbers, the cloud's path and the section to the user. If R1 to R4 fail,
      the change stops here with the finding (design D8's stop rule).**

## 4. Recording 6, the whole stretch (only if group 3 holds and on the user's go)

- [ ] 4.1 The fit of the whole blind stretch with its margins; R1 to R3 per stair with its own withheld blocks (the
      step up 23-26 s and 105.5-108 s, the middle stair as before, the raised part 66-70 s and 72-75 s); run time
      stated; if over 15 minutes, the finest level on the stairs' ranges only (design, risks).
- [ ] 4.2 `check` on the whole stretch for the run's, the stations', `height6`'s and the fitted trajectory: one table.
- [ ] 4.3 The cloud of the whole recording on the fitted trajectory and the section along the passage, as the user
      made it (R8). **Stop for the user's look.**
- [ ] 4.4 Recording 5 once, without any change of constants: `check` before and after a fit; reported, not judged.

## 5. Close

- [ ] 5.1 `results.md`: what the joint fit recovers and what it cannot (weak directions, what remained at each stair),
      and what a second odometry pass has to do that this fit cannot. The conclusion reviewer on it (one agent, on the
      user's go).
- [ ] 5.2 The check register recorded from a clean tree (additions only); the state of `passage-stations-and-standing-
      hold` noted (its P8 and its follow-up point here). **Stop: the user decides on the second pass (a new change) and
      on what goes to master.**
