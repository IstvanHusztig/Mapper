# Tasks

All code on the branch `narrow-experiment`; nothing goes to master before the user says so. Recording 9 is the only
recording (the user, 2026-11-28). Python only: no dMapper run, no agent, no build. Experiment folder:
`C:\Users\User\Downloads\dLidar\experiments\passages\rec9\` (results in `results_fit.md` there). Numbers before
verdicts; the user judges the clouds. Each task starts on the user's go. Building: Opus, high effort; the conclusions:
Fable, high.

## 1. The patches and the yardstick (design D2, D7)

- [x] 1.1 `tools/revisit_fit.py`: the `Rule` constants; reading a capture, the cache and a trajectory folder; views,
      patches, block patches, pairs by separation class; tests on made-up points.
- [x] 1.2 `check`: the report by separation class and direction with coverage, NOT MEASURED below `min_pairs`,
      thickness, `--hold`; tests.
- [x] 1.3 The generator of made-up passages in `tests/test_revisit_fit.py` (design D9).

## 2. The joint fit (design D2 to D6)

- [ ] 2.1 The correction on knots; the pair residual with both sides in the Jacobian, the weights, the cap, the
      kernel; the levels with their gates; the stop when a class loses its pairs. Tests: planted errors on both visits
      recovered; the start beyond the coarsest gate stops with the message and writes nothing.
- [ ] 2.2 The gyro term with its bias, the report of the start's departure from the gyro. Tests: a planted gyro bias
      is recovered.
- [ ] 2.3 The stations as measurements along, the priors, the gauge and its naming. Tests: a step edge between two
      stations moves the second visit back while station views stay within their sigma; visits swapped and the gauge
      at the other end give the same relative geometry.
- [ ] 2.4 Sigmas per knot and the "held by the prior" flags; the outputs. Tests: the featureless tube, the two-layer
      scene, the dwell, the output scenario of the spec.
- [x] 2.6 The coarse tie along the travel (D10), with tests.
- [x] 2.8 D11 in the tie stage, with tests.
- [ ] 2.5 `tools/README.md` entries (`revisit_fit.py`, `along_check.py`); the sections in `checks/instruments.toml`.
      Done when the tool tests pass in `tools/step_checks.py` and the change validates.

## 2b. Ties and free space in the fit (design D12, D13; only on the user's decision at 2.29)

- [x] 2.10 D14, the faults with their tests.
- [ ] 2.11 D12: the tie factor between two groups of knots, targets against the original start, one optimisation.
      Tests: an injected 0.40 m tie changes the visits' relative place by 0.40 m within 3 cm; a station's place kept.
- [ ] 2.12 D13: rays from the optical origin, occupancy, unknown space, places with their curves and opportunity,
      bounds. Tests: a ledge seen from below and from on top; a real overhang, a grazing ray and a true opening; a far
      fault that does not outvote a near place.

## 2c. The accelerometer (design D15 to D19)

- [x] 2.14 D15's check (`motion`), with its known-answer tests.
- [x] 2.15 D15's term: the accelerometer rows with the offset; the gyro bias on its own knots; tests.
- [x] 2.16 D16: sigmas of far places per source removed, settling, the jump list, the pairs gated again; tests.
- [x] 2.19 D18: disjoint windows, the derivative, coverage on made-up walks; tests.
- [ ] 2.20 D19, first part (Opus high; about 3 hours): one window rule for the term and the check; the check with a
      declared offset; the term withheld in blocks (an option of its own); the guard's three outcomes. Tests: a
      planted 1 degree tilt at a fixed heading read with the declared offset; a held block gives no row and the check
      is read there; planted shifts of 8, 20 and +-32 ms; a flat record.
- [ ] 2.21 D20's sigma of far places (only if a far height is to be stated in centimetres, on the user's go).
- [ ] 2.22 D19 and D20, the rest (with 2.28): unbroken spans for every term; the jump list from the rows' own
      residuals, pairs followed by their returns; candidates through confirmation; tests.

## 2e. Recording 9 (design D21 to D27; each task on the user's go)

- [x] 2.23 R22, the comparison set of recording 9 frozen (`rec9\freeze_r22.py`, `rec9\r22\`); closed 2026-11-28 with
      the limits fixed by the user (D27).
- [ ] 2.24 D22, the free-space measure (Opus high; about a day): a command of its own; tests on the scene made per
      firing; tolerances fixed there. Then read, no fit: recording 9's frozen places on the stations' and the fits'
      trajectories. **Stop: the numbers to the user.**
- [x] 2.25 D25: the rests read on recording 9 (6.0 s and 227.0 s), the ends carried, pairs per leg, the state saved,
      the check's largest stretches listed; 57 tests pass.
- [ ] 2.26 D23, the fit of a place (Opus high; about a day): the times that see a place, named; knots that move and
      views that observe; anchors as measurements; the join's report (R25). Tests: a made-up stair fitted without one
      of its viewing intervals stays doubled and says which is missing; a misplaced anchor does not bend the inside
      beyond its sigma; nothing outside moves. Then the first portion (the far end with the raised part, about 108-152
      s) set up, not judged.
- [ ] 2.27 D24's test on that portion (Opus high; about 2 hours). **Stop (Fable high): the step rule is chosen.**
- [ ] 2.28 The chosen rule built, with 2.22. The portion fitted until settled: R25, R26, R27, R18 and R21, the prior on
      and negligible (D17); then a second portion of recording 9 with the same constants. **Stop: the numbers to the
      user; a regression holds 2.29.**
- [ ] 2.29 The acceptance on recording 9: the portions named beforehand, fitted; the cloud of the whole recording; the
      table R18 to R27 with every place not judged and every stretch unresolved. **Stop (Fable high): the user's look.**
      Then, with the user: 2.11 and 2.12 (free space into the fit), group 3.

## 2f. The position along (design D26)

- [x] 2.30 The stations' "hidden" rule and report (with `passage-stations-and-standing-hold` task 2.8): recording 9
      18 -> 20 joins, the view at 154 s placed +3.49 m, sigma 1.74 -> 0.30 m; Livox 3 unchanged, Livox 4 still without
      a join; 33 tests.
- [x] 2.31 The exploratory fit of recording 9 from the corrected stations (`rec9\fit9_d26`): ghosts and the doubled
      stair gone, the floor rises 0.7 degrees at 33.5-40 m; the user: "yes except the bent it looks better".
- [x] 2.32 The measure of the position along (`tools/along_check.py`, 10 tests); read on recording 9 (D27).

## 3. Close

- [ ] 3.1 `rec9\results_fit.md`: what the joint fit recovers and what it cannot, and what a production form has to do.
      The conclusion reviewer on it (one agent, on the user's go).
- [ ] 3.2 The check register recorded from a clean tree. **Stop: the user decides on the production form (a new
      change) and on what goes to master.**
