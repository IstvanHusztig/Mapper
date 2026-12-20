# Tasks

## 1. The rule, switched off

- [x] 1.1 Change the draft to the one setting of D1 with the end velocity (D1-D3), refused below 0; verify with unit tests: two
  in a row, each of the three quantities alone holding the window, a step not applied, a step taken back by the step check.
- [x] 1.2 The setting loads, saves, has its description, counts as replayable and enters the hash only when not 0 (D8); the golden
  settings files regenerated in their own commit; verify with the settings tests and a test that a default hash is unchanged.
- [x] 1.3 Not in a replay with forced counts (D7); verify with the solver test and a record-and-replay test with the rule on.
- [x] 1.4 Guide and `docs/regions/solver.md` name the setting; verify with `tools/build_docs_index.py --check`.

## 2. The table of every iteration

- [x] 2.1 The table in the run's state (as its verdicts) and its CSV file, for a run and a replay (D4); verify with a test on the synthetic
  recording: the distances match the poses, the last row is 0, the result is bit-identical with it on and off.
- [x] 2.2 `tools/stop_rule_table.py`: per limit the figures of D5; verify with a Python test on a small made-up table with a known
  answer, one window creeping in one direction among them.
- [x] 2.3 Complexity check and clean-code review, then commit; verify: both window replays and 44_short bit-identical.

## 3. Measure and choose the limit

- [x] 3.1 Recording 9, odometry only, 100 iterations with the table (about 8 min, nothing else running); verify: poses equal
  `odometry_check/r9_iter100` bit for bit, no window at the time limit.
- [x] 3.2 Livox 3 the same way (about 12 min); verify: no window at the time limit. (No earlier run of it with today's
  odometry settings kept its windows; that the table changes nothing is shown by 3.1 and the checks of 2.3.)
- [x] 3.3 The table of limits for both, shown to the user with a proposed limit; done when the user has chosen one or dropped the rule.

## 4. Confirm

- [x] 4.1 One full run of recording 9 and of Livox 3 with the chosen limit (about 40 and 20 min); verify against 100 iterations: the
  position difference per section beside the two repeat runs, the places off along the passage (repeat runs 1 and 2 of 231), the
  wall pairs of Livox 3, the iterations and the times.
  Measured 2026-12-20 at 0.01 mm: recording 9 odometry 437.5 -> 50.3 s, map against 100 iterations median 2.0 / p95 6.3 / largest
  40 cm (repeat runs 0.7 / 2.6-5.1 / 11-36, whose raw odometry is identical, so they show the later stages' spread only), raw odometry up
  to 2.5 m away in the blind passage, 4 places off (repeat runs 1-3, accepted 4); Livox 3 largest 1.7 cm, wall pairs equal.
  Cause traced 2026-12-20 by three replays of recording 9, windows 101-212 from the same start (`stop_rule/trace`): the rule drifts
  1.80 m, starting damping 5.5 instead of 5.0 (100 iterations) 1.89 m, the same way, both breaking away at windows 175-176: each window there
  travels 60 mm otherwise (information ratio 0.01-0.02, the LiDAR holding 81 % along). The drift is the odometry's own fragility in the
  blind passage, not the rule's; 160-196 s was not traced.
  With the fine grid (`ndt_indoor`) at 1 / 0.5 / 0.1 of its weight, damping 5.0 and 5.5 part by 1.89 / 1.08 / 0.23 m. Distance along, windows
  101-212: finished maps 16.29-16.35 m (rule 16.29, 100 iterations 16.35); odometry 11.8 (base), 13.7 (5.5), 13.4 (rule), 13.1 / 14.2 (half),
  10.1 / 10.4 (a tenth): less weight makes the answer steadier, not right. Every one falls short; the passage fit makes it good.
- [x] 4.2 The user's decision to switch it on or not, recorded with the numbers in the tracker (C13), the roadmap (P11) and
  `docs/regions/solver.md`; switching on, with its baselines, only after it.
  Decided 2026-12-20 (the user, after looking at recording 9: "map is good, switch the stop rule on"): on at 1e-5 m in the two
  Livox settings files; the L2 settings unchanged (not measured there).
- [x] 4.3 Step checks on the branch, and the merge after the user's word; verify: everything identical with the rule off.
  Step checks 2026-12-20 (a6325398): guards, both replays, term table and 44_short identical, 696 C++ tests passed; open: one tool test
  (`test_passage_chain.py`, derived settings against recording 9's) must name `window_settled_step_m` as a known difference, and the
  user's word on it and on the pinned settings hash. Output: `experiments/odometry_check/stop_rule/step_checks.txt`.
  Accepted 2026-12-20 (the user): the test names the setting, the pinned hash, the changes the register lists; merged into master.
