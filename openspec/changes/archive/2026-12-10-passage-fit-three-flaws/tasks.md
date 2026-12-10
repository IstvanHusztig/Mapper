# Tasks

Rules: the back-end region agent works in the standing worktree `region-a` on its own branch and hands it back; the
gyro derivative (group 2) at high effort; no full runs by the agent (group 6 is the orchestrator's, at night, one
heavy job at a time); no C++ build while a batch of runs is going on the main tree; a changed or removed check goes
to the user; numbers before any verdict.

## 1. The list

- [x] 1.1 Every rounding site in the stage and the Python (design D4), classed "imitates a printed file" or "the
      method", with file and line. Verify: the list in the hand-back; no code changed yet.
      Done 2026-12-09: the list in the hand-back (imitating: the stage's along_of .2f/.3f, the witness reading's .4f,
      millisecond() for the ranges, the gyro scale divided out; the Python's placement .2f/.3f, between rows .4f, the
      chain's --range .3f. Method: the 1 cm grid of candidate shifts, the 0.1 s travel grid, the knot counts, the voxels).

## 2. The exact gyro bias derivative (design D1, D2, D5)

- [x] 2.1 Python: the finite-difference test on walks turning 0.06 and 0.3 rad/s (theta and bias columns) and the
      straight walk; it fails today on the bias columns. Verify: the test's failure today, recorded.
      Done 2026-12-09 (`GyroColumns`): on c288a1c2 the bias columns' cost gradient is 1.2e-2 / 6.9e-2 / 2.25e-1
      relative off (0 / 0.06 / 0.3 rad/s), the Jacobian 4.6e-3 / 8.7e-3 / 3.3e-2; the theta columns' cost gradient
      holds (<= 1.9e-8), their Jacobian is 4.0e-3 off (design D2). The user decided (2026-12-09) to fix the theta
      columns too: the test then checks their Jacobian to the bias columns' tolerance and fails on 126 of 126
      columns before the fix (fd/python_theta_test_before.txt).
- [x] 2.2 Python: `gyro_rows` with the columns of D1. Verify: 2.1 passes; the other Python fit tests pass.
      Done 2026-12-09: bias cost gradient <= 1.4e-9, Jacobian <= 1.6e-10 relative, with J_l^-1(e) (D1's J_r^-1(e)
      leaves 6.3e-3 to 6.7e-3). The theta columns J_l^-1(e) G^T R_q^T (= J_r^-1(e) R_{q+1}^T): Jacobian 4.0e-3 -> 6.2e-11.
      test_revisit_fit.py 138 pass at a6aabb15 after two values changed (the bit-for-bit digests, moved by
      7.4e-9 m; the witness row's digits); gyro_rows 0.192 -> 0.255 s on 1001 knots (bias columns only), 0.143 -> 0.231 s with the theta columns
      (time_gyro_rows_theta.txt).
- [x] 2.3 C++: the same test in `tests/revisit_terms_test.cpp` (fails today), then `revisit_terms` with D1.
      Verify: it passes; the other passage and revisit tests pass.
      Done 2026-12-09: built at cadabd8f (bias test first) 24 assertions fail (bias cost gradient, e.g. -390.32 by
      the finite difference against -479.41 by the rows); at a1c6a10c (theta test first, bias fixed) 1676 fail
      (knot columns 2.1e-3 off, limit 9.9e-5); at b4ccd6f9 `-tc="revisit*,passage*"` 152 of 152 cases pass
      (cpp/tests_fix2.txt; one commit earlier 151, a refused state's message, put right in b4ccd6f9).

## 3. The gyro scale (design D3)

- [x] 3.1 Python: the fit scales the raw gyro by the settings' `gyro_scale_x/y/z`, one log line; the chain hands the
      settings on; the state exchange notes scaled samples. Verify: the test with 1.004; the chain's tests pass.
      Done 2026-12-09: `--settings` (log line "gyro scale x/y/z ... applied"), the chain passes it to fit and check, the
      state carries `gyro_scale`; the stage no longer divides the scale out and refuses a Python state without the
      array or with another scale. `GyroScale` passes; test_passage_chain.py 113 pass.

## 4. Full precision (design D4)

- [x] 4.1 Python: the stations and witness files with full digits, read back exact. Verify: the round-trip test.
      Done 2026-12-09: placement, between rows and the chain's ranges with %.17g; `FullDigits` passes.
- [x] 4.2 C++: the rounds of class "imitates" removed, the "method" ones commented. Verify: the station time and
      witness tests; the other passage tests pass.
      Done 2026-12-09: along_of, the witness reading and the ranges as computed (millisecond() removed); the witness
      case with every digit; passage_stage_test's state cases gain "no gyro_scale" and "scaled otherwise"; 152 of 152
      passage and revisit cases pass.

## 5. The checks on the branch

- [x] 5.1 The port check (`tools/passage_port_check.py`) one update exact on the new method, from a state made by the
      new Python. Verify: its output in the hand-back.
      Done 2026-12-10 by the back-end agent on the capture of the first reference run (`p3_refs/rec9_d1`, master's
      exe; outputs and scripts in `experiments/regions/back-end/2026-12-10-port-check/`, no code change). Stations
      8 of 8 hold, portions 2 of 2 (the same range, 16.268171760000001 - 215.74830413999999 s). With the Python's
      inputs: update 1.1 holds in 13 of 13 items (gyro matrix 6.81e-16, gradient 4.15e-14; applied step within
      5.16e-13 m), update 1.2 in 12 of 12 (applied step within 2.34e-12 m). With the C++'s own inputs: 1.1 holds in
      12 of 13 (gyro: matrix 2.01e-9, gradient 7.82e-7 against the limit 1e-9; applied step within 5.37e-9 m), 1.2
      in 10 of 12 (gyro gradient 1.29e-6; the start's prior gradient 1.13e-9; applied step within 9.41e-9 m). The
      inputs differ by 2.19e-7 rad/s in the gyro (1.18e-7 on 2026-12-07, when the gyro item also differed, gradient
      3.23e-7); the agent's simulation gives 2.187e-7 for two float roundings of the debiased, scaled sample
      (`remove_gyro_bias_from_rests` unscales, debiases and stores a float again), not measured in the C++. Levels
      2-5 and later updates not checked. Found on the way: `tools/loop_graph.py read_capture` reads capture
      formats 1-4, dMapper writes format 5; the Python tools were given a format-4 copy (the appended block cut).
- [x] 5.2 `tools/step_checks.py` in the worktree (after the main tree's batch is done): 44_short and the replays
      bit-identical, the tests and the register; changed assertions listed for the user. Verify: its summary.
      Done 2026-12-09 at b4ccd6f9 (step_checks_b4ccd6f9.log): build ok, 452 of 452 C++ cases, 671 tool tests,
      characterization and loop guard identical, both replays and the term table identical, 44_short identical
      (11 files, 0 time-limit windows); the register: 7 assertions changed, 1 case removed (renamed), confirmed
      by the user on 2026-12-09.
- [x] 5.3 Hand-back: branch, the rounding list, the tests' before/after, the port check, the step checks.
      Done 2026-12-09, without 5.1: the captures of 2026-12-07 are refused by today's settings refusals, so the
      port check runs from a capture of tonight's first run (the orchestrator, with group 6). Read by the
      conclusion reviewer: nothing blocking; "exact" means the residual's Jacobian with the weight held fixed
      (design D2).

## 6. The reference runs (design D6; the orchestrator)

- [x] 6.1 Merge after the ownership check, the conclusion reviewer on the hand-back and the step checks on the main
      tree (no number changes outside the passage stage). Verify: `step_checks.py` on master.
      Done 2026-12-09: merge ec3f8a19; step checks on master at 71cb67aa ALL HOLD (452 of 452 C++ cases, 674 tool
      tests, register identical, characterization, loop guard, both replays and the term table identical, 44_short
      identical with 0 time-limit windows; `experiments/passages/p3_refs/step_checks_master.log`). Pushed with the
      user's yes (20729eba).
- [x] 6.2 The runs of D6 at night, one after the other, in one background script. Verify: every run's exit and
      health in its log.
      Done 2026-12-10 (`experiments/passages/p3_refs/`, master's exe; the table `collect.py`): recording 9 draws 1-3
      (draws 2 and 3 with one gyro sample changed by +-1e-6 rad/s, since recording 9 stops no window at the time
      limit), Livox 3, Livox 4, all exit 0, 0 time-limit windows; the Python chain (its fit restarted twice after
      stops for low memory; its kept odometry and capture runs taken with the build unchecked, as the chain allows,
      since the step checks had relinked the unchanged exe). Run health: no bent or fast window; the velocity-jump
      chi2 trigger on every run (recording 9 26/159, Livox 3 36/169, Livox 4 65/298).
- [x] 6.3 **Stop: the numbers to the user** (the gate on recording 9, the stations term per draw against the Python's
      spread, Livox 3 and 4's walls, the bias and placement moves). The user decides on new references.
      Done 2026-12-10: numbers shown, interpreted on Fable high after the conclusion reviewer (four corrections
      taken), the user's yes to the references of 6.4. Not measured: the Python's spread (one run), the C++'s bias
      (no table), Livox 4's wall pairs (the same trajectory as P2's replay, whose pairs stand).
- [x] 6.4 New references as decided; knowledge file (Known flaws closed), roadmap P3, `CLAUDE.md` only if a merge
      needs a line; archive.
      Done 2026-12-10: Python `p3_refs/py_chain`, C++ `p3_refs/rec9_d1` with d2 and d3 as its spread, the gate's
      comparison still `chain/gate_rec9`; `docs/regions/back-end.md` (the flaws closed, the fit's scatter along and the
      single-precision gyro input recorded), the roadmap. The spec delta's wording brought in line with what was
      built: the inverse left Jacobian (design D1), the straight walk's conditions, the port check's same inputs.
