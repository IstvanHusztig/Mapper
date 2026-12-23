# Tasks

> **Not built (the user, 2026-12-23).** The advance is about 2 mm/s in the median, while the solve moves the start velocity
> 17-37 mm/s from its prior anyway. No gain was shown: Livox 3 ends at most 2.7 cm apart; Livox 4 43.5 cm apart, mostly
> where the scans hold almost nothing, so it says nothing about better or worse. In such sections the surface pattern now
> measures the travel where the surfaces carry a pattern (the two were not measured together). Building it would need a
> new measurement and new baselines. The flaw F2a stays a recorded weakness and the marker K3 stays `should_fail`.
> The code existed only on branch `region/inertial/2026-12-12-start-velocity-over-gap` (commits 58f5ebce and 4bf05a89,
> the branch deleted 2026-12-23), never in master: the ticks of tasks 1.2 and 1.3 mean done on that branch only. Task
> 2.4 dates the start of the Livox 4 difference wrongly (at 179-183 s): see the P4a row of `docs/roadmap.md`.

## 1. Decide and implement

- [x] 1.1 Settle the source of the acceleration over the gap (design decision 1); check the unused last-node sample in `accelerometer_term.cpp` and how the window's acceleration is stored (`imu_acc`, world frame, offset)
      Settled 2026-12-12 (design decisions 1-3, with the measurements): the previous window's last sample, its solved
      last-node attitude, the gravity after the fold; guard at 3 node spacings and at rest. `imu_acc` is the specific
      force in the body frame in the accelerometer's units (g); the world acceleration is `(R f - gravity) * to_mps2`
      minus the window's offset, which starts at zero in every window and is folded into the gravity vector afterwards.
- [x] 1.2 (on the branch only) Advance the prior mean in `prepare_velocity_state` (the start-velocity prior; the joint-covariance path was removed with layer 2 on 2026-11-25), with the gap guard; at rest and without a carried velocity unchanged. The last node's world-frame specific force goes into the carry in `update_acc_term_after_window` (window capture format 4; older captures load without it)
      Done 2026-12-12: `WindowLoopCarry::handoff_force(_valid)` set in `update_acc_term_after_window`, the advance and
      its guards (rest, no sample, gap not positive or over 3 median node spacings) in `prepare_velocity_state`; capture
      format 4 (`WindowCapture::handoff_force_in_file`, one replay log line for an older file). Release only: 512 unit
      tests pass, the failing assertions are the known markers K4, K6, K7, K9.
- [x] 1.3 (on the branch only) Remove `doctest::should_fail` from `unit case K3 marker`; add a case for a data gap. The K3 characterisation
      case (the unmoved mean) becomes the positive case, the carry's sample set in its fixture: a changed check and a
      removed marker, which go to the user with the check register (design decision 4)
      Done 2026-12-12 (approved by the user with decision 1.1): both K3 cases assert the true start velocity (to
      1e-9 and 1e-4 m/s); a new case for the guards (2 spacings advanced, 4 spacings and no sample not); a capture
      test for format 4 and 3.

## 2. Measure

- [x] 2.1 Release build and `tools/step_checks.py` in a standing region worktree; report which guards, replays and 44_short move and by how much (no verdict)
      2026-12-12, region-a at 58f5ebce (Release only): build, 512 unit tests and 686 tool tests pass; both guards
      IDENTICAL; replay 44_short 20-40 s 1 of 21 windows identical, largest difference 1.8 mm / 0.20 deg; replay Livox 3
      100-130 s 1 of 84, 3.1 mm / 0.058 deg; no last iteration differs (forced); 44_short 9 of 11 files different, no
      window at the time limit; check register: 4 assertions changed, 1 case removed (K3, approved), additions.
      On the 44_short replay the advance is 1.56 mm/s in the median (3.42 max), 0.39 (0.85) of the prior's sigma; the
      solved start velocity is 36.9 mm/s from the prior before and 39.1 after (median).
- [x] 2.2 Replays of the Livox 4 turn windows (369 to 378) before and after: start-velocity move, normalised move, claimed sigma
      2026-12-12: capture 131.7-135.8 s (windows 367-378) from a master run (e9c7d2ef code, `settings/livox-vertical.toml`,
      `experiments/p4a_gap/livox4_turn`), replayed by the master and the branch build. Advance 2.09 mm/s median (3.24
      max), 0.29 (0.70) of the prior's sigma (4.6 to 13.7 mm/s); prior to solved start velocity 17.2 -> 16.7 mm/s
      median, 35.9 -> 34.2 max; velocity chi2 14.4 -> 15.3 median, 67.7 -> 61.6 max; normalised start-velocity move
      8.8 -> 8.2 median, 32.7 -> 29.8 max; poses differ from the capture by at most 0.28 mm / 0.0007 deg.
- [x] 2.3 Re-run the synthetic loop tables (R1, R2, R3) and compare the end-velocity readings
      2026-12-12, 10 seeds, settings `on` and `shipped` (the two give the same runs now), master and branch build
      (`experiments/p4a_gap/tables/before`, `after`; valid seeds R1 10, R2 5, R3 10 on both sides). Before -> after,
      all windows: end-velocity error RMS R1 61.06 -> 61.58 mm/s, R2 228.1 -> 200.9, R3 15.91 -> 15.95; velocity NEES
      per dof (mean) 15.19 -> 15.38, 11.63 -> 5.05, 0.91 -> 0.91; velocity chi2 median 4.08 -> 3.95, 2.09 -> 1.99,
      1.60 -> 1.63; normalised start-velocity move median 2.44 -> 2.35, 1.37 -> 1.29, 0.90 -> 0.92; end error (mean)
      10.7 -> 11.0 mm, 1737 -> 1784 mm, 25.8 -> 25.9 mm (seeds better / worse 3/7, 2/3, 4/6).
- [x] 2.4 Full runs (44, 44_short, Livox 3, Livox 4) as a measurement against the old baselines (`--tolerance`, `tools/trajectory_seams.py`), one after another
      2026-12-12, branch build at 58f5ebce, one after another, no window at the time limit; before = the baseline
      folders, for Livox 4 a master run of the same day (`experiments/p4a_gap/livox4_turn/run`, `run_after`; both
      with `log_window_terms`). Largest position difference (`trajectory_seams.py`): Livox 3 2.7 cm, 44_short 2.5 cm
      (neither ever above 5 cm); Livox 4 43.5 cm at 181.4 s (above 5 cm from 95.3 s, longest stretch 211.7-297.9 s);
      44 62.4 cm at 274.8 s (above 5 cm from 10.7 s, 50 cm from 59.8 s). Advance over the whole Livox 4 run: median
      2.03 mm/s, p95 4.20, max 6.81 (0.38 / 0.85 / 1.36 of the prior's sigma); Livox 3 100-130 s replay 1.95 / 4.02 /
      6.64 (0.43 / 0.95 / 1.63). Livox 4's difference starts in the blind stretch at 179-183 s (windows 498-510,
      information ratio 0.006-0.09 in both runs): prior to solved start velocity up to 372 mm/s before, 818 (window
      498) and 1175 mm/s (window 508) after; largest speed 1.42 -> 1.81 m/s, largest pitch bend 0.27 -> 0.61 deg;
      bias-high windows 3 -> 0. The verdict summaries of all runs: the session's report. `run_health.py` NOT MEASURED
      (the runs have no `log_window_diagnostics` lines).
- [ ] 2.5 If the maps differ, the seven-member sweep on Livox 4 (`verify-robustness`), before and after; overlapping envelopes are inconclusive
      not done: the change is not built (the user, 2026-12-23).

## 3. Decide

- [ ] 3.1 Show the numbers and the before/after maps to the user; no verdict before the user's look
      not done: the change is not built (the user, 2026-12-23); the maps were not put forward for a look.
- [ ] 3.2 On the user's decision: re-record the manifests and baselines in their own commit, update `docs/regions/inertial.md` (F2a) and `docs/code-review-tracker.md`, archive the change
      not done as written: the user's decision is not to build it (2026-12-23), so no manifest or baseline changes; F2a is
      noted as a recorded weakness in both documents and the change is archived unbuilt.
