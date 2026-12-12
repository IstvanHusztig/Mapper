# Tasks

## 1. Decide and implement

- [x] 1.1 Settle the source of the acceleration over the gap (design decision 1); check the unused last-node sample in `accelerometer_term.cpp` and how the window's acceleration is stored (`imu_acc`, world frame, offset)
      Settled 2026-12-12 (design decisions 1-3, with the measurements): the previous window's last sample, its solved
      last-node attitude, the gravity after the fold; guard at 3 node spacings and at rest. `imu_acc` is the specific
      force in the body frame in the accelerometer's units (g); the world acceleration is `(R f - gravity) * to_mps2`
      minus the window's offset, which starts at zero in every window and is folded into the gravity vector afterwards.
- [ ] 1.2 Advance the prior mean in `prepare_velocity_state` (the start-velocity prior; the joint-covariance path was removed with layer 2 on 2026-11-25), with the gap guard; at rest and without a carried velocity unchanged. The last node's world-frame specific force goes into the carry in `update_acc_term_after_window` (window capture format 4; older captures load without it)
- [ ] 1.3 Remove `doctest::should_fail` from `unit case K3 marker`; add a case for a data gap. The K3 characterisation
      case (the unmoved mean) becomes the positive case, the carry's sample set in its fixture: a changed check and a
      removed marker, which go to the user with the check register (design decision 4)

## 2. Measure

- [ ] 2.1 Release build and `tools/step_checks.py` in a standing region worktree; report which guards, replays and 44_short move and by how much (no verdict)
- [ ] 2.2 Replays of the Livox 4 turn windows (369 to 378) before and after: start-velocity move, normalised move, claimed sigma
- [ ] 2.3 Re-run the synthetic loop tables (R1, R2, R3) and compare the end-velocity readings
- [ ] 2.4 Full runs (44, 44_short, Livox 3, Livox 4) as a measurement against the old baselines (`--tolerance`, `tools/trajectory_seams.py`), one after another
- [ ] 2.5 If the maps differ, the seven-member sweep on Livox 4 (`verify-robustness`), before and after; overlapping envelopes are inconclusive

## 3. Decide

- [ ] 3.1 Show the numbers and the before/after maps to the user; no verdict before the user's look
- [ ] 3.2 On the user's decision: re-record the manifests and baselines in their own commit, update `docs/regions/inertial.md` (F2a) and `docs/code-review-tracker.md`, archive the change
