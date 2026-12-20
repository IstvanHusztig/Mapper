# Tasks

Release only. Numbers before verdicts; a **Stop** waits for the user. Design work on Fable high, runs and checks on Opus
medium. Branch `feature/2026-12-20-ground-pattern` (worktree region-a), based on the trial branch.

## 1. The measurement and the term

- [x] 1.1 The picture and the match in `src/domain/ground_pattern.{h,cpp}` (design D1, D2), tests on made-up floors
      (known shift, uniform floor, too few common cells, a shift at the edge).
- [x] 1.2 The term beside the origin fix, target and weight in `WindowNoiseModel`, the source `ground_pattern` in the
      per-term table and `--term-scale` (D3); tests of the term and of the table's sum.
- [x] 1.3 The loop: the reference in `WindowLoopCarry`, the measurement in `prepare_window`, the fill in
      `finish_window` and `rebuild_window_loop`, the capture's refusal (D6); settings, hash, `setting_reach`,
      descriptions; golden TOML files in their own commit.
- [ ] 1.4 The reading (D5): feature columns, the record's columns, the summary line.
- [ ] 1.5 Build; tests; the clean-code reviewer; step checks with the setting off: every guard IDENTICAL.

## 2. The forest

- [x] 2.1 Windows 60-230 by replay from the record, setting on: distance per 10 s against the steps; four variants
      (damping 5.0 / 5.5, stop rule on / off): ends apart (about 4 min each).
- [ ] 2.2 The whole recording once (about 45 min): start-to-end before the loop closure, the loop closure's outcome,
      `verify-run`; the result's folder for the user's look.
- [ ] 2.3 **Stop: the numbers and the map to the user.**

## 2b. Every surface (design D0, step 2; after 2.1 shows the floor works inside the odometry)

- [ ] 2b.1 The picture as cells in space, every point within range; tests with a patterned wall and a patterned
      ceiling (a known shift along them found), a bare wall (no answer); the floor's tests still pass.
- [ ] 2b.2 The time per window measured; the forest's windows 60-230 again (must equal the floor's result within the
      spread of 2.1).

## 3. How general

- [ ] 3.1 Livox 3 once with the setting on: difference from its baseline, wall pairs.
- [ ] 3.2 Recording 9 by `--from-snapshot` is not possible (the odometry changes): the reading alone on its saved
      result first (share of windows with a clear match in the passage), then one run on the user's go.
- [ ] 3.3 **Stop (Fable high):** used everywhere or only in weak sections (D4); the sigma; what follows of D7.
- [ ] 3.4 The user's decision: on in the Livox settings (new baselines), kept off, or removed.

## 4. Close

- [ ] 4.1 Knowledge files, the guide, CLAUDE.md, roadmap, tracker R73, the docs index.
- [ ] 4.2 Register, master reviewer after the push, archive.
