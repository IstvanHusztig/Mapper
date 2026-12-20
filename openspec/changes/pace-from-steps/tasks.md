# Tasks

Release only. No run and no agent starts without the user's go; each step names its cost. Numbers before verdicts; a
stop marked **Stop** waits for the user. Models: measuring and building on Opus medium; the stops' readings and the
design decisions on Fable high.

## 1. The step model against the scans (Python, no dMapper run)

- [ ] 1.1 Copy the evidence of 2026-12-20 (`forest_evidence.txt`, the scripts that made it, the dog and scene tables)
      from the session's scratch folder to `experiments/odometry_check/stop_rule/forest/`, with a `results.md`.
- [ ] 1.2 `tools/gait.py check` (design D1): walked stretches the scans hold, leave-one-stretch-out calibration,
      relative error per stretch and per window, correlation between neighbouring windows; `tests/test_gait.py` with a
      made-up walk (known step length, a planted 5 % stretch) and the `ő` in a path. About 2 h.
- [ ] 1.3 Run it on the existing results of the forest, Livox 3, Livox 4 and recording 9 (minutes; no dMapper run).
      The table per recording into `results.md`.
- [ ] 1.4 **Stop (Fable high): gate G1** (median at most 5 %, 95th percentile at most 10 % per recording with five or
      more stretches). Missed: the numbers to the user, the change stops here.

## 2. The term, off by default

- [ ] 2.1 The step reading and the step model in `src/domain` (ported from `tools/gait.py`; the constants frozen with
      the Python's), tests on synthetic IMU and one comparing both on a recorded IMU file.
- [ ] 2.2 The pace term beside the accelerometer's terms (design D3), its weight in `WindowNoiseModel`, the source
      `pace` in the per-term table and in `--term-scale`; a test of the term on its own equations
      (`tests/window_terms_test.cpp`) and of the table's sum against the solve.
- [ ] 2.3 `[pace_from_steps] use_pace_from_steps`: TOML, settings hash, `settings_refusals`, `setting_reach`, the
      settings editor's description; golden TOML files in their own commit.
- [ ] 2.4 Step checks with the setting off: every guard IDENTICAL; the register: additions only.

## 3. The second round

- [ ] 3.1 The weak walked sections from the first round's readings (design D4, the readings rule's own function), with
      tests on synthetic windows.
- [ ] 3.2 The second round in the window loop through `rebuild_window_loop` (design D5): progress, Pause, cancel, the
      stage durations; tests on the synthetic routes (R2's blind middle walked with planted steps): windows before the
      section bit-identical, no section: no second round.
- [ ] 3.3 The window record's columns and the manifest's model (a new schema that reads the old), the results JSON
      block, the log's summary line, `--probe report`; replay of a second-round window bit for bit (test).
- [ ] 3.4 The replay-only option that forces the projection on in named windows (design D7.1), with a test.
- [ ] 3.5 The clean-code reviewer on the change; step checks, setting off: every guard IDENTICAL.

## 4. Measured (the user's go for each; design D7, limits frozen there)

- [ ] 4.1 Planted weak sections: three held stretches of the forest and two of another recording, by replay (about
      5 min each).
- [ ] 4.2 Noise floor: the forest's windows 60-230 with the term, damping 5.0 / 5.5, stop rule on / off (four replays,
      about 4 min each).
- [ ] 4.3 **Stop (Fable high):** 4.1 and 4.2 against their limits; go on or stop.
- [ ] 4.4 The whole forest recording once (about 50 min): start-to-end before the loop closure, the loop closure's
      outcome, the two marked places prepared for the user's look (`verify-run`, `verify-map`).
- [ ] 4.5 Livox 4 and recording 9 once each, before and after, with `tools/wall_pairs.py` on their frozen sets.
- [ ] 4.6 The end runs with the setting off (full 44, Livox 3, 44_short): IDENTICAL.
- [ ] 4.7 **Stop: the numbers and the maps to the user.** Their decision: on in the Livox settings files (then new
      baselines in their own commit), kept off, or removed.

## 5. Close

- [ ] 5.1 Knowledge files (inertial, noise-budget, front-end, verification), the guide's terms and the settings page,
      CLAUDE.md's Run section, `docs/roadmap.md`, tracker R73; `python tools/build_docs_index.py`.
- [ ] 5.2 The check register recorded, the master reviewer after the push, archive.
