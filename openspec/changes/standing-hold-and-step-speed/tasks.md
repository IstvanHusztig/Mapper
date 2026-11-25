# Tasks

All code on the branch `narrow-experiment` (the user, 2026-11-25); nothing of this change goes to master before the
user says so. Experiment folder: `C:\Users\User\Downloads\dLidar\experiments\passages\gait\`. Release only. No run and
no agent starts without the user's go; each stage below names what it costs. Numbers before verdicts; the user judges
the maps.

## 1. Prototype (design D5; no dMapper run, no agent)

- [ ] 1.1 `tools/gait.py detect <recording>`: the state per 0.36 s, the step rate and the two test values from the raw
      IMU file; tests in `tests/test_gait.py` on made-up signals (a 2 Hz walk, a stride peak under 1.4 Hz, standing
      with a turn, travel without steps, a change of state). Done when the tests pass.
- [ ] 1.2 Detection on scans 5 and 6 and the two earlier Livox recordings, against what is known (rests, the three
      far-view stretches of scan 6, its unbroken walk back, steps out against back in scan 5). Done when the table is in
      `results.md`.
- [ ] 1.3 `tools/gait.py calibrate <result>...`: speed against step rate on the windows where the scans hold the
      travel, from the existing results of the two earlier Livox recordings; the two constants, the relative error per
      recording and per stretch. Done when the fit and its residuals are in `results.md`.
- [ ] 1.4 The known answer (D5.3) and the arm's motion (D5.4) on scan 6. Done when both are in `results.md`.
- [ ] 1.5 The numbers and the proposed limits to the user. **Stop: on the user's go the rule is frozen in
      `RULE.md`; if D5's stop condition holds, the change ends here with the finding.**

## 2. The code (only after 1.5; one region agent at a time, each on the user's go; step checks about 8 min each)

- [ ] 2.1 `src/domain/gait.{h,cpp}`: the reading from IMU samples and orientation, the limits from `RULE.md`; tests on
      the model walker (the three scenarios of the spec, a change of state, bit-equal for the same input). The reading
      on `Window`, set once per run before the window loop; columns in `window_features.csv`.
- [ ] 2.2 The settings (D4) in `OdometryConfig`, `toml_io` (with `added_later` defaults), the golden TOMLs in their
      own commit; the weights in `build_window_noise_model`, the `noise budget` and `window noise` lines; tests of
      the weights and of the off case.
- [ ] 2.3 The standing hold (D2): the two terms next to `add_zero_velocity`, the anchor in `WindowLoopCarry`; tests of
      the terms on their own equations, of the anchor's start and end, and the spec's stop scenario on a synthetic
      route.
- [ ] 2.4 The step speed (D3): the term, its linearisation and its fallbacks; tests on its own equations (a known
      travel, a zero iterate, a window not walking) and the spec's blind-stretch scenario.
- [ ] 2.5 The window capture file's new format with the readings; older captures load; the refusal with a term on and
      no readings; the per-term table's two rows.
- [ ] 2.6 The step checks on the branch (all guards IDENTICAL with the terms off; the register: additions only).
      Done when they hold.

## 3. The corridor (only on the user's go; about 8 min per run, one at a time)

- [ ] 3.1 Scan 6, loop closure off: the standing hold alone, the step speed alone, both. E1 to E4 of design D6 for
      each beside `livox6_r100`. Done when the table and the three clouds' paths are with the user.
- [ ] 3.2 Scan 5 with both; scan 6 with both and loop closure on. Done when their rows are in the table.
- [ ] 3.3 The conclusion reviewer on the table. **Stop for the user's look and decision.**

## 4. The rooms (only on the user's go; 20 and 35 min)

- [ ] 4.1 The two earlier Livox recordings with both terms on: E5. Done when the differences, the run checks and the
      clouds' paths are with the user. **Stop for the user's decision on the settings file and on the merge.**

## 5. Close (on the user's decision)

- [ ] 5.1 Docs: the guide's Fundamentals (gait reading, standing, step speed, in general words), the pipeline page,
      `CLAUDE.md`, `docs/regions/inertial.md` and `noise-budget.md`, `tools/README.md`, `docs/provenance.html`
      (sources: the research's section 2), `checks/instruments.toml` (the tool); the docs index rebuilt.
- [ ] 5.2 The step checks and the end runs; the register recorded; the master reviewer; archive.
