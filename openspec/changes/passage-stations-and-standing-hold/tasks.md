# Tasks

All code on the branch `narrow-experiment`; nothing of this change goes to master before the user says so. Recording 9
is the only recording (the user, 2026-11-28). Experiment folder: `C:\Users\User\Downloads\dLidar\experiments\passages\`.
Release only. No run and no agent starts without the user's go; each step names its cost. Numbers before verdicts; the
user judges the maps.

## 1. Done before (kept as the record)

- [x] 1.1 `tools/gait.py` with `tests/test_gait.py`.
- [x] 1.2 The standing hold as first built (one pin per node), off by default: `src/domain/gait.{h,cpp}`,
      `add_standing_hold`, settings, tests; step checks with it off: every guard IDENTICAL.

## 2. Prototype of the stations (design D7)

- [x] 2.1 `tools/passage_stations.py stretches`: blind stretches and their directions from a run's readings (D2), with
      tests.
- [x] 2.2 `faces` (D3), with tests.
- [x] 2.3 `stations`: views joined into a map of faces (D4), with tests.
- [x] 2.4 `place` (D5), with tests.
- [x] 2.8 Hidden means in the sightline (2026-11-28, with `revisit-joint-fit` task 2.30): on recording 9 the view of
      153.75-155.25 s now joins; refused joins reported with their reason, bridged stretches with their sigma; tests for
      a side opening's wall and a wall with a doorway; 33 tests (`rec9\results_stations.md`).
- [x] 2.9 Robustness on recording 9 (S3, S4; Opus; about 15 min of machine time, on the user's go): `sight_share` and
      `sight_cell_m` varied one at a time, the join order reversed, each station withheld in turn. Done when the table
      is in `rec9\results_stations.md`. Done 2026-11-29 (`rec9\robust9.py`, 11 min): S3 all 21 views within 2.5
      sigma (largest 1.87); the reversed order keeps all 20 joins; S4's limit exceeded by 5 of the 7 constant
      variants: the view of 161.75-163.75 s is lost at share 0.4, that of 153.75-155.25 s at 0.6 and 0.7; both hold
      at 0.3 and 0.5 (largest move 3.14 m at 161.75 s, 10 sigma). Cause (`rec9\candidates9.py`): 18 shifts with 2 or
      more agreeing faces, the taken one unique only through single line-of-sight verdicts.
- [ ] 2.7 The conclusion reviewer on the prototype's results (one agent, about 30 min, on the user's go). **Stop
      (Fable, high): on the user's go the rule is frozen in `stations\RULE.md`.**

## 3. The stage (design D1 to D5; after 2.7; Opus high; one region agent in its worktree; about 2 to 3 days)

- [ ] 3.1 `src/domain/passage_faces.{h,cpp}`: faces from points and rotations, with the rays down the middle and the
      outlines the line-of-sight test needs; tests on made-up passages, the same input bit for bit.
- [ ] 3.2 `src/application/passage_stations.{h,cpp}`: stretches from the readings, the joins of D4 with the
      line-of-sight test, the refused joins with their reasons; tests (S5).
- [ ] 3.3 The placement and the stage in `post_process` before the loop closure; the readings' along-direction sigma
      and its use by the readings rule; `passage_stations.csv` (stretches, faces, joins, refused joins with reasons,
      stretches without a station with their sigma, moves) through the result sink; the log lines; settings
      `[passage_stations]` outside the odometry settings hash; tests (off keeps the results, repeatable).
- [ ] 3.4 The step checks with the stage off (every guard IDENTICAL; the register: additions only).

## 4. Recording 9 through dMapper (on the user's go; Opus medium)

- [ ] 4.1 Recording 9 from its odometry snapshot (`fine_time\livox9_r100`) with the stage on (about a minute): S1, S2
      and S7 against the prototype; whether the loop closure then pulls the passes together in height (measured, no
      change); Livox 3 and 4 from their snapshots: S6.
- [ ] 4.2 The conclusion reviewer on the numbers. **Stop: the user's look at the cloud (S8); the decisions on the
      settings file, the standing hold (D6) and the merge.**

## 5. The standing hold (only on the user's decision at 4.2)

- [ ] 5.1 Corrected (one bounded measurement per window, sigmas from the motion at recording 9's rests, its row in
      the per-term table, the capture format), or removed; step checks, every guard IDENTICAL with it off.

## 6. Close (on the user's decision)

- [ ] 6.1 Docs: the guide's Fundamentals (blind stretch, face across a passage, station, line of sight), the
      pipeline page, `CLAUDE.md`, `docs/regions/back-end.md`, `tools/README.md`, `docs/provenance.html`,
      `checks/instruments.toml`; the docs index rebuilt.
- [ ] 6.2 The step checks and the end runs; the register recorded; the master reviewer; archive.
