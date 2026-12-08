# Tasks

**Parked 2026-12-03 (user):** waits for `revisit-joint-fit` 3.2, the user's decision on the production form of
placing a blind stretch (the passage work now places it with the stations and the revisit fit). Resume or drop then.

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
- [x] 2.10 D9, measured before built (Opus high; about 3 hours, machine time under 30 min; no change to
      `tools/passage_stations.py`): `rec9\evidence9.py` from the saved faces and the recording's cache. For every
      join of recording 9 at the moment before it is made, and every competing shift with two or more agreeing
      faces within reach: the five kinds of evidence of D9, each as a number. The table of how far each separates
      the taken shift from the others in `rec9\results_stations.md`. **Stop (Fable high): the evidence that goes
      into the rule, and the margin.**
      Done 2026-11-29 (`rec9\evidence9.py`, `rec9\diag_e2.py`): 8 of the 20 joins have competitors; the taken
      shift is best on E2 and E3 in all 8, on E4 and E5 in 6, on E1 in 4; E2 depends on the state of the maps (the
      154 s view's competitors 0.99 at its join, 0.22-0.52 when the maps meet later at sight_share 0.6).
      Corrected 2026-11-29 after Codex's review (`codex_lead_rule_review_answer.md`,
      `codex_review\lead_rule\`): E3 was predicted with joins made later; with only the earlier ones the taken
      shift is best on E3 in 5 of the 8 and the 115.25 s join lies 4.02 sigma from its prediction; the search for
      shifts is not complete (21 stretches missed at 6 joins; at 193.25 s one with two faces and no contradiction),
      so E2 separates at most 7 of the 8. The rule first proposed at the stop (E2 and E3 summed, margin 2) was
      withdrawn.
- [x] 2.13 The evidence as it stood at each decision (Opus high; about half a day, machine time under 15 min).
      (a) The search for shifts made complete in `tools/passage_stations.py`: every reachable stretch of shifts on
      which `min_faces` faces agree, not only the starts at single face distances; a test on faces at 0, 2.18, 10
      and 12 m against 0 and 2 m (the shift near +0.09 m is found); D4 otherwise unchanged; which of the 20 joins
      D4 then keeps (S12: a test that has to change goes to the user first). (b) In `rec9\evidence9.py`, two
      rounds: round 1 the joins with no other shift at all; round 2 every other pair of maps against that fixed
      map: each shift with its place in metres and in sigma (the shift between the two maps, both sides' own
      joins kept, nothing made later used) and each line-of-sight conflict with its ray count and the views it
      rests on. The tables in `rec9\results_stations.md`. **Stop (Fable high): the rule; whether Codex's further
      steps (frozen labels, planted cases, a comparison of policies) are needed.**
      Done 2026-11-29 (`rec9\search13.py`, `rec9\rounds13.py`; tables in `rec9\results_stations.md`): (a) 35 tests
      (33 unchanged, 2 added); recording 9 with D4: 19 joins, the 153.75/161.75 s map left ambiguous (+39.61 m, 3
      faces, against +35.70 m), 193.25 s 0.16 m from its place before. (b) Round 1: 15 joins, 14 at D4's relative
      places within 0.16 m, one false (100.75 to 43.75 s, +0.64 m against D4's +18.13 m; z -7.03 against the
      placement at the moment; the largest |z| of the other 14 is 4.38). With that join refused (a diagnostic
      variant, |z| > 5): the 154 s view is tied to 115.25 s at D4's relative place, and that map has one shift
      without a contradiction into the main map, D4's (z +1.44); two pairs keep a second clean shift within
      reach of the place (161.75/179.25 s into 85-106 s: +4.27 against +1.69 m; 193.25/196.25 s into 85-106 s).
- [x] 2.11 The rule of D9 as proposed after task 2.13 in `tools/passage_stations.py` (Opus high; about half a
      day; pending the rerun of S3 and S4 on the tool as it is, `rec9\robust13.py`): the veto by the place
      (`place_veto_sigma` 5; the placement with the joins made so far); every refused, ambiguous or vetoed pair
      reported as a candidate with its competing shifts (faces, contradictions with share and sample count, place
      in metres and sigma), no node moved; the tests of S11 and Codex's made-up cases (a chance match of two faces
      between two small maps far from its place is vetoed; a duplicated view adds no evidence; a missing outline
      is told from a seen obstruction); the spec's requirement on the face count rewritten; S12.
      Done 2026-11-29: `place_veto_sigma`, `place_predictor`, `place_system` (the placement's equations, `place`
      unchanged bit for bit), `sight_share_of`, `candidate_report`, the log lines; 40 tests (33 unchanged, 7
      added); the spec's requirement rewritten (two faces or the one closing wall, every shift considered, the
      veto, candidates), S4 restated with the user (no view joined at another place; a change between joined and
      candidate listed), S9 and S11 reworded. Recording 9 (`rec9\rule211\`): 19 joins, none vetoed (largest
      |z| 4.02, the view of 115.25 s), the result the same bit for bit as without the veto; one candidate, the
      153.75/161.75 s map, 21 shifts reported (+26.62 m: no contradiction, z -0.17; +35.70, +37.08, +39.61 m: no
      contradiction, z +2.89, +3.36, +4.21).
- [x] 2.12 Recording 9, Livox 3 and Livox 4 again from their saved faces (Opus; about 30 min of machine time):
      S9, S10, S6; S4 on every constant of the join's rule, `place_veto_sigma` among them; S3 and the reversed
      order (`rec9\robust9.py`).
      Done 2026-11-29 (`rec9\task212.py`, `rec9\robust212_rest.py`; tables in `rec9\results_stations.md`; runs and
      clouds in `stations\rule212\`): recording 9 19 joins, none vetoed, one candidate (153.75/161.75 s); Livox 4
      no join; **Livox 3 one join (+1.71 m, z +0.96, new with the complete search) and a move of 5.07 m through
      the walk carried after a one-view main map: S6 fails**; S3 holds (largest 1.79); S4 as restated holds in 10
      of 11 variants, exceeded at `place_veto_sigma` 3 (0.161 m against 0.15 m).
- [x] 2.14 A single view pins nothing (design D5, after task 2.12; Opus high; about an hour, runs of seconds): in
      `tools/passage_stations.py` only a map of two or more joined views carries a walk, the speed of the carry
      only from spans between joined views; where no station spans a walk the stretch is not moved. A test (one
      join of two views close together at a stretch's end moves nothing outside them). Livox 3 and Livox 4
      again: S6 as restated; recording 9: its placement against task 2.12's (each change listed).
      Done 2026-11-29 (`keep_unspanned`; the main map chosen among maps of two or more views; 41 tests, 40
      unchanged; `rec9\task214.py`, `stations\rule214\`): Livox 3 one join, the largest move 0.08 m, inside
      the join's own span (219-222 s; task 2.12: 5.07 m), 10.7 s of walking not moved; Livox 4 unchanged (no
      join, no move); recording 9 within 0.002 m of task 2.12. S6 as restated holds.
- [x] 2.15 The heading, measured before the stage is built (design D5; Opus high; about 2 to 3 hours, dMapper
      runs of minutes each, on the user's go): the stations' trajectory of recording 9 written into its odometry
      snapshot (`fine_time\livox9_r100`; a writer beside `tools/snapshot_trajectory.py`, positions only, checked
      by reading it back), dMapper from that snapshot with the settings of the snapshot's run; the wall angle per
      10 s slice (`rec9\pass_yaw_slices.py`) and the floor per pass (`rec9\measure9.py`) against the odometry's
      and the stations' own; the cloud for the user's look. Numbers, then **Stop (Fable high): the stage as
      planned, or the fit before it.**
      Done 2026-11-29 (`write_positions` in `tools/snapshot_trajectory.py` with a test; `rec9\task215_*`; table in
      `rec9\results_stations.md`): from the odometry's snapshot and from the stations' the loop closure's pose graph
      result is discarded as implausible (largest segment correction 20.87 m and 29.84 m, limit 6 m; the original
      run of recording 9 the same, 20.87 m); both trajectories come out unchanged, so the V stays and dMapper's
      loop closure as it stands does not correct the heading here.
- [x] 2.16 What the loop closure would do, from the two captures of task 2.15 (Opus high; about 1 to 2 hours,
      machine time in seconds with `tools/loop_graph.py`, at most one dMapper run of about 4 minutes on the
      user's go). (a) The odometry's capture (`task215\A_odometry`): the pose graph's own solution, the one
      discarded at 20.87 m: its places along the corridor against the stations' (the stations moved nodes by up
      to 19.47 m), the wall angle per 10 s slice and the floor per pass. (b) The stations' capture
      (`task215\B_stations`): which segment gets the 29.84 m and from which edges; the graph solved again with
      the blind stretches held as the stations place them (their sigma along the direction in place of the
      readings rule's loosening, what the built stage hands on). Numbers, then **Stop (Fable high): the loop
      closure's solution is right (the stage as planned, and the stations licence a large correction); right only
      with the stretches held (the stage as planned); or wrong either way (the fit before the stage).**
      Done 2026-11-29 (`rec9\task216_*`; tables in `rec9\results_stations.md`): dMapper with the limit at 40 m
      accepts its solution (95 loops, 21.31 m); it holds one wall angle along the corridor (spread 1.53 deg against
      the odometry's 4.4 deg: the V is gone) and keeps the corridor short (the far end 3.76 m from the start, the
      stations 38.01 m). The pose graph in Python pulls the far part 10 to 22 m towards the start also from the
      stations' trajectory and with the blind stretches held.
- [x] 2.17 The stations along, the loop closure across (Opus high; about 1 to 2 hours, machine time in minutes,
      no dMapper run): on the stations' capture (`task215\B_stations`, its kept edges from `task216\B_replay`)
      with `tools/loop_graph.py`. (a) The hypothesis: for every kept loop edge, its correction along the passage
      against how far apart the stations place its two segments (a match that slides one piece onto the other
      cancels the separation). (b) The graph solved with every loop edge's information along the passage removed
      (across, height and rotation kept) and the odometry edges from the stations' trajectory (as configured; and
      the candidate 145-170 s at 3 m). (c) Its trajectory: the place along against the stations', the wall angle
      per 10 s slice, the floor per pass (`rec9\measure9.py`), the cloud for the user's look. Known limit: the
      saved matches were made sliding; their heights near the stairs may be off, so the floors are a lower bound
      of what a build that matches with the place held can do. Numbers, then **Stop (Fable high).**
      Done 2026-11-29 (`rec9\task217*.py`; tables in `rec9\results_stations.md`): the matches that move a piece
      by more than 1 m along follow the stations' separation (slope 0.93, correlation +0.90); without their
      information along, the solve keeps the stations' places (0.45 m) and the passes' floors together (median
      -0.02 m, largest 0.28 m; the stations +0.18 / 0.86 m), but the wall angle's spread stays 5.0 deg (the
      stations 5.1, the loop closure 1.5) and the way out has a second floor layer in 32 bins (the stations 14).
- [ ] 2.7 The conclusion reviewer on the prototype's results (one agent, about 30 min, on the user's go). **Stop
      (Fable, high): on the user's go the rule is frozen in `stations\RULE.md`.**
      A first review, of task 2.9's numbers, was made on 2026-11-29 (its findings are in `rec9\results_stations.md`);
      the user chose D9's round before a freeze.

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
      Confirmed by the master review of 2026-12-03 (`docs/code-review-tracker.md` R1, R2): the weight is added once per
      node (about 1.6 cm effective on the L2, 2.2 cm on the Livox, not 0.3 m), and the per-term table has no row for
      it (the row and a completeness test are `per-term-probes` 4.1b).

## 6. Close (on the user's decision)

- [ ] 6.1 Docs: the guide's Fundamentals (blind stretch, face across a passage, station, line of sight), the
      pipeline page, `CLAUDE.md`, `docs/regions/back-end.md`, `tools/README.md`, `docs/provenance.html`,
      `checks/instruments.toml`; the docs index rebuilt.
- [ ] 6.2 The step checks and the end runs; the register recorded; the master reviewer; archive.


## Archived 2026-12-08 without its spec delta

Replaced by `passage-fit-stage` (archived the same day): the revisit fit and the stations now run inside dMapper and are specified in the main spec `passage-fit-stage`; the standing hold was removed (code review R37). The open tasks above were not done here and are not owed.
