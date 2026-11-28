# Tasks

All code on the branch `narrow-experiment` (the user, 2026-11-25); nothing of this change goes to master before the
user says so. Experiment folder: `C:\Users\User\Downloads\dLidar\experiments\passages\`. Release only. No run and no
agent starts without the user's go; each stage names what it costs. Numbers before verdicts; the user judges the maps.

## 1. Done before the revision (kept as the record)

- [x] 1.1 `tools/gait.py` (detect, calibrate, answer) with `tests/test_gait.py`; detection on four recordings; the
      step model's fit and its known answer (`gait/results.md`).
- [x] 1.2 The standing hold as first built (one pin per node), off by default: `src/domain/gait.{h,cpp}`,
      `add_standing_hold`, settings, tests; step checks with it off: every guard IDENTICAL.
- [x] 1.3 Recording 6 with the hold (`livox6_imu_hold`): the stops held (9.4 m to 0.45 m), the walks not.
- [x] 1.4 Offline: the gravity audit, the wall stations, the combined model and its cloud, two reviews
      (`gravity_audit/`, `wall_stations/`, `combined/`, `codex_answer.md`, `codex_review_answer.md`).
- [x] 1.5 The user's decisions: only the standing hold of the first plan (option 2); the proposal revised to
      stations first, the corrected hold, no step term.

## 2. Prototype of the stations (design D7; no dMapper run, no agent; about half a day)

- [x] 2.1 `tools/passage_stations.py stretches <run>`: the blind stretches and their directions from a run's readings
      (D2); tests on made-up readings (a straight run, a stop inside it, a bend, a run under 5 s). Done when the tests
      pass and the stretches of the existing runs of recordings 5 and 6 and of the two earlier recordings are in
      `stations/results.md`.
- [x] 2.2 `faces`: local planes with normals, both in-plane extents, no lower distance limit, rotations interpolated,
      the lever arm applied, slices of at most 0.2 s, tracks (D3); tests on made-up points (an end wall, side walls
      only at a range limit, a door frame, a wall seen while approaching). Done when P1 is reported for both
      recordings.
- [x] 2.3 `stations`: shifts between epochs scored by sets of faces and by faces that should have been seen, the
      runner-up margin, chains and their closures, sigmas (D4); tests on made-up faces (identical doors at even
      spacing, two competing shifts, four faces from both ends). Done when P2 is reported, with the alias, the mirror
      and the start-to-end tie of recording 6 each named.
- [x] 2.4 `place`: the chain along the direction with stations, tracks, the standing windows and the constant-speed
      prior (D5); each station left out in turn; stretch ends without a station. Done when P3 and P4 are reported and
      the cloud of recording 6 placed by it is written.
- [x] 2.5 The sensor's motion at the stops from the tracks (speed and range per stop), and the standing windows of
      the two earlier recordings that move (D6). Done when the table and the proposed `standing_reach_m`,
      `standing_reach_sigma_m`, `standing_velocity_sigma_mps` are in `results.md`.
- [x] 2.6 The two earlier recordings as controls (P6, offline: stretches, faces, what would move). Done when their
      rows are in `results.md`.
- Round 1 result (2026-11-26, `stations/results.md`): P1 to P3 hold on recording 6; P4 (recording 5) and P6 (Livox 4)
      fail: a join by two faces' distances alone is not robust. Not frozen. A second round on the faces' identity is
      needed before 2.7 can end in a rule.
- Round 2 result (2026-11-26, `stations/results.md` "Round 2"): faces carry what the rays down the middle of the
      passage say (stop, seen through, cover); a stopping face cannot match one seen through; a view of one closing
      wall joins when the map has one closing wall that way. Recording 6 kept, recording 5 joined (38.90 / -0.19 m),
      the Livox 4 join refused, Livox 3 untouched; 21 tests. Not frozen: 2.7 next.
- Round 3 result (2026-11-26, after the Codex review `codex_round2_review_answer.md`; `stations/results.md` "Round 3"):
      the single-wall join symmetric and only when it is the one pairing, crossings counted at the plane, closing walls
      in the hidden-wall test, flags recomputed after merges; 27 tests. Same results; order-independent; recording 6
      holds under every threshold and box change, recording 5's single-wall joins are lost (never misplaced) when the
      box moves. Not frozen: 2.7 next (Fable).
- [x] 2.8 Hidden means in the sightline (2026-11-28, `revisit-joint-fit` design D26 and its task 2.30, which carries
      it out; before 2.7): on recording 9 the view of 153.75-155.25 s was never joined because the wall of a side
      opening, 1.4-3.2 m sideways of the sensor, counted as `blocking` by its size alone; the placement bridged
      137.75 to 161.75 s and drew the way back's middle stair 3.4 m off. A face hides another view's face only where
      that view's sightlines pass through the places its own returns fill; where rays were seen passing it hides
      nothing; its size alone hides nothing. Refused joins are reported with their reason, bridged stretches with
      their sigma. Tests: a side opening's wall does not refuse a join; a wall with a doorway hides behind its solid
      part only. Recordings 9, 6 and 5 again from their saved faces; every join that appears or goes is listed.
      Done 2026-11-28 with revisit-joint-fit task 2.30 (`stations/results.md`, last section).
- [ ] 2.7 The conclusion reviewer on `results.md` (one agent, on the user's go); the numbers, the cloud's path and the
      proposed limits to the user. **Stop: on the user's go the rule is frozen in `stations/RULE.md`; if P1 to P3
      fail, the change stops here with the finding.**

## 3. The standing hold, corrected (design D6; after 2.7; step checks about 8 min)

- [ ] 3.1 The place term as one bounded measurement per window, the settings `standing_reach_m` and the two sigmas
      with the values of 2.5, the refusal of a sigma that is not positive and finite; the weights in the noise model
      and its log lines; the golden TOMLs in their own commit. Tests: the term's gradient inside and beyond the reach,
      the node-count scenario, the hand inside the reach.
- [ ] 3.2 The term's row in the per-term table; a window without accelerometer makes only the readings near it
      unknown (test).
- [ ] 3.3 The gait states and the anchor in the window capture (a new format; older captures load); the replay with
      the hold; the refusal without them (tests).
- [ ] 3.4 The step checks with the hold off (every guard IDENTICAL; the register: the changed cases listed for the
      user, the rest additions). Done when they hold.
- [ ] 3.5 Recording 6 with the corrected hold (one run of 8 min, on the user's go): P7. Done when the stops' travel
      and the run check are with the user.

## 4. The stage (design D1 to D5; after 2.7; one region agent at a time, each on the user's go)

- [ ] 4.1 `src/domain/passage_faces.{h,cpp}`: faces and tracks from points and rotations, the rule's constants; tests
      on a synthetic passage (the spec's face scenarios), the same input bit for bit.
- [ ] 4.2 `src/application/passage_stations.{h,cpp}`: stretches from the readings, ties with their runner-up, chains,
      stations; tests (the spec's station scenarios, the review's alias as a made-up case).
- [ ] 4.3 The placement and the stage in `post_process` before the loop closure; the readings' along-direction sigma
      and its use by the readings rule; `passage_stations.csv` (stretches, faces, ties with runner-up, stations,
      moves) through the result sink; the log lines; settings `[passage_stations]` outside the odometry settings hash;
      tests (the spec's placement scenarios, off keeps the results, repeatable).
- [ ] 4.4 The step checks with the stage off (every guard IDENTICAL; the register: additions only).

## 5. The recordings (only on the user's go)

- [ ] 5.1 Recordings 5 and 6 with the corrected hold and the stage, from one odometry run each (8 min) and the stage
      from its snapshot: P1 to P4 on the built stage against the prototype; the clouds' paths to the user (P8).
- [ ] 5.2 The two earlier recordings from their snapshots with the stage on: P6.
- [ ] 5.3 A measurement for the follow-up, no change: in the stop windows of recording 6, how much information along
      the weak direction the scan matching had from the far faces before the degeneracy projection removed it (window
      replay with the per-term table). Done when the numbers are in `results.md`.
- [ ] 5.4 The conclusion reviewer on the results. **Stop for the user's look and the decision on the settings file,
      the merge and the follow-up (the second pass).**

## 6. Close (on the user's decision)

- [ ] 6.1 Docs: the guide's Fundamentals (blind stretch, face across a passage, station, gait reading, standing
      hold, in general words), the pipeline page, `CLAUDE.md`, `docs/regions/back-end.md`, `inertial.md`,
      `noise-budget.md`, `tools/README.md`, `docs/provenance.html` (sources: the research of
      `narrow-passage-settings`, the two reviews), `checks/instruments.toml` (the tools); the docs index rebuilt.
- [ ] 6.2 The step checks and the end runs; the register recorded; the master reviewer; archive. The follow-ups
      written into the regions' open questions with this change's numbers: stations as a prior of a second odometry
      pass, the loop closure in stretches without stations, the step length as a state, what a cave offers in the
      place of flat faces.
