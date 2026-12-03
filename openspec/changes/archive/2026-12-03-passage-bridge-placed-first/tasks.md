# Tasks

Every run is the orchestrator's, one at a time, and needs the user's go that names it. Edits of the fit are the
back-end agent's, on its branch in worktree region-a. Models: runs and reading on Opus medium; the stops marked
"judgment" on Fable high, for that step only.

## 1. The limits, fixed before any run

- [x] 1.1 The user confirms or changes the limits of design D4 (coarse stage from both starts: recess gap within 20 cm,
      largest speed over 0.2 s at 146-152 s at most 1.75 m/s; full run: recess edges between the passes no further
      apart than `fit_d29`'s 0.13 / 0.11 m, stairs pass, no new report card failure). Verify: the confirmed limits are
      written into design D4 with the date.

## 2. The inertial measurements place the bridge (code that exists)

- [x] 2.1 Coarse stage on the ACCEPTED inputs with the branch `region/back-end/2026-12-02-accel-phase` and
      `stay_from_stations=1` (about 40 min; out `rec9/bias/accel_stay_coarse`). Verify: `coarse_read.out` and
      `whole_walk.out` exist and list the recess gap per update, the speed and the mismatch at 146-152 s next to the
      runs without the setting (-111 and -95 cm).
- [x] 2.2 The same on the CHAIN inputs (about 40 min; out `chain/full_rec9/accel_stay_coarse`). Verify: the same two
      files, next to the chain run without the setting (+4 cm).
- [x] 2.3 Stop, numbers to the user (judgment): both starts against the limits of 1.1, and 12-16 m in `whole_walk.out`.
      Verify: the user's decision is recorded here as one of: (A) both starts hold -> group 3; (B) the bridge moves the
      right way but the pairs hold it back -> 2.4; (C) not shown -> group 5.
      Decided 2026-12-02: (A). Coarse stage, recess gap +4 cm from both starts, speed at 146-152 s 1.16 m/s from both
      (`rec9/bias/accel_stay_coarse`, `chain/full_rec9/accel_stay_coarse`). Open: 50-76 s (about 6-17 m along; the difference at 11-15 m) lies up to
      0.95-0.99 m behind `fit_d29` in both runs (0.26 m with the accelerometer change alone): judged in 4.3.
- [ ] 2.4 Only on (B): a level without pairs before level 1 (design D1's alternative), built by the back-end agent
      with a test on a made-up walk (a bridge with pinned ends and a start 1.2 m off inside comes within 0.2 m with the
      pairs off, and the result of a walk without a bridge is unchanged), then 2.1-2.3 again with it. Verify: the
      test passes, the whole test file shows no other change, and the two coarse reads exist.

## 3. Make it the fit's behaviour (only after (A))

- [x] 3.1 The back-end agent: `stay_from_stations` on by default (or set by the chain for every stage, as the user
      decides), with a test that the guard scenes of a featureless passage still hold with it on. Verify: the test file
      passes except the two old-layout tests of 3.2; `region_owners.py --diff` shows only the back-end's files.
      Decided 2026-12-02 (user): the default stays off; the chain sets `stay_from_stations=1` for every stage (3.4).
- [x] 3.2 The two tests that describe the old layout of the accelerometer windows
      (`ForceTerm.test_overlapping_windows_are_weighted_by_their_correlation`,
      `Coverage.test_what_the_term_does_not_see_of_the_positions`): rewritten for the new layout or removed, as the
      user decides. Decided 2026-12-02 (user): rewritten for the new layout. Verify: the user's decision is recorded here; the whole test file passes.
- [x] 3.3 The reading per level (design D6): largest speed over a knot interval and largest accelerometer mismatch at
      the centres and midway, with times, in the log and `revisit_levels.csv`. Tests: a planted bump of 1.2 m over 2-3 s
      is named by the reading; a fit with and without the reading is identical in every number. Verify: both tests pass.
- [x] 3.4 The chain (`experiments/passages/chain/scan_chain.py`) passes the settings to every stage; its own tests
      pass. Verify: `python -m unittest` of the chain's tests, and the fit's log of a dry stage shows the settings.
- [x] 3.5 Merge the branch into `narrow-experiment` (the orchestrator, after the user's go). Verify: the whole Python
      test file passes on the main tree; `python tools/region_owners.py` reports 0 problems.

## 4. The full result from both starts

- [x] 4.1 Full chain run on the chain inputs (about 2 h): cloud, measures, comparisons with `fit_d29` and
      `local_cap_fine`. Verify: `four_places_vs_d29.out`, `stairs_sections.png`, `report_card.txt`, `seams_vs_d29.out`
      and `fit_code.txt` exist for the run.
- [x] 4.2 The three fit stages on the accepted inputs (about 1.5 h) with the same code, read with the same measures.
      Verify: the recess gap at the end of each stage and the four-places numbers for it.
      Done 2026-12-02 (`rec9/bias/accel_stay_full`, code 5908e75): recess gap at the end of coarse / settle / fit
      +4 / +3 / +4 cm (chain inputs +4 / +3 / +4), speed at 146-152 s 1.16 / 1.17 / 1.17 m/s; recess out
      28.84-29.58 m, back 28.76-29.49 m (edges 0.08 / 0.09 m apart); stairs pass; report card 1 of 17 fail (wall
      angle spread 1.20 deg, `fit_d29` 1.12); fit level 5 not settled after 30 (last 2.76 cm); 50-76 s up to 0.91 m
      behind `fit_d29` at 66-68 s.
- [x] 4.3 Stop, numbers and pictures to the user (judgment): both runs against the limits of 1.1; a section through
      11-15 m along (50-76 s; the walk out lies at about 6-17 m) against `fit_d29` (the stretch the start's prior no longer holds, task 2.3); the user's look.
      If 50-76 s is wrong there: `stay_from_stations` limited to the stations' bridges, a change of its own.
      Verify: the user's verdict is recorded here.
      Decided 2026-12-02 (user, after the pictures of both runs and `section_50_76s.png`): "it looks good". Both runs
      meet every limit of 1.1; the 50-76 s stretch (up to 0.91 / 1.03 m behind `fit_d29` at 66-68 s) is accepted as
      it is, so `stay_from_stations` is not limited to the bridges and group 5 is not needed.
- [x] 4.4 Documents for what was shown: design D36 and the D34 rows ("a moment that starts far off...", "the walk out
      near the first stair") in `revisit-joint-fit`; the knowledge entries of back-end, inertial, lidar-matching and
      noise-budget (the three agents' hand-backs of 2026-12-02 and this change's results); `python
      tools/build_docs_index.py`. Verify: `build_docs_index.py --check` passes and each region file names the
      evidence folder.

## 5. The search over offsets (only after (C), or if 4.3 fails)

Not needed (4.3). At the archive (2026-12-03, user) the spec's requirement "A search may place a blind stretch only
where the evidence singles out one placement" was left out of the main spec `blind-stretch-placement`: nothing builds it.

- [ ] 5.1 Design on Fable high (judgment): design D5 frozen (the score, the profile, the margin, the withheld surface,
      the range), from a read-only prototype on the saved coarse starts of both inputs that scores offsets of the
      bridge and names the best and the second best. Verify: the prototype's table for both starts, and D5 rewritten
      as a decision with its numbers.
- [ ] 5.2 The back-end agent builds it with the spec's four scenarios as tests (one placement stands out; repeating
      relief; no relief; a start shifted by 0.17 m). Verify: the four tests pass; the whole test file shows no other
      change.
- [ ] 5.3 Coarse stages from both starts with the search, read as in 2.1-2.2. Verify: the two coarse reads.
- [ ] 5.4 Stop, numbers to the user (judgment), then group 3 (without 3.1 if the setting was not shown) and group 4.
      Verify: the user's decision is recorded here.

## 6. Close

- [x] 6.1 `python tools/step_checks.py` on the main tree (the Python tool tests are part of it; no C++ number may
      move). Verify: its last line reports every check held.
- [x] 6.2 The open questions of design.md (the `drop`, the length along) and the parked exact pair derivative written
      as open questions in the back-end's knowledge file. Verify: the three lines are in `docs/regions/back-end.md`.
