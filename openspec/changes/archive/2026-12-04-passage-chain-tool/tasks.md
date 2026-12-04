# Tasks

Every agent and every run needs the user's go that names it. Edits are made by the region agents in their standing
worktrees, on their own branches. The orchestrator merges after the step checks. Models: building and runs on Opus
medium; the review on Opus medium.

## 1. The chain as a tool (verification agent)

- [x] 1.1 `tools/passage_chain.py` from `scan_chain.py` (design D1, D4): the eight steps unchanged, no written-in
      path, the executable found or given, the ends carried inside it.
      Verify: `tests/test_passage_chain.py`:
      - a missing executable or recording stops before the first step and names it;
      - a step whose output exists is skipped and logged;
      - the rests found on a made-up IMU file, and the IMU copy's gyro corrected;
      - refusal below the free memory;
      - the old `test_scan_chain.py` cases carried over.
- [x] 1.2 The settings derived (design D2).
      Verify: a test derives both files from `settings/livox-vertical.toml` and compares every setting with recording
      9's two files (their values read once into a fixture).
- [x] 1.3 `tools/passage_check_rec9.py` with the moved measures (design D3), paths as arguments; the general measures
      and `summary.md` in the chain.
      Verify: tests on made-up clouds for the moved measures' entry points; the straight-axis refusal; the summary
      naming the check as not valid on a made-up bent walk.
- [x] 1.4 Docs: `tools/README.md` sections for both tools. The proposed text for the guide's analysis tools and the
      `checks/instruments.toml` entries goes in the hand-back (the orchestrator's files).
      Verify: `python tools/build_docs_index.py --check` holds after the orchestrator's part.

## 2. The fit's reports (back-end agent)

- [x] 2.1 R3 and R4 in `tools/revisit_fit.py` (design D5).
      Verify: tests in `tests/test_revisit_fit.py`:
      - a pair whose own and confirmed normals fall in different classes is counted by the confirmed one;
      - the last update of a level has its "after" costs;
      - the fit on the test walk gives identical positions before and after.

## 3. The review of R5 (one review agent, read-only)

- [x] 3.1 `tools/passage_stations.py`, `tools/along_check.py`, `tools/passage_chain.py` and the moved helpers, line by
      line.
      Verify: the findings recorded in `docs/code-review-tracker.md`; those that change no result fixed by the owning
      region's agent with a test each; those that would change a result given to the user (recorded here with the
      user's decision).
      2026-12-03: the review done: the move kept the behaviour; findings R13-R20 in the tracker. The user agreed: R13,
      R14, R18, R19, R20 fixed (no result changes); R15 measured from the walked line; R16 weak windows only (read at the
      gate); R17 a log line first.
      Fixed 2026-12-03 (merge 621f6c4; R17 logged in 85e9837). The user accepted: R18 as built (the first IMU stamp
      against the first LiDAR point time, both within 0.1 s of zero; the first node starts at the first window, 0.63 s on
      recording 9), and the IMU-copy test comparing the linked file's bytes (the made-up recording now has a real LAZ).
      Recording 9's straight-axis reading with R15: 0.13 m (was 0.41 m with the start's offset).

Decided 2026-12-03 (user, after the hand-backs of groups 1 and 2):
- the straight-axis limit is the p90 of the sideways medians per 0.5 m along, at most 0.5 m (`STRAIGHT_LIMIT_M`; recording
  9 reads 0.36-0.41 m; single points reach 2.9 m at a side step);
- the gate (4.2) compares with the accepted run's remaining numbers (`chain\full_rec9`: four places, stairs, walls,
  report card, yardstick, the difference from `fit_d29`), because that run's trajectory files and clouds were removed
  in the cleanup of 2026-12-03;
- the changed assertion in `test_the_moves_of_every_update_are_kept_and_add_up_to_the_correction` (every update now has
  its gyro "after" cost: the old assertion recorded the R4 defect) is accepted;
- the positions test keeps its exact fingerprints, with a comment that a numpy or BLAS update can require renewing them.

## 4. Merge and the gate

- [x] 4.1 Merge groups 1-3 after `region_owners.py --diff` and `tools/step_checks.py` in each worktree; the step checks
      on master; the register recorded (additions only).
      Verify: the step checks' last line on master.
- [x] 4.2 The chain from the repo on recording 9 into a new work folder (about 2 h, 10 GB free; on the user's go).
      Verify: the comparison with `chain\full_rec9` against the limits of design D6, and the time-limit count of the
      odometry run.
      2026-12-04 (`chain\gate_rec9`, fit 114 min): every D6 limit holds. The recess is identical (out 28.84-29.58 m,
      back 28.76-29.49 m); the walls are identical (return minus walk p90 0.8 / 0.8 cm); the report card is the same
      (1 of 17 fail, the walls' angle spread 1.27 deg); the stairs pass (0.002 / 0.005 / 0.004 m). Moments along:
      157 / 4 / 70. Against `fit_d29`: the same largest difference, 1.172 m at 66.4 s. 0 windows at the time limit;
      straight axis 0.12 m. The run found two defects, both fixed with a test: the stations' folder was created after
      their face cache (81e118d), and the summary read `fit.log` from `fit/` instead of the work folder. The R17
      projection line is not exercised on recording 9 (no walk left unpinned after the last station).
- [x] 4.3 Stop, numbers and pictures to the user. Verify: the user's verdict recorded here.
      2026-12-04: the user looked at `chain\gate_rec9` (the cloud and the pictures): "excellent".

## 5. Close

- [x] 5.1 `docs/roadmap.md` (stage C done), the master reviewer on the push, archive.
      Verify: the reviewer's report has no open defect; the change archived.
      2026-12-04: the master review of b137b92..92329e4 found R21-R24 (tracker): R21 and R22 fixed (merge 850232c, a
      test each; a missing executable keeps the kept odometry and capture with a note, the user's decision), R23 and R24
      recorded without a fix; no open defect. Step checks on master: all hold but the unrecorded register, recorded
      (additions only), then IDENTICAL.
