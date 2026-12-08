# Tasks

Rules for every group: an agent works in its standing worktree on its own branch and edits only its region's files; the
orchestrator merges after the ownership check and the step checks; a run or an agent starts on the user's go; a number
is shown before any verdict; a changed or removed check goes to the user. Release builds only (the one Debug build is
task 8.5, asked first).

## 1. Before the port: decisions and the two Python measures

- [x] 1.1 The user's answers to the design's two open questions: the standing hold (remove, proposed, or fix and keep);
      the per-update gyro bias and accelerometer offset in the Python fit's saved moves (`per-term-probes` 2.3).
      Verify: both answers written into the design's "Open Questions" with the date.
      **Done 2026-12-06:** remove the standing hold (1.7); save the per-update bias and offset (`per-term-probes` 2.3).
- [x] 1.2 A start trajectory for the Python stations and the chain (verification agent; the back-end's
      `revisit_fit.py` already takes one): `passage_stations.py --start FOLDER` and the chain's option that starts the
      stations and the fit from the loop closure's replay trajectory of its own capture. Without the option every
      output is unchanged.
      Verify: tests (additions only): the stations from a start equal to the capture's nodes give the files of a run
      without the option, byte for byte; the chain's stamps refuse a kept unit made from another start.
      **Done 2026-12-06** (08689ef, merged): `--start FOLDER` on both; the chain converts dMapper's chunked replay
      folder into `stations/start` (the capture's stamps, a 1 us check); the start is in the stations' stamp and the
      face cache key. 7 test cases (additions only); without the option byte for byte master's files; step checks
      ALL HOLD. `--whole-walk` refuses `--start` (`revisit_fit.stations_of` measures against the capture's nodes;
      lifting it needs the back-end).
- [x] 1.3 The loop-closed start on recording 9 (design D2): the loop closure's replay on the gate's capture with the
      Livox rules and the fine-time step off; how far its trajectory lies from the odometry's
      (`trajectory_seams.py`); then one chain run from it (about 2 h, background), read with the gate's scripts
      against `gate_m20`.
      Verify: the gate's table with one more column, in `experiments\passages\chain\portions\loop_closed_start.md`.
      **Done 2026-12-06, without the chain run:** the loop closure's replay is bit for bit the capturing run and its
      trajectory is the odometry's (0.000 m): the pose graph's result (largest segment correction 15.45 m, size
      limit 12.72 m) is discarded as implausible. So the loop-closed start is the odometry's start and the column is
      `gate_m20`'s. What the discarded graph wanted, each kept edge against the accepted fit, and the solve with
      the readings rule off are in the note (read by the conclusion reviewer).
- [x] 1.4 **Stop: numbers to the user.** The order stands (the run becomes the port's reference), or the design goes
      back to the user with the numbers.
      **The user, 2026-12-06:** the order stands and `gate_m20` is the port's reference. The loop edges in a blind
      stretch are to be fixed "at the right time and place": in the loop closure, as its own change, after gate 2
      and before the gates on recordings (task 7.0).
- [x] 1.5 The Python fit's floor (design D8): recording 9's portion fitted once more from the reference start moved
      by 1e-9 m (about 107 min, background); the difference of the two results per stretch.
      Verify: the table in `experiments\passages\chain\portions\floor.md`.
      **Done 2026-12-06** (101 min): the two results differ by at most 0.419 m (172 s), 90th percentile 0.026 m,
      median 0.005 m; all of it along the passage in the blind stretch (sideways at most 6 mm, up 4 mm, turn
      0.07 deg); outside the blind stretch at most 7 mm. 9 of 100 stretches of 2 s above 10 cm. The runs part at
      the first update by 3 pairs of 230444. Not separated: the 1e-9 m from three commits to the fit since `gate_m20`.
- [x] 1.6 **Stop: numbers to the user.** The tolerance of a whole fit, fixed by the user from the floor.
      **The form fixed by the user, 2026-12-06** (design D8, "The floor measured"; after the conclusion reviewer):
      sideways, height 2 cm, turn 0.2 deg, along outside the blind stretch 2 cm; along inside it per stretch of 2 s
      the larger of 5 cm and 3 times the Python's own largest difference there; the Python cost per term at the C++
      result within the Python runs' spread. **Closed 2026-12-06** with the runs `floor_same` and `floor_y` (four
      runs, six pairs; `floor.md`, "Four runs"): the per-stretch limits are `floor\floor_limits.csv`; the cost's
      margin, by the user: at most the largest Python value plus the runs' spread, in total and per term.
- [x] 1.7 Decided in 1.1: the standing hold removed (inertial agent): `use_standing_hold`,
      `standing_reach_sigma_m`, `add_standing_hold`, its noise-model entries, tests and docs; the gait reading stays.
      The golden TOML files regenerated in their own commit. Tracker R1 closed as removed; `per-term-probes` 4.1b
      marked without subject.
      Verify: the step checks IDENTICAL; the register's removed cases listed and approved by the user.
      **Done 2026-12-06:** merged a53a015 (3 settings incl. `standing_velocity_sigma_mps`, 175 lines out); guards,
      replays and term table IDENTICAL; one removed case approved by the user; the output params TOML loses three
      lines, so both manifests and baseline folders were updated for that file only (44_short IDENTICAL after).

## 2. The frame: settings, the pipeline, the replay (orchestrator)

- [x] 2.1 `docs/regions/owners.toml`: the new files of design D4 named per region.
      Verify: `python tools/region_owners.py` reports 0 problems.
      **Done 2026-12-06** (e0eebf7): the files do not exist yet, so they are `planned` entries (new in
      `tools/region_owners.py`: a planned file need not exist, and a new file that matches is the region's).
- [x] 2.2 The settings of design D7 in `OdometryConfig` and `TomlIO` (`[passage_fit]` outside the settings hash;
      `gyro_bias_from_rests` inside); the refusals before the run, in one function the CLI and the GUI's view-model
      call; the golden TOML files regenerated in their own commit.
      Verify: tests: each refusal with its message; a snapshot accepted with other `[passage_fit]` values and refused
      with another `gyro_bias_from_rests`; the step checks IDENTICAL.
      **Built 2026-12-06:** `src/domain/settings_refusals.{h,cpp}` (the CLI exits 1 before reading data; the GUI's
      view-model does not start and calls the notifier's new `run_refused`); `gyro_bias_from_rests` is in
      `added_later` (hashed only when on, so every existing snapshot and capture still matches) and `[passage_fit]`
      is outside the hash and accepted by the loop closure replay; with `gyro_bias_from_rests` on the load fails
      ("not built yet") until group 3; the CLI exits 1 when a recording cannot be loaded (it crashed before).
      After the master review (R38-R40, 2026-12-07): a run with `gyro_bias_from_rests` on is refused before it starts
      while the rests are not built (`GYRO_BIAS_FROM_RESTS_BUILT`, set by group 3), and the window replay refuses it.
      Tests: `tests/settings_refusals_test.cpp` (4 cases) and one view-model case; 290 C++ cases pass; the golden
      TOML files regenerated in their own commit. The parameters file a run writes gains the new keys: its
      reference in the 44 and 44_short manifests renewed with the user's approval (be813e0), 44_short IDENTICAL.
- [x] 2.3 The port `PassageReport` and its folder adapter; `RunStage::PassageFit`; the stage's call in `post_process`
      (an empty stage that reports "not built"); the stage durations line; the GUI's stage name.
      Verify: `gui_view_model_test` and the pipeline's tests pass; with the stage off the step checks IDENTICAL.
      **Built 2026-12-07** (d21f2ce): the port takes named tables (the stage owns the Python columns) and the
      pipeline keeps them until `save` hands them to `FolderPassageReport` (the GUI's output folder is not known
      before); `state.passage_fit` carries the outcome into the results file; an exception inside the stage restores
      the windows; `passage_fit_strict` ends the CLI with exit 1 before saving. The stage durations line names
      `passage fit` after the loop closure only when the stage is on (`tools/run_health.py` reads the five-stage
      line as before; the six-stage one is task 6.2). `tests/passage_frame_test.cpp`, 5 cases. The step checks
      with the stage off: run before the push.
- [x] 2.4 `dMapper --replay-passages` (design D8): the loop closure's replay, then the stage, on the recording's cache
      and IMU; `--passage-parts`; refusals as the loop closure's replay.
      Verify: on the gate's capture the trajectory before the stage is bit for bit the loop closure replay's; a
      missing cache exits 1 and names the file.
      **Done 2026-12-07:** on the gate's capture (`loop_closed_start\passage_replay`, the capture's settings with the
      stage on) the 13 trajectory files and `session_poses.mrp` are byte for byte the loop closure replay's; an empty
      recording folder exits 1 naming `cache\intermediate_points_0.cache`; the stage off in the parameters exits 1.
      The stage's settings are asked as a replay: the rests setting is the capture's own (design D8). No unit test
      (the CLI's replays have none); `--passage-parts` and `--passage-state` are parsed and handed to the stage,
      which does not read them yet.
- [x] 2.5 `settings/livox-vertical-passages.toml` and the test that compares it with `livox-vertical.toml` setting by
      setting.
      Verify: the test; the file is not refused.
      **Done 2026-12-06:** five settings differ (`use_passage_fit`, `loop_closure_fine_time_placement`,
      `use_gyro_bias_estimation`, `gyro_bias_from_rests`, `imu_acceleration_offset_rw_mps2_sqrt_s`), each marked in
      the file; the test compares every setting of the table. A run with it stops at the load until group 3.

## 3. The rests (inertial agent; region-b)

- [x] 3.1 `src/domain/passage_rests.{h,cpp}`: the rests and the corrected gyro (design D3), and their use in the load.
      Verify: `tests/passage_rests_test.cpp`: two rests with a drifting bias, one rest, none, a rest that is too
      short, overlapping rests; with the setting off the step checks IDENTICAL.
- [x] 3.2 Recording 9's IMU: dMapper's rests against the chain's `rests.csv`.
      Verify: times equal, means within 1e-9 rad/s.
      **3.1 and 3.2 done 2026-12-07** (branch commit 6d1a737, merged): the chain's rule in `passage_rests`, called in
      `OdometryPipeline::load` after `load_data`; the rests are found on the gyro before `gyro_scale`, as the chain does.
      8 test cases. Recording 9: rests 0-12 s and 223-232 s, equal to the chain's; means within 4.2e-12 rad/s; the
      corrected samples within one float step of the chain's copy (2.4e-7 rad/s; 30011 of 115912 not bit-equal:
      dMapper corrects the float it read, the chain the text's double). The passage replay applies the same
      correction when the capture was made with the setting. The "not built" branch of `settings_refusals` and the
      tests' `NOT_BUILT` removed with the user's approval (2026-12-07).
- [x] 3.3 The odometry of recording 9 from the raw files with the three settings, against the chain's odometry
      (`trajectory_seams.py`; one run, about 15 min, on the user's go). A number for the record, no limit.
      Verify: the largest position difference and where, in the inertial region's notes.
      **Done 2026-12-07:** the odometry of recording 9 from the raw files with the chain's odometry settings and `gyro_bias_from_rests`
      (588 s; rests 0-12 s and 223-232 s) against the chain's odometry (`gate_m20\odometry`): within 9 mm up to 60 s,
      above 5 cm from 62.9 s, above 50 cm from 69.4 s, largest 7.006 m at 171 s (82-193 s above 5 cm throughout);
      route 104.8 m against 115.1 m. The two part in the blind stretch (36-195 s), where the odometry stalls.
      Evidence: `experiments/regions/inertial/2026-12-07-passage-rests/run_33/`.
      A number for the record: the port is checked on the chain's own capture (D8), and recording 9 from the raw
      files is judged by the gates' limits (D9), not against the chain's odometry.

## 4. The stations (back-end agent; region-a)

- [x] 4.1 `passage_faces` and `passage_stations` in the domain: the stretches from the readings, the faces, the
      epochs and groups, the joins with the line-of-sight rule, the placement along, the list of stretches.
      Verify: doctest cases carried over from `tests/test_passage_stations.py` (the stretches, the faces, the joins,
      the placement on made-up readings), each naming its Python case.
- [x] 4.2 The stations in the stage and the replay (`--passage-parts stations`); their report file.
      Verify: on the reference capture and start against `passage_stations.py`: the comparison of design D8's row,
      written by a tool of the verification kit (`tools/passage_port_check.py stations`).
- [x] 4.3 `passage_portions` and its report; `--passage-parts portions`.
      Verify: doctest cases from `Portions` of `tests/test_passage_chain.py` (out and back, a slow walker, a stretch
      walked once, two stretches 80 s apart, A B A B, a walker beside another passage, no stretch); the list on the
      reference capture equal to the Python's.
- [x] 4.4 Merge after the ownership check and the step checks (stage off: IDENTICAL; the register: additions only).
      **Group 4 done 2026-12-07** (branch commit 34f567b, merged 21d738f). On the gate's capture against `gate_m20`:
      1 stretch, times identical; directions within 2.8e-17; 473 faces within 7e-15; 89 ties and the placement equal;
      node positions within 2.75e-9 m; 1 portion, range difference 0 s. The 20 joins are the same with the same final
      maps, but joins 19 and 20 come in the other order: two single-wall candidates tie at an rms of exactly 0 in
      Python, and a last-bit difference decides in C++; only one logged line differs. **Accepted by the user,
      2026-12-07** (the port check reports it as "the same joins in another order"). 41 s and 0.7 GB against the
      Python's 2 min. 58 C++ cases and 7 Python tests. Changed with the user's approval: six assertions of
      `tests/passage_frame_test.cpp` (the stage now runs the stations: on a walk without readings it fails safe)
      and the removal of the "rests not built" refusal with its two test parts.
      **Open for the next back-end job:** the stage's stand-in `rests_of` in `passage_stage.cpp` is to be replaced
      by the inertial region's `passage_rests`.

## 5. The fit's parts (back-end agent; region-a)

- [x] 5.1 `revisit_patches` and `revisit_pairs`: patches per level, pairs within the gate, confirmed normals, the
      second gate, classes, weights (the cap per patch, the kernel), held directions.
      Verify: doctest cases from `tests/test_revisit_fit.py` for these parts; on the reference start per level the
      sets equal to the Python's and the values within 1e-9 (`passage_port_check.py pairs`).
- [x] 5.2 `revisit_terms`: the rows of the pairs, the gyro with its bias knots and rests, the accelerometer windows
      with their correlation, the stations along, the priors and the stay; the time-shift guard; the motion reading.
      The normal matrix summed per chunk in a fixed order, per source with probes on (design D4).
      Verify: each term on its own equations against a finite difference; one thread against many, bit for bit.
      Also here (code-review R37, the user 2026-12-06): if the terms do not use `src/domain/gait.*`, it is removed
      with its test (the removed cases listed for the user). **Removed 2026-12-07** (the user's go): the terms do not
      use it; `tests/gait_test.cpp`'s 5 cases went with it.
- [x] 5.3 `revisit_solve`: dense and sparse Cholesky, the sigmas (the inverse, or the knots' blocks by solves).
      Verify: on made-up systems the two solves agree within 1e-10 relative; a system above the dense size solves
      sparse; the blocks equal the inverse's.
      **5.1-5.3 done 2026-12-07** (branch commits 54eab44, a7276ba, e1db24b; merged). 5.1: at every level the patch,
      pair and class sets and the held ranks equal the Python's at the reference start, no pair on one side only
      (level 1: 15725 patches, 230444 pairs; levels 3-5: 493032 patches, 6.4 to 6.7 million pairs). Values: from the
      same start within 1e-11 relative (centroids 7e-15 m); from the C++ stations' start up to 2.75e-9 m, normals
      1.7e-8, weights 6.1e-8 relative, because that start differs from the Python's by up to 2.75e-9 m (above D8's
      1e-9 for the values; the sets are equal). C++ serial 2 to 11 s per level against the Python's 6 to 60 s; the
      replay up to the fit's start 238 s, 2.3 GB. 5.2: every term against a finite difference; one thread against many
      bit for bit; the gyro bias's derivative is the Python's approximation, about 2x off on z in a turn in the
      Python's own rows (Codex's open finding). **The user, 2026-12-07: carried for now, then fixed, in the Python
      and the C++ together** (recorded in the back-end's known flaws). 5.3:
      dense and sparse within 1e-10, 12675 unknowns sparse. 26 C++ cases. Gait: the fit does not need
      `src/domain/gait.*` (the stations' standing reader already ports `gait.detect`): R37 can close by removal.
      Open for 5.5: the stage has no `ParallelExecutor` yet (a signature change in the pipeline and the replay);
      the IMU reaches the stage as floats (gyro sums about 1e-8 relative at "one update"); a Debug build before the
      fit runs (thread-local scratch, the parallel loop over pair chunks, large allocations).
- [x] 5.4 The state exchange (verification agent, with 5.5): `revisit_fit.py` exports a saved state before an update
      in a plain binary form; the replay's `--passage-state`; the stage's probe snapshot in `per-term-probes`'s form.
      Needs `per-term-probes` 2.3 as decided in 1.1 and its snapshot file (its group 4), or the writer built here
      under that design.
      Verify: a state exported and read back equals the Python's arrays bit for bit.
      **Added 2026-12-06 (design D8, "The floor measured"):** the Python fit exports the asked states while it
      runs, in double precision, with the update's pair list (a state rebuilt from saved moves reaches about 1e-7 m
      only); and the exchange the other way: a C++ state assembled by the Python fit, for the cost per term at the
      C++ result.
- [x] 5.5 `revisit_fit`: one update (the solve, the cap per knot, reversal damping, the applied step), the levels, the
      three stages of the schedule, the fit's own stops.
      Verify: one update from a Python state at level 1 and at level 5 (design D8's row; `passage_port_check.py
      update`, the probes' `compare` per source); the guard scenes of `tests/test_revisit_fit.py` as doctest cases
      (the planted bump, the featureless tube, a start too far off), the long ones `doctest::skip`.
      **Added 2026-12-06 (design D8):** the updates checked are the first of every level and three at the finest;
      the sums on the common pairs, the pairs only one side has listed with their distance to the gate; the
      reference run is a Python fit made on or after 2026-12-06 from `gate_m20`'s start.
- [x] 5.6 **Stop: numbers to the user** if "one update" does not hold its tolerance after the cause is named per
      source; else go on.
      **Reached 2026-12-07.** From the Python's exported states with the Python's inputs, one update at 1.1, 2.1,
      3.1, 4.1, 5.1 and at settle 5.1 and fit 5.1, 5.2: the same pairs (230444 to 7.66 million), every source within
      2.6e-13 relative, the applied step within 1.3e-11 m. With the stage's own inputs the gyro source, the stations
      and ties, the start's prior and the applied step (1.3 to 4.7 mm) differed, from two input differences: the
      Python fit reads the raw gyro, without the measured `gyro_scale_z` 1.004 the load applies; and it reads the
      stations from files printed with 2 to 3 decimals (322 station views against 319). **The user, 2026-12-07:**
      the stage follows the Python in both for now (the fit's gyro without the scale; the stations rounded as the
      files), each recorded as a flaw to fix in the Python and the C++ together, with the gyro bias derivative.
      C++ 15 to 27 s per update against the Python's 11 to 207 s; peak 6.0 GB at the finest level against 6 to 7 GB.
- [x] 5.7 `revisit_carry` and `revisit_witness`: the handle, the pieces; the displacement between two sides with its
      sigma over voxels, the judgement.
      Verify: doctest cases from `BetweenRanges`, `WitnessSigma` and `WitnessReading`; on the same fitted poses
      against the Python (design D8's row).
- [x] 5.8 Merge as 4.4.
      **5.4, 5.5, 5.7 done 2026-12-07** (branch commits ca09d68, cc81f2b, bd2e43e, 7298410; merged). 5.4: the Python
      fit exports a state while it runs (`fit --export-update L.I --export-dir F`, the form DMPSTATE; with it off
      15 result files byte for byte as before), `src/infrastructure/passage_state_file` reads and writes the same
      bytes, and the stage writes its state so that the Python resumes from it bit for bit (the cost check of 6.3).
      5.5: with the two decisions of 5.6 in, one update with the stage's OWN inputs at the eight updates: the same
      pairs, every source within 2e-13 relative but the gyro (matrix 1.8e-9, gradient up to 8.6e-7: the IMU reaches
      the stage in single precision, 5.9e-8 relative, above the 1e-9 of D8 for that source only), the applied step
      within 4.0e-9 m and 2.1e-9 rad (limit 1e-6 m). 5.7: on `floor_same\fit_p1` the carried poses within 4.4e-16 m,
      the pieces within 3.1e-13, the witness rows within 6.7e-16 m, the same counts and the outcome supported.
      The witness's judgement reads the values rounded to 4 decimals, as the chain does (the same kind of flaw as
      the stations' digits; recorded). C++ 17 to 28 s per update against the Python's 11 to 207 s. Not ported: the
      returns sample (numpy's random generator), `place_sigmas`, `end_steps`. `published` and the whole fit are not
      wired (group 6). A Debug build is due before the whole fit runs (task 8.5: parallel pair loops, large
      allocations).

## 6. The whole stage (back-end agent, then the orchestrator)

- [x] 6.1 The stage's loop over the portions: each from the last trajectory, the outcomes of design D5, the limit of
      D6, the reports of D7, the error caught at the stage's edge, `passage_fit_strict`.
      Verify: tests on made-up walks: no stretch; one pass; the first portion stops; a contradicted witness; too
      large; an allocation that fails (a planted failure); two portions in the order of the walk. In each the poses
      are bit for bit unchanged where nothing is published.
- [x] 6.2 Progress and Pause per update; `run_health.py` reads the summary line (verification agent).
      Verify: the view-model test (a paused fit resumes to the same result); `run_health`'s tests.
      **6.1 and 6.2 done 2026-12-07** (branch commits 8535a46, 50cf64f; merged). The loop `passage_fit_portions`
      with the three stages per portion, the size known before any fit (6K + 3B + 3 against
      `passage_fit_max_unknowns`), `stopped` by the fit's rule or by `std::bad_alloc`, the decision `passage_settle`
      (design D5), and the windows written only for a published portion. Tables `passage_result`, `passage_fit_p<n>`,
      `passage_updates_p<n>`, `passage_pieces_p<n>`, and two new ones, `passage_witness` and
      `passage_witness_judged`. Tests on made-up corridors: no stretch, one pass, too large, an allocation that fails
      (an executor that throws), the contradicted witness, a published fit (21 s); skipped by default and passing
      with `--no-skip`: the first portion stops (43 s), two portions (91 s), one thread against many (35 s), a
      paused fit equals an unpaused one (7.5 s). `run_health.py` reads the six-stage line and the summary line. On the
      gate's capture the single updates 1.1 and fit 5.2 and the carry are bit for bit the earlier job's. Open (the
      orchestrator): the peak memory reader (the stage says NOT MEASURED), the view-model's own pause case, a `fit`
      test of the port check, `run_replay.py` for `--replay-passages`.
- [x] 6.2b The review's findings on the loop (code-review R49-R52, 2026-12-07; back-end agent, R52 the orchestrator):
      the stations' trajectory written as the stage's base whatever the portions' outcomes (R49, the user's
      decision); a later portion's stretch direction turned with its start (R50); an allocation failing before the
      portion's `try` stops that portion only (R51); the tables of rolled-back portions not saved (R52). Also owed
      from 6.1 and 6.2: the peak memory in the result row, and the Pause case through the GUI's view-model.
      Verify: a test per finding (two portions, the first published or contradicted: the other stretch's poses the
      same); the step checks IDENTICAL with the stage off.
      **Done 2026-12-08** (the back-end's d687789, merged; the orchestrator's 16e4d40 and the commit after the
      merge). R49: the stations' trajectory is written before the first portion (one writer for `poses` and
      `motion_model_poses`). R50: each portion's along is built from the trajectory it starts from, its stretches and
      station views turned as `stretch_along` does. R51: the whole portion inside one guard; a failed allocation
      stops it, a write already made is undone, earlier portions stay. R52: after a stage error the tables of
      rolled-back portions are dropped and a failed `passage_result` row is written. The peak memory: Windows' peak
      working set through the run services (`process_memory`), for the report only. The Pause case: the GUI's own
      `GuiProgress` as the stage's reporter, paused at the third checkpoint and resumed from another thread, the
      result bit for bit a run's not paused (skipped by default; passes with `--no-skip`). Changed checks, approved
      by the user: three cases now assert the stations' poses where they asserted the unchanged windows (two
      renamed), one long case's setup. On the gate's capture the stations and portions are byte for byte as
      before; recording 9's whole fit is unchanged by the code's reading (one portion, turn 0, published) and was
      not rerun.
- [x] 6.3 The whole fit on the reference capture by the replay (one run, on the user's go): the trajectory and the
      moves per update against the Python reference, per stretch; time and peak memory beside the chain's.
      Verify: `passage_port_check.py fit` against the tolerance of 1.6 (positions per direction and per stretch, and
      the Python cost per term at the C++ result); the replay run twice gives identical files.
- [x] 6.4 **Stop: numbers to the user** (gate 2 of design D9): every part's comparison, the whole fit, the cost.
      **6.3 and 6.4, 2026-12-07/08** (`experiments\passages\chain\portions\stage_fit.md`; the comparison read by the conclusion reviewer, the three stages
      cross-read by Codex, `reports/codex_stage_fit_review.md`). The stage on the gate's capture: portion 1 published,
      witness supported, as the Python; 33 min and 4.8 GB against 107 min and 7.3 GB; run twice, every result file
      byte for byte the same but the time column and the loop log's timing. Against the Python reference: sideways
      7.2 mm, height 3.3 mm, turn 0.058 deg, along outside the blind stretch 9.5 mm, 0 of 80 stretches above their
      limit. The Python's cost at the C++ result: the total (47820, the lowest of five) and five terms hold; the
      stations term does not (85.5 against the limit 82.2; the Python runs 60.7 to 71.5). A second C++ draw (one
      gyro sample changed by 1e-6 rad/s): every cost row holds (stations 81.5), 2 of 80 stretches above their limit
      (by 1.3 and 0.4 cm); the two C++ draws end 0.346 m apart. The C++ follows the Python through 9 updates in
      every printed digit and parts at level 3 by one pair of 7.47 million (the stations' start differs by
      2.75e-9 m); the hand-over between the stages, the cap, the damping and the stations are the same on both
      sides (Codex; the orchestrator's reading). The stations term's excess sits before 60 s: every fit shifts the
      eight tightest knots (31.2 to 31.6 s, sigma 1.0 to 2.6 cm) 3 to 4 cm along, the C++ runs 0.5 to 0.8 cm further
      than the Python runs, which is 9.4 of the 14 by which the first run exceeds the reference; three of the four
      Python runs are one path, so the limit rests on two independent Python results.
      **The user, 2026-12-08: accepted, recorded as open** (whether the C++ leans to a higher stations term cannot be
      told from three independent paths; to be closed by more C++ draws that part early, a night's run). The
      per-knot reading is the orchestrator's and has not been read by the conclusion reviewer.
- [x] 6.5 Merge as 4.4; the conclusion reviewer on the comparison's summary before it is stated.
      **Done:** merged and pushed (cd3ef43); the reviewer read the comparison on 2026-12-07 (not "within the
      tolerance": the positions hold, the cost holds on 6 of 7 rows).

## 7. The gates on recordings

- [x] 7.0 (change `loop-edges-blind-stretch`, proposed 2026-12-07) Before any run of this group: the loop closure's edges in a blind stretch (design D2, "Measured"; the
      back-end's known flaw) fixed in their own OpenSpec change (the back-end region), or the user's decision to
      run the gates without it. From then on the stage starts from what the loop closure really leaves; whether
      recording 9's loop closure then changes the trajectory, and what the stage gives from it, is measured there.
      Verify: that change archived, or the decision written here with its date.
      **Done 2026-12-08:** the rule built and merged (1871f84c, `loop_closure_skip_blind_edges`, on in the passage
      settings; the stage refuses without it); measured in that change's 3.1-3.4; its archive follows with its docs.
- [x] 7.1 The limits of gate 3 and what counts as a failure at gate 4, proposed from stage D's table and the floor.
      **Stop: fixed by the user before any run.**
      **Fixed 2026-12-08 (the user):** recording 9 against stage D's gate limits unchanged; Livox 3 and 4: no new
      failure in the run check, the user's look decides.
- [x] 7.2 Recording 9 through dMapper alone (one run with `livox-vertical-passages.toml`, on the user's go): the run
      check (verify-run), `passage_check_rec9.py`, the trajectory against `gate_m20`, the stage's reports, time and
      memory.
      Verify: the table against the fixed limits; the pictures for the user's look.
      **Done 2026-12-08** (d1a85f1; `experiments\passages\stage_runs\rec9`, `rec9_check\`): 44 min (odometry 607 s,
      loop closure 118 s, stage 1829 s); 1 portion (16.3-215.7 s) published, witness supported. Every gate limit
      holds: recess out 28.84-29.58 / back 28.77-29.49 m (accepted 28.84-29.58 / 28.76-29.49, limit 0.15 m); stairs
      0.003/0.005/0.005 m; walls between passes 0.3-0.8 cm; report card 17 measured, 0 fail; yardstick 164 agree,
      5 off (limits >= 150, <= 6); against the accepted trajectory outside 50-76 s 0.131 m (limit 0.35), after the
      stretch 0.023 m (limit 0.10); speed 1.15 m/s (limit 1.75). Wall pairs at z = 0: median 6 mm, p90 35 mm. Run
      health clear (bend 0.3 deg max).
- [x] 7.3 Livox 3 and Livox 4 with the same file (two runs, one after the other, on the user's go): the run check, the
      stage's outcomes, the clouds for the user's look; what the stage does at Livox 4's stall.
      **Done 2026-12-08** (`stage_runs\rec3`, `rec4`, `map_check\README.md`): run health clear on both. Livox 3
      (22 min): the portion 190.7-238.2 s one pass, not fitted; the stations' placement written. Wall pairs (frozen on
      the normal-settings baseline, median / largest): baseline 8 mm / 0.22 m, passage settings with all loop edges
      8 mm / 0.25 m, with the blind-edge rule 16 mm / 0.23 m, final 20 mm / 0.42 m (4 pairs >= 30 cm, one wall piece
      seen from the stairs at 216-218 s). Livox 4 (40 min): no stations ("no two views tied"); the portion
      153.5-202.9 s contradicted in height (-2.0 -> -5.6 cm, sigma 0.4 cm), not published; the stage changed
      nothing; wall pairs 14 mm median with and without the blind-edge rule.
- [x] 7.4 **Stop: the user's look and decision** on recording 9, Livox 3 and Livox 4; `blind-stretch-zigzag` kept or
      dropped.
      **The user, 2026-12-08:** the maps look good, maybe slightly better than before the merge; the stage is usable
      as it is. The Livox 3 stairs recorded as a weakness (`docs/regions/back-end.md`, Known flaws), fixed later: a
      portion that is not fitted keeps the loop closure's result and its loop edges (changes the decision of
      2026-12-07 that the stations' trajectory is always written; for its own change). `blind-stretch-zigzag`: stays
      parked (the user, 2026-12-08; design D10's note).

## 8. Close

- [x] 8.1 Docs: `CLAUDE.md` (the stage, the replay, the rests setting), the guide (`docs/index.html`: the stage in the
      pipeline, its settings, its reports; the terms Station and Blind stretch if not yet there), `docs/PIPELINE.md`,
      `docs/regions/back-end.md` and `inertial.md` from the hand-backs, `tools/README.md`
      (`passage_port_check.py`, the chain's start option), `checks/instruments.toml` (the port check as an instrument),
      the roadmap; `python tools/build_docs_index.py`.
      Verify: `build_docs_index.py --check` holds.
      **Done 2026-12-08:** CLAUDE.md (the passage fit, the replay, the blind-edge setting, `gyro_bias_from_rests`,
      the pipeline's stage list), the guide (terms Blind stretch and Station, the pipeline note `#passage-fit-stage`,
      `[passage_fit]`, the two settings' rows, the passage replay among the instruments), PIPELINE, tools README
      (`passage_port_check.py`; the chain's `--start` was there), instruments.toml (`passage_port_check`), the
      roadmap; back-end.md and inertial.md were written from the hand-backs as they came. `--check` holds.
- [x] 8.2 The table of recorded weaknesses carried into this change's design as it stands after the gates (what stage
      A did not take, and what the gates added).
      **Done 2026-12-08:** design, "Recorded weaknesses after the gates".
- [x] 8.3 The check register recorded from a clean tree; the step checks and the end runs (stage off: IDENTICAL).
      **Done 2026-12-08** (commit 9102e8f): the register compares IDENTICAL (recorded at 8d5ab08b, no case added
      since); the step checks ALL HOLD; the end runs: 44 IDENTICAL (35 files), 44_short IDENTICAL (11), Livox 3 34 of
      35 identical, the output params TOML different only by this change's settings (added at their off defaults:
      `gyro_bias_from_rests`, `loop_closure_skip_blind_edges`, `[passage_fit]`; removed: the three standing-hold
      keys). That file's reference renewed with the user's approval (`tools/baseline/livox3.manifest.json`, the
      baseline folder's file; the old one kept beside the folder); both folders then IDENTICAL (35 files).
- [x] 8.4 The master reviewer on the push; its findings fixed or recorded.
      **Done 2026-12-08:** the review of cd3ef43..b5c3f93 found R53-R56 and one docs point; R53 fixed by the
      orchestrator (6b7622e), R54-R56 by the back-end agent (merged f68e761); step checks ALL HOLD on b2dda57a;
      pushed 0ca858b. The docs point (a blind stretch has its own rule, not only weak runs joined) goes to the
      documentation step D1; the spec's refusal list and the portion stop brought in line with R53 and R54.
- [x] 8.5 One Debug build and the stage's tests in it, asked of the user first (new memory handling and threading).
      **Moved (the user, 2026-12-08):** not run here; the one Debug build of the year's freeze (roadmap V2) covers
      the stage's memory handling and threads together with the UI's.
- [x] 8.6 Roadmap A.6: `revisit-joint-fit` and `passage-stations-and-standing-hold` archived with their notes;
      `blind-stretch-zigzag` as decided in 7.4. Archive this change.
      **Done 2026-12-08:** both archived without syncing their spec deltas (replaced: the revisit fit and the
      stations are this change's spec `passage-fit-stage`; the standing hold was removed, R37);
      `blind-stretch-zigzag` stays parked; this change archived with its spec synced as a new main spec.
