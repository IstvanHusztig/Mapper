# Roadmap

<!-- docs-nav -->
> [dMapper docs](README.md) › Plans and research · [All documents](README.md) · [User guide](index.html)

Terms used here: [trajectory](index.html#t-trajectory), [window](index.html#t-window),
[portion](index.html#t-portion), [blind stretch](index.html#t-blind-stretch).

The plan the user set on 2026-12-08. **By the end of 2026:** dMapper robust and precise, and the new UI; the merge of
two scans is already on master (2026-12-25). **In 2027:** merging sessions that meet in several places, and other teams'
results. Every step waits for the user's go. Each step's details are
in its OpenSpec change (`openspec/changes/<name>/`); this page gives the order, what each step needs, and where it
stands. The status column is updated when a step starts or finishes; the days are estimates, not promises.

## Where we stand

As of 2026-12-30. Everything planned for the release of 27.1a is built and on master: the result view, the merge of two
scans, the Downloader, the guide as a website and the fixes of the start-up gyro bias.

- The clean-up and housekeeping, planned until 5 January ([the calendar](#the-calendar)). Steps 1 to 6 are done and on master (2026-12-27); step 7 (P9 and P17 item 9) is done and on master (2026-12-28). The review planned for 5 January was done on 28 December; its fixes are on master (2026-12-28): step checks passed, 44 identical. The outdated places in the documents were corrected on 28 December too, pulled forward from 5 January. The full run of Livox 3 was done on 28 December: identical, 36 files, 559 s, peak 2.4 GB. The short review of what was pushed after that review was done on 28 December too: nothing that changes a map or a result of a normally processed recording; its four small findings are fixed and on master (2026-12-28): step checks passed, 44_short identical. The version 27.1a is merged into master and pushed (2026-12-28). P17 item 5 (the cell-matching rule written once) and the fix and new tests for what the audit of the tests found are done and on master (2026-12-29), step checks passed. The loop closure's fits now run on all cores (on master, 2026-12-29). The check with the shipped Livox settings is done and on master (2026-12-29), step checks passed with `livox8` identical (16 files). All of this is in 27.1a: master was merged into `release/27.1a` the same day. Left before the release: what was planned on 30 December (the next points), the last check on 6-7 January and the release on 8 January; then the presentation on 9 January.
- All the time: what the user notices while using dMapper is fixed first.
- 30 December (decided 2026-12-30): five small faults of the [code review tracker](code-review-tracker.md) (R86, R91, R92, R111, R124), in work.
- 31 December and 1 January: task 1.3 of `merge-two-clouds` (the places' code apart from the window's); master only.
- 2-5 January: the first part of P16, the loop closure gone through; it reads and measures only.
- 6-7 January: the last check. The version number 27.1a was pulled forward to 28 December: merged into master and pushed.
- 8 January: the release. 9 January: the presentation.
- After that: the order given in [the calendar](#the-calendar).

Decisions that still hold:

- The window's texts stay English; no translation file (the user, 2026-12-27).
- P4a is not built (the user, 2026-12-23).
- No year's freeze this year (the user, 2026-12-24).
- The merge fits the pairs once, as marked (the user, 2026-12-25).
- Clouds that meet in several places come later (M4).

## In work now

Updated with every step that starts or ends (the user, 2026-12-19). As of 2026-12-30.

| Work | Branch or place | State | Next |
|---|---|---|---|
| Five small faults of the [code review tracker](code-review-tracker.md), each first reproduced with a test: R86 (`threshold_nr_poses = 0` crashes), R91 (`clear_color` as whole numbers crashes), R111 (a LAZ cut off near the start of its points can crash), R92 (a parameters file that could not be written is reported as saved), R124 (a disk that fills up at the last moment can go unnoticed) | `fix/2026-12-30-five-faults` | in work, started 2026-12-30. Fault fixes, so meant for master and `release/27.1a`; not expected to change a map | each merge after the user's go |
| The loop closure's fits on all cores (pulled forward from I5 / P16 by the user; `loop-closure-parallel-fits`) | master (merged 78bc2d21); in `release/27.1a` since 2026-12-29 | done 2026-12-29: the loop closure stage of Livox 3 345 -> 75-78 s, of 44 about 407 -> 79 s; every result identical; step checks passed on the branch and on master | whether a cheaper rough search is worth proposing (a question to the user) |
| P17 item 5: the cell-matching rule written once (`match_ndt_cell` in `src/domain/ndt_map.h`, in place of four copies). The user started it on 2026-12-28, before the release instead of after 9 January | master (merged ad220418) | done 2026-12-29, on master and pushed, step checks passed. No result changes: the full 44 (35 files) and Livox 3 (36 files) identical, the branch's step checks all held | - |
| Audit of the tests (the user, 2026-12-29), read-only: are the C++ and Python tests realistic, do they only cover clean input, or were they made to fit the code; and can the step checks pass without having checked anything | master | done 2026-12-29: all 1,741 tests read (969 C++, 772 Python); for 1,594 (92 %) the expected result comes from outside the code (sorted by reading, no fault was planted). No habit of tests made to fit the code. The gap: single parts are tested, how they work together often is not. No test was changed. Findings: `audit_cpp.txt` and `audit_py.txt` in `dLidar/experiments/test-audit-2026-12-29/` | what is done about it: the next row |
| What the audit found, before the release (the user, 2026-12-29) | master (merged 49c991d4) | done 2026-12-29, on master and pushed, step checks passed. (a) Damaged lines in the IMU file are left out, counted and named in a warning; before, the walk ended at the first one. The fix went to `release/27.1a` first (C++ tests passed, 44_short identical); the rest followed with master the same day. (b) New tests, no existing test changed: place after lost hold and height-drift edges through a whole run, an incomplete result shown as failed, the command line's exit code, a dropped window, the merge's refusal and warning, the Downloader waiting; 15 planted faults all caught. (c) The computed walk with known truth, shipped Livox settings, 20 seeds: the loop's largest error median 0.28 m, max 0.35 m (2026-11-21: 29.7 / 36.9 m); its errors are still larger than claimed, mostly in turns. Code and settings both changed since, so no single cause is claimed | - |
| The weekly region check | master | done 2026-12-28, on master: 15 files got their region, five region notes shortened | - |
| Clean-up and housekeeping before the release: steps 1 to 7 of the calendar | master | steps 1 to 6 done 2026-12-27, on master. The report change (the loop closures used are in the results JSON, `--probe report` reads them there, the log only for older results) is merged and pushed 2026-12-27, with new baselines for 44, 44_short and Livox 3. Step 4 (P17 item 2): the step checks passed, results identical. Step 5 (P17 item 4, the rules about the settings): the step checks passed, results identical. Step 6 (P17 item 8, the passage fit's check code): done, no result changed. Step 7 (P9 and P17 item 9, the user 2026-12-28): done 2026-12-28, step checks passed, 44 identical, on master | all seven steps done |
| The review of 5 January, pulled forward to 28 December: everything pushed since 27 December | master | done 2026-12-28: reviewed in four parts; no fault that changes the map of a normally processed recording. Three faults and three small ones fixed and on master, step checks passed, 44 identical; three noted as open ([code review tracker](code-review-tracker.md), R105-R113). The outdated places in the documents were corrected on 2026-12-28 and are on master (text only, no code). The full run of Livox 3 was done on 2026-12-28: identical, 36 files, 559 s, peak 2.4 GB. The short review of what was pushed after this review (planned for 5 January) was done on 2026-12-28: nothing that changes a map or a result of a normally processed recording, four small things (R114-R117) | - |
| The fixes of the short review: the interrupted copy from dLidar, the newest file of a result folder, a warning for windows the loop closure can't read again, a wrong sentence in the guide | master | done: on master 2026-12-28; step checks passed (929 C++ and window tests, 772 Python tests, all replays and 44_short identical) | - |
| What the user notices while using dMapper | - | open all the time | fixed first, as it comes up |
| The version number 27.1a (pulled forward from 6-7 January) | master; `release/27.1a` is the release branch and stays | done 2026-12-28, merged and pushed: set once in the root `CMakeLists.txt`; window, result files and the program files' properties take it from there. All C++, window and Python tests passed, replays identical; 44, 44_short and Livox 3: every map file identical, only the version's texts differ, their manifests renewed. `release/27.1a` was moved up to master (a8023a6a) and pushed to GitHub on 2026-12-28; it gets only fixes for faults found in the release, each brought to master too; new work goes to master. On 2026-12-29 (the user) master (47264957) was merged into `release/27.1a` (9d73e2ee) and pushed: both have the same content, so 27.1a has the faster loop closure (same result), the one cell-matching rule, the new tests and the check with the shipped Livox settings; the version is still 27.1a. Step checks passed on the release branch: 951 C++ tests, 772 Python tests, all replays, 44_short and `livox8` identical. From here it again gets only such fixes | the last check, 6-7 January |
| Recording 9: the run after the fix "gyro bias removed once" | master | done 2026-12-26 (about 40 min); the median velocity chi-square went from 21.8 to 14.9 | the maps are not compared yet: the user's look |
| Pace from the steps (`pace-from-steps`) | on hold | the floor pattern solved its case (since replaced by the surface pattern); stays an outside check | - |
| Left open, nothing depends on them | - | the drop of the Wi-Fi in a real copy (tried only in tests); the tabs' open checks: the batch against the command line, the time to switch a tab, hidden tabs' sections at the memory limit | - |

Found 2026-12-21 (the remedy the user chose is the switch `log_weak_axis_diagnostics`, off by default, the Analysis menu's
"Weak-axis check"): with the Analysis option "Window diagnostics" on, the weak-axis check
(`log_weak_axis_diagnostics`) takes about 1.1 s in every window with an information ratio below 0.45; on the forest
that is 1726 of 1826 windows, about 30 of the odometry's 39 minutes. It changes no result. The timing was read from the
run's log; no replay confirmed it yet.

Waiting for the user's word: the legend's text for a result without a window record. To measure when the computer is
quiet: opening the forest result took 9 minutes (2026-12-19, with other jobs running).

## The calendar

The calendar runs to the presentation on 9 January 2027 (planned again with the user, 2026-12-24).
All features planned for the release were built by 27 December. The days until 5 January were planned for the clean-up, which was done by 28 December; what is done in the days after it was decided on 2026-12-30.
One PC: one heavy job at a time, long runs into the nights.

| Days | Lane M | Nights (long runs) |
|---|---|---|
| 9-11 | P1, P2, P2b, P2c, P3, P3b, P6a, U0 to U6 (done) | |
| 12 | P4a coded and measured, then parked; the instrument planned (three Codex reviews) | P4a's full runs |
| 12 | I1 the per-term tool's C++ core (done) | the full 44 after I1 (done) |
| 13 | I2 the report of one run (done, on the saved Livox 4 run, no run) | |
| 13 | I10 cause tracing (done) | |
| 13-14 | I11 light checkpoints (done; the record on by default) | the full 44 after I11 |
| 15-24 | I3 the result view in the UI (7-8.5 days with the overview, the levels of detail and the Analysis menu in the result view, dropped 2026-12-24); done 2026-12-24 but for 10.9's screenshots, see the I3 row | |
| 24-25 | all done: I4 (I5 is done inside P16); the four fixes from its review and six smaller ones; the two read-only checks; the merge of two scans with its tidying up (planned for 26-30 December), except one item, task 1.3 of `merge-two-clouds` (the places' code apart from the window's, one rule for what waits), still open (also with the plan archived) and not needed for the merge (planned on 2026-12-30 for 31 December and 1 January; before that it was the first thing after 9 January, and second, after P17 item 5, until item 5 was pulled forward on 2026-12-28); the guide's part on merging (planned for 3-5 January) | the full 44 |
| 26-27 Dec | D2 and D3 done on 25 December (pulled forward from 3-5 January); P17 (b), items 10 and 3, pulled forward (the user, 2026-12-25) and done on 25 December; the Downloader with its review fixes (done 2026-12-27); the run of recording 9 (done 2026-12-26) | |
| 27 Dec | step 1: the four faults the map of the code found: notes lost when a result has no window record; a point cloud file that cannot be opened or breaks off midway; a failed consistency step that says nothing; the setting `passage_fit_margin_s` without effect. **Done** 2026-12-27, on master (merged 1902dab5) | |
| 27 Dec | step 2, housekeeping and unused code: the regions' file list (`owners.toml`) completed with the files of the merge and the Downloader; the small leftovers of the Downloader's code and the compiler warning from libssh2; P15; the unused structs and functions from HDMapping (`structures.h`, `transformations.h`; about 800 lines, mostly unused) and other dead code no test calls. What needs a changed test waits (the tests are for later, the user). **Done** 2026-12-27, on master (merged 457998e2): about 670 lines of unused code removed, results identical. Open: R69 (the user's decision); `ts_failure`, the debug flag and `optimize_lidar_odometry` (only tests call it) need changed tests, later; `revisit_fit`'s results nobody reads (`terms`, `jumps`, `levels`): remove or write out, the user's decision; a `ProcessingSetup` is still made for every tab type, harmless | |
| 27 Dec | step 3, the loop closure, P17 item 1, larger than thought. First a replay check of its own for the loop closure (the step checks replay only two window captures). Then `close_loops`, `weak_runs` and `optimize_loop_pose_graph` split, also `loop_fine_time_step` (349 lines, complexity 82), which reads the edges by its own copy of the same rule; the report no longer reads results back from the log's text. **Done** 2026-12-27, on master (merged 6a76bdd3), results identical. The report change (approved by the user 2026-12-27) is merged and pushed 2026-12-27 (merge f0d31474): the loop closures used go into the results JSON, `--probe report` reads them there (the log only for older results); new baselines for 44, 44_short and Livox 3 (every file identical but the results JSON) | |
| 27 Dec | step 4, P17 item 2: what one window passes to the next, in one place. **Done** 2026-12-27, on master (`window_carry.h`, `window_hand_off`; no number, log line or file format changes) | |
| 27 Dec | step 5, P17 item 4: the rules about the settings in one place. **Done** 2026-12-27, on master (`src/domain/setting_rules`; no result changed) | |
| 27 Dec | step 6, P17 item 8: the passage fit's check code out of the stage. **Done** 2026-12-27, on master (`passage_checks`, `passage_inputs`; no result changed). The guide's pictures (the user) | |
| 28 Dec | step 7: P9 (the memory of a long slow walk) and P17 item 9 (the user, 2026-12-28). **Done** 2026-12-28: step checks passed, 44 identical, on master. The review planned for 5 January: everything merged since 27 December reviewed, and the outdated places in the documents (`CLAUDE.md`, `ARCHITECTURE.md`, the regions' notes and others) corrected the same day. The short review of what was pushed after that review too; its four small fixes are on master | the full 44 and Livox 3 done for this state (Livox 3 identical, 36 files, 559 s, peak 2.4 GB) |
| 29 Dec | P17 item 5 (set after 9 January, pulled forward on 2026-12-28), the audit of the tests with its fix and new tests, the loop closure's fits on all cores and the check with the shipped Livox settings: done and on master; master merged into `release/27.1a` ([In work now](#in-work-now)) | |
| 30 Dec | five small faults: R86, R91, R111, R92, R124 ([In work now](#in-work-now)); fault fixes for master and `release/27.1a`, each merge after the user's go | |
| 31 Dec - 1 Jan | task 1.3 of `merge-two-clouds` (the places' code apart from the window's); master only, no result changes | |
| 2-5 Jan | P16, first part: the loop closure gone through, the forest scan first, with a list of which loops help or harm (with what of I5 this needs). It reads and measures only, no number changed; the user picks the fixes from the list | |
| 6-7 Jan | the last check of the version released: the full 44 and Livox 3 on `release/27.1a`. The version number 27.1a was pulled forward: merged into master and pushed 2026-12-28 (all tests passed, map files identical); `release/27.1a` is the release branch and stays (moved up to master, a8023a6a, and pushed to GitHub 2026-12-28; only fixes for faults found in the release go there, each brought to master too; new work goes to master). On 2026-12-29 master was merged into it once ([In work now](#in-work-now)); from there the same rule holds again. The program files' properties take it too; a settings file of 0.1 gives a version notice and still loads, results of 0.1 open without a version check | |
| 8 Jan | the release of dMapper 27.1a (the user, 2026-12-26: 27 from 2027, 1 = the first release, a = alpha) | |
| 9 Jan | the presentation | |

The days are estimates, the dates rough. Beside the steps, all the time: what the user notices while using dMapper is fixed first. Each
step waits for the user's go.

**Rules for the clean-up before the release (proposed 2026-12-27):**

- No step changes a result: bit-identical, with the step checks after each.
- One step at a time, each on its own side branch, merged on the user's go.
- A flaw found on the way is shown to the user, who decides whether it is fixed now. One whose fix changes the map waits
  until after 9 January, unless the user says otherwise.
- No code change after 5 January but fixes of what is found. A step not finished by 5 January stays on its branch and is not in the release.
- One review covers all pushes since 27 December, in place of one review per push (done 2026-12-28); a short one, planned for 5 January, covers what is pushed after that (done 2026-12-28).

**Decided 2026-12-20 (the user):** first the replay-record branch (after the look at the node's card) and P8 (P8 removed on 2026-12-27, the user), then only I3
until the 24th. **Decided 2026-12-24 (the user):** no year's freeze (V2) this year; the merge of two scans is the feature
before the presentation.

**After 9 January** (decided 2026-12-30; the dates are rough): the fixes of P16 that the user picked from the list of
2-5 January, then P4b, V1, P5 (the settings audit; the user decides per setting), then P10, P12, P13, P14 and P18, in the
same order as before. The fixes that change results get their baselines in V1. Task 1.3 of `merge-two-clouds`, first here
until 2026-12-30, is planned for 31 December and 1 January; P17 item 5, which the user's order of 2026-12-28 had before it,
was pulled forward the same day. P17 items 11 to 14, if not done earlier. The user decides on P17 item 16. I6 to I9, I12
and I13 wait for the user as before. Proposed, waiting for the user: the rest of the test audit's open findings
([code review tracker](code-review-tracker.md), R119-R123); R124 is one of the five faults of 30 December. R118, the check
with the shipped Livox settings, is done and on master (2026-12-29), step checks passed with `livox8` identical (16 files).

## Rules that keep it efficient

1. **Nothing twice.** A step whose result a later step gives anyway is dropped. Before a run: does a later run cover it?
2. **Baselines once.** Every step that changes the odometry's numbers (P4b) is measured on its own by replay and one
   run; the new baselines are set once, at V1.
3. **Reference fits once.** P2 and P3 both change the passage stage; the Python reference and the C++ draws are made
   again once, after P3, and answer the open question on the stations' cost at the same time.
4. **Documentation last** (the user, 2026-12-08): one pass at D. Only `CLAUDE.md` gets the few lines a merge needs,
   because every session works from it.
5. **Long runs at night, one heavy job at a time.** A run beside another job changes its timing, and through the
   per-window time limit its result.
6. **Settings audit after the last change of a number**, so its table is made once.
7. **No Debug build is planned now** (V2, where the one build was to be made, is dropped for this year); one is made
   only after asking the user.
8. **One review per push**, not per commit; the check register recorded at merges only.
9. **The UI changes no number.** Its only run check is a GUI run of the short recording against its manifest.

## Track P: precision and robustness (lane M)

| ID | Step | Change | Needs | Est. | Status |
|---|---|---|---|---|---|
| P1 | Close the passage stage: step checks, end runs, push, master review, archive (also `loop-edges-blind-stretch`, `revisit-joint-fit`, `passage-stations-and-standing-hold`) | `passage-fit-stage` group 8 | | 1 day | **done** 2026-12-08: step checks and end runs hold, the review's R53-R56 fixed, the four changes archived, pushed |
| P2 | A portion walked once keeps the loop closure's result and its loop edges (the stairs of the Livox 3 recording: wall pairs 8 mm to 20 mm today) | new change | P1 | 1-2 days | **done** 2026-12-08 (`blind-edges-in-fitted-portions`, merged 8169828): the edges are left out only inside a portion to be fitted, a one-pass portion keeps the loop closure's result; Livox 3 back at 8 mm, recording 9 bit for bit. Left: the stairs' wall 0.23 m off (P2b) |
| P2b | The stairs of the Livox 3 recording with the passage settings (0.23 m; 0.01-0.04 m with the normal settings). Measured 2026-12-09: the fine-time step is not the remedy (it is not applied there with either settings file); the passage settings' odometry needs a loop correction of 1.81 m where the normal settings need 0.30 m. Next: which of the two odometry settings costs it (the gyro bias from the rests with the running estimate off, or the acceleration offset held), then whether the passage fit can run without it | new change | P2 | 2-3 days | **closed** 2026-12-09, recorded as a weakness (back-end knowledge file), no settings change. Runs A and B: neither setting alone (stairs 0.08-0.13 m with the offset back, 0.07-0.10 m with the running bias; largest correction 0.32 / 0.67 m). The noise floor with the normal settings: the odometry moves by at most 0.04 m, the final result by 0.69 and 0.74 m at the stairs with the thinning changed by 1 mm (limit 0.50 m), because the registration of one loop edge (54 -> 100) is then rejected and a cross-floor edge (91 => 100) places the visit 0.44-0.51 m off; so this wall cannot rank the settings. Recording 9 with the offset at 0.01: report card 17 of 17, but 10 windows up to 5.2 m/s in the blind stretch and 0.66 m from the accepted chain (0.17 m with 0.0001): 0.0001 stays. Follow-up candidate: P2c |
| P2c | A loop edge at the end of a blind stretch that the fine-time reading puts beyond its limit is not used (the Livox 3 stairs: edge 91 => 100 read at -0.50 m against a limit of 0.35 m, kept today). Screened by loop closure replay from the snapshots of the seven noise-floor runs, then one reprocessing | `loop-edge-time-support-limit` | P2b | 1-2 days | **done** 2026-12-10 (`loop-edge-time-support-limit`, merged 80f011b1): `loop_closure_time_support_limit`, off by default, on in `settings/livox-vertical.toml` (the user's decision), not in the passage settings. The seven noise-floor runs with the rule on: 91 => 100 taken out in three, nothing in the other four (byte-identical); largest difference from base 0.689 -> 0.083 m, 0.745 -> 0.101 m, 0.324 -> 0.310 m (limit 0.50 m); the stairs' wall 0.44-0.51 -> 0.08-0.12 m in the two thinning runs (base 0.01-0.04 m). The Livox 3 baseline's positions stand (only the params TOML's hash). Validated on one recording. Left, recorded as weaknesses (back-end knowledge file): a registration accepted at the overlap threshold (54 => 90) decides 0.31 m in one run; the fine-time step wants 2.5-2.7 m on the stairs' run and is stopped by one edge or by 4 mm of its held-out check |
| P3 | The fit's three flaws, in the Python and the C++ together: the gyro bias derivative in a turn, the gyro without the measured scale, the stations and the witness on rounded values. Then the reference fits again, with more C++ draws (the stations' cost question) | `passage-fit-three-flaws` | P2 | 2-3 days | **done** 2026-12-10: the three fixes in both languages, merged ec3f8a19, new references recorded. On recording 9 the items the gate measures are unchanged, except that two of three C++ runs lie 0.44-0.46 m from the accepted result along the passage (limit 0.35 m) and the Python run has 17 moments off (limit 6); the fit's own scatter there is 0.36 m, before and after, recorded as a weakness. The stations' cost: the lean of the C++ not seen on four full runs |
| P3b | The passage fit's scatter along the passage on the corridor recording (0.36 m at 165-180 s between runs that differ in one gyro sample), looked into with the probes (the user, 2026-12-10). (1) From the three saved runs, no new run: the update where they part and the term that changes first. (2) Only if that leaves it open: runs 1 and 2 replayed with their fit states saved, the Python's probes on both (not tried yet on a dMapper state). Then a stop with the numbers: one term pulls wrongly (a fix), or nothing holds the position there (recorded, no tuning) | none yet (a fix gets its own) | P3; (2) after P2c's captures and the UI's builds | (1) minutes, (2) 1.5 hours | **closed** 2026-12-11, recorded as a weakness (back-end knowledge file), no fix: nothing reliable holds the position along at 167-177 s, two runs end 0.36 m apart at nearly the same cost; the sigma along the fit publishes there (1.0-1.4 cm) is not to be trusted. Not tried: more than 30 updates |
| P6a | The probes on chosen odometry windows (tasks 4.2 and 4.3: the snapshot file for a range, the Python probes on it). Moved ahead of P4a (the user, 2026-12-11), to show what P4a and P4b change in a window | `per-term-probes` | U6 | 1 day | **done** 2026-12-11 (merged e7af88f0): `probe_snapshot_*` writes `solve_snapshots.bin`, `term_probes.py run` and the probe `window_pull` read it; on the 44_short replay all 6,552 rows of the C++ table reproduced within its 9 digits; results unchanged, step checks on master hold. 4.3's check changed with the user's approval (`share` is not the table's pull). Left: the full-44 manifest's params hash, at task 8.9's end run |
| P4a | The start velocity over a gap | `start-velocity-over-gap` | P1, P6a | 1.5-2 days | **not built**, 2026-12-23 (the user): coded and measured on a branch 2026-12-12 (tasks 1.1-2.4), never merged, the branch deleted. The advance is about 2 mm/s in the median, the solve moves the start velocity 17-37 mm/s from its prior anyway; no gain shown (Livox 3 at most 2.7 cm apart; Livox 4 0.44 m, mostly where the scans hold almost nothing). The surface pattern now measures the travel in such sections where the surfaces carry a pattern (the two not measured together). It would need a new measurement and new baselines. On Livox 4 the hand-offs are first 1 cm apart at window 297 and the difference grows from window 455 (task 2.4's dating at 179-183 s was wrong). F2a stays a recorded weakness (marker K3 `should_fail`); measurements in `openspec/changes/archive/2026-12-23-start-velocity-over-gap` |
| P4b | The tail re-propagation's acceleration | `tail-repropagation-acceleration` | P1, P6a | 1.5-2 days | January, on its own: P4a is not built (the user, 2026-12-20 and 12-23). After P17 (a) and the odometry's clean-up of P17 (b), item 2 (step 4) |
| P5 | Settings audit: the table against today's settings, the user's decisions, dead settings removed; also an "added later" number setting left out of the settings hash at its default ([R113](code-review-tracker.md)) | `settings-audit` | V1 | 1-2 days | January (the user, 2026-12-20) |
| P6 | The fit's open probe questions that are left (tasks 2.3, 3.1, 3.2 and the stations' probe point, group 6). The odometry's part of the old P6 is track I | `per-term-probes` | I1 | 1-2 days | todo |
| P7 | The wall pattern as a measure of travel: the along yardstick (which already places 164 of 231 moments of the corridor recording within 4 cm, as a check only) read against earlier returns only, with finer patterns, the reflectivity, and the controls; then the decision on a route into dMapper | `wall-pattern-travel` | | 1-2 days | **rejected** 2026-12-09 (the user): measured on the corridor recording, the bars not met (planted slides right 76-78 % against 95 %; earlier returns only: wrong 14-18 % against 2 %, the last 8 s 26 %; density control 11-14 % against 5 %; reflectivity no agreeing moment). No route into dMapper; the tool options not merged (branch `region/verification/2026-12-09-wall-pattern-yardstick`); result `experiments\passages\wall_pattern\result.md`; change archived |
| P9 | The map points since the last rebuild grow with time, not distance: a long slow walk can run out of memory and lose the run. The rebuild reads the windows from the point store instead; no number changes | tracker R65 |  | small | done 2026-12-28 (step 7): step checks passed, 44 identical, on master |
| P10 | A map cell whose normal got the wrong sign rejects every later point. Count first how often it happens, in a replay; a fix changes numbers and is the user's decision | tracker R64 |  | small for the count | proposed; January |
| P11 | How many iterations a window needs (every window runs all 100): full Livox 3 runs with 40 and 20 iterations against 100, then the user's decision on a stop rule; Done before on the L2 only: a loose threshold (1e-2) made the map 0.5-1.5 % less sharp; 44 settled after median 51, at most 91 (2026-10-04); a stop rule in physical units (1e-5 m / 1e-6 rad) saved about 45 % of the iterations, not adopted since it did not cure the dependence on the starting damping, its effect on the map not judged (2026-10-18). New: the Livox with its present settings. If 40 differs noticeably from 100, close this and keep 100; if not, the rule in physical units is the candidate, not a lower count. Livox 3 with 20 and 40 iterations (2026-12-19): at most 1.5 cm from 100, the same wall gaps. The user, 2026-12-19: the iterations adapt to the window, more in narrow and blind passages; recording 9 with its passage fit is the test | tracker C13 |  | small | **done** 2026-12-20 (`window-stop-rule`, merged df755e06): on at 0.01 mm in the Livox settings, the odometry 9 to 11 times faster |
| P12 | The time limit of 10 s per window makes a result depend on how busy the computer is: decide between a limit in iterations only and a warning | tracker C13 | P11 | small | proposed; January |
| P13 | Further speed-ups that keep every number: the sines and cosines once per node, one parallel pass for both grids, per-window precomputation. Measure the phases' shares on a Livox run first | new change |  | 1 day | proposed; January |
| P14 | The rest test is made twice and can disagree in the first window after a stop (at most centimetres, not seen in a run) | tracker R66 |  | small | proposed, low priority; January |
| P15 | Small ones: the map test that does not check what its comment says (tracker R69); `--replay-from ... --to-end` that stops early: done already, it exits 1; `tools/reflectivity.py` takes the corrected intensity of a dMapper result as raw; the memory peak of the overview at full density, to measure with `render_bench --loader` | tracker R69 |  | small | **done** 2026-12-27: R72 fixed; the overview of a copy of the forest result (91.5 million points): 148 s and at most 5.5 GB with the even 2 cm grid; asked for 1 cm it coarsens to 1.56 cm, 340 s and at most 9.3 GB of 32 GB. Open: R69, confirmed by arithmetic, a changed test is the user's decision |
| P16 | **The loop closure reviewed as a whole** (the user, 2026-12-20), with everything that touches the same code done in it once: (1) read the code and the logs, the forest first: the floors by height on a slope and cross-floor tries outdoors, repeated places, the search range against large drift, what rejects a loop and whether the log names it, the fixed limits in the code, where the time goes; this also shows where the probe points belong; (2) the three functions over the limits split (`close_loops`, `weak_runs`, `optimize_loop_pose_graph`; measured 2026-12-27), and `loop_fine_time_step`, a split that comes first and alone, before the release (step 3 of the calendar, P17 item 1, with a replay check of its own first); later, here, the probe points (all of **I5**, `per-term-probes` group 12), no number changed; (3) measure with them which loops help or harm, on the forest and the Livox recordings, the rules made on one recording among them: the ranked list with evidence; (4) the fixes the user picks from the list, each screened by replay: candidates C24 (ties in the coarse search, a robust kernel), C25 (an edge pinned at its segment's first node), the rules not run again after an edge is taken out (the back-end file's open question); (5) the time per try, with the results kept. Added 2026-12-22: a stricter rule for the fine-time step (it made a third copy of the forest's street sign by taking a move with a hardly better score), and the forest's loop closure time (27 to 50 of 44 to 66 minutes; the longer one with builds beside it). Not in it: the consistency stage's own flaws (C1, C35), the passage fit | new change; takes in I5, C24, C25 | I3 (the card, for I5's 12.2) | set after (1) | **speed-up of its fits done** (pulled forward by the user, `loop-closure-parallel-fits`, 2026-12-29). **part pulled forward** (the user, 2026-12-24): a read-only check of the registration (fitting) code, done 2026-12-24, its fault fixed (`loop-fit-far-from-origin`, 2026-12-25). The split comes before the release (step 3, P17 item 1). **First part 2-5 January** (decided 2026-12-30): the loop closure gone through, the forest scan first, a list of which loops help or harm; reads and measures only, with what of I5 this needs. The fixes the user picks come after 9 January, first in the order, before P4b; it takes in I5; its changed numbers get their baselines in V1 with P4's |
| P17 | **Separation of concerns, the whole code** (proposed by the user, 2026-12-23). (a) A read-only check of the whole codebase, the domain and application layers (the business layer) first: the `clean-code-reviewer` agent, area by area along the ten regions and the orchestrator's shared files. The findings go into one list, ranked by what they cost when the code is changed; the user decides what is done. (b) The clean-up of what the user chose, in steps that change no number (bit-identical, step checks after each). Known candidate: the odometry gets one clear input and gives one clear result, and the later stages see only that. Evidence (read 2026-12-23): `src/domain/odometry_state.h` holds the odometry's maps next to other stages' values (`loops_closed`, `passage_fit`, `paths`); `src/domain/window.h` carries the result (poses, readings) and the odometry's working values; `optimize_windows` (`src/application/run_odometry.h`) takes 13 parameters, four of them debug outputs; `src/application/run_odometry.cpp` has 1,753 lines and mixes computing with logging and recording. The odometry snapshot (`restore_odometry` in `odometry_pipeline.cpp`) shows how little the later stages need. No plug-in interface for a second odometry: there is none, and with a clear result it is a small step later. It brings no map precision, only safer changes | new change for (b) | (a): none; (b): the user's choice from (a)'s list | (a) small; (b) see the list | **(a) done** 2026-12-24. (b): the order is in [the ranked list](#p17-the-ranked-list-of-the-code-check); items 10 and 3, pulled forward (the user, 2026-12-25), are done and on master; item 6 is done (2026-12-26); item 7 is not planned; item 15 is done (2026-12-27); items 1, 2, 4 and 8 are done (steps 3 to 6 of the calendar, 2026-12-27), item 9 is step 7 (coded 2026-12-28); item 5 is done (pulled forward by the user; done 2026-12-29, on master and pushed, step checks passed); items 11 to 14 after 9 January or earlier; the user decides on item 16. Steps 1 (faults, not a list item) and 2 are done (2026-12-27). (a) came before P16 and P4b, which both change code it looked at; the loop closure's split comes before P16, so nothing is done twice; the odometry's part (item 2) before P4b |
| P18 | Two checks left from `reflectivity-fitted-response` (archived 2026-12-25): (a) the step in the reflectivity between 1.40 and 1.70 m on a second recording; (b) the fitted and the cosine response beside each other on the first cave recording, the user's look; the one that loses is removed | - | (b) a cave recording | small | proposed; after 9 January |

### P17: the ranked list of the code check

From the read-only check of 2026-12-24 (four reports: application, domain, window, and infrastructure with the command line
and the passage fit). The most costly comes first. None of these is a fault in the map: they make later changes slower and
riskier. The real faults the check found are already fixed on master. Some files were only skimmed, so the list may not be
complete. The sizes are the reviewer's rough estimates for a developer. The list was checked against the code on
2026-12-27; items 11 to 16 were added then and are not ranked by cost. The faults found that day are in the
[code-review tracker](code-review-tracker.md) (R85 to R104 and R59).

| No. | What | Why it costs | Size | When |
|---|---|---|---|---|
| 1 | Loop closure: one 300-line function does everything (`close_loops`), and the report reads its results back from the log text; `loop_fine_time_step` (349 lines, complexity 82) reads the edges by its own copy of the same rule | every new rule means editing that function; a changed log sentence can break the report | 2+ days | split done 2026-12-27, on master; the report change merged 2026-12-27 |
| 2 | Odometry, from one window to the next: what is passed on is spread over several places and mixed with counters and diagnostics (`WindowLoopCarry`) | a new value has to be added in several places; a missed one breaks replays | 2 days | done 2026-12-27, on master (step 4); no number changed |
| 3 | The odometry's main file (`run_odometry.cpp`): computing, logging and measuring mixed in about 1,750 lines | changes are hard to check | 2 days | done 2026-12-25, no number changed |
| 4 | Settings: the rules about them are kept in about seven places | two of those had already drifted apart, a real fault (fixed) | 2+ days | done 2026-12-27, on master (step 5); no result changed |
| 5 | Map matching: the same cell-matching rule exists four times; the copies differ on purpose (view-point test, minimum range, number of points): one rule must keep each difference, or maps change | a change in one is easily missed in the others | up to 1 day | done: pulled forward (the user, 2026-12-28), done 2026-12-29, on master and pushed, step checks passed |
| 6 | Saving: the window and the command line each have their own code for it | every new output has to be built twice | 1 day | done 2026-12-26, on master; no number changed |
| 7 | Window: each processing is tied to a tab, and opening results works in several ways | would have been in the way of a batch box (removed 2026-12-27) | 2 days | not planned; it was only needed for the batch box, which the user removed on 2026-12-27 |
| 8 | Passage fit: about 600 lines of check code sit inside the stage | changes have to be made twice | 1 day | done 2026-12-27, on master (step 6); no result changed |
| 9 | Blind passages: the search for blind stretches is already one function; the collection of its input is still written three times | a change of the input has to be made three times | hours | done 2026-12-28 (step 7, `passage_track_of`): step checks passed, 44 identical, on master |
| 10 | Dead code: unused leftovers in the odometry | confusing, otherwise harmless | hours | done 2026-12-25, no number changed |
| 11 | Passage fit: its main function `revisit_fit` (627 lines, complexity 150), with `passage_run_stretch` (254 lines) and the stage's tables | every change of the fit means editing one function | not estimated | after 9 January, or earlier if time is left |
| 12 | The consistency step is one function of 250 lines | a fix (C1, C35) cannot be tested alone | not estimated | after 9 January, or earlier if time is left |
| 13 | The replay and report commands (`run_replay_diff_command`, `find_report_places`, `run_replay_from`, `run_replay` and others) | each new option or report part grows them | not estimated | after 9 January, or earlier if time is left |
| 14 | The window's main file `app.cpp` (1,596 lines, one class, not testable) | every new window feature goes in there | not estimated | after 9 January, or earlier if time is left |
| 15 | Unused code from HDMapping | read and kept up for nothing | not estimated | done 2026-12-27, about 670 lines removed |
| 16 | The Python passage tools (about 9,400 lines beside the C++ stage) | every change of a passage rule is made twice | not estimated | the user decides whether they are kept |

## Track U: the new UI (lane U)

Change `gui-target-layout` on the branch `feature/gui-target-layout` (proposal, spec deltas, design, tasks; the canvas
"dMapper target layout" is the reference). Dear ImGui stays; GLFW and OpenGL 3.3 replace freeglut and the old drawing
path.

| ID | Step | Tasks | Needs | Est. | Status |
|---|---|---|---|---|---|
| U0 | The user confirms the base, the scope and `clear_color` | 1.1 | | minutes | **done** 2026-12-09 (all three as proposed) |
| U1 | The base: GLFW, OpenGL 3.3, the camera as an object; the GUI as it is today | group 1 | U0 | 1.5-2 days | **done** 2026-12-11 (merged 337e9dc2, tested by the user) |
| U2 | The layout: theme, fonts, run panel, stage list, toolbar, status bar, the run's states, the result card | group 2 | U1 | 1.5-2 days | **done** 2026-12-11 (merged 337e9dc2, tested by the user) |
| U3 | The log panel | group 3 | U2 | 0.5 day | **done** 2026-12-11 (merged 337e9dc2, tested by the user) |
| U4 | The view: sessions in the scene, colour modes, edge shading, axes and scale bar | group 4 | U2 | 1-1.5 days | **done** 2026-12-11 (merged 337e9dc2, tested by the user) |
| U5 | Picking a node; the trajectory coloured by window verdict | group 5 | U4 | 1 day | **done** 2026-12-11 (merged 337e9dc2, tested by the user) |
| U6 | Close: checks, the canvas brought in line, the user's decision, merge | group 6 | U3, U5 | 0.5 day | **done** 2026-12-11: merged and pushed (62d87e63), step checks, check register recorded, a GUI run of the short recording identical with the per-term table off and on (+4.5 % time). Left: the canvas's look, the by-hand ticks the user's test did not take one by one, `gui-target-layout` and `separate-app-settings` are archived |

## Track I: the one debug instrument (lane M; `per-term-probes`, revision of 2026-12-12)

The user's decision of 2026-12-12: one instrument instead of the per-term table, the Python probes and the window
diagnostics side by side; one place per question (C++ owns what is used, Python keeps a bench); the per-term tool is the
engine under everything; the UI opens the end result, the person marks a defect in the map, and the cause is read from
the run's own data. Details: design D12-D33, task groups 8-19. Every step's runs and agents wait for the user's go.
The user's decision of 2026-12-12 (later): cause tracing, a replay with one change (a setting, or one term scaled)
against a clock-free base, so that what changed what in a run can be traced; light checkpoints, the record carrying
the loop's state. Order: I2 (the "where", text and CSV) → I10 → I11 → I3 → I5 → the rest (design D33). I2, I10, I11 and I3 are done, I5 is part of P16, and I6 to I9, I12 and I13 wait for the user's go.

| ID | Step | Tasks | Needs | Est. | Status |
|---|---|---|---|---|---|
| I1 | The per-term tool's C++ core: the step checks' stale-file hole closed, `dMapper --probe` with the selection, the completeness test against the solve's own equations, the rows in the row form, `who` / `fights` / `dominates` with stiffness beside contribution; then the Python copies removed after the user has seen the withdrawn checks | group 8 | | 2-3 days | **done** 2026-12-12 (merged and pushed, the master review's findings fixed in 8.10, the full 44 identical with its manifest) |
| I2 | The report of one run from saved results, for agents: places to check, readings, what held and pushed, what the later stages did, as text and CSV (the sentences and the file to send move to I3). First on the saved Livox 4 run alone; a stop with the report | group 9 | I1 | 1.5 days | **done** 2026-12-13 (`dMapper --probe report`; on the saved Livox 4 run the section 482-498 ranks first of 22 places, the five lowest information ratios inside it; the reading fixed after the user's look, 9.7) |
| I10 | Cause tracing: `--replay` with `--clock-free`, `--set key=value` or `--term-scale source=k`, the settings' reach table, `--probe diff` (first window that differs, incoming and response, which terms took over); odometry first, agents first | group 18 | I2 | 2-3 days | **done** 2026-12-13 (`dMapper --replay ... --clock-free / --set / --term-scale`, `--probe diff`; the real case on Livox 4 windows 367-378: the diff tells where and how much, the per-term table's one-step estimate about 8 times below the measured move, a known flaw; the master review's five findings fixed) |
| I11 | Light checkpoints: the record carries the loop's state per window, the map rebuilt from the cache; a replay from any window, to the end of the odometry and the later stages (the map question) | group 19 (with 11.3, 11.6, 11.7) | I10 | 2-3 days | **done** 2026-12-14: merged and pushed; the record compact (format 2) and on in every run by default (the user's decision on the measured cost: the size limit waived on the L2 recording, 5.24 % against 2 %) |
| I3 | The result view in the UI: a loader for the end result, the trajectory coloured by trouble, places; mark a section first (a spot on the map and its passes, or a section of the trajectory), with or without a warning; its card holds everything the run recorded there, stage by stage, down to the final pose, and "why" from the per-term rows or a replay from the record on a click; no simple or advanced levels (revised with the user 2026-12-14, design D28); the Analysis menu in the result view (from the record, on by default since 2026-12-14; dropped by the user 2026-12-24); a large result opens as an overview, full density only for the marked sections, levels of detail while the camera moves (measured first); marks and findings saved with the result; save and open the report. The 2027 step M1 (open a finished result) comes with it | group 10 | I2, I11 | 7-8.5 days | **done** 2026-12-24; 10.6b and 10.6c dropped by the user; open only the guide's pictures (10.9) |
| I12 | Save a result again (proposed 2026-12-19, the user's wish): from the final trajectory and the placed clouds (only the saving, minutes) or from the window record (the later stages and the saving), for settings that move no pose (the reflectivity); in the window the user loads a result or its record and saves again, the place in the window to be decided with the user | 10.6o | I11 | 1-2 days | proposed, waits for the user's go |
| I13 | What the forest case of 2026-12-20 showed to be missing in the instruments (tracker R73): (1) a long weak section with a large uncertainty becomes a place to check, though no window flag fires; (2) the distance checked against the steps counted from the IMU, as a reading of the run (today `tools/gait.py` and a script by hand); (3) a discarded loop closure shown as a problem in the window, not only as a log line; (4) `--probe diff` names the first window beyond a threshold; (5) `tools/gait.py` fails on a folder name with ő. The spread of a section under small changes is I8, two saved results compared is I9 | new change | I3 | set with the user | proposed 2026-12-20, (1) and (2) first; waits for the user's go |
| I4 | What a run saves for it: the later stages' evidence, the recording's content hash, the record in every run (its cost measured, the default the user's decision) | group 11 | I2 | 2 days | **done** 2026-12-24: the processing's log in the result folder, the recording's SHA-256 in the window record and the log, `dMapper-cmd --probe report` from the result folder alone; no measurable cost on time or memory, result files identical; the per-term table costs about 8 % odometry time and 9 MB on the short recording. 11.1 and 11.8 dropped by the user |
| I5 | The loop closure's and the consistency stage's probe points, so a mark names the stage that moved a wall | group 12 (the old group 5) | I1; its 12.2 after I2 and I3 | 2 days | done inside P16, January (the user, 2026-12-20); what P16's first part needs, 2-5 January (decided 2026-12-30) |
| I6 | Trying a fix: the capture for exact windows and the capture-only run, `--probe reproduce` (the checkpoint measurement moved to I11) | group 13 | I4, I11 | 1-2 days | todo, the user's decision |
| I7 | One settings control for the diagnostics, old keys as aliases | group 14 | I1, I4 (14.6 needed 11.8, which was dropped 2026-12-24) | 1-2 days | todo, the user's decision |
| I8 | Stress: how far a section moves under small changes, on one run: a list of I10's `--set` replays with the spread on top | group 15 | I10 | 1 day | todo, the user's decision. The forest case needed it and did it by hand (2026-12-20) |
| I9 | Judging a change: I10's diff on two full results; the paired experiment deferred | group 16 | I10 | 1 day | todo, built when a change needs it (P4a was one; not built since 2026-12-23). The forest case needed it: the diff takes replays only, not two saved results (2026-12-20) |

## Track V: baselines and the year's freeze

| ID | Step | Needs | Est. | Status |
|---|---|---|---|---|
| V1 | New baselines after P16 and P4b (manifests and baseline folders, the old ones kept with a date); map quality on the L2 recording's three inputs; the user's look at the clouds | P16, P4b | 1 day | January, after P16 and P4b |
| V2 | The year's freeze: every recording through the frozen code (the end runs, the passage recordings with the passage settings), the run and map checks, the one Debug build, the master review; the version raised to 0.2.0, since results changed (the user, 2026-12-08) | P2, P3, P5, U6; on the 26th only without P5 (the user's decision above) | 2-3 days | dropped for this year by the user (2026-12-24); in its place a last check of the version released on 8 January, on 6-7 January, with version 27.1a (the user, 2026-12-26) |

## Track D: documentation (last)

| ID | Step | Needs | Est. | Status |
|---|---|---|---|---|
| D1 | The guide reworked in one pass: the pipeline with the passage fit, the settings from the audit's table, the UI's sections (with app settings and the Analysis menu; the open tasks of the archived `gui-target-layout` 6.4 and `separate-app-settings` 4.2), `ARCHITECTURE.md`, `tools/README.md`. **Plan agreed with the user 2026-12-24:** the guide as a static website, opened by a double click: a page per chapter with the same menu, search and previous/next; old links keep working; every page of `docs/` gets a place in a chapter (14 of 37 were linked from no chapter), and a check finds a page without one; the `.md` files stay and the docs script makes web pages of them; one diagram tool (`tools/docs_diagram.py`, from the scripts in `experiments/diagrams`) draws all diagrams in one look, and the pipeline diagram stays interactive; outdated pages are listed for the user to decide, nothing is deleted without their word. |  | 2-3 days | **website accepted** 2026-12-24, D2 written 2026-12-25; open: the pictures of chapters 2-4 and the sentence under the start page's title |
| D2 | The recording procedure for every user and team (best practices: rests at the start and the end, pace, passages walked out and back, what a refused recording means) | D1 | 0.5-1 day | **done** 2026-12-25, on master (c4db6fe7), together with the known limits rewritten |
| D3 | The open changes' specs synced and the changes archived; this page closed for 2026 | D1 | 0.5 day | **done** 2026-12-25 for the finished changes: `loop-fit-far-from-origin`, `blind-edges-in-fitted-portions`, `blind-passage-reference` and `reflectivity-fitted-response` archived (`merge-two-clouds` archived 2026-12-26, after the user's two scans). Closing this page for 2026 stays open, at the year's end |
| D4 | The per-term tool's page in the guide: the three-layer diagram (probe points → rows → questions → queries, the registry where a question becomes a query) with an agent's example on one window. Drafted 2026-12-12 as `C:/Users/User/Downloads/dLidar/experiments/diagrams/per_term_tool.html` (scripts `per_term_layers.py`, `per_term_page.py` beside it); brought into `docs/` with the top line, the terms line, See also, dark mode and both maps, and redrawn with I2, I3 and I5 as they land | I1; in D1's pass | 0.5 day | **done** 2026-12-24 (page in the website) |

## 2027: merging sessions, also from other teams

The merge of two scans is on master since 2026-12-25, before 9 January (the calendar above). It covers M3 and a part of M5. M1 is done. M4 comes later.
The rest is not planned in days yet. What it needs, in the order that avoids rework:

| ID | Step | Prepared by |
|---|---|---|
| M1 | Open a finished result in the UI, without processing | I3 built it; **done** |
| M2 | A result format another team's dMapper can read next year: version, sensor and units inside | the version number (27.1a), the results JSON |
| M3 | Aligning two sessions: a rough placement by hand or by common points, then the loop closure's registration between sessions | the loop closure's capture and replay; done for two clouds with `merge-two-clouds` (2026-12-25) |
| M4 | A joint solve that keeps each session's own shape and adds the links between sessions, with honest uncertainties | P2 to P4 (the precision and the readings each session brings); later, after the merge of two scans |
| M5 | The UI for it: the session list, colour and visibility per session, the placement by hand | U2, U4; a part of it in the merge of two scans, the rest later |
| M6 | A recording check with clear messages as part of the product (today the skill `verify-recording`) | D2 (the procedure it checks) |

**Old cave maps** (the user, 2026-12-22): old drawn maps beside dMapper's own, each step its own change.

| ID | Step | Needs | Status |
|---|---|---|---|
| C1 | A scan of an old map becomes a clean, scalable SVG: walls as strokes, apart from lettering, scale bars and insets (`tools/cavemap2svg.py`) | - | **done** 2026-12-22: accepted by the user, merged |
| C2 | Matching: an agent scales, turns and moves the SVG until most of its walls lie on the measured ones (`old-cave-map-matching`) | C1; the measured walls as lines in metres (how the scan is cut is a later step of its own) | proposal accepted by the user 2026-12-22, nothing built; not scheduled, the user decides its priority later |

**The wall pattern in dMapper's solution** (the user's idea of 2026-12-08: cracks, joints and edges displace the
measured points, and that fine pattern fixes the position along a passage; brightness as a second source).
Measured as step P7 above and rejected by the user on 2026-12-09: the pattern is the wall's (the shuffle control
reproduces 0.6 %) and reads a slide of 0.2 m right in 93-96 %, but it reads wrong too often to steer the map (from
earlier returns only 14-18 %, from the last 8 s 26 %), and the reflectivity gave no agreeing moment. No test
recording is asked for; a cave may not need it (the user). The along yardstick stays the gate's check, unchanged.
Codex's review of the brightness idea: `experiments\passages\codex_reflectivity_answer.md`.

Also for 2027, each its own change: measuring, sections and 2-D contours, the map
quality report, georeferencing as a module, level of detail for very long recordings, the tools' shared code as a
library, the learned tuner, a fly-through render.

**Last: the cloud in a VR headset** (the user's wish, 2026-12-17; at the end because it is the most expensive step,
in money and in work). A headset with tracked controllers (e.g. a Quest 3 through OpenXR): walking through the cave's
cloud at its true scale, and pointing at a wall in 3D to mark a spot or a section, where the mouse moves in 2D. It
needs stereo rendering at the headset's frame rate (much more than the 33 ms of today's view), the overview and the
full density within that budget, and the places, notes and marks usable from the controllers. The desktop's own way
to pick in 3D comes first (10.4b: the crosshair on the nearest surface); the VR pick would reuse its surface pick.

## Waiting and parked

- **The passage fit on by default** (A.5): waits for a second passage recording (a cave, or a passage that is not
  straight). Each new scan adds evidence; nothing in this plan waits for it.
- **`blind-stretch-zigzag`**: parked (the user, 2026-12-08). The fine-time step it repairs is off with the passage
  stage on, but a stretch walked once is not fitted by the stage; P2 is done since 2026-12-08; the decision is open.
- **The final retune of the settings**: waits for a cave recording.

## Done

### Done in December 2026

| Work | Branch or place | State | Next |
|---|---|---|---|
| The Downloader tab (`scan-downloader`): scans copied from dLidar over the network and processed; before the release of 27.1a on 8 January 2027 and the presentation on 9 January | master | on master since 2026-12-27; tried by the user 2026-12-26: download, processing and one-click connect work; the plan is archived (2026-12-27) | the review of the pushed code is done; its three faults are fixed and the PC stays awake while scans are copied or processed (on master, 2026-12-27). The drop of the Wi-Fi in a real copy, if the user tries it (so far tried only in tests) |
| With `gyro_bias_from_rests` (the passage settings) the gyro bias is removed once: the start-up step is skipped. The one real fault of the master review of 2026-12-26 (`fa3eae46^1..d90afa5d`); the merge fixes, the shared saving code and the file split came out clean | `fix/2026-12-26-rests-bias-once` | done 2026-12-26, on master: 859 C++ tests and 766 tool tests passed, the step checks all hold (replays, guards and 44_short bit-identical). Results with the passage settings change slightly, the effect on a map is not measured. Settings without the rests are unchanged | the run of recording 9 is done (2026-12-26, see In work now) |
| Start-up gyro bias: after a shaky first second the next calm one within 5 s is used (`fix/2026-12-25-startup-bias`) | master | done: merged to master 2026-12-26; step checks all hold (856 C++ tests, 766 tool tests); the full 44 and 44_short bit-identical, Livox 3 at most 7 mm (new baseline). On the user's garage walk: windows marked "bias high" 61 -> 6, the map not visibly better. Second step: a stretch whose median is above 2 deg/s on an axis counts as movement too, done and on master (857 C++ tests, 766 tool tests passed; replays, guards, 44_short and Livox 3 bit-identical; the full 44 not run for this step, its bias stays 0) | - |
| Ten smaller fixes | master (merged 070d14c2, pushed; check register bd0b10d4) | done 2026-12-25; step checks passed | - |
| Two read-only checks: the loop closure's registration (fitting) code, pulled forward from P16; P17 part (a), the whole code | read-only, no branch | both done: the fitting check found the fault of the fitting fix below; P17 (a)'s ranked list went to the user | items 10 and 3 of [the list](#p17-the-ranked-list-of-the-code-check), chosen by the user, are done (next row) |
| P17 (b), items 10 and 3 of [the list](#p17-the-ranked-list-of-the-code-check) | merged and pushed (`refactor/2026-12-25-odometry-file`) | done 2026-12-25, on master: 855 unit tests and 766 tool tests passed, the step checks all hold, the full 44 (35 files, one map rebuild), Livox 3 (36) and 44_short (11) bit-identical | the merge test is done (2026-12-26); item 6 of the list was built the same day (next row) |
| P17 (b), item 6 of [the list](#p17-the-ranked-list-of-the-code-check): a run's outputs in one place for the window and the command line (`RunOutputs`) | merged and pushed (`refactor/2026-12-26-run-outputs`) | done 2026-12-26, on master: no result changes; 858 C++ tests and 766 tool tests passed, the replays, the guards and 44_short (11 files) bit-identical; the check register's one question (the new test is built on Windows only) accepted by the user; the full 44 and Livox 3 not run | - |
| Merging two separate scans into one map (`merge-two-clouds`) | master (6e705b27, pushed) | on master since 2026-12-25; the user tried it and the merge worked. The missed warning "not held along" is fixed (b9e9ed60). Two of the five points of the review are fixed on master (fa3eae46, check register d2fe20af; all 855 unit tests passed, step checks skipped on the user's word); the pairs are fitted once, as marked (the user, 2026-12-25). The guide's part on merging is written. The user's test with two scans of their own worked (2026-12-26) | nothing: the plan is archived (2026-12-26) |
| The loop closure's fit corrects the heading at any distance from the map's origin (`loop-fit-far-from-origin`, archived 2026-12-25) | master (6e705b27, pushed) | done 2026-12-25. New baselines: 44 at most 0.10 m, loops 91 -> 92; Livox 3 at most 6 mm; 44_short unchanged. Same odometry, before and after: forest, loops used 12 -> 24, up to 2.38 m; recording 9, 11 -> 11 loops, up to 0.37 m, almost all along the passage | - |
| The rotation point moves with the red cross in the live preview (`per-term-probes` 10.6r, part of I3) | master (merged 365fa2e2, pushed) | done 2026-12-21; first built following the mouse, corrected by the user: the cursor is the red cross | no look waited for: the user was happy with the window (2026-12-22) |
| An export of a place waits while a run goes (`per-term-probes` 10.6k, part of I3) | master (merged ff530377, pushed; check register 5724ed39) | done 2026-12-23: results, marked sections, spot passes and exports wait for scan processing and go on while it is paused (design D42) | - |
| The passes over a marked spot (`per-term-probes` 10.5, design D39, part of I3) | master (merged ff530377, pushed) | done 2026-12-23, with a colour picker per pass (10.5b) | - |
| The card "What the run recorded here" (`per-term-probes` 10.6, design D40, part of I3) | master (merged ff530377, pushed) | done 2026-12-23: a sentence or two in the place's box, the numbers in the result's files | - |
| The guide as a website (D1 and D4, with 10.9's guide chapter) | master (merged 0e4eabf0, pushed) | accepted by the user for master 2026-12-24: a static website in 13 chapters with the cave look (`tools/build_guide.py`, `docs_diagram.py`, `docs_cave_picture.py`); four outdated pages deleted | open: the pictures of chapters 2-4 (the user's screenshots of the window) and the sentence under the start page's title, which the user decides later |
| The report of the marked places (`per-term-probes` 10.7) and the look at the whole (10.8), part of I3 | master (10.7 merged and pushed, 9cc36130; the 10.8 change merged 68b59881, pushed) | done 2026-12-24: 10.7 accepted by the user; 10.8 the user's look, with one change from it (the texts "Found here too" and "No automatic warning here" taken out of a marked place's box and report) | - |
| Fixes from the master review of 81532658: the places' report and the guide's tools | master (merge of fix/2026-12-24-report-and-guide, a27fbc05, pushed) | done 2026-12-24: the report has no folder path and keeps a spot's passes when its points are not loaded; three broken sentences and the step numbers in the guide, the search order, more faults found by the guide's check; step checks all hold; two windows on one result noted as a weakness in docs/regions/gui.md | - |
| I4 (`per-term-probes`) | master (merged 2026-12-24, a0ef2e71) | done 2026-12-24: the processing's log in the result folder, the recording's SHA-256 in the window record and the log, `dMapper-cmd --probe report` from the result folder alone; no measurable cost on time or memory, result files identical; the per-term table costs about 8 % odometry time and 9 MB on the short recording. 11.1 and 11.8 dropped by the user. 10.6b, the card's "why", dropped by the user (2026-12-23); 10.6c, the Analysis menu in the result view, dropped by the user (2026-12-24): it rested on 10.6b's replay, and the command line already gives its tables; the menu stays before a run | - |
| The surface pattern on in the built-in values | master (merged and pushed, eed54aa2) | done 2026-12-23 | - |
| Fixes of 2026-12-23: loading a result never freezes the window; the one-laz error; a running tab closed after a countdown; old loop closure captures replayable again | master (merged ff530377, pushed; check register 5724ed39) | done 2026-12-23 | - |
| The second master review's points 1 to 3: the card's sentence for a place found again; a result's duration without the pauses; a stopped run that fails while saving leaves no folder | master (merged and pushed, 84a02a12) | done 2026-12-24 | point 4 (memory read during a pause) noted in `docs/regions/gui.md`, not measured |
| The weak-axis check a switch of its own (`log_weak_axis_diagnostics`, `[lidar_odometry_debug_info]`, off; the Analysis menu's "Weak-axis check"), apart from "Window diagnostics" | master | done 2026-12-21 (it took about 30 of the forest's 39 odometry minutes with Window diagnostics on) | - |
| Weak means held by nothing (`weak-means-unmeasured`) | master (merged b5fad63a, pushed) | done 2026-12-20: a weak run's uncertainty counts only the windows nothing measured (surface pattern, or place found again), the places name a section held by the pattern; documents written | archived 2026-12-23 |
| The height-drift edges (`loop-height-drift`, archived 2026-12-21); the floor pattern (`ground-pattern-hold`) | - | the floor pattern is removed: replaced by that of all surfaces (the user, 2026-12-22) | `ground-pattern-hold`: archived 2026-12-23, without making its spec a main spec |
| Master review of 91fc195a..c78dd5cc (the weak rule, 10.6r, the weak-axis switch) | master | done 2026-12-21: one defect fixed (the floor pattern holds only the horizontal part of a weak run; merged 93b0bbb9, new baselines, Livox 3 below 0.5 mm), two recorded (tracker R74, R75) | - |
| The Settings window holds only what no menu holds (result view, log file, shortcuts), every setting explained on hover | master | done 2026-12-21 (the user: the View and Analysis sections were copies of the toolbar's menus, the texts hard to read) | no look waited for: the user was happy with the window (2026-12-22) |
| Tabs (`per-term-probes` 10.6d): Processing and Results tabs, "+" adds the type chosen in the dropdown, runs one after the other | **merged to master 2026-12-22** | the user accepted the look and the changed checks; a tab is named "Processing-<recording>"; 753 test cases pass, the replays and 44_short identical | review 2026-12-23: a second tab ran with old settings after an edit, sections were read during a run; both fixed and merged 2026-12-23 (tracker R80-R84). Open: the batch against the command line, the time to switch a tab, hidden tabs' sections at the memory limit |
| Every surface's pattern, up and down too (`surface-pattern-hold`) | **merged to master 2026-12-22** | on in the Livox settings, the floor's pattern removed (the user's decision); full runs of Livox 3, forest and recording 9 done | done 2026-12-22: end runs on master and new baselines (Livox 3 within 6 mm of the old one; 44 and 44_short only the saved settings' names). The search made faster 2026-12-23, results identical (Livox 3: odometry 149 -> 98 s, 73 s without the pattern; the whole run 618 -> 555 s). Archived 2026-12-23; not run: tasks 3.2 (in part), 3.4, 3.5, 4.2; the stricter fine-time rule is P16 |
| Finding the place again after a turn without hold (`place-after-lost-hold`): the forest's doubled street sign | **merged to master 2026-12-22** | on in the Livox settings; full forest run: the sign stands once (its pole within 6 cm, before 58), the path moved only there; after the turn the heading differs by about 1 deg from the last run, up to 2 m far from the sign, which one is right is not known; Livox 4 and recording 9: nothing moved; the user accepted the forest. Small slips tested the same day: a path the scans pull back by themselves is no longer moved as well (30 cm lengthwise: 62 -> 3.5 cm off), replays that would leave a step are refused (tracker R76-R78) | archived 2026-12-23; its time (G5) not measured |

### Before this plan

- 2026-12-08: the passage fit as a stage of dMapper (`passage-fit-stage` groups 1 to 7): each part matches the Python
  chain; the straight-passage recording through dMapper alone meets every limit of the Python gate; two other
  recordings without a new failure; the user's look: the maps look good. Loop edges in a blind stretch are not used
  (`loop-edges-blind-stretch`).
- 2026-12-06: the fit on portions in Python (`passage-fit-portions`, archived).
- 2026-12-04: the passage chain as a supported tool (`passage-chain-tool`, archived); normalized reflectivity, level A
  (`reflectivity-normalization`, archived, new baselines).
- 2026-12-03: the order C, D, A decided; `livox-range-100m` and `check-register` archived; the first group of
  `per-term-probes` merged.

Earlier history: [Narrow passages: roadmap](narrow-passages-roadmap.md) and `openspec/changes/archive/`.

## See also

- [Narrow passages: roadmap](narrow-passages-roadmap.md): the earlier plan of the passage work
- [Code-review tracker](code-review-tracker.md): the findings and their status
- `openspec/changes/`: every open change with its tasks
- [All documents](README.md)
