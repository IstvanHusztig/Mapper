# Tasks

Every agent and every run needs the user's go that names it. Edits are made by the region agents in their standing
worktrees, on their own branches (design D11). The orchestrator merges after the step checks and the user's decision.
Models: building and runs on Opus medium; the stops marked "judgment" on Fable high, for that step only. The points
P1-P10 are those of `proposal.md`; each task names the points it builds.

**Order (the user's decision of 2026-12-12, design D33):** 9 (the report's "where" as text and CSV) → 18 (cause
tracing) → 19 (light checkpoints with the record) → 10 (the result view) → 12 (the later stages' probe points) → the
rest on the user's decision. The group numbers are kept; the order is this line.

## 1. The probe folder, the row form and the reader (verification agent; region-b)

- [x] 1.1 The row form and its writer (design D6; P5, P9, P10): the columns, the unknowns' names, absent values, the
      settings hash and the commit in every file.
      Verify: `tests/test_term_probes.py`: a round trip writes and reads every column; an absent value reads as "not
      measured"; adding a probe adds rows and no columns.
- [x] 1.2 The registry for probes and queries (design D3; P1, P2): files in `tools/probes/` and
      `tools/probes/queries/` found by name; dependencies between probes ordered; an unknown name stopping before any
      work, with the known names listed.
      Verify: tests:
      - a probe file dropped into a temporary probes folder is found and run, and no other file changed;
      - "fight" without "share" switched on computes "share" first, and gives the same rows as from written "share"
        rows;
      - a misspelled probe or query stops with the list of names.
- [x] 1.3 Ranges and stretches (design D5; P4): one shared grouping function.
      Verify: tests: rows of a 0.2 s stretch length sum exactly to the 2 s rows; a range keeps only overlapping solves;
      a pair probe without a range warns and stops at 10,000 rows.
- [x] 1.4 The probes `share`, `fight`, `step_taken`, `partner_switch`, `pairs` on made-up snapshots in design D1's
      shape (design D8; P1, P5). Each is checked against a made-up solve with a known answer:
      - `fight`: the planted tug of war (1 m against 1 m, net 1 cm);
      - `step_taken`: the planted cap (0.5 m wanted, 0.1 m allowed: 0.4 m taken by the cap), and a planted
        reversal damping of 0.5 at one knot reported as the reversal damping's, apart from the cap;
      - `partner_switch`: the planted partner switch;
      - `pairs`: hand-computed pair pulls;
      - `share`: opposite yaw from two sources gives opposite signs.

      Verify: the tests pass.
- [x] 1.5 The converters for old `window_terms.csv` and `revisit_terms.csv` (design D6; P9).
      Verify: a converted old fit table gives the same shares as the prototype reader `terms_read.py` on the same range
      (its numbers read once into a fixture), with signed turns reported as not measured; an odometry table and a fit
      table come out in one form with their producers.
- [x] 1.6 The queries `who`, `fights`, `dominates`, `taken`, `compare`, `course`, `warn` (design D9; P2, P6, P7, P10).
      Each is checked on made-up rows with known answers:
      - `compare`: one dropped pair and one doubled share found, nothing else; different recordings refused with the
        cause;
      - `course`: forward three updates, back two, with the turn marked at the fourth; a planted reversal damping of
        1, 1, 1, 0.5, 0.25 listed per update for its knot, apart from the cap's factor;
      - `warn`: the planted stuck stretch ranks first in fight, the planted back-and-forth moment first in
        back-and-forth, and the report has no pass or fail.

      Verify: the tests pass.
- [x] 1.7 Docs: `tools/README.md` (the reader, the row form, the queries); a section in the guide on adding a probe or
      a query, in general words (`docs/index.html#instruments`); the instrument's entry in `checks/instruments.toml`
      (known answer: the planted cases now, and 3.1's real case once read; planted fault; smallest effect; valid for;
      guards).
      Verify: `python checks/check_register.py` exits 0; `python tools/build_docs_index.py --check` holds.
- [x] 1.8 Merge into the main tree after `python tools/region_owners.py --diff` (verification's files only) and
      `tools/step_checks.py` in the worktree (all hold; the register shows additions only).
      Verify: the step checks' last line on the main tree after the merge.
      Done 2026-12-03: merged into master (2687db0, follow-ups a986b5e, register 9a5c074); step checks on master: ALL HOLD.

## 2. The revisit fit's probe point, live and from saved states (back-end agent; region-a)

- [x] 2.1 The fit's snapshot in design D1's shape, read-only (design D2): the pair classes, gyro, accelerometer,
      stations and priors; the wanted and applied step with its limits; the pair identities.
      The reversal damping's factor goes into the snapshot per knot, apart from the cap's.
      Verify: tests in `tests/test_revisit_fit.py`:
      - a probe that writes raises;
      - the snapshot's cap and reversal factors multiply to today's per-knot `take`;
      - a fit on the test walk with every probe on and with none gives identical result files, every file except
        `probe_rows.csv`.
- [x] 2.2 Live probes through `--set probes=... probe_range=... probe_stretch_s=...`, and `term_share` producing
      `revisit_terms.csv` byte for byte as before (design D4, D7; P1, P4).
      Verify: a test compares `revisit_terms.csv` of a fit at the main tree's commit with the branch's, byte for byte.
      **Done 2026-12-06 (2.1, 2.2, 2.4; merged 4ceefdc, branch 7ca9766):** every result file identical with probes off
      against master and with every probe on against off (test walk, three rules); `revisit_terms.csv` pinned by
      master's sha256; tests 115 -> 124 (additions only).
- [ ] 2.3 Probes from a saved run (design D4; P3): `tools/term_probes.py fit <run folder> --update L.I` rebuilds the
      update from `revisit_state.npz` and `revisit_moves.npz` and assembles its snapshot without fitting.
      The completeness test for the fit (design D7b): the sources' normal matrices and gradients add up to the
      update's own.
      Verify: a test runs a fit with `share` and `pairs` live, then the same probes from its saved states for two
      updates, and gets the same rows within the stated tolerance.
- [x] 2.4 Docs: the `revisit_fit.py` section of `tools/README.md` (the probe settings, reading saved runs) and the
      back-end region file's entry (written by the orchestrator from the hand-back).
      Verify: `build_docs_index.py --check` holds.
      **Partly done 2026-12-06:** built as `revisit_fit.py probes <capture> <recording> --saved F --update L.I`;
      completeness test at relative 1e-12. Saved against live: without the gyro within 4.9e-9 m. With the gyro the
      bias and offset rows are not reproduced (the saved moves hold no per-update bias and offset; at 2.2 up to
      1.5x the value, the knot rows within 4e-6 m). Open: `term_probes.py fit` delegating to it (verification's
      file, with `run_probes` making a new stateful probe per call); whether to save the per-update bias and offset
      steps in `revisit_moves.npz` (a result file changes: the user's decision).
      **Decided by the user, 2026-12-06: save them.** Done in 8840f9f: `revisit_moves.npz` holds float64
      `bias_before` and `offset_before` (each update's start); saved against live with the gyro at most 3.8e-9 m,
      3.7e-8 deg, 6.9e-12 rad/s, 4.9e-10 m/s2. Still open: `term_probes.py fit` delegating to the rebuild.
- [x] 2.5 Merge as in 1.8 (back-end's files only). **Done 2026-12-06:** 4ceefdc; step checks ALL HOLD on eea3c46.
      Verify: the step checks' last line on the main tree.

## 3. The questions on recording 9 (no new fit; probes on saved runs)

- [ ] 3.1 On the saved span-fix fit of 2026-12-02 and on `fit_d29`: `warn` over the whole walk; `course 148.4`;
      `compare` of the span-fix fit with `local_cap_fine` over 146-150 s, with pairs kept, dropped, new and switched at
      level 2, update 3. This is the 2026-12-02 question, now asked through the tool.
      Verify: the outputs in `experiments\passages\probes\` (`warn_*.out`, `course_148.out`, `compare_148.out`), and
      the rank of a moment within 147-150 s in the span-fix fit.
- [ ] 3.2 Stop, numbers to the user (judgment): the rankings of both fits, the course of 148.4 s and the comparison.
      Verify: the user's decision is recorded here: limits for the warnings, no limits yet, or a probe or query to
      change first.

## 4. The odometry's probe point (noise-budget agent; region-a; after group 3)

4.2 and 4.3 are moved ahead of group 3 and of roadmap step P4a (the user, 2026-12-11; roadmap P6a).

- 4.1 (replaced by 8.5, revision of 2026-12-12) The C++ table as the sink's first built-in probe (design D7), with `window_terms.csv`, `window_features.csv`
      and the step checks' replay reference bit for bit.
      Verify: `tests/window_terms_test.cpp` passes unchanged; `tools/step_checks.py` in the worktree reports the
      per-term table replay identical.
- 4.1b (replaced by 8.3) The standing hold's row in the per-term table, and the completeness test (design D7b): the rows' normal
      matrices and right-hand sides add up to the window problem's equations, with the standing hold on and the window
      standing, and with every other term.
      Verify: a new case in `tests/window_terms_test.cpp` fails at the main tree's commit (no standing hold row) and
      passes on the branch; with the hold off, `window_terms.csv` and the step checks' reference are unchanged.
      **2026-12-06: without subject for the standing hold**, which was removed (a53a015, `passage-fit-stage` 1.7).
      The completeness test with the other terms stays open.
- [x] 4.2 The snapshot file for a range (design D4; P3, P8): `probe_snapshot_from_s` / `_to_s` / `_stages` outside the
      settings hash; a window capture replay writes `solve_snapshots.bin`; the gyro bias and velocity columns in the
      unknowns' layout (P5).
      Verify: a doctest on a synthetic window: the snapshot's per-source normal matrices sum to the window's; a planted
      bias step is read back by `share` in the bias rows; every result is identical with the setting on and off.
      Done 2026-12-11 (region-a): `window_solve_snapshot` (`src/domain/window_solve_snapshot.{h,cpp}`, sources through a
      visitor of `window_term_table`), the writer `src/infrastructure/solve_snapshot_file.{h,cpp}`, the reader
      `tools/solve_snapshot_file.py`. Doctests `solve snapshot*` in `tests/scan_to_map_test.cpp`: the sources are the
      table's in-total rows and give the solver's weight and gradient along all twelve motions within 1e-9, the steps
      the solver's within 1e-8, the shares sum to the solved step; a planted bias update of (4, -3, 5) mrad/s is read
      back within 25 % in the bias rows, the largest share from `edge_rotation`. 44short-20-40 replay with the setting
      on: 21 of 21 windows identical with the capture, `window_terms.csv` and `window_features.csv` byte-identical
      to the setting off and to the step checks' reference; 42 records, 61 MB, replay 27.9 -> 31.9 s.
- [x] 4.3 The Python probes run on the odometry's snapshot file (`term_probes.py run`).
      Verify (changed with the user's approval, 2026-12-11: `share` is N^-1 g_s, not the table's pull m^T g_s / m^T N m,
      so the two cannot agree): (1) a new probe `window_pull` gives, from the snapshot, the C++ table's weight and pull
      per source and motion within the CSV's 9 significant digits; (2) on the same file the sources' shares sum to the
      solved step, and the damping factors give the applied step.
      Done 2026-12-11 on the 44short-20-40 replay's file: (1) 6,552 rows, none missing on either side; pulls within
      4.8e-9 relative, weights within 3.7e-9 of the source's largest weight; (2) within 2.1e-11 and 1.5e-16 over 42
      solves. Python tests `TermProbeSolveSnapshotFile` (round trip, refusal, `window_pull` against hand values,
      `run` with a failed record).
- 4.4 (replaced by 8.9) Docs: `CLAUDE.md` (the per-term table bullet), the noise-budget region file, `tools/README.md`.
      Verify: `build_docs_index.py --check` holds.
      2026-12-11: the part of 4.2-4.3 written (a CLAUDE.md bullet under the per-term table, the region file's Owns and
      Experiments, `tools/README.md`); the index rebuilt and `--check` holds. Open for 4.1.
- 4.5 (replaced by 8.9) Merge as in 1.8 (noise-budget's files only), then `tools/end_runs.py --only 44` (about 25 min, on the
      user's go): IDENTICAL.
      Verify: the end run's last line.

## 5. The loop closure's and the consistency stage's probe points (back-end agent; region-a; done as group 12 of the revision)

- [ ] 5.1 The loop closure's graph solve writes its snapshot in design D1's shape (odometry steps and kept edges as
      sources, the edges' identities) from a run and from `--replay-loop-closure` (P3, P8).
      Verify: a test on the synthetic loop: `share` gives each edge's and each step's share of a stretch's correction,
      and the shares sum to the correction; the replay with the capture's own settings is still bit for bit.
- [ ] 5.2 The consistency stage's solve writes its snapshot for a range, from a run and from `--from-snapshot`.
      Verify: a test in `tests/consistency_test.cpp`: the shares sum to the step; the results are identical with the
      setting on and off.
- [ ] 5.3 Docs: `CLAUDE.md` (the loop closure and consistency bullets), the back-end region file.
      Verify: `build_guide.py --check` holds.
- [ ] 5.4 Merge after the step checks, with the end run of 44 on the user's go.
      Verify: the end run's last line.

## 6. The stations' probe point (orchestrator; after group 3)

- [ ] 6.1 `tools/passage_stations.py` hands its placement to the probes (joins and priors as sources, the joins'
      identities), live on its capture (P8).
      Verify: a test on a made-up passage: `share` gives each join's share of the placement along it, and the shares
      sum to the placement; the stations' output is identical with probes on and off.

## 7. Close

- [ ] 7.1 The check register recorded from a clean tree (additions only); the step checks on the main tree; the master
      reviewer on the push; archive.
      Verify: the register's diff lists only added cases; the step checks' last line; the reviewer's report has no
      open defect.

## Revision of 2026-12-12: the one instrument (design D12-D30)

**The first cut is groups 8 to 12** (design D25): the per-term tool's C++ core, the report of one run on it, the result
view in the GUI, what a run saves for it, the later stages' probe points. Groups 13 to 16 follow one at a time on the
user's decision; group 17 waits until a result asks for it. Tasks 4.1, 4.1b, 4.4 and 4.5 are replaced by group 8, and
group 5 is done as group 12. No task changes a result number. Each group is merged on its own after
`tools/step_checks.py`; a group that changes code on a run's path (8, 11, 12, 13, 14) is followed by
`tools/end_runs.py --only 44` on the user's go. Every run and every agent needs the user's go that names it. Building
on Opus medium; the stops marked "judgment" on Fable high. Folded in: Codex's three reviews of 2026-12-12
(`C:\workspace\probes_p6a\codex\analysis.md`, `review2.md`, `review3.md`) and the user's directions of the same day.

**Working rule (design D30):** every analysis in this work is done with the tool. A question it cannot answer becomes
a probe or a query of it, not a script that is thrown away. Every stop to the user states the per-term tool's
condition: what is built, on which case it was used, what is open.

## 8. The per-term tool's C++ core (design D13, D17, D22, D30; replaces 4.1, 4.1b, 4.4, 4.5)

One branch per owner: the table and the snapshot (noise-budget), the tests of the window problem's equations (solver),
the tools and their tests (verification), the command line (orchestrator).

- [x] 8.1 `tools/step_checks.py` cannot pass on old files: a fresh folder per check, the table replay's exit status
      and the expected number of fresh, parseable tables required before any comparison.
      Verify: tests: planted matching files from an earlier run beside the capture and a replay that fails; a replay
      that exits zero but writes no table, or fewer than expected: the check fails each time.
      **Done 2026-12-12:** `table_files`, `clear_table_files`, `term_table_results` in `tools/step_checks.py`; the tables
      next to the capture are removed before the replay, and the replay's exit status and every window of the capture
      are required. `StepChecksTermTableTest` (8 cases) passes.
- [x] 8.2 `dMapper --probe <action> ...` is dispatched before the argument-count rules of `src/main.cpp`, through a
      registry found by name, with the selection of design D12 (`ProbeSelection`: windows by number, or a time range
      turned into window numbers once and named in the output; the state; the motion and the direction); an unknown action or name ends the process, with the known ones listed, before any
      input is opened.
      Verify: process-level tests: a `--probe` command does not start a run or the GUI; a misspelled action and a
      query that needs rows another did not produce exit non-zero and open nothing.
      Done 2026-12-12: `probe_registry.{h,cpp}`, `src/presentation/cli/probe_cli.cpp`; through the exe a misspelled
      action and a bare `--probe` exit 2, a missing input 1, no run or window started; doctests count that no input is
      opened and that an input holding other probes' rows exits 1 naming them.
- [x] 8.3 The completeness test of design D22: every coefficient against `WindowProblem::linearize`, the expected
      sources listed independently of the table's visitor, over every branch named there.
      Verify: new cases in `tests/window_terms_test.cpp`: one source left out fails and names it; two labels swapped
      fail; the snapshot file's round trip still holds.
      Done 2026-12-12, in `tests/scan_to_map_test.cpp` instead (its room, corridor and maps are local to that file):
      "window term table: its sources are the solve's, each under its own label". Five windows: room with both grids
      and the priors; the corridor with the projection acting (checked); at rest with the zero-velocity term; the weak
      end velocity tie; accelerometer and gyro bias off (the velocity continuity). Each source against the test's own
      from the term functions, and their sum against `WindowProblem::linearize`, entry by entry within 1e-10: all
      hold. The velocity prior left out is named, and so is the sum; gyro bias prior and accelerometer swapped are both
      named while the sum still matches. The solve snapshot's round trip and the other table cases pass (27 cases).
- [x] 8.4 The row type in C++ (design D6) and the reader of a saved `window_terms.csv` into rows, with the projected
      contribution and the share of the stiffness as two quantities, the start and end velocity among the unknowns'
      names, the producer from the table and the commit from the results JSON (`build_info.git_commit` and
      `git_uncommitted_changes`; the parameters file holds only the version and the build date). A replay writes no
      results JSON: rows a replay makes (8.5) carry the running build's commit; a replay's CSV read later has the commit
      "not recorded" unless it is given.
      Verify: doctests with hand values; the saved Livox 4 run's window 489 (guess, stretch along travel): the
      velocity prior holds 15,939 of 18,374 of the stiffness with zero contribution.
      Done 2026-12-12: `probe_rows.{h,cpp}`, `term_queries.{h,cpp}`, `probe_rows_csv.{h,cpp}`; window 489 through
      `dMapper --probe table`: 15,939.1 of the weight, 86.75 %, contribution 0; the net against the table's own total
      within 2.6e-9. The results JSON has no settings hash: rows read from a result carry "not recorded" there.
- [x] 8.5 The table writes its rows in the row form from a run and a replay, each value computed once and written in
      both forms; `window_terms.csv` and `window_features.csv` byte for byte for the same range.
      Verify: the step checks' per-term table replay identical; a doctest compares the native rows with those read
      back from the CSV of the same replay.
      Done 2026-12-12: `FolderWindowTermSink` also writes `<prefix>probe_rows.csv` from the same record (both tables,
      exact, and the window's direction), with the run's name, the odometry settings hash and the build's commit; the
      run, the replay and the GUI pass their settings. The step checks' table replay of 44_short 20-40 s alone:
      `window_terms.csv` and `window_features.csv` IDENTICAL, `probe_rows.csv` 2.8 MB, read by `--probe who`; the
      doctest compares the native rows with the file exactly and with the 9-digit table within its digits.
- [x] 8.6 `dMapper --probe table | who | fights | dominates`, with an explicit quantity (stiffness or contribution),
      phase, motion and producer; opposing sources stay visible; sources not in the total are not counted.
      Verify: doctests: native rows give a non-empty answer; a strong restraint with zero pull leads by stiffness and
      is absent by contribution; cancelling sources; a suppressed value; imported share rows, mixed producers, a
      quantity that is not there; directions exactly 10 degrees apart, above it, a fallback direction and a near tie.
      Done 2026-12-12: `--producer`, `--by`, `--state`, `--motion`, `--unknown`; the travel direction read from
      `window_features.csv` (`along_x/y`, fallback where the result moved less than 1 cm); two runs on one window ranked
      together (the change per source) only within 10 degrees, otherwise flagged. On the saved Livox 4 runs before and
      after P4a: window 508 flagged (30.4 degrees, the design's 30), window 489 0.06 degrees apart and compared.
- [x] 8.7 Stop for the user: the list of checks that 8.8 withdraws (from the check register and
      `checks/instruments.toml`), before anything is removed.
      Done 2026-12-12: the list was shown (3 Python tests withdrawn and moved to C++, 2 withdrawn with window_pull, of
      which the run command's is rewritten on share, 8 changed to the C++ who, the `[term_probes]` instrument's two
      cases changed, no instrument removed); the user's go.
- [x] 8.8 The removals that 8.3 to 8.6 make possible, each in the commit that moves its fixtures and consumers: the
      Python `who`, `fights`, `dominates` (the fit's share rows read by the C++ queries first; `fight_rows` and
      `fight_moments` in `tools/probe_lib.py` stay for `warn` and the `fight` probe),
      `tools/probes/window_pull.py`, `tools/window_terms.py`; the test that no name is in both registries.
      Verify: the moved fixtures pass in C++; `python tools/term_probes.py queries` no longer lists the ported names;
      task 3.1's commands (`compare`, `warn`, `course`) still run; the registry test fails when a name is put back.
      Done 2026-12-12: the planted solves' share rows are fixtures (`tests/data/term_probes/share_*.csv`); C++ gives
      the Python answers on them (A 0.6 / B -0.2 / net 0.4; fight 99 then 1; A dominates [0, 2) with 0.947). The
      Python tests that used `who` as a vehicle run `dMapper --probe who --csv` on the Python's rows (helper
      `cpp_probe`; the C++ who also names the unknowns without rows); `test_r11` did not use window_pull and is
      unchanged. `tools/window_terms.py`'s range summary is ported as `dMapper --probe summary` (its numbers on
      `window_terms_50_51.csv` in a C++ case) rather than dropped. `term_probes.py queries` lists compare, course,
      taken, warn; a ported name points to `dMapper --probe`; `cpp_probe_actions` / `names_in_both` and their test
      fail with `who.py` put back (checked). 44 Python and 14 C++ cases pass.
- [x] 8.9 Docs: `CLAUDE.md`, the noise-budget region file, `tools/README.md`. Merge after the step checks; the full 44
      on the user's go.
      Verify: `build_docs_index.py --check` holds; the step checks' and the end run's last lines.
- [x] 8.10 The master review's findings on group 8: two inputs of one run name refused (exit 1, naming both) instead of
      merged; `--seconds` turns a time into the windows whose span [start, end) meets it (the travel direction rows carry
      the window's duration as t1; else the next window's start), of the selected producer, and the fit's rows beside
      them keep the time range; `--unknown` values checked, a one-dash option and a non-finite time refused (exit 2); two
      fit runs compared only on the same section; a capture's folder loads its one replay's `*_probe_rows.csv`.
      Verify: the new doctest cases in `tests/term_queries_test.cpp`; the step checks (results unchanged).
- [x] 8.11 The second review's findings: a table given by path is named as the sink names its run (the folder, and a
      replay's settings name from the prefix), so two runs' tables are compared, not refused; a window's span for
      `--seconds` ends at the next window's start (its points run up to it), the rows' t1 only for the last window.
      Verify: the doctest cases in `tests/term_queries_test.cpp` (names of tables by path, a time after a window's last
      node); the step checks with group 9's first merge.

## 9. The report of one run, from saved results (design D26, D27; orchestrator, tests with the verification agent)

- [x] 9.1 The result reader (application layer): the result's own pair of tables (a replay's prefixed tables in the
      same folder are not taken; rows of mixed invocations are refused), the parameters file and, where given, the
      log, named on the command line; each window matched to exactly one node within the precision its time was
      printed with; the final trajectory from each chunk's local poses and `session_poses.mrp`, in recorder time.
      Verify: doctests on made-up results: offsets near zero, at the printed precision's edge and at another decimal
      exponent; a row that fits two nodes is refused; a second chunk that is rotated is placed right; a result without
      the per-term rows is read with them named as not recorded.
- [x] 9.2 The places to check and the ranked observations (design D26 part 2): the order written down (evidence
      groups, sort key, tie-break, overlaps, missing values, a clean run) and frozen on fixtures before 9.6; the weak
      runs from the loop closure's own function.
      Verify: doctests: two competing places come out in the stated order; with two display counts the places'
      windows, boundaries and ids are the same; a weak run with one readable gap is one place; two touching runs with
      axes more than 30 degrees apart are two; a rest; a clean run has no place and its ranked observations are
      listed as such.
- [ ] 9.3 Moved to group 10 (design D33): the sentences serve a person sending a report; built with the result
      view. The text below stays as its specification.
      The sentences of design D26 part 3, each with its reading and value.
      Verify: doctests: the jump turned across the weak axis, with the geometry held, drops the line for the jump
      along it; a window without a valid direction of travel gets no statement about it; a stop reason other than
      the time limit never gives the time sentence; no sentence holds "fast" or "far"; a missing reading is named as
      not measured.
- [x] 9.4 Part 4 from 8.6's queries (the same code, design D30) and part 5 from the result's files: the hand-off to
      final distance per window; the applied loop edges and the passage fit's outcome from a named log, labelled as
      read from the log.
      Verify: doctests with hand values; on the saved Livox 4 run the largest hand-off to final distance is 1.2726 m
      at window 495 and 0.8161 m at window 498; a result without a log names those parts as not available.
- [x] 9.5 The report as text and CSV (design D33: the one file of D27 is built with 10.7; until then the parts that
      concern it wait there): `--probe report <result> --params <file> [--log <file>] [--csv]`. Below, the file's
      specification, for 10.7: `--probe report <result> --params <file> [--log <file>]
      [--out <file>]` (by default into the result's `reports/` folder) and `--probe report --read <file>`; allow-listed fields only; stable ids for places.
      Verify: doctests: all six parts are in the text and in the file; the scope line is there; read back, the file
      gives independent expected values (not only the same as written); another schema version is refused; a made-up
      result whose parameters, session file and log hold a personal folder and whose recording files hold a personal
      name leaves no trace of either in the file.
- [x] 9.6 The real case, no run: the report of the saved Livox 4 run (`experiments\p4a_gap\livox4_turn\run`), alone.
      Verify: the report and its file in `experiments\probes_p6a\report_livox4\`; the values of design D26's real
      case are in it; where the stretch stands in the fixed order, and the first place that overlaps windows 455 to
      510 with its coverage; the file's size against the budget.
- [x] 9.7 Stop, the report to the user (judgment): does it point at what matters; what the sentences should say
      differently; the per-term tool's condition. The rule changes only on the user's decision.
      Done 2026-12-13 (Fable): the stall ranks first; five presentation faults found (reviewed) and fixed on the
      user's yes: part 5 shows the change across a place (before, after, largest step, peak) and the run's largest
      steps, not the largest distance (carried-in distances read as moves); part 4 says in how many windows each
      source is the largest holder beside the pooled share, and that pushes are summed; places not shown keep their
      flagged windows in sight, observations name a hidden place's rank; the window directly before a place is
      attached to it; the bend says when no window is flagged; no group numbers. The order (D34) is unchanged.
- [x] 9.8 An entry in `checks/instruments.toml` (the known answers of 9.2 to 9.4); docs: `CLAUDE.md`,
      `tools/README.md`, the guide's instruments chapter. Merge after the step checks.
      Verify: `build_docs_index.py --check` holds; the step checks' last line.
      Done 2026-12-13: `[run_report]` (all five items established; the real case's known answer measured 2026-12-12);
      the guide's instruments table and "Which one when", `tools/README.md`, `CLAUDE.md`, `docs/roadmap.md`; the docs check holds.
- [x] 9.9 The master review of the push (2026-12-13), its findings fixed: (1) a flag group touching two weak runs made
      two places share windows; now cut at the runs (D34). (2) The loop edges read from the log were every accepted
      registration; same-floor edges are now the `loop edge i -> j kept` lines, cross-floor ones lose the `not used`
      lines. On the saved Livox 4 run: 166 edges listed against the log's 91 before, 91 and consistent after; P482-498
      is credited with 2 edges, not 4. (3) `std::cout` restored by a guard also when the settings loader throws. (4) Not
      changed: one window that matches no node makes the whole hand-off column not measured (no case today; recorded).

## 10. The result view in the GUI (design D21, D28; orchestrator)

Revised 2026-12-14 with the user (design D28): the person marks a section first, at any time, with or without a
warning; the card of a marked section holds everything the run recorded there, stage by stage, down to the final pose;
no "simple" or "advanced" levels, modes or switch; marks and what was found on them are saved with the result. The
later stages' parts of the card need groups 11 and 12. Added the same day (the user's ideas, after the record became
every run's default): the Analysis menu moves to the result view (10.6c); a large result opens as an overview with full
density only for the marked sections, and the camera moves smoothly over it with levels of detail (10.0, 10.2b).

- [x] 10.0 Measure first, on the largest result at hand (a Livox 4 result) and on a small one: the saved cloud's size
      and point count, the time to load it whole and the peak memory, the frame time while the camera moves with the
      renderer as it is, and the same at a few point budgets. From them the budgets of 10.1 (frame time while moving,
      time to full detail at rest, load time) and where the overview is needed.
      Verify: the table in this file, before 10.1 is shown to the user.
      Measured 2026-12-14 with `tools/render_bench` (the GUI's Renderer and Camera, the merged cloud loaded with
      LASzip on one thread, a random subset per budget, two camera orbits of 120 frames: the whole map in view and close
      inside it; each frame timed to glFinish, swap interval 0; 1920 x 1080, point size 1.4 px, edge shading 0.25 unless
      named; AMD Radeon integrated graphics of this workstation):

      | Result | Points | File | Load | Peak memory |
      |---|---|---|---|---|
      | 44_short (L2) | 1.7 M | 21 MB | 1.2 s | 0.27 GB |
      | 44 (L2) | 16.4 M | 152 MB | 9.8 s | 1.50 GB |
      | Livox 4 (Mid-360S) | 56.0 M | 640 MB | 38.3 s | 4.53 GB (3.93 without the subsets' copies) |

      Frame time, median / 95th percentile, ms (overview orbit; inside orbit):

      | Points drawn | 44 | Livox 4 |
      |---|---|---|
      | 1 M | 4.4 / 6.1; 8.3 / 10.3 | 6.4 / 8.1; 5.8 / 8.3 |
      | 3 M | 8.0 / 9.3; 15.1 / 17.0 | 10.4 / 11.7; 8.7 / 12.5 |
      | 10 M | 20.1 / 21.6; 30.3 / 32.0 | 22.4 / 24.8; 18.0 / 24.1 |
      | 30 M | | 56.9 / 61.3; 43.4 / 59.7 |
      | all | 29.3 / 30.2; 39.7 / 42.0 (16.4 M) | 103.5 / 111.3; 68.9 / 81.9 (56.0 M; largest 184) |

      Livox 4 without edge shading: 3 M 8.1 / 6.0 ms median, all 102.9 / 64.7 ms (edge shading costs little). Upload to
      the graphics card: 1.3 s for all 56 M points. 44_short: 1.7 M points 5.8 / 10.8 ms.

      Second set, the same day (median / 95th percentile / largest, ms; overview; inside):

      | Drawn | 44 | Livox 4 |
      |---|---|---|
      | 4 M, time order | 10.1 / 11.4 / 17.8; 17.8 / 19.6 / 21.0 | |
      | 5 M, time order | 11.9 / 12.8 / 16.1; 20.7 / 22.6 / 24.3 | 12.7 / 14.1 / 18.8; 9.5 / 14.9 / 15.9 |
      | 6 M, time order | 13.4 / 14.3 / 16.6; 22.7 / 26.6 / 29.1 | 14.8 / 16.2 / 22.1; 10.8 / 16.6 / 16.8 |
      | 5 M, shuffled | 12.8 / 13.7 / 15.0; 44.7 / 58.5 / 61.9 | 13.6 / 15.5 / 19.5; 10.2 / 28.7 / 30.6 |
      | all, shuffled | 32.0 / 32.8 / 33.4; 113.1 / 151.7 / 160.9 | 101.9 / 123.4 / 133.8; 68.8 / 185.3 / 198.2 |
      | 5 M, 4 layers each in time order | 11.9 / 12.7 / 13.3; 21.5 / 23.6 / 29.9 | 13.3 / 14.7 / 15.8; 9.4 / 15.8 / 17.1 |
      | 5 M, 16 layers each in time order | 12.3 / 13.3 / 14.1; 23.1 / 26.0 / 33.5 | 12.6 / 13.8 / 14.4; 9.6 / 16.3 / 25.3 |
      | 5 M, point size 3 px | 14.9 / 15.6 / 21.3; 20.8 / 22.5 / 22.9 | 16.9 / 19.4 / 22.9; 10.9 / 19.1 / 20.8 |
      | 5 M, point size 6 px | 24.2 / 25.4 / 31.1; 24.2 / 27.4 / 29.8 | |
      | all, 16 layers (after the master review) | | 100.6 / 107.7 / 113.6; 59.9 / 89.4 / 92.5 |

      A shuffled order close inside the map: 44 median 2.2 (5 M) to 2.9 (all) times the plain order's, 95th
      percentile 2.6 to 3.6 times; Livox 4 median about the same, 95th percentile 1.9 to 2.3 times: a subset must keep
      the points' order. 16 layers at 5 M cost up to 15 % in the median and the 95th percentile against the plain
      order, the largest frame up to 59 % (4 layers less); their number is settled in 10.2b. The "inside" orbit circles the middle of the map's bounding box, which for some shapes is not inside
      the map: 10.2b's measurement adds a path along the trajectory. One chunk
      file of the Livox 4 result (about 3 M points, 33-44 MB) loads in 2.0-2.2 s on one thread (file cache warm).
      Thinned to voxels (the merged cloud): 0.10 m gives 0.93 M points for Livox 4 (1.7 %) and 0.46 M for 44 (2.8 %);
      0.05 m 2.7 M and 1.6 M. The workstation has 31 GB of memory.
      Done 2026-12-14. The limits chosen from it (Fable; checked by the conclusion reviewer, whose doubt about a
      shuffled subset the measurement confirmed) and approved by the user the same day ("yes i approve the limits but
      keep them as settings so that for more potent machines it can be changed"): design D28's table: while moving 95 %
      of the frames within 33 ms by at most 5 million points; full detail within 0.4 s after the camera stops; at most
      60 million points at full density loaded; the overview at 0.10 m (0.05 m since 2026-12-15, the user after seeing it); a marked trajectory section's full density
      within 6 s; the layout in 16 layers in time order, no tree; the values as app settings.
- [x] 10.1 The delta of `openspec/specs/gui-workflow/spec.md` (the result loader, the overview and full density per
      section, the Analysis menu in the result view, the report file as a second output, the mark of a section and its
      card, picking a node unchanged) and the budgets (the main thread's work per frame; from 10.0 the frame time while
      moving, the time to full detail and the load time), shown to the user before any code.
      Verify: `openspec validate per-term-probes`; the user's yes recorded here.
      Done 2026-12-14: `specs/gui-workflow/spec.md` of this change (modified: no editing, redraws, run panel with Open
      result, result card, app settings with the view's limits, analysis options; added: a saved result opens in the
      result view, mark a section and read its card), the main thread's work besides drawing below 2 ms per frame;
      validated; the user's yes ("yes commit").
- [ ] 10.1b The menu (☰) and the Settings window (the user, 2026-12-15): the toolbar's "..." replaced by a menu button
      with Settings... first, then Lock Z and the axes in the map only (the fixed views are the cube's, the rotation
      centre Shift+R's, the version the window title's); the Settings
      window holds every app setting a person sets (the View menu's, the theme, the result view's overview grid and
      most points, the Analysis options), saved as they change; the result view's values are used by the next
      opening. The thinning by shape's finest and coarsest grid take the overview grid's place when 10.2a builds
      them, and the other two of D28's limits join when 10.2b does.
      A press on the title bar (the toolbar's empty part, which moves the window) closes an open menu, as a press
      anywhere else does (the user, 2026-12-15).
      Verify: the app settings test saves and reads the result view's values; the user's look at the menu and window.
- [ ] 10.2 The result loader: the final cloud, the final trajectory, the readings and the per-term rows of a saved
      result, read off the main thread; the run that has just finished is shown through it; what the saved clouds
      cover is named.
      Verify: tests: a made-up result loads after a process restart with no recording cache; the cloud's time units
      are checked against the trajectory's; a result whose last chunk was left out says so; a second load that
      overtakes the first leaves the newer one shown; time and peak memory measured on the largest recording at hand.
- [x] 10.2a The overview thinned by shape (design D28; the user, 2026-12-15: harder on walls and large surfaces, less
      on small objects and toward edges, between a finest and a coarsest grid), before the overview is saved (10.2b),
      so that it is built once:
      1. The logic, without a file (`src/application/overview_thinning.{h,cpp}`; the cells' work through the
         `ParallelExecutor` port): each cell of the coarsest grid judged from the fine cloud's points in the ball
         around its own points' centroid (the thickness, the share off the plane, the spread and the offset from the
         covariance and the centroid, and the bend against its neighbours' planes), the three
         kinds (flat inside its surface, flat but rough, detail with the rim), the thinning on each cell's grid in the
         points' order on one lattice from the map's origin, and the cap raising the grids from the fine end. Tests on
         made-up clouds, design D28's known answers, each of which can fail: a wall in 50 directions and at 50 places
         against the lattice (every cell that holds points flat inside and keeping exactly one point), the plate (the coarsest inside, a band on the finest along its border between half a
         cell and two cells wide), the rail at 0.3 m and at 0.1 m, the creases of 90 and 135 degrees, the column and
         the curved wall, the wall with 2 cm of noise, the rough face, the doubled wall 8 cm apart and the widest
         gap that reads as one wall written down, equal grids (the uniform thinning point for point), the cap's order
         and the grids named, the serial executor against the parallel one.
      2. The loader reads at the finest grid and thins by shape after the chunks are on one grid; its log line and
         the result's coverage name the grids used and each kind's share of the cells and of the points; `render_bench
         --loader` takes the two grids and prints the same, and with an option the histogram of the balls' thickness.
      3. The app settings: the overview's finest and coarsest grid (2 to 20 cm, the coarsest never below the finest)
         in the place of the overview grid, in the Settings window; a file that still holds the old key loads, with the
         log's line.
      4. Measured on the three reference results (44_short, the full L2 one, Livox 4), one after the other: the
         balls' thickness, from which the flat limit is set before any look, as low as the clean walls allow, with
         the gap of a doubled wall it hides; then for the pairs 2.5/5, 2.5/7.5, 2.5/10
         and 5/10 cm beside the uniform 5 cm: the points shown, each kind's share, the first opening's time and peak
         memory. A first opening of the Livox 4 result above 30 s or 1.5 GB goes to the user before anything is built
         on it.
      5. Stop, the user's look (judgment, theirs): the numbers of 4 and a build in which both grids are settings; they
         set the two defaults, or say that the uniform grid stays (then both defaults are equal and the code remains
         as the off switch's known answer). No verdict on the look from the numbers.
      Verify: the tests of 1; the settings test saves and reads both grids; the loader's test on a made-up result (a
      wall, a rail, equal grids); design D28's table row and this task filled with the measured numbers; `openspec
      validate`; the step checks hold, with the register's additions only.
      Done 2026-12-15 (branch probes/2026-12-15-overview-thinning). The first test runs changed two constants (D28: the
      lift, the offset limit 0.2). Measured (render_bench --loader; time, peak memory, points shown): the full L2 result
      at the even 5 cm 7.0 s, 0.36 GB, 1.62 M; by shape 2.5/10 cm 12.8 s, 0.78 GB, 3.00 M; Livox 4 at 5 cm 14.0 s,
      0.52 GB, 2.74 M; 2.5/10 cm 25.1 s, 1.24 GB, 4.89 M (within the 30 s / 1.5 GB gate); 44_short at 5 cm 2.8 s, 0.08 GB, 0.26 M; 2.5/10 cm 2.5 s, 0.11 GB, 0.39 M. On
      Livox 4 at 2.5/10 cm 23 % of the cells are flat, 3 % rough, 74 % detail (few points 279 k, bent 269 k, off centre
      97 k, not spread 42 k, thick 1 k); the filled balls' thickness 8/12/22/33/41 mm at 10/25/50/75/90 %. The user's
      look on Livox 4: "it looks great ... it rocks": the defaults stay 2.5 and 10 cm. Equal grids are not judged.
- [ ] 10.2b The overview and the layers (design D28's limits; at 0.05 m Livox 4 shows 2.74 M of the 5 M cap, so a walk about twice as long reaches it and today loses its last chunks whole: the cap must thin evenly over the whole walk instead): the overview built from the saved final cloud at a
      result's first opening (thinned by shape, 10.2a, coarser in the cap's order if it would exceed the budget while
      moving) and saved in a subfolder of the result with the two grids, the cap and the constants it was built with
      (another value builds it again); full density read only for the sections marked for analysis (the user,
      2026-12-15: an option of the result view, on; at most the marked points, 5 M, in all, the least recently used
      section dropped above them, a larger section thinned evenly; a trajectory section's time range, a spot's passes
      found from the trajectory, every pass), the overview's own points there giving way to it; every frame draws the
      overview and the marked sections whole, moving or not (nothing vanishes). The four values (the overview's points,
      its finest and coarsest grid, the marked points) and the option are app settings with design D28's defaults.
      Rejected by the user (2026-12-15) after it was built: the whole result loaded in the background and drawn in 16
      layers while moving (parts of the view vanished at every move).
      First the measurements D28 names as missing, each giving its limit before it is built on: the chunk files read
      in parallel (the first opening of a large result; a spot's several passes), the opening with a saved overview,
      the layers at a larger point size, a cold file cache.
      Progress 2026-12-15: the overview saved in the result and reused (overview/overview.bin with its key; tests);
      measured: the chunk files in parallel, the opening with a saved overview, the layers at 4 and 6 px (D28). Still
      to measure: a cold file cache, a spot's several passes.
      Verify: tests on made-up results: the overview saved and reused (a second opening reads no point of the full
      cloud); a trajectory section reads only the chunks covering its time range and keeps only its points; a spot
      seen in two passes reads the chunks of both; over the marked points the least recently used section goes and the
      overview comes back there; a larger section thinned evenly; the option off loads nothing; a newer open drops the
      sections; no result file changes. Measured with `tools/render_bench`: 10 M points drawn whole within design D28's
      frame limit at 1.4, 4 and 6 px; the user's look at a marked section with the marks (10.3, 10.4).
- [x] 10.3 Without a mark: the final trajectory coloured by trouble, a place's own marker on a green section, the
      list of places in plain words, a click moves the camera and opens the place's card (10.6).
      Verify: tests on the scene's own data: the camera moved; the folded details; the same data as
      `--probe report` gives; no control for comparison, experiment or Stress exists; the main thread's work per
      frame within the budget; the user's look.
      Done 2026-12-16: the list, the click to the place and the rings passed the user's look ("feature is working"; their
      requests became 10.3b); opening the place's card comes with 10.6.
- [x] 10.3b Places to check as notes (the user's request after their look, 2026-12-16; done 2026-12-16, passed the user's look after a second round: an editable title above the note, a target button and a drawn bin, dark-red markers with their colour in the app settings): each place in its own box with a delete
      button, its text wrapped inside the box and editable, so a place is also the note of a simple analysis; "Add place"
      under the list adds one at the picked trajectory node; the list saved as `places_to_check.json` in the result
      folder after every change (once it exists it is the list); a deleted found place stays deleted, "Add the found
      places again" brings back the missing ones. After region-b's merge and the two programs (dMapper / dMapper-cmd).
      Verify: tests of the saved list read back (a text and a folder name with an umlaut), an unreadable file (the found
      places shown, the file untouched), bringing found places back; the user's look (edit, delete, add, reopen).
- [x] 10.4 Mark a section: the mark mode, in two ways (a hit on a visible cloud point; a section of the trajectory
      from one node to another), the symptom (pose error, doubled wall, bent passage, blurred or missing surface,
      other) and the note, undo, the confirmation; the mark bound to its result (design D28); the path sections that
      passed nearby, under that name.
      Verify: tests: two points at one screen position and different depths give the nearer one; an empty pixel and
      a hidden layer give nothing; picking a node works as before; a trajectory section gives exactly its nodes'
      windows; a mark with no place nearby keeps "no automatic warning here"; the user's look.
      Proposed 2026-12-16 (after 10.3b, waits for the user's go): a mark is a place of the same list, not a second
      list: "Add place" takes a section too (the picked node, then a second node: the nodes between them and their
      windows), the symptom is a choice in the place's box above its note, and the list's file (places_to_check.json,
      schema 2) keeps the section's two node times and the symptom; a found place and a mark then share the box, the
      ring, the card (10.6) and the saving (10.7's marks part, done by 10.3b). The cloud-point way (a hit on a visible
      point) and the passes (10.5) build on it.
      Started 2026-12-16 on the user's go: the trajectory way built (Start a section here / End the section here, the
      nodes between and their windows, the section's first node marked while the last is picked), the symptom choice
      in every box, both saved in places_to_check.json; open: the cloud-point way, undo, the bound result check.
      The user's look, 2026-12-16: the buttons under the list are unclear and seemed not to work; the boxes open and
      close (closed at first) and sit in the panel's own scroll (done at once). Proposed (waits for the user's go):
      marking from the map, not the list. A right click on a node of the trajectory opens a menu: "Mark a place here",
      "Start a section here", and once a section is started "End the section here" / "Cancel the section"; a right
      click on a marked section: "Delete this section" (and "Show its box"). Every mark is one kind of thing: a mark on
      the trajectory's nodes (one node: a place; two: a section); found places, added places and sections share the
      list, the box, the saving and the card (10.6), and the list's buttons go. A marked section is drawn over the
      trajectory as a thicker line with its ring and number in its own colour (blue by default, an app setting like
      the places' colour, with a light outline so it reads on a blue cloud). A right click without a drag opens the
      menu; a right drag still moves the view sideways, and Ctrl + right still sets the rotation point.
      Designed 2026-12-17 on the user's go (design D35, checked against the code by the conclusion reviewer): a spot of
      the cloud as a third kind of place (a right click on a drawn point with no node under the cursor, "Mark this
      spot"; the window that measured the point; its passes within spot_near_m, each loaded at full density), "No
      automatic warning here" / "Found here too" / "Not judged" in a mark's box, undo and redo in place of a
      confirmation (Ctrl+Z / Ctrl+Y, the "Place 3 deleted. Undo" line). The list's file stays schema 1 (the "schema 2"
      above was wrong): a spot is an optional key an older build ignores.
      Built 2026-12-17 (branch gui/2026-12-17-mark-spot): pick_point, the spot with its passes, "Mark this spot",
      found_at_mark, undo/redo (Ctrl+Z / Ctrl+Y, 100 steps, one step per field edit), the spot in the list file; tests
      on made-up scenes and results; planted faults (the depth comparison reversed, the one-step-per-field rule
      removed) fail them. A click's pick measured on the largest result at hand (Livox 4: 4.9 M overview points, a
      120 s section of 4.5 M points drawn whole; `render_bench <result> --pick 5`, 24 angles x 2 cursors per path):
      median 33-41 ms, largest 53 ms, within the 100 ms budget. Passed the user's look on 2026-12-17 after two rounds of
      remarks (the result's path, the view kept still, the go-to, the section line, the log file, full density asking
      before it thins, 1.5 m around a spot); merged d57e5510.
- [ ] 10.4b PROPOSED, waits for the user's go (the user, 2026-12-17: picking a spot or a rotation point in the cloud
      is hard, the mouse moves in 2D). A placing mode: a right click on the view opens the menu, "Place the rotation
      point here" or "Mark a spot here" starts it; from then a small crosshair lies on the nearest surface under the
      cursor like the cursor's shadow (flat on the surface, tilted with it, its distance shown), and the next left
      click places it; Esc or a right click cancels. The surface: the points in a narrow cone around the line of sight
      grouped by depth, the nearest group dense enough to be a surface (a lone point does not win), a small plane fitted
      there and the crosshair on it. Tab (or Alt + wheel) steps to the next surface along the same line ("surface 2 at
      7.9 m") and back. The same pick for both actions; Ctrl + right/middle click on a trajectory node keeps setting the
      rotation point at once. Later, a step of its own: a slab or box that shows only part of the cloud (a plan view of a
      cave). Hardware (3D mouse, VR) not part of it.
      First step (clean-code reviewer, 2026-12-17): the full density's decisions (asked, waiting, loaded, over-limit
      consent, room) out of GuiViewModel into an application class (`SectionBook` in `full_density`), tested without
      a thread; the view-model keeps the worker and the lock.
      With it, the master review of 15fc9e81..eee39258 (the user agreed, 2026-12-17), each with a test that fails
      without its fix: (1) a refused run start or a failed open leaves the sections of the result still shown as
      they were (today the queue, the waiting list and the consent are cleared and the places keep ids that are never
      asked again); (2) a waiting section is asked again with the present detail radius and limit, and one with no
      room is judged again when the room grows; (5) `Session::add_point` hides an overview point only inside a
      section's ball (`covers`), as `hide_inside` does.
      And the threading check of the view-model (Fable, 2026-12-17; no data race in use): (T1) an exception out of the
      window during a run destroys the view-model under the run's thread (and the exit removes the point store under
      a run); (T2) the room is set only while the cloud is drawn, so a section over the limit is judged "no room" on a
      room of 0 and stays so; (T3) a section read for an older result can reset the newer result's sections
      (`file_section`); (T4) a section given up while read is logged as loaded; (T5) a section that cannot be read is
      shown nowhere but the log; (T6) the per-term tables are closed after the run reports it has finished. Step
      stops before the crosshair (the user).
      Revised with the user on 2026-12-17 (design D36; go for step 1 only):
      - [x] step 1, the pick without any change of the window (`surface_pick.{h,cpp}`): the drawn points sorted into
            screen tiles, the surface rule in metres, the surfaces along the line of sight; tests on clouds with a known
            answer (a near wall with wide gaps, a floor at a low angle, rough rock, a railing before a wall, a lone
            point, a wall's edge, a doubled wall); `render_bench <result> --surface`: times and wrong surfaces against
            the raw points, beside `pick_point`'s. Limits: lookup 2 ms (95 %), sorting 100 ms, wrong at most 5 % and at
            most half of `pick_point`'s; tuned on Livox 4, read once on Livox 3. STOP: the numbers to the user.
            Measured (design D36): wrong 5.5-9.5 % against `pick_point`'s 40-51 %, lookup 1.6-3.3 ms (95 %), sorting
            up to 113 ms; the user, 2026-12-17: these are the limits (10 %, 4 ms, 115 ms).
      - [x] step 2, the placing mode: menu, crosshair, Tab, Esc, the distance; replaces "Mark this spot". After the
            user's look (2026-12-17): the node's menu has "Rotation point here" (at once, no crosshair); Ctrl + right and
            Ctrl + middle click no longer set the rotation point (and the ground-point fallback went with them).
      - [ ] step 3, docs, review, step checks, the user's look.
      - [ ] when 10.4b closes: delete `pick_point` (the old click rule, kept only as the comparison of
            `render_bench --surface`), `render_bench --pick` and their test cases (the "no dead code" rule); and the
            review's point 7 of step 2: the ring's geometry out of overlays.cpp into a testable function.
      - [x] "Mark a place here" out of the node's menu (the user, 2026-12-17: a spot or a section marks a place with its
            full density; a place at a node was only a note). The found places keep their kind.
      - [ ] with it: `PlaceRequest::add_place` and `PlaceMarks::add_place` are no longer asked for by the window; delete
            them and move the four test cases that use them as "a change" (place_notes_test, saved_result_test) to a
            spot or a section (changed checks: to the user with the register).
- [x] 10.4d (the user's go, 2026-12-18; built with the master review's fixes of 12e81a05 on gui/2026-12-18-review-fixes; later, from the clean-code review: one status lock per frame for all ids (place_density), the draw gate's sum into Scene, after their look at master 12e81a05): what the full density is doing, and
      sections shown or hidden.
      - a line with a bar in the places list while a section is read ("Loading section 2 at full density: chunk 3 of
        7") and while the rest of the cloud is drawn thinner; when done one line that stays ("Section 2 loaded: 1.8 M
        points"); each box says waiting, loading, loaded or hidden;
      - an eye in each spot's and section's box: hidden, it is not drawn and not counted in the frame (the user: "not
        each of them should be visible so they are not redrawn and making view slower"); the overview's own points
        come back where it lies and the overview returns to the finer level the shown sections allow; shown again
        at once from memory, asking first when it would thin the rest ("Show them, thin the rest");
      - "Unload the points" in the box's right-click menu and in the menu of its ring on the map (the note stays, the
        memory goes; the eye loads it again);
      - the main cloud's eye is the toolbar's Cloud; hidden, the sections stay drawn and the frame is still measured.
- [ ] 10.4c Two dMapper windows each keep their own log file (master review, 2026-12-17: the second truncates the
      first one's live `gui_log.txt`, and a path changed A -> B -> A moves the session's own first part over the
      previous session's; a new path that can't be opened closes the old file too). Low, later: a spot's measured pass may overlap the next pass (`spot_passes`, points
      counted twice against the limit; the fix: `spot_passes` merges passes that overlap or touch after the measuring
      window is added, test in `tests/place_notes_test.cpp`: a spot measured by a window that reaches into a pass beside
      it has one pass, not two; the user, 2026-12-17: in 10.4c, not now); `Camera::go_to` during a view transition freezes its angles midway; two
      separate edits of one field merge into one undo step (`record_step`).
      Master review of c0b020c1 (2026-12-17, all low): a section being read when the marked points or the detail
      around a spot change is filed with the old values (`SectionBook::set_budget` / `file`: mark it stale, read it
      again); an error out of the window just as a run ends frees the view-model under the run's last notification
      (`end_run` sets running before `run_changed_`; join instead of detach once not running); `clear_point_store`
      logs the cache path the run's thread may be writing at its start; a section given up or of a result no longer
      shown still reads all its chunk clouds (a cancel per read; at a run's start it competes for the disk); the room
      is known only while the cloud is drawn.
      Verify: tests: the surface pick on synthetic clouds (a wall behind a sparse railing, a lone point in front of a
      wall, a gap through which the far wall shows): the nearest dense surface, its plane, the step to the next surface;
      the mode's states (start from the menu, place, cancel); the time per frame of the hover pick on Livox 4 within the
      frame budget; the user's look.
- [x] 10.5 The passes over a mark from the saved cloud's point times: the returns inside the region, grouped into
      passes, the region widened by the person.
      Verify: tests on made-up results: a wall seen in two passes and one seen in three; a wall the path passed behind
      (near, not seen) gives no pass; two floors; neighbouring windows of one pass are one pass; a part the saved
      clouds do not cover is named; the mark is kept when the search fails; time and memory measured.
      Designed 2026-12-23 on the user's go (design D39): from the points already loaded around the spot; the list of the
      box narrowed to the passes that measured it; the points coloured by their pass on a switch in the box.
- [x] 10.5b **The colours of a spot's passes** (the user, 2026-12-23, at the look at 10.5; the rest of the trajectory in
      grey was offered and refused: the trajectory's colours stay):
      - the passes' first colours are none the trajectory uses: chosen against the theme's trajectory colours
        (`trajectory`, `window_good`, `window_warning`, `window_bad`), dark and light, not a fixed list beside them;
      - a click on a pass's colour in the box opens a colour picker; the colours are kept with the spot.
      - the part of the trajectory walked during a pass has that pass's colour, the rest keeps its own; hidden, or with
        the option off, the whole trajectory looks as always (the user, asked which of two readings was meant).
      Verify: tests: every first colour stands apart from every trajectory colour in both themes and from the other
      passes'; a picked colour is saved and read back, an older list without colours gets the first ones; the look.
- [x] 10.6 The card of a marked section or a place: what the run recorded about its windows, in the order the stages
      worked: the Analysis options of that run with what each recorded (an option that was off named, never blank); the
      odometry (solve, why it stopped, readings, verdicts, pose, hand-off); the loop closure (edges touching the
      section, applied or not and why, each node's correction); consistency, the passage fit and every later stage that
      ran; the final pose and the distance to it stage by stage. A later stage whose evidence the run did not save is
      named as not recorded (groups 11 and 12 fill it).
      Verify: tests on made-up results: every part present where recorded and named where not; the values equal the
      command line's (`--probe report`, `who`) for the same windows; no level, mode or switch exists; the user's look
      on the saved Livox 4 run.
      Designed 2026-12-23 on the user's go (design D40): in the place's box; the odometry's readings, what the later
      stages moved (for a spot per pass), and what the run did not record.
      The user's look, 2026-12-23: the numbers say nothing to a person. Now a sentence or two: a problem with its pass,
      and what was moved afterwards (design D40 as rewritten); the numbers stay in the result's files.
- [x] 10.6b DROPPED 2026-12-23 on the user's decision (for who fixes the map, not for the window: `--probe who`, `fights`;
      design D41). It was: the card's "why" part: 8.6's answers (what held, by stiffness; what pushed, by contribution; what fought)
      for the section's windows: at once from the run's per-term rows; otherwise from the window record, one line with
      its time that starts, on the person's click only, a replay of the section's windows from the record with the
      per-term table on (design D32, the iteration counts forced), off the main thread and cancellable, its rows kept
      with the mark; a result without a record names the setting a later run needs.
      Verify: tests: with the per-term rows the part is filled with the command line's values; with only the record,
      nothing is replayed before the click, the replay's rows equal those of a run with the per-term table on for those
      windows bit for bit, a cancel leaves the card as it was; without a record the setting is named; time per pass
      measured on 44_short and Livox 3.
- [x] 10.6c DROPPED (the user, 2026-12-24): it rests on the replay of 10.6b, which is out of the window, and its tables are
      for tracing a fault, not for a person who looks at the map: the command line gives them (`--replay-from`,
      `--probe`). The Analysis menu stays as it is, before a run. What it was to be: the Analysis menu in the result view (design D28, the user 2026-12-14): its odometry options (the per-term
      table, window verdicts, window noise, window diagnostics, iteration convergence) asked of a marked section and
      filled from the saved rows or by the replay of 10.6b (one replay for all of them), each window's stop reason taken
      from the record's row (a replay reports "forced" where the run stopped at the iteration or time limit); the run panel keeps before a run the window record (on by
      default, from the app settings as today), the stage timing, and the options a replay cannot give yet (the later
      stages', until groups 11 and 12), each with its measured cost. The app settings' Analysis options that move are
      read from an older `app_settings.toml` without error and no longer written; `window_record`'s stored value is
      kept.
      Verify: tests: an option asked of a section with only the record gives, after one replay, the values a run with
      that option on gives for those windows, bit for bit, the verdicts and their counts included (a window that
      stopped at the time limit in the run says so); nothing replayed before the request; an older app settings file
      loads and keeps its record value; the run panel shows the record and the stage timing and no option a replay
      gives; the user's look.
- [x] 10.6e (the user's go, 2026-12-17; the user's look at 10.4b: "thinning on flat surfaces is a bit too extreme"):
      the overview's density in the run panel's Result block, under the result's path ("Overview density"); the same
      app setting as Settings -> result view (one value, two places):
      - flat surfaces: a slider of the spacing, 2.5 cm (as fine as edges and rails) to 10 cm (the default);
      - most points: NOT a setting (the user, 2026-12-17: "what should someone do with that default who has a 10 times
        stronger graphics card"; "if you can measure the max limit dynamically the setting makes no sense"): the
        overview's cap from the free memory (a quarter, 64 bytes a point, a power of two of millions), the level drawn
        and the marked sections' limit and room from the card's measured time for the clouds (FrameCapacity, timer
        queries); `overview_million_points` and `marked_million_points` removed from the app settings (an older file
        still loads; the keys are ignored);
      - "Rebuild overview" applies them (no rebuild while dragging: the overview is built from the chunk clouds, about
        40 s on Livox 4), naming that cost first; the new overview saved as now. The two go together: at 2.5 cm the flat
        cells alone would add about 3.2 M points on Livox 4 and push it over 5 M, where the cap coarsens it again.
        The crosshair follows by itself (its spacing comes from the overview's grids, D36).
- [ ] 10.6d (the user's idea after the look at 10.4, 2026-12-17; the user's go 2026-12-21; layout given by the user
      2026-12-21; design D38): tab types and tabs. A type dropdown in the upper left corner (Processing, the default,
      and Results now; Download later) sets the type of the tab in front; the row of tabs under the toolbar, "+" adds
      a Processing tab. The tab's type decides the left panel and the view. A type is one row of a table, so Download
      is one more row. A tab keeps its type, camera, colour mode, pick and its content (setup and run, or result with
      places, undo and sections). Built before 10.6 and 10.6c. Comparing two results in one view is the step it
      prepares, not part of it. Branch `feature/2026-12-21-tabs`.
  - [x] 10.6d.0 The design to the user (D38). Decided 2026-12-21: only an empty tab changes its type; several
        Processing tabs run as a batch, one after the other; a finished run's result opens in a new Results tab;
        tabs not restored at the next start in this step.
  - [x] 10.6d.1 `OpenResult` out of `GuiViewModel`, still one of it; `PlaceMarks` takes the `OpenResult`. Nothing
        changes on screen. (`ProcessingSetup` moved to 10.6d.4, where several Processing tabs first need it.)
        Verify: the view-model's tests pass with their meaning unchanged; the clean-code reviewer.
  - [x] 10.6d.2 (coded 2026-12-21, the user's look 2026-12-21: the x did nothing, "+" added only one kind; both fixed the same day, clicked in `tests/gui_panel_test.cpp`) `TabBook`, `Tab` and the type table in `lo_gui_view_model`; sessions by a number that never changes;
        the type dropdown (`panels/toolbar`), the row of tabs with "+" and close (`panels/tab_strip`),
        `panels/result_panel` out of the run panel; one tab of each type at a time.
        Verify: tests: "+" adds a Processing tab in front; the dropdown sets the front tab's type only; a type added
        to the table (a test's own) is offered, chosen and kept per tab; the last tab closed leaves a Processing tab.
  - [ ] 10.6d.3 (coded 2026-12-22; open: hidden tabs' sections first at the memory limit, the front tab's sections read
        first, the switch time in `render_bench`) Several Results tabs: the list of `OpenResult`, the load queue (front tab first, each load to its
        end), the exporter's queue, one section reader serving the tab in front first, one
        section limit (a hidden tab's sections go first), the graphics card rule (the tab in front and the one before).
        Verify: tests: two results in two tabs keep their places, notes, undo, camera and colour mode apart; the same
        result loaded again brings its tab to the front; closing a tab leaves the other's file untouched and frees
        its sections; at the limit a hidden tab's sections go before the front tab's; `render_bench`: the time to
        switch to a tab whose buffers were freed.
  - [ ] 10.6d.4 (coded 2026-12-22, tests `gui_run_queue_test.cpp` with real short runs; open: the batch of two 44_short
        runs against the CLI's; the user's look 2026-12-22: good, a tab's name now begins with its type) `ProcessingSetup` out of `GuiViewModel`; several Processing tabs as a batch (`RunQueue`: each its own setup, Start while a run goes queues,
        the next starts when one ends, a failed one does not stop the rest, a running tab cannot be closed); a
        finished run's result in a new Results tab (in front only if its run's tab was).
        Verify: tests of these rules with a fake run; a batch of two 44_short runs whose results equal the CLI's;
        step checks; the user's look.
  - Known and small, not fixed (review of 2026-12-22): a run waiting does not start while a file dialog is open; Start
    in the microseconds in which another run ends can leave that run without its result tab (the result itself is
    saved); a Start elsewhere while a failed run's preview is rebuilt leaves that preview incomplete; an error of an
    export during a run can be named as the cause of that run's failed load.
  - [x] 10.6d.6 (merged 2026-12-23, step checks all identical) The master review's findings (tracker R80-R84; the user's go, 2026-12-23): a tab's settings are those of
        the file it names, no marked section is read while a run goes, three small ones. No map changes.
  - [ ] 10.6d.5 The guide (`docs/index.html`, `docs/result-overview.html`), CLAUDE.md, the docs index, the roadmap.
- [ ] 10.6f PROPOSED, waits for the user's go to build (the user's idea, 2026-12-18, after
      https://github.com/Noniv/abyssal-garden; the form below agreed with the user the same day): a fly mode of the
      result view, not a view of its own (the same cloud, trajectory and places), after 10.6g (the cubes make a view
      from inside affordable):
      - entered by "Dive in here" in a trajectory node's menu (at the sensor's place, looking along the walk) or a
        toolbar button; the cloud fills the window, the panels and the toolbar hidden, one small line with the keys and
        the speed;
      - the mouse only looks around (no cursor, no menus); W A S D, E / Q up and down, Shift faster; no collision;
      - a crosshair fixed in the middle of the screen: the ring on the surface there once the view stands still (the
        surface rule of 10.4b with the middle in place of the cursor); a left click marks the spot, its note is written
        in the places list afterwards. Spots only: no section is marked while flying (the user);
      - Esc leaves: the cursor, the panels and the view from before come back;
      - points near the camera drawn larger, so that a near surface does not fall apart into dots;
      - optional: "Follow the walk", the camera moving along the smoothed trajectory (the fly-through video planned on
        2026-10-16, live in the window).
      Verify: tests on the camera (the moves; entering and leaving keep the rotation point's view) and on the mark from
      the screen's middle; the frame time along the walk measured with `render_bench --tiles` ("inside"); the user's look.
- [ ] 10.6g The cloud drawn by cubes (design D37; the user's go, 2026-12-18, after a research of games and point cloud
      viewers; it replaces the measured point limits of 10.6e):
      - [x] measured: the card and the rule (`render_bench --card`, `--tiles`), the cubes' side fixed at 3 m;
      - [ ] A. the overview by cubes, the crosshair on the same points; the user's look;
      - [ ] B. the sections by cubes, limited by memory only (limit, consent and "no room" removed); the regulator on the
        card's time; messages to the log panel (warning yellow, error red), the box with a short grey state; the user's
        look;
      - [x] C. close-out: docs (`render_bench` in `tools/README.md`), the removed checks to the user, step checks, merge.
        Done 2026-12-18: the removed and changed checks agreed by the user; step checks on f211e6a9: 673 cases, 695 tool
        tests, guards, replays and 44_short identical; a section of 19 M points 20 ms, 24 ms at most (forest). A and B are
        built and merged; they stay open for the user's words on the sections and the sideways drag.
      Verify: no hole and no jump (tests on the order and the counts); the crosshair within D36's limits
      (`render_bench --surface`); every view of the forest's overview under 33 ms; the user's look.
- [x] 10.6i The user's look at step B (2026-12-18): "Not chosen" out of "What did you see?" (the chosen one clicked again takes it
      back); the View menu colours by the normalized reflectivity too, and "as recorded" shows the recorded value (it
      showed a saved result's normalized one). The saved overview holds both (format 2; an older one is built again once).
- [ ] 10.6j PROPOSED (the user's question, 2026-12-18; the analysis with Fable, nothing decided): would a better calculation
      of the normalized reflectivity make sense? Start from the archived change `2026-12-04-reflectivity-normalization`
      (levels B and C of its proposal, the user's decision of task 2.2) and its readings `range.out` and `views.out`.
      An own change if it goes ahead: it alters the saved intensity, not this view. It went ahead (the user's go,
      2026-12-18): change `reflectivity-fitted-response`.
      First reading 2026-12-18 (one forest walk, Mid-360; `experiments\reflectivity\forest_response\response.out`,
      `check.out`; reviewed): the same 5 cm voxel reads 4-6 times darker under about 1.5 m than at 2-3 m (measured at
      40-70 deg only; cause unknown; 31 % of the points lie there); the value falls with the angle less than the cosine
      on these rough surfaces (0.80-0.86 at 35-50 deg, cosine 0.75; beyond 50 deg not settled); the cosine makes the
      views of a voxel agree no better (scatter x1.385 -> x1.417); a fitted range and angle correction x1.30. No number
      shows a gain in contrast: the spread between surfaces contains the artefact. Next, on the user's go: the near
      step on a second recording, with near-normal views.
- [ ] 10.6h After 10.6g step B (the user's wish and go, 2026-12-18; a place only, not the whole map): export a place to check as a cloud for
      CloudCompare or another viewer:
      - a small export button in each box of a section or a spot, and the same in the box's right-click menu;
      - every recorded point of it, read from the chunk clouds as a section is loaded (nothing thinned; whether it is
        loaded or shown does not matter): a section its time range, a spot its passes within the detail around a spot;
      - one LAZ file in the map's coordinates (places lie on each other and on the merged cloud; a single chunk file has its own origin), with intensity,
        time and, for a spot, the number of the pass; a save dialog that proposes the result folder and the place's name;
      - on a thread of its own with the list's bar; done or failed in the log, with the file's path.
      Verify: the exported points are those of the section at full density, at the same coordinates (test on the made-up
      result); the user opens one in CloudCompare beside another one of the result.
- [x] 10.6k The master review of 12e81a05..bc66114a (2026-12-18; nothing to revert, six findings; branch
      `gui/2026-12-18-master-review-fixes`):
      - [x] "Export the points..." in the map's right-click menu did nothing: the menu's choice now reaches the export
        as the list's does (`App::draw_frame`).
      - [x] An export could replace a file without a question: the save dialog asks about the name as typed, and
        ".laz" was added afterwards. The name is now completed by `export_file_for` (`place_export.{h,cpp}`): a name
        without .laz or .las gets .laz ("spot 1.5 m" too, which was refused before), and where that file exists the
        first free "name (2).laz" is taken and named in the log. `scan_lio_...` is refused in any folder, not only in
        the result's own.
      - [x] A cloud or a section the graphics card has no memory for: `CloudBuffer::set` reads the card's answer, leaves
        the buffer empty (nothing is drawn from storage that is not there) and the log names it. Not testable without
        a display; the sections are bounded by the main memory only, so this is the card's own limit.
      - [x] For one frame after another result was read, an export could take the old list's place with the new
        result's folder: `ask_export` asks nothing unless the list shown is the shown result's.
      - [x] Exports still waiting when the window closes are named in the log ("was not exported: dMapper was closed
        first") instead of dropped without a line.
      - [x] The review of that push (5fe37ea7), three more: the cloud's draw by runs drew from the buffer left empty
        after a failed upload (`Renderer::draw_cloud` now draws nothing from an empty one); two exports given the same
        name before the first was written ended in one file (`PlaceExporter::files`, counted as existing by
        `export_file_for`, also for a name typed with its ending); `ask_export` read the result and its folder in an
        order that let another result come between them.
      - [x] The review of b30b9287, one more: "Replace" in the save dialog was not followed when an export still waiting
        had the same file (an older file exported twice, or one finished while the dialog was open): the points went to
        "name (2).laz". `export_file_for` now takes another name only for a waiting file that is not on the disk.
      - [x] (the user's look, 2026-12-23) What waits for a run goes on while the run is paused, and stops before it goes
        on (design D42). A click on a pass put the rotation point beside the walk (the mean of its nodes): now on its
        middle node, a section's and a found place's too. A spot's few thousand points were "0.0 M". Messages have a
        sign and a colour: yellow what goes on or waits (pale blue was not seen), orange what needs attention, red what failed; help and
        details stay grey.
      - [x] (the user's go, 2026-12-23) An export or a section's read went on when a run started, and its load could
        change the run through the time limit (`real_time_threshold_seconds`). A section's read stops and is asked again
        since the tabs (10.6d); now the export too: the one going on is stopped and made again, first of all, when no
        run goes or waits any more, one asked during a run waits; the list says so ("An export waits until the run has
        ended"), and those not made when the window closes are named in the log. The exporter moved into the view-model,
        which holds and releases it with the sections.
      Verify: the export's test (`saved result: a place is exported*`) with the new checks; the user tries the map menu's
      export and a name typed without its ending.
- [x] 10.6l REMOVED 2026-12-19 on the user's decision (the web and the discs; the hiding of 10.6m is preferred; the code is
      in git, up to 629bb4e8). The user's go 2026-12-18 for steps 1 and 2, to be done WITH FABLE (the user: "leave this for fable"; no code
      yet, branch `gui/2026-12-18-point-size-by-distance`). The user's idea on Livox 3 ( "hard to see something because
      the walls are too transparent ... should we maybe compute a mesh like web"): walls that look closed.
      The user tried a larger point size: it helps.
      Cause (from the code and the app settings, not measured): a point is drawn with one size in pixels whatever its
      distance (`point_size_px`, 1 in the user's settings); the closer the view, the more pixels lie between two
      neighbours of a wall (2.5 cm apart at 5 m: about 5 pixels), and what is behind shows through.
      - Step 1: each point drawn as large as the distance to its neighbours looks from there (the cube's grid over the
        depth, in the vertex shader, with a largest size), the View menu's size as a factor on it. No new data.
      - Step 2, if step 1 is not enough: discs turned into the surface, from normals computed once with the overview.
      - The user's rules for the discs (2026-12-18): "disc should be only as large to halfway close distance to neighbor
        and points on the margin have no discs".
      - An option in the View menu, not always on (the user, 2026-12-18: "this should be an option in View dropdown not
        always on as its costly"): saved with the other view choices in the app settings, off by default. Off, nothing
        of it is computed, kept in memory or drawn: the view and its frame time are as before.
      - Found while reading the code (2026-12-18), open for the design:
        - the cube's grid alone does not give a point's gap: the overview mixes grids (2.5 cm on detail, up to 10 cm
          on flat walls) and a point does not say which one it was thinned on. A neighbour distance per point would
          serve step 1 and the discs; `CloudPoint` is 28 bytes by a static_assert, its padding is used up;
        - a frame draws only the first part of a cube's points, so the gap drawn is the larger of the point's own and
          the cube's drawn spacing; a wider spacing while the view moves must widen the points too;
        - round discs of half the distance to the nearest neighbour touch and leave gaps between them (on a square
          grid they cover 78 %), and thinned points stand unevenly, so which neighbour the distance is taken to needs
          a measured choice; neighbours across a cube's border must be found, or the border looks like a margin;
        - the same for a section at full density (0.4 cm) and the live preview (not cut into cubes).
      - Research (Sonnet, 2026-12-18): Potree sizes points by the spacing at their octree depth and the camera distance
        (Schuetz 2016); oriented discs need a normal per point (2 bytes octahedral), gl_PointCoord and gl_FragDepth, all
        in OpenGL 3.3; writing gl_FragDepth gives up the early depth test; published speeds are of 2005 hardware. Not
        sourced: a disc seen from the side is thin, so it keeps the gap of a doubled wall a large round point hides.
      - The disc options measured in Python on the Livox 3 overview (Fable, 2026-12-18; one even grid of 2.5 cm, 4.43 M
        points; scripts, outputs and the pictures `3_view_35.png`, `3_view_62.png` in `experiments\gui\discs\`; one
        recording, two views; checked by the conclusion reviewer):
        - The points of a surface do not stand as an even sheet: seen from the front about 3000 per m2 against 1600 for
          one layer on the grid (1900 to 3700), thickness 0.9 cm (clean walls) to 1.4 cm (all cells with a surface),
          the nearest point 1.5 cm away (median). The cause (the surface's angle to the grid, passes, noise) was not
          separated.
        - The user's rule taken literally (radius = half the way to the nearest point) closes 19 to 47 % of a surface
          seen from the front, by the way of probing; half the way to the 4th nearest 86 %, to the 6th 95 %.
        - A radius from the grid: 0.5 of it 84 %, 0.71 (the cell's corner) 98 %, 0.87 99.8 %, with 1.5 / 3 / 4.5 discs
          over a place (a disc of any point within 5 cm of the plane counts).
        - A disc per 5 cm cell at the centre of its points closes the same with about 4 times fewer discs (700 against
          3000 per m2) and an evener brightness, but draws the cell's centre: the surface's thickness, which is what
          shows a blurred or doubled wall, is not drawn any more.
        - With a surface test over about 10 cm, 69 % of the points get a disc (the result depends on the test: 9 to
          69 %); of the cells with a surface 0.7 % stand on a margin (no neighbour over 150 deg around). The points
          without a surface are the larger part of what stays points.
        - In the pictures (share of the picture filled, which is not the same as a wall closed): 1 pixel 40 / 76 %,
          4 pixels 94 / 99 %, the literal rule 77 / 95 %, step 1 (round, 0.71 of the grid, facing the viewer) 94 /
          100 %, discs in the surface at 0.71 of the grid 88 / 97 %. A disc near the eye is large (1.8 cm at 25 cm).
        - Not measured: the frame time (only in the window), a forest, a doubled wall.
      - Not proposed: a mesh of the whole result (it closes real openings, smooths over doubled walls, which the view
        is there to show, and takes long to compute).
      - The user's decisions on the measured options (2026-12-18): "disc per point with slider"; "and on trees and
        fine structure leave just points", "as it is now". So: one disc per point that stands on a clear surface, its
        size by a slider (0.50 to 1.00 of the spacing, 0.71 to start with); everything without a clear surface and the
        points at a surface's end stay the points they are now. Step 1 as a mode of its own (every point round and
        sized by distance) is dropped: it would fatten trees and fine structure.
      - [x] Built (Fable, 2026-12-18, branch `gui/2026-12-18-point-size-by-distance`):
        - `CloudSurfaces` (`src/application/cloud_surfaces.{h,cpp}`): the points' sums per cell of 5, 10 and 20 cm,
          each cell judged from its 27-cell block (wide in two directions: the root of the middle eigenvalue at least
          half a cell; thin in the third: at most 0.45 of it; at least 12 points, else the larger cells); the normal,
          the spacing (1.38 over the root of the points per m2 seen from the front) and how far the surface's end is
          (from where the block's centre of points lies) as 4 bytes per point. Verdicts kept as a sorted list (41 MB for
          4.4 million points), the sums freed.
        - `SurfaceFinder` (`src/presentation/gui/surface_finder.{h,cpp}`): on a thread of its own while the View
          menu's option is on, one cloud after the other (the saved result's overview, each shown section from its own
          points; over 8 million points from one in n); a cloud whose points are others is found again, one that only
          gives points to a section is not (`Session::cloud_content`); off: everything given up.
        - The renderer: a second vertex buffer of 4 bytes per point (`CloudBuffer::set_surfaces`, `CloudPoint` stays
          28 bytes), filled at most 1.6 million points per frame; the disc shader (a square per point, the ray through
          each pixel against the disc, `gl_FragDepth`). Added after the first pictures: the disc's depth falls back
          towards its rim (overlapping discs meet without a step, so the edge shading draws no ring around each), and a
          disc under 4 pixels or of a cloud drawn thinner is a plain square (far walls were most of the cost).
        - View menu "Discs on surfaces" with the slider (0.50-1.00, 0.71 to start), app settings `[view]
          surface_discs`, `disc_size`.
        - Measured with `render_bench <result> --discs` on the Livox 3 overview (4.43 million points, one grid of
          2.5 cm; this workstation's integrated graphics, 1920 x 1080; pictures and tables in
          `experiments\gui\discs\bench3\`): 69 % of the points on a surface, 68 % with a disc of 0.71; surfaces
          found in 2.9 s (sums 1.7, cells 1.2), looked up for all points in 0.1 s. Seen from inside (12 views, median /
          most): picture filled 28 / 54 % with points of 1 pixel, 61 / 80 % with 2 pixels, 88 / 95 % with 4 pixels,
          92 / 98 % with discs 0.50, 96 / 99.9 % with 0.71, 98 / 100 % with 1.00; a frame 11.5 / 19 ms with points of
          1 pixel, 17.5 / 27 ms, 21 / 33 ms and 31 / 51 ms with those discs. From 8 m behind: 17 / 21 ms against 21 /
          29, 27 / 36 and 39 / 50 ms. The whole map from afar: 2.3 ms either way.
        - Seen in the pictures: at 0.71 small cracks stay where the points stand unevenly, and the edge shading turns
          them black; at 1.00 they are gone. Where the cloud is thin (few points far from the walk) the discs are as
          large as the points stand apart, tens of centimetres.
        - Not done: a section's discs were not measured or looked at (built, tested without a display); a disc whose
          centre leaves the view vanishes whole (a ragged rim of at most a disc at the view's edge); the early depth
          test is lost for the whole cloud while the option is on (an extension, conservative depth, could give a part
          of it back).
      - [x] The user's look (2026-12-18): the discs at 0.71 of the spacing hide details; now a disc's radius is half the
        distance to the neighbour (`disc_share`, slider 0.25-1.00, 0.50 to start). The user took the **web** instead.
      - [x] Web between points (View menu, off by default; app settings `[view] point_web`, `web_reach`, `web_width_px`):
        the Gabriel graph of neighbouring points (`src/application/point_web.{h,cpp}`), found by `WebFinder`
        (`src/presentation/gui/web_finder.{h,cpp}`) on a thread of its own, one web for the cloud (of all its points, so
        a section that comes or goes only changes which lines are drawn) and one for each section or spot (a point per
        cm). Sliders: the longest line in grid steps (0.50-2.00, 1.50 to start) and the width (1-4 px). Only the part in
        view whose grid is a pixel or wider is drawn. A cloud over 24 million points gets a wider grid. Off with the
        main cloud, like its points. Livox 3, all lines drawn, from inside: 38 ms a frame against 15 ms with points
        alone, picture filled 86 / 28 % (2.5 cm grid, lines up to 2.0 steps). The user: keep it as it is; slow on the forest,
        accepted. Not measured: the forest's frame time and the time to find its web at 24 million points (89 s at 12).
      - [x] Overview density down to 0 (full density: one point per mm, as the memory allows), default 2 cm
        (`overview_density_of`); below the finest grid it takes the finest along. Opening a result at 0: done by the
        user's window only, not measured.
      Verify: the frame time with `render_bench` before and after; the user's look at Livox 3, the forest and a place
        with a doubled wall, after each step.
- [x] 10.6m The user's ask (2026-12-19): "make the hiding an option in the view dropdown and toggled by pressing ctrl+h". Points behind
      a surface are not drawn (`CloudHiding`), off by default. Measured on Livox 3 (6.6 million points, 1920x1080, the integrated card,
      median frame, off -> gap 4 cm): near 24 -> 40 ms, inside 16 -> 34 ms, whole 2.7 -> 4.3 ms. Gaps of 8 and 16 cm hide little more
      and leave dark fringes beside openings. The user's look
      2026-12-19: "real cool, and helps the most"; the web and the discs (10.6l) removed.
- [x] 10.6n The user's asks (2026-12-19): surfaces that look closed ("points in the middle of objects are larger and thiner at
      margins to have smooth surfaces"; built as a fill on the screen instead, the plan reviewed and started on the user's go), and
      "trajectory should be hidden the same way, not to shine trough walls". **Fill surfaces** (View menu, under the hiding, off by
      default, app setting `[view] fill_surfaces`): the empty pixels between a surface's points take the colour of the surface's
      points around them; the rim, rails and branches stay points; no point is added. With the hiding on the trajectory and the
      axes behind a surface are covered (with or without the fill), and a click on a covered trajectory node does not pick it.
      The gap now means the widest empty circle that closes (reach = half the gap; before: 0.71 of it), default 6 cm.
      The surfaces are found for 2 x 2 pixels at once (`find_surfaces`), each pixel's own point judged at full size after.
      Known answer `render_bench - --hide-check` (a wall with a hole, a missing point, points behind it, a doubled wall seen
      along it): all hold. Measured on Livox 3 (6.6 million points, 1920x1080, the integrated card, median frame; points ->
      hiding 6 cm -> with fill): near 21.8 -> 29.6 -> 30.4 ms, inside 15.5 -> 25.9 -> 26.7 ms, whole 2.4 -> 5.5 -> 5.3 ms (the
      hiding alone was 40 / 34 / 4.3 ms before); the picture's share with a colour, inside: 60 % -> 11 % -> 99 %.
      Not compared: a fill by the nearest point's colour against the blend built. The user's look 2026-12-19: "i like what i see"; merged.
- [ ] 10.6o PROPOSED, waits for the user's go (the user's wish, 2026-12-19, after the forest recording was reprocessed for
      its reflectivity alone): **save a result again** with other settings that do not move a pose, without the odometry.
      Two ways in, both from what a result already holds:
      (a) from the final trajectory and the placed chunk clouds: only the saving stage again (the reflectivity's way and
          the output's other settings); minutes, like `tools/reflectivity.py` (2 min on the forest, 91 million points);
      (b) from the window record (the odometry's poses): the later stages again (loop closure, passage fit,
          consistency), then the saving; today only `dMapper-cmd --replay-from <result> ... --windows <last>-end --to-end`,
          which also rebuilds the map and solves the last window (not needed for this).
      The settings' reach table (`setting_reach.cpp`) decides which way a changed setting needs, and refuses one that
      needs the odometry, naming it. The new result goes into a new folder; the result it came from stays as it was.
      In the window: the user loads a result (or its record) and starts the saving again from there. **Where it goes in
      the window is open** (the run panel's Result field, the result's menu, or the Processing workspace of 10.6d): to
      be decided with the user before it is built.
      Verify: (a) on a result saved with the cosine and saved again with 'fitted': positions, times and raw values
      identical, the written values as a fresh run's; with the same settings every file but the parameters file
      byte-identical; (b) with the run's own settings the trajectory bit for bit as saved; a setting of the odometry
      refused with its name; the time against a full run; the user's look at the placement.
- [x] 10.6p Coded on `fix/2026-12-19-replay-record` (the user's go, 2026-12-19), the user's look owed: with "Hide points
  behind surfaces" on, a section's line and the numbered rings of sections and spots are hidden where a surface covers
  their place, as the trajectory is (today they are drawn over the picture and shine through); the cross of the current
  rotation point is never hidden (today it is drawn into the map with the axes, so walls cover it). The chosen place's
  ring: hidden like the others. Without the hiding nothing changes.
      Built on `fix/2026-12-19-replay-record`; the user's look on recording 9, 2026-12-19: "all good".
- [ ] 10.6q **The distance of a trajectory node** (the user, 2026-12-20, looking for a section of recording 9 by its time): the card of a
      clicked node, which names its window and time, also names the distance walked to it and the straight distance from the start.
      Verify: a unit test on a route with a known answer; the user's look. (Built on `fix/2026-12-19-replay-record`.)

- [ ] 10.6r (the user, 2026-12-20; built after the trial branch is merged): **the rotation point under the cursor in the live preview**.
      While a run is shown live, the view turns about the surface point under the cursor, and the point follows the cursor when
      it moves. The picture must not jump when the point changes (`Camera::pivot_at` keeps it still); where no point is drawn under
      the cursor, the point still lies under it, at the depth of the nearest drawn surface on the screen; during a turn the point is held. Decided by the user: only the live preview, and automatic, with no crosshair,
      menu or click; the result view stays as it is.
      Verify: unit tests for the choice of the point (a surface, no point under the cursor, a turn going on); the redraw during a run stays
      within its limit, so that the processing is not slowed; the user's look.
      Built 2026-12-21 on `feature/2026-12-21-cursor-pivot`. The user, 2026-12-21: the cursor is the red cross, the run's
      last finished pose, not the mouse; first built following the mouse (b3a94fb6), then changed: the rotation point moves
      with the red cross (`live_pivot.{h,cpp}`, `App::follow_red_cross`; tests `tests/gui_live_pivot_test.cpp`), held while a
      button is down in the view or the camera moves on its own; no frame added.
- [ ] 10.6s (the user, 2027-01-02; the go the same day; coded on `gui/2027-01-02-foldable-groups`, the user's look owed): **the groups of
      the Point cloud menu can be folded**: a click on a group's heading folds or unfolds its entries. Which groups are folded is
      remembered (app settings); a folded "Colour by" names the mode in use beside its heading; the shortcuts work as before.
      Verify: a panel test (fold, unfold, kept after a restart); the user's look.
- [x] 10.7 The report of the marked places. Built 2026-12-24 on the user's go, accepted by the user the same day; it replaces the one
      file to send of design D27 (a person sends the whole result folder: the user, 2026-12-23), and takes the marks' part
      of 11.10. The places, marks and notes are saved with the result and there again when it is opened (done by 10.3b).
      - One text file `places_report.txt` in the result folder, written anew by itself whenever the places are saved: no
        button, nothing new in the window. A result without a mark or note of the user's gets none.
      - Its head: dMapper's version, the result's name, the walk's length and duration, how many places.
      - For each place, in the list's order: its name, what the user saw and wrote, its time from the start and its
        windows, a spot's position and radius, its passes with their times and windows, and the card's sentences.
      - What was not measured is said (a spot's passes are known only once its points were loaded).
      - No path in it.
      Not in it: the log, the recording's hash (11.10, 11.2, with I4), the readings and per-term rows (in the record).
      Verify: tests: every part above for a section, a spot and a found place; a changed or deleted place changes the
      file; no path; every other result file unchanged; the user's look at the file.
- [x] 10.8 Stop, the user's look at the whole (judgment): can a section with a defect seen in the map be marked, even
      where nothing is flagged, and its history and cause read;
      would a person who is no expert find the place and send the report; the per-term tool's condition.
      Done 2026-12-24 (the user). One change: "Found here too: place 1" is not needed, the list shows it: out of the box and the report,
      with its opposite "No automatic warning here" (the user); "Not judged: <why>" stays.
- [ ] 10.9 Docs: the guide's GUI chapter (in general words, no recording of this workstation named), `CLAUDE.md`.
      After the freeze (V2): tell the user, they make screenshots of the window for chapters 2-4 (the user, 2026-12-24).
      Merge after the step checks.

## 11. What a run saves for it (design D14, D23; orchestrator)

      The user, 2026-12-24 ("yes, build I4 like that on a side branch"): 11.2, 11.4, 11.10 and the open part of 11.6 built
      together; 11.1 and 11.8 dropped.
- [x] 11.1 DROPPED (the user, 2026-12-24): the run's own log (11.10) says which loop edges were used and how long each
      stage took, and the report reads it. It was: the diagnostics folder with an invocation id, reserved before the work; in it, at the end of the run, what
      the later stages did: the applied loop edges with their ranges, each stage's outcome and duration, the passage
      fit's outcome per portion; the report's part 5 reads it.
      Verify: doctests on the loop recording: the saved edges are those applied, not those first kept; a skipped and
      a failed stage are recorded as such; two replays of one parameter name have two folders; the result folder's
      file set is unchanged.
- [x] 11.2 The recording's content hash (the files the run read, in order, by role) in the manifest.
      Built 2026-12-24: SHA-256 per file (as `certutil -hashfile <file> SHA256` gives it), with role, name and size, in the
      record's manifest, the log and the report; computed on a thread of its own while the recording is read;
      `--replay-from` says whether the recording is the one the run read.
      Verify: doctests: a copy at another place verifies; one changed value inside an IMU file of equal size, a
      missing pair and a changed order are told apart from the original.
- [x] 11.3 (built in group 19, on by default since 2026-12-14) The record: `window_record.csv` with the readings and the compact row for every window (design D14), the
      row's own slots filled in `report_window` and `finish_window` and published before the window is announced; the
      jump's sigma along the weak axis from the full covariance; the manifest completed last; a debug setting as the
      test control (every `[lidar_odometry_debug_info]` key is written to the parameters file, so the golden TOML files
      and the manifests' parameter hashes are updated in their own commit, reviewed as parameter-only, as in 14.4).
      Verify: doctests: the row read at the moment of the announcement holds the hand-off and the rebuild, in a window
      with a discarded solve and in one that rebuilt the map; a late failure, a cancel and a failed sink leave a
      partial record that a reader does not take as complete; a file with the right count but a doubled and a missing
      window is refused; a `--from-snapshot` run without an odometry stage says so; every result of the loop guard is
      the same with the control on and off.
- [x] 11.4 The report reads the record, each part labelled with its source.
      Built 2026-12-24: `--probe report <result folder>` alone is enough: the feature table where there is one, else the
      record's windows; the folder's own settings file and log unless others are named.
      Verify: doctest on the loop recording: the readings both sources hold are equal; a reading only one holds is
      shown with its source and not compared.
- [x] 11.5 The limits for the overhead agreed with the user before the measurement.
      Agreed 2026-12-13 (the user: "Yes use the limits"), before any number was seen: record on against off, alternating,
      3 trials each, one Release build, 44_short by the command line and once in the GUI on a timed run. Poses, stop
      reasons, iteration counts, guards and every result file identical (no tolerance); no window at the time limit added
      in any trial (one stops the step); odometry time (median) at most 2 % longer; margin to the time limit per window
      (median) at most 2 % smaller; peak memory at most 2 % higher; the record's size at most 2 % of the result folder;
      the rebuild time of --replay-from reported, without a limit.
- [x] 11.6 The measurement of design D23 on one Release build, the control on and off in alternating repeated trials:
      the two locked replays and 44_short; once with the GUI on a timed run; and the per-term table option's cost on
      the same runs, which the Analysis dropdown then shows beside the option.
      Verify: the table in this file; any window at the time limit stops the task.
      Measured 2026-12-13 on 44_short (record off/on alternating, 3 trials each, region-a's Release build): result files
      identical but the settings file (which carries the key); windows at the time limit 0 in all; odometry 90.6 -> 91.4 s
      (+0.9 %); margin to the time limit per window 8.72 -> 8.73 s; peak memory 0.476 -> 0.480 GB (+0.9 %); the record
      11.8 MB = 25.5 % of the 46 MB result: beyond the agreed 2 % (Livox 3: 6.8 %). The window_record_nodes.csv is 99 %
      of it (two poses per node as text). The per-term table option's cost: not measured.
      The GUI on a timed run, measured 2026-12-13 by the user (master's Release build, `settings/l2-vertical.toml`, the
      Analysis option "Window record" on, every other option off): 10 of 11 result files identical to the baseline, the
      settings file differing by its own `write_window_record = true` only; windows at the time limit 0; odometry 89.0 s
      (per window 1.2-1.4 s against the 10 s limit); the record complete, 70 of 70; `--replay-from` on that result,
      windows 50-70 with the run's own settings: 21 of 21 identical, the state rebuilt in 0.4 s.
      The compact format (19.4, node file binary, final pose only), 2026-12-14, 44_short, 3 trials each: odometry median
      87.5 -> 89.3 s (+2.06 %, trials scatter about 1.8 s), peak memory +0.4 %, margin -0.2 %, 0 time-limit windows,
      results identical but the key; the record 2.42 MB = 5.24 % of the result (Livox 3: 13.3 MB = 1.5 %). Again with
      6 trials each on master's build: odometry median 99.1 -> 92.7 s (single trials 89.6-118.4 s, the machine also
      busy), margin 8.705 -> 8.705 s, peak memory +0.4 %, 0 time-limit windows, results identical but the key. The
      per-term table option's cost: still not measured (this task stays open for it).
      2026-12-24, 44_short by the command line, master 1834aece against I4, 2 trials each, alternating: whole run 85.9 and
      86.4 s -> 85.1 and 87.1 s; odometry 73.0 and 73.6 -> 72.0 and 74.1 s; peak memory 513 and 511 MB in both; the
      result 51.03 -> 51.07 MB (the log 30 kB); the 11 result files identical to the baseline. With the per-term table
      on: odometry 78.5 and 80.4 s (about +8 % on the mean), whole run 91.3 and 94.2 s, the result 60.18 MB (+9.1 MB,
      8.4 MB of it `probe_rows.csv`), peak memory unchanged, the map files identical. Hashing reads 220 MB/s: 2.8 s for a
      610 MB cloud, on a thread beside the loading.
- [x] 11.7 Stop, numbers to the user (judgment): the record becomes every run's default, or not; the control is removed
      only on a yes. Without it the result view works on runs made with the per-term table option.
      Decided 2026-12-14 (the user, on the recommendation): the record on by default in every run, the control kept as a
      setting (`write_window_record = false` switches it off) and the GUI's Analysis option on by default. The size limit
      is not met on the L2 recording (5.24 % against 2 %): an exception the user granted, since the record's content per
      node is the same for every sensor and the result's size follows the sensor's point density; the time limit held
      on the second set (median, 6 trials each). The three manifests' settings hash changed with it.
- [x] 11.8 DROPPED (the user, 2026-12-24): the old scripts go on reading the log. It was: `tools/run_health.py` and `tools/honesty_report.py` take the flags, eligibility, limits and counts from the
      record, with a denominator per reading; the old-log reader stays.
      Verify: fixtures: the first window, a missing eligible value, a ratio printed as 0.450, a bend of 3.0004 degrees,
      a duplicate row, a timeout, a default run; the consumers (`passage_chain.py`, `perturbation_sweep.py`,
      `run_livox4_gain_comparison.py`) run on a record and its log; the verify-run skill and the agents' instructions
      updated, `python tools/check_agent_setup.py` holds.
- [x] 11.10 (the user's idea, 2026-12-23; their go 2026-12-24) **a result folder that someone else can send us
      and we can trace**. An external user sends the whole folder; what is missing in it today:
      - the run's log, every message with its time, from the window and from the command line, written as the run goes
        (a crash keeps it), as `dMapper_log_<version>_<date-time>.txt`. A run that fails has no result folder today, so
        its log has no place: a folder with the log and the settings only, named as failed.
      - of the marks (`places_to_check.json` is there already): a spot's passes as shown, with their times and windows,
        so that what the person saw is found without the window.
      - which recording it was: 11.2's content hash. We ask the user for the raw recording beside the result folder (the
        user, 2026-12-23): with it a section can be replayed, and the hash says that it is the one the result was made from.
      The log holds paths with the user's name: they are shortened to the recording's and the result's folder names.
      Built 2026-12-24: while a run of the window computes, its folder is `lio_result_<n>_running`; saved it is
      `lio_result_<n>`, after an error `lio_result_<n>_failed` (log and settings; what was written before, if it failed
      while saving). A stopped run leaves nothing (the user's decision of 2026-12-23). The command line writes into the
      folder it was given. A spot's passes are in `places_report.txt` since 10.7.
      Verify: a GUI and a CLI run of one recording have the same messages in their logs; a failed run leaves its log;
      no path outside the two folders in it; every other result file byte-identical.
- [ ] 11.9 Docs as 9.8. Merge after the step checks; the full 44 on the user's go.

## 12. The later stages' probe points (design D30, P8; the earlier group 5; back-end agent)

Done inside the roadmap's P16, the review of the loop closure, with the split of its functions (the user, 2026-12-20).

- [ ] 12.1 Tasks 5.1 to 5.4 are done here, as written there.
- [ ] 12.2 The report's part 5 and the card of a marked section (10.6) read those rows: for a mark's passes, which loop edges and which
      odometry steps carried the correction between them.
      Verify: a test on the synthetic loop: the shares named for a stretch between two passes sum to its correction;
      the card's values equal the command line's.

## 13. Trying a fix: checkpoints measured, and from a report to its stretch (design D16, D29; on the user's decision)

Design D33: 13.1 and 13.2 are replaced by group 19; 13.3 and 13.4 stay (the path without a record); 13.5 waits for
the report file (10.7).

- [ ] 13.1 What a replay checkpoint costs: the size and the write time of the state at several points of one run,
      from the captures at hand and, on the user's go, one run with captures at three points.
      Verify: the table in this file.
- [ ] 13.2 Stop, numbers to the user (judgment): checkpoints during a run, or the re-run up to the stretch.
- [ ] 13.3 The capture's window form (`capture_windows = 'w<first>-w<last>'`, beside the seconds form), counts checked
      before indexing, a file name that is unique per range and never written over, and each window's original stop
      reason stored (a new capture format; older formats still load, without the reasons).
      Verify: doctests on the loop recording: the capture holds exactly the named windows as solved windows with their
      outcomes; a file with a wrong count is refused; an older format loads.
- [ ] 13.4 `--capture-only`: completed, capture only, cancelled and error are told apart from the window loop to the
      command line's exit code; no post-processing and no map after a capture-only end; an empty range, a partial
      capture or a failed write is an error.
      Verify: tests with spies, for a success, a cancel, an error and a repeat: the exit code, the manifest, the
      range, the stop reasons and the capture's contents; post-processing and the map save did not run; the windows
      solved up to the range are bit for bit those of a full run; the window after the range was not solved.
- [ ] 13.5 `dMapper --probe reproduce <report> <recording> <output> --place <id> | --mark <id> [--full]` as design D29
      says: the content hash, the report's settings with the overrides apart, the build facts, the reserved cache,
      the comparison from the first window, the two statements kept apart.
      Verify: doctests on the loop recording: a report of a run reproduces with no difference; a recording with one
      changed value is refused before any run; a planted difference before the first place is reported with its
      window and size; a changed intermediate pose with the same hand-off is seen; the same odometry with another
      loop placement is "odometry reproduced" and not "map reproduced"; no place is picked where a mark exists.
- [ ] 13.6 The real case, on the user's go: from the Livox 4 report of 9.6 to the capture of its stretch (one run up
      to the stretch, about 9 minutes), the strict replay, and a replay with the per-term rows.
      Verify: the strict replay reproduces and the per-term rows are not empty; the outputs in
      `experiments\probes_p6a\reproduce_livox4\`, shown to the user.
- [ ] 13.7 Docs as 9.8 and `docs/regions/verification.md`. Merge after the step checks; the full 44 on the user's go.

## 14. One settings control (design D20; on the user's decision)

Design D33: after group 10; its golden files and hashes are rewritten together with 19.1's, once.

- [ ] 14.1 The delta files for `processing-pipeline` and `gui-workflow`, shown to the user before any code.
      Verify: `openspec validate per-term-probes`; the user's yes recorded here.
- [ ] 14.2 `probe_terms`, `probe_deep`, `probe_stages` with the range grammar; the step checks' own settings injector
      moved to the new keys.
      Verify: doctests on the grammar and its refusals; results identical with every level on.
- [ ] 14.3 The old keys as aliases: translated when explicitly present and of the right type, before unknown keys are
      rejected; never written; not in the settings hash; a disagreement stops the load.
      Verify: doctests: an old false beside another old true; an old and a new key that disagree; absent defaults; the
      disabled -1 ranges; a malformed pair; save and reload; an old odometry snapshot still loads.
- [ ] 14.4 The golden TOML files (all three) and every parameter hash that holds the keys (44, Livox 3, 44_short and
      the saved Livox 4 baseline), each difference reviewed as parameter-only before a reference is updated, in their
      own commits.
      Verify: `compare_baseline.py` on 44_short IDENTICAL after its hash; the solve's settings hash unchanged.
- [ ] 14.5 The Analysis options (all stay before a run: 10.6c is dropped) follow the new keys, and `app_settings.toml` is migrated.
      Verify: `tests/gui_view_model_test.cpp`: the migration; a loaded file that disagrees with the dropdown; a run
      with the per-term option on saves the detail the result view reads.
- [ ] 14.6 Stop for the user: the per-window log lines of the old switches go, once 11.8's fixtures hold (a changed
      instrument). Then the removal, docs, merge after the step checks, the full 44 on the user's go.

## 15. Stress (design D19; on the user's decision, when a question of sensitivity exists)

Design D33: a thin layer on group 18: 15.1's member replay is 18.2's clock-free replay; the members are `--set`
replays; 15.2 and 15.3 add the family and the spread.

- [ ] 15.1 The member replay: `dMapper --replay <capture> <params> --experiment <folder>`, no time limit, the settings'
      iteration cap, the per-window results and the member manifest in a folder of its own; the strict replay
      unchanged.
      Verify: doctest: a member with the capture's own code and settings writes the capture's poses bit for bit where
      no recorded window had stopped at the time limit, and names the windows that had; two members of one parameter
      name do not share files.
- [ ] 15.2 `dMapper --probe members <params> <folder>` writes the family's settings files; `tools/perturbation_sweep.py`
      takes its settings members from it; `tools/run_replay.py --members <list>` runs them one after another through
      the gate, the reference too, each executable and working folder pinned and what ran checked against what was
      planned.
      Verify: the five effective settings equal the sweep's present ones on frozen fixtures, with the resume
      fingerprints; a failed member stops the list and the rest are marked as not run.
- [ ] 15.3 `dMapper --probe stress <member folders>` on one code: the measure, the windows and the family frozen
      before the run; whether each member reached the solve read from the equations; every member reported; the
      spread and the scope line; no better or worse.
      Verify: doctests: hand values for the spread; equal outputs with changed weights count as exercised; changed
      anchors at equal counts are seen; a member that did not reach the solve, a missing or timed-out member make the
      screen incomplete; all members ran under the same time policy.
- [ ] 15.4 On a capture at hand, on the user's go (five members, about five minutes); an entry in
      `checks/instruments.toml`; docs; merge after the step checks.

## 16. Judging a change (design D15, D18; built when a change needs it)

Design D33: 16.1 is 18.6's diff applied to two full results (with 9.1's reader); 16.2 and 16.3 wait in group 17.

Needs the capture-only run (13.4) and the member replay and runner (15.1, 15.2): if group 16 comes before groups 13
or 15, those tasks are done first, as written there.

- [ ] 16.1 `dMapper --probe locate <result> <reference>`: per stage, the first difference, the thresholds' first
      crossings, the largest single increase, the peak, the recovery (or none), the longest stretch above a threshold;
      per window the incoming difference apart from the response; the loops accepted in both.
      Verify: doctests: "the start is not the peak"; a pair that never recovers; a pair whose odometry and final-map
      peaks are at different times; another recording and unequal node timestamps refused. The known answer on the
      saved Livox 4 pair in `checks/instruments.toml`: windows 297, 462, 491, 496 (1, 5, 10, 20 cm); the largest
      increase at window 501; 1.365 m at window 503; the final maps' 0.435 m at 181.44 s; entering window 498 the
      hand-offs 0.2387 m and the prepared starts 0.2389 m apart, each on its own; a planted change of one fails it.
- [ ] 16.2 `dMapper --probe experiment <member folders>`: the controls, the signed effects of the code and of the
      history and their interaction with the first window above the tolerance, the scope line; incomplete, inexact
      and counterfactual as design D18 defines them; Stress's rule for two codes (design D19).
      Verify: the known answers of design D18 and the two-code cases of D19 as doctests; two executables swapped and
      a cell run twice are caught by the runner.
- [ ] 16.3 On a change that needs it, on the user's go: an experiment branch that is never merged, with the change
      behind a test control, one build; two capture-only runs, the two strict controls, the four members.
      Verify: the four cells, the effects, the first affected windows and the scope, shown to the user.

## 18. Cause tracing: a replay with one change (design D31; orchestrator; after group 9)

- [x] 18.1 `--replay` dispatched before the argument-count rules, with its options (`--clock-free`, `--set`,
      `--term-scale`, `--out`); an unknown option, a malformed value or two changes give exit 2 before anything is
      opened.
      Verify: doctests of the parse; `dMapper --replay <capture> <params>` alone behaves as today (the step checks'
      replays bit for bit).
      Done 2026-12-13: `src/application/replay_command.{h,cpp}`, dispatched in `main.cpp` for any count; tests `tests/cause_tracing_test.cpp`; the plain replay of 44_short 21 of 21 identical.
- [x] 18.2 The clock-free mode: the iterations end by the settings' count or by convergence, never by time; a replay
      with a change is always clock-free, and so is its base; the control (clock-free base against the capture) is
      printed.
      Verify: the same clock-free replay with `real_time_threshold_seconds` 1e-6 and 1e6 gives the same files, bit for
      bit; without `--clock-free` and 1e-6 they differ (so the test can fail).
      Done 2026-12-13: `WindowRange::clock_free` (no `out_of_time`, no forced counts); test in `tests/window_capture_test.cpp` (1e-6 and 1e6 equal, without clock-free 1e-6 differs); 44_short clock-free base 21 of 21 identical with the capture (the time limit had no share there).
- [x] 18.3 The reach table: every key of the TOML (`TomlIO::POINTERS`) with its reach (replayable, mixed, needs a full
      run, later stage, no effect on the odometry); `--set` of a key that is not replayable is refused with its reach.
      Verify: a test fails when a key has no entry (a key planted in a copy of the list); `--set gyro_scale_x=...`
      exits 1 naming "needs a full run"; `--set lm_factor_initial=...` runs.
      Done 2026-12-13: `src/application/setting_reach.{h,cpp}`; the test holds every key of `TomlIO` and of `setting_list` against it, a planted key is found; `--set gyro_scale_x=1` exits 1 "needs a full run".
- [x] 18.4 `--set <key>=<value>`, typed as the TOML loader types it; the run named `<capture>/<params>/set:<key>=<v>`
      in the rows and the files.
      Verify: a value of the wrong type exits 2; the run name is in `probe_rows.csv`; `--set` of a key to its own value
      gives files equal to the clock-free base.
      Done 2026-12-13: `set_setting_from_text` (`setting_list`); `--set nr_iter=abc` exits 2; run `44short-20-40/i10/set:lm_factor_initial=5.0` (its own value) gives poses and `window_terms.csv` equal to the clock-free base byte for byte.
- [x] 18.5 `--term-scale <source>=<k>`: the source's weights scaled in `build_window_noise_model`, the source named as
      the per-term table names it; an undetermined window reported as undetermined.
      Verify: the completeness test (8.3) with k = 0.5 on one source: that source's rows are half, the sum still equals
      `linearize`; k = 1 gives files equal to the base; an unknown source exits 2 with the list; the origin fix at
      k = 0 on the synthetic recording gives "undetermined", not NaN rows.
      Done 2026-12-13: `scale_window_noise` (`window_noise_model`), applied in `prepare_window`; the completeness test with k = 0.5 on each of the 12 sources (`tests/scan_to_map_test.cpp`); k = 1 equal to the base; unknown source exit 2 with the list. On the synthetic recording origin_fix = 0 and ndt_indoor = 0 leave every window determined (NDT and the origin fix each hold the position alone there), so the test holds "a number or undetermined, never NaN"; a failed solve is counted per window (`WindowOutcome::steps_not_applied`) and logged and written as undetermined.
- [x] 18.6 The replay writes its windows' final poses beside its rows; `dMapper --probe diff <base> <changed>`: the
      first window that differs at exact equality, per window the move of position and heading with the incoming part
      apart from the response (D15), per source the change of stiffness and contribution (8.6).
      Verify: a replay against itself: no difference; made-up outputs with a difference planted from window k: the
      first is k, and an incoming difference with no response is reported as incoming.
      Done 2026-12-13: `<prefix>window_poses.csv` (17 digits, rotation matrix, undetermined flag) and `dMapper --probe diff` (`src/application/replay_diff.{h,cpp}`); tests with planted differences; on 44_short `velocity_prior=0.5`: first window 50, its stiffness halved (w69 along 0.051 -> 0.026).
- [x] 18.7 The real case, on the user's go: the saved Livox 4 capture (`window_capture_131.7-135.8s.bin`), the
      velocity prior scaled 0 and 0.5, and one replayable setting; the numbers to the user.
      Verify: the three diffs and the controls in `experiments\probes_p6a\cause_livox4\`.
      Done 2026-12-13 (user go): windows 367-378 (the capture's range; not the weak section 482-498 the report ranks first). Clock-free base 12 of 12 identical with the capture (no window at the time limit). Largest hand-off move: velocity_prior=0 9.0 mm (w367), =0.5 2.4 mm (w367), imu_accel_floor_sigma_mps2=0.2 1.8 mm (w378); first different window 367 in all three. Velocity prior's stiffness at w378 along 0.572 -> 0.000 / 0.113 / 0.359. 15-16 s and 1.8 GB per replay. Files and diffs in `experiments/probes_p6a/cause_livox4/`.
- [x] 18.8 Stop, numbers to the user (judgment): does the diff say what changed what; the per-term tool's condition.
      Done 2026-12-13 (judgment on Fable, reviewed by the conclusion reviewer): the diff said reliably where a change
      acts and how much (controls exact; w367 a clean direct effect, 2.4 / 9.0 mm for velocity_prior 0.5 / 0), but not
      why: the incoming priors, the weights, the move's axes and an end velocity left open had to be read beside it, and
      the shares misled (NDT's share doubled at w378 with its weight unchanged). Fixed on the user's go ("combine diff
      with scale to be meaningful and fix found issues"): the diff names the change from the rows' run, prints the scaled
      source's weight ratio per window and unknown (velocity_prior=0.5 on Livox 4: along 0.50 at w367 -> 0.10 at w378,
      sideways and up stay 0.49: the compounding through the carried covariance is along only), the hand-off along /
      sideways / up, the incoming velocity prior and the handed-on sigma per window (from the features file), LEFT OPEN
      where the handed-on sigma grows ten times (velocity_prior=0: w374-378, 12.5 mm/s -> 17.8 m/s, no solve failed),
      each source's weight beside its share, and leaves out the rows where nothing changed; the README states the
      compounding. Controls `--term-scale <source>=1.000001` for velocity_prior, ndt_indoor and accelerometer: largest
      hand-off 1.4e-9, 4.0e-9, 0.8e-9 m (heading at most 1.1e-7 deg), so the floor change's 0.2-1.8 mm are its effect.
      Recorded, not investigated: the per-term table's one-step reading of the velocity prior at w367 (stiffness 14.2 %,
      contribution -0.99 mm along stretch; c / (1 - s) = 1.15 mm) is about 8 times smaller than the measured removal
      (8.9 mm); every window of this section stopped at the iteration limit (100, threshold 1e-12 never reached).
      The per-term tool's condition: core, report and cause tracing built; cause tracing used on 44_short and Livox 4
      windows 367-378; the weak section 482-498 needs a capture (I11).
- [x] 18.9 Docs: `CLAUDE.md` (the replay with other settings runs with the time limit unless clock-free; the loop
      closure replay as cause tracing for loop edges), `tools/README.md`, the guide's instruments chapter; an entry in
      `checks/instruments.toml` (18.2 to 18.6's known answers). Merge after the step checks.
      Verify: `build_docs_index.py --check` holds; the step checks' last line.
      Done 2026-12-13: the docs above; `build_docs_index.py --check` holds; the branch's step checks: ALL HOLD (564 cases, 691 tool tests, replays and 44_short identical); merged to master.

## 19. Light checkpoints with the record (design D32, D14; orchestrator; after group 18)

- [x] 19.1 The record (11.3) carries the loop's state exactly per window (`WindowLoopCarry`, the final poses, the
      iteration count), in a stated format.
      Verify: written and read back, every value equal; a value the reader lacks is named, not defaulted.
      Done 2026-12-13: `write_window_record` (debug key, outside the settings hash; the GUI's Analysis "Window record");
      `record_<date-time>/` with `window_record.csv`, `window_record_nodes.csv`, `run_manifest.json` (written last; the
      format in `src/infrastructure/window_record_file.h`); the row filled at the end of `finish_window`, the window
      announced after it. Tests `tests/window_record_test.cpp`: every value read back equal, a window without readings
      empty (not 0), a partial record, a doubled or missing window, a wrong count and a non-number refused.
- [x] 19.2 The map rebuilt from the recording's cache and the record, without solves, up to a chosen window.
      Verify: at the start of the guard captures' ranges (44_short 20-40 s, Livox 3 100-130 s) the rebuilt maps, points
      and carry equal the captures' own, bit for bit.
      44_short done 2026-12-13 (`--replay-from ... --against`, part by part): equal to the same run's capture and to the
      guard capture, 10 of 10 repeats; the maps compared cell by cell in key order (a hash map's order depends on its
      history, and nothing reads it). Found on the way: `load_point_cloud` left `Point3Di::index_point` uninitialized
      (read by nothing; the cache and captures held stack contents, 1 load in 10 differed), now 0. Livox 3 100-130 s
      done the same day (one Livox 3 run with the record, on the user's go): the state before window 279 equal to the
      run's capture and the guard capture, 6 of 6 (rebuild of 278 windows 3.2 s); windows 279-362 84 of 84 identical;
      `--to-end` from 279: 424 windows identical and all 31 result files byte for byte the run's. The record 59.7 MB,
      6.8 % of the 882 MB result (44_short: 11.8 MB, 25.5 %).
- [ ] 19.3 A replay from the record: `dMapper --replay-from <result> <recording> <params> --windows a-b [changes of
      18]`, also to the end of the odometry, then optionally the later stages (`--to-end`), for the map question.
      Verify: windows a-b with the run's own settings come out bit for bit with the run's (forced counts from the
      record); with `--to-end` and no change the final trajectory equals the run's.
      Done 2026-12-13 on 44_short: windows 50-70 from the record 21 of 21 identical (rebuild 0.4 s, replay 27 s);
      `--windows 50-end --to-end`: the trajectories, poses and all three LAZ files byte for byte the run's; a change
      (`--term-scale velocity_prior=0.5` against the clock-free base) first differs at window 50, 3.1 mm / 0.24 deg, and
      `--probe diff` reads it. Synthetic: the rebuilt state equals the run's capture part by part, the replay to the last
      window gives every pose of the run.
- [x] 19.4 The measurement on one run (record size, write time, rebuild time), the limits agreed first (11.5); the stop
      to the user: the record by default or not (11.7).
      Done 2026-12-14: the numbers in 11.6, the decision in 11.7 (on by default). The record made compact first
      (format 2: node file binary, final pose only; 44_short 11.8 -> 2.42 MB), merged 93066e02.
- [x] 19.5 Docs as 18.9. Merge after the step checks; the full 44 on the user's go (the record changes the results'
      files).
      Done 2026-12-14: docs with each merge; step checks ALL HOLD on 93066e02 and d4346e70; the full 44 on d4346e70
      (record on by default) IDENTICAL with its new manifest, 35 files, odometry 888 s, peak memory 4.3 GB, its record
      written.

## 17. Deferred until a result asks for them (design D25)

- [ ] 17.1 The lock per recording in the gate (`tools/kit_lib.py`), shared by runs and replays.
      Verify: tests with two processes, two spellings of one path, and another recording that is not blocked.
- [ ] 17.2 Deep's iteration record, in replays only: what the solver tried, clamped and kept.
      Verify: a planted rejected step and a planted final roll-back are in the record; rows inside the range and none
      outside; results identical.
- [ ] 17.3 Perturbing the captured state as a labelled experiment (design D19).
- [ ] 17.4 The removals of design D24 that are the user's decision (`tools/trajectory_seams.py`, the legacy CSV files).
- [ ] 17.5 Colour by a reading or a term in the result view, if it is wanted.
