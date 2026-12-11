# Tasks

Every agent and every run needs the user's go that names it. Edits are made by the region agents in their standing
worktrees, on their own branches (design D11). The orchestrator merges after the step checks and the user's decision.
Models: building and runs on Opus medium; the stops marked "judgment" on Fable high, for that step only. The points
P1-P10 are those of `proposal.md`; each task names the points it builds.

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

- [ ] 4.1 The C++ table as the sink's first built-in probe (design D7), with `window_terms.csv`, `window_features.csv`
      and the step checks' replay reference bit for bit.
      Verify: `tests/window_terms_test.cpp` passes unchanged; `tools/step_checks.py` in the worktree reports the
      per-term table replay identical.
- [ ] 4.1b The standing hold's row in the per-term table, and the completeness test (design D7b): the rows' normal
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
- [ ] 4.4 Docs: `CLAUDE.md` (the per-term table bullet), the noise-budget region file, `tools/README.md`.
      Verify: `build_docs_index.py --check` holds.
      2026-12-11: the part of 4.2-4.3 written (a CLAUDE.md bullet under the per-term table, the region file's Owns and
      Experiments, `tools/README.md`); the index rebuilt and `--check` holds. Open for 4.1.
- [ ] 4.5 Merge as in 1.8 (noise-budget's files only), then `tools/end_runs.py --only 44` (about 25 min, on the
      user's go): IDENTICAL.
      Verify: the end run's last line.

## 5. The loop closure's and the consistency stage's probe points (back-end agent; region-a; after group 4)

- [ ] 5.1 The loop closure's graph solve writes its snapshot in design D1's shape (odometry steps and kept edges as
      sources, the edges' identities) from a run and from `--replay-loop-closure` (P3, P8).
      Verify: a test on the synthetic loop: `share` gives each edge's and each step's share of a stretch's correction,
      and the shares sum to the correction; the replay with the capture's own settings is still bit for bit.
- [ ] 5.2 The consistency stage's solve writes its snapshot for a range, from a run and from `--from-snapshot`.
      Verify: a test in `tests/consistency_test.cpp`: the shares sum to the step; the results are identical with the
      setting on and off.
- [ ] 5.3 Docs: `CLAUDE.md` (the loop closure and consistency bullets), the back-end region file.
      Verify: `build_docs_index.py --check` holds.
- [ ] 5.4 Merge as in 4.5, with the end run of 44 on the user's go.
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
