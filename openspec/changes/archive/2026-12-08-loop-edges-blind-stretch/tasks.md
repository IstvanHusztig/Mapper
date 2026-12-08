# Tasks

Rules as in `passage-fit-stage`: an agent works in its standing worktree on its own branch and edits only its region's
files; a run or an agent starts on the user's go; a number is shown before any verdict; a changed or removed check goes
to the user. Release builds only.

## 1. The decision

- [x] 1.1 The user's answers to the design's two open questions (the rule; the stage's refusal).
      Verify: both written into the design with the date.
      **Done 2026-12-07:** any weak run; the stage refuses to run without the setting.

## 2. The rule (back-end agent; the settings: orchestrator)

- [x] 2.1 The setting `loop_closure_skip_blind_edges` in `OdometryConfig` and `TomlIO` (`[loop_closure]`, a loop
      closure setting a replay may change); the golden TOML files regenerated in their own commit; the manifests'
      reference for the parameters file renewed (the user's approval).
      Verify: the settings tests; a snapshot and a loop closure capture made without it still load.
- [x] 2.2 The rule in `close_loops` (design D1, D1b, D2): edges that touch a weak run left out, logged, counted, listed in
      the replay's JSON (`edges_not_used_blind`); refused without the readings rule.
      Verify: `tests/loop_closure_test.cpp` (additions): a loop through open places unchanged with the setting on; an
      edge into a made-up weak run left out and listed; the refusal; with the setting off the graph bit for bit.
- [x] 2.3 `settings/livox-vertical-passages.toml` sets it; `settings_refusals` refuses the stage without it (design D3).
      Verify: the settings files' comparison test (six settings differ); the refusal's test.
- [x] 2.4 Merge after the ownership check and the step checks (setting off: IDENTICAL; the register: additions, and
      the settings tests' changed counts listed for the user).
      **Done 2026-12-08:** merged 1871f84c, register 8d5ab08b (changes approved by the user), pushed d1a85f1.

## 3. Measured on captures

- [x] 3.1 Recording 9's gate capture by `--replay-loop-closure` with the setting on: the edges not used, the largest
      segment correction, the trajectory against the prototype's and the odometry's (`trajectory_seams.py`).
      Verify: the numbers in `experiments\passages\chain\portions\loop_edges.md`.
      **2.1-2.3 and 3.1 done 2026-12-08** (branch commits 994f7e9, ade0f0e, e2f661e, dd7b1ec, 9f69dec; merged). The
      rule as built: an accepted registration is not a loop edge when a window of either segment lies in a weak run
      of the readings rule or in a blind stretch of the passage stage (`passage_blind_stretches` with the stations'
      rule; a shared helper in `passage_stations`); the filter acts before the pruning; the log and the replay's
      JSON (`edges_not_used_blind` with `kind`, `blind_stretches`) name which applied. Recording 9's capture by
      replay: the setting off bit for bit (115560 of 115560 nodes); on: the stretch windows 99-540, 13 edges kept,
      76 not used (75 by a weak run, 1 by the stretch: 6 -> 79), none dropped, largest segment correction 1.445 m
      (limit 7.41 m), from the odometry 1.445 m at 114.5 s and 0.028 m in height, 1.402 m at the walk's end; equal
      to the prototype within 1.1e-7 m. (The first build, weak runs only, kept 6 -> 79 too: 5.86 m and 0.43 m in
      height; design D1b.) Evidence: `experiments/regions/back-end/2026-12-08-loop-edges/`. Changed checks,
      approved by the user: the refusals' counts 5 -> 6 and 4 -> 5, the settings files' comparison case renamed
      to six settings. The replay exits 1 on the setting's refusal.
- [x] 3.2 The passage stage from that trajectory (the passage replay with the setting on): stations and portions
      against the Python's, the whole fit against the tolerance of `passage-fit-stage` D8 (one run, on the user's go).
      **Covered 2026-12-08** by the full run of recording 9 (`passage-fit-stage` 7.2; the user agreed to drop the
      separate replay): every gate limit holds.
- [x] 3.3 Livox 3 and Livox 4 captures by replay, the setting on against off: edges not used, trajectories,
      wall pairs on the frozen sets (on the user's go: the captures' places asked of the user).
      **Done 2026-12-08** on the captures of `passage-fit-stage` 7.3 (`experiments\passages\stage_runs\map_check`):
      Livox 3 77 -> 52 loops, wall pairs median 8 -> 16 mm (largest 0.25 -> 0.23 m), trajectory against the
      baseline 0.644 -> 0.693 m at 213.8 s; Livox 4 90 -> 58 loops, median 14 mm both, largest 0.404 -> 0.364 m.
- [x] 3.4 **Stop: numbers to the user.** The setting stays in the passage settings file, or the design goes back.
      **The user, 2026-12-08:** the setting stays; the Livox 3 stairs (fewer edges and the stations' placement in a
      one-pass portion) recorded as a weakness, fixed later.

## 4. Close

- [x] 4.1 Docs: `CLAUDE.md` (the loop closure's settings), `docs/regions/back-end.md` (the known flaw closed or
      narrowed), the guide's loop closure section; `python tools/build_docs_index.py`.
      **Done 2026-12-08** with `passage-fit-stage` 8.1 (the guide's `[loop_closure]` table has the setting's row).
- [x] 4.2 The master reviewer on the push; `passage-fit-stage` task 7.0 ticked; archive this change.
      **Done 2026-12-08:** reviewed with `passage-fit-stage` 8.4 (R53 was this rule's refusal gap, fixed);
      archived with its requirement synced into `loop-closure`.
