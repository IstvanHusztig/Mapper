# Tasks

Rules as in `passage-fit-stage`: an agent works in its standing worktree on its own branch and edits only its region's
files; a run or an agent starts on the user's go; a number is shown before any verdict; a changed or removed check goes
to the user. Release builds only.

## 1. The decision

- [x] 1.1 The user's answers to the design's two open questions (the rule; the stage's refusal).
      Verify: both written into the design with the date.
      **Done 2026-12-07:** any weak run; the stage refuses to run without the setting.

## 2. The rule (back-end agent; the settings: orchestrator)

- [ ] 2.1 The setting `loop_closure_skip_blind_edges` in `OdometryConfig` and `TomlIO` (`[loop_closure]`, a loop
      closure setting a replay may change); the golden TOML files regenerated in their own commit; the manifests'
      reference for the parameters file renewed (the user's approval).
      Verify: the settings tests; a snapshot and a loop closure capture made without it still load.
- [ ] 2.2 The rule in `close_loops` (design D1, D1b, D2): edges that touch a weak run left out, logged, counted, listed in
      the replay's JSON (`edges_not_used_blind`); refused without the readings rule.
      Verify: `tests/loop_closure_test.cpp` (additions): a loop through open places unchanged with the setting on; an
      edge into a made-up weak run left out and listed; the refusal; with the setting off the graph bit for bit.
- [ ] 2.3 `settings/livox-vertical-passages.toml` sets it; `settings_refusals` refuses the stage without it (design D3).
      Verify: the settings files' comparison test (six settings differ); the refusal's test.
- [ ] 2.4 Merge after the ownership check and the step checks (setting off: IDENTICAL; the register: additions, and
      the settings tests' changed counts listed for the user).

## 3. Measured on captures

- [ ] 3.1 Recording 9's gate capture by `--replay-loop-closure` with the setting on: the edges not used, the largest
      segment correction, the trajectory against the prototype's and the odometry's (`trajectory_seams.py`).
      Verify: the numbers in `experiments\passages\chain\portions\loop_edges.md`.
- [ ] 3.2 The passage stage from that trajectory (the passage replay with the setting on): stations and portions
      against the Python's, the whole fit against the tolerance of `passage-fit-stage` D8 (one run, on the user's go).
- [ ] 3.3 Livox 3 and Livox 4 captures by replay, the setting on against off: edges not used, trajectories,
      wall pairs on the frozen sets (on the user's go: the captures' places asked of the user).
- [ ] 3.4 **Stop: numbers to the user.** The setting stays in the passage settings file, or the design goes back.

## 4. Close

- [ ] 4.1 Docs: `CLAUDE.md` (the loop closure's settings), `docs/regions/back-end.md` (the known flaw closed or
      narrowed), the guide's loop closure section; `python tools/build_docs_index.py`.
- [ ] 4.2 The master reviewer on the push; `passage-fit-stage` task 7.0 ticked; archive this change.
