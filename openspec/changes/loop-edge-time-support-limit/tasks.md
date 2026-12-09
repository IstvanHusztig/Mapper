# Tasks

Rules: numbers before any verdict; every run on the user's go, one heavy job at a time; the C++ (group 2) only after
the stop of group 1 and by the back-end region agent in its worktree; a changed or removed check goes to the user.

## 1. The screening (no C++)

- [ ] 1.1 Loop closure captures of the seven noise-floor members of Livox 3 (`stage_runs/rec3_noise/<member>`):
      `--from-snapshot` with the member's own settings and `capture_loop_closure = true`, one after the other in one
      background script. Verify: seven captures; each run's final trajectory equals the member's
      (`tools/trajectory_seams.py`, 0 m).
- [ ] 1.2 `tools/loop_graph.py`: the time-support reading of a kept edge from the capture (rho, sigma_a, the limit)
      and the rule of design D1 as an option. Verify: a test on a made-up graph with one edge wrong inside its
      source segment (taken out, the others kept); on the two thinning members the tool's reading of 91 => 100
      equals the log's (-0.495 m of 0.368 m, -0.502 m of 0.351 m) to the printed digits.
- [ ] 1.3 The table of design D4 per member, rule off and on, without and with the fine-time step
      (`tools/loop_fine_time.py`): edges taken out, the stairs' wall, pairs at or above 0.30 m, the largest
      difference from base. Verify: the rule-off rows equal the members' own results.
- [ ] 1.4 The same count on Livox 4 (`stage_runs/rec4`) and recording 9 (`stage_runs/rec9`): edges taken out, the
      largest move of the trajectory. Verify: the rule-off rows equal the captures' own results.
- [ ] 1.5 **Stop: the numbers to the user**, read by the conclusion reviewer first. The user decides whether the
      rule is built.

## 2. The rule in dMapper (after the user's go at 1.5)

- [ ] 2.1 The setting `loop_closure_time_support_limit` (`OdometryConfig`, `TomlIO::POINTERS` and `CATEGORIES`,
      outside the odometry settings hash) and the refusals of the spec. Verify: the settings tests; the golden TOML
      files regenerated in their own commit.
- [ ] 2.2 The rule in `close_loops` after the pruning and the match check (design D1, D2, D3); the report's list;
      the log lines. Verify: a test on the synthetic loop recording with an edge made wrong inside its source
      segment; the scenarios of the spec.
- [ ] 2.3 The replay: the JSON's `edges_not_used_time_support`; the refusal on a capture without per-window
      information; the fine-time step reads the edges left. Verify: the replay of a thinning member's capture takes
      out 91 => 100 and gives the prototype's trajectory within 1 mm.
- [ ] 2.4 `tools/step_checks.py` in the worktree: everything identical with the setting off; the register's
      difference additions only. Verify: its summary in the hand-back.

## 3. Confirm and close

- [ ] 3.1 Merge after the ownership check, the conclusion reviewer and the step checks on the main tree (no number
      changes with the setting off).
- [ ] 3.2 One reprocessing from the snapshot per member with the setting on (seven runs, in one background script),
      read with run health, the wall pairs and the seams. Verify: every run's exit and health.
- [ ] 3.3 **Stop: the numbers to the user.** The user decides whether a settings file turns the rule on.
- [ ] 3.4 As decided: the settings file and its baselines; `docs/regions/back-end.md` (the Livox 3 stairs entry),
      the roadmap's P2c, `CLAUDE.md` (Run, the loop closure rules); archive.
