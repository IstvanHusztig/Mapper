# Tasks

Rules: numbers before any verdict; every run on the user's go, one heavy job at a time; the C++ (group 2) only after
the stop of group 1 and by the back-end region agent in its worktree; a changed or removed check goes to the user.

## 1. The screening (no C++)

- [x] 1.1 Loop closure captures of the seven noise-floor members of Livox 3 (`stage_runs/rec3_noise/<member>`):
      `--from-snapshot` with the member's own settings and `capture_loop_closure = true`, one after the other in one
      background script. Verify: seven captures; each run's final trajectory equals the member's
      (`tools/trajectory_seams.py`, 0 m).
      Done 2026-12-10: `experiments/passages/p2c/<member>` with `captures.sh` / `captures.out`; 0 m in all seven.
- [x] 1.2 `tools/loop_graph.py`: the time-support reading of a kept edge from the capture (rho, sigma_a, the limit)
      and the rule of design D1 as an option. Verify: a test on a made-up graph with one edge wrong inside its
      source segment (taken out, the others kept); on the two thinning members the tool's reading of 91 => 100
      equals the log's (-0.495 m of 0.368 m, -0.502 m of 0.351 m) to the printed digits.
      Done as its own tool, `tools/loop_time_support.py` (it uses `loop_graph.py` and `loop_fine_time.py`), tests
      `tests/test_loop_time_support.py`; the readings equal the logs'.
- [x] 1.3 The table of design D4 per member, rule off and on, without and with the fine-time step
      (`tools/loop_fine_time.py`): edges taken out, the stairs' wall, pairs at or above 0.30 m, the largest
      difference from base. Verify: the rule-off rows equal the members' own results.
      Done (`p2c/rule_<member>.json`, `p2c/rule_on_<member>`, `p2c/pairs.out`): 91 => 100 taken out in thinning -1 mm,
      thinning +1 mm and span +5 %, nothing in the other four; largest difference from base 0.689 -> 0.083 m,
      0.745 -> 0.101 m, 0.324 -> 0.310 m; pairs at or above 0.30 m 4 -> 0, 4 -> 0, 0 -> 0; the stairs' wall
      0.44-0.51 -> 0.08-0.12 m in the two thinning members.
- [x] 1.4 The same count on Livox 4 (`stage_runs/rec4`) and recording 9 (`stage_runs/rec9`): edges taken out, the
      largest move of the trajectory. Verify: the rule-off rows equal the captures' own results.
      Done (`p2c/rule_rec4.out`, `p2c/rule_rec9.out`): Livox 4 17 readings, none taken out, largest |rho| / limit
      0.27, move 0.000 m; recording 9 (passage settings) no reading, nothing taken out.
- [x] 1.5 **Stop: the numbers to the user**, read by the conclusion reviewer first. The user decides whether the
      rule is built.
      The user, 2026-12-10: build it.

## 2. The rule in dMapper (after the user's go at 1.5)

- [x] 2.1 The setting `loop_closure_time_support_limit` (`OdometryConfig`, `TomlIO::POINTERS` and `CATEGORIES`,
      outside the odometry settings hash) and the refusals of the spec. Verify: the settings tests; the golden TOML
      files regenerated in their own commit.
      Commits 25be7bb1 and 4d911ff6 (the golden files).
- [x] 2.2 The rule in `close_loops` after the pruning and the match check (design D1, D2, D3); the report's list;
      the log lines. Verify: a test on the synthetic loop recording with an edge made wrong inside its source
      segment; the scenarios of the spec.
      Five cases `loop closure time-support limit*` in `tests/loop_closure_test.cpp`.
- [x] 2.3 The replay: the JSON's `edges_not_used_time_support`; the refusal on a capture without per-window
      information; the fine-time step reads the edges left. Verify: the replay of a thinning member's capture takes
      out 91 => 100 and gives the prototype's trajectory within 1 mm.
      Done with the fine-time step off in the replayed copies of the settings: a replay of a capture made with the
      step on is refused where the pose graph result changes (the existing rule of `loop-closure-fine-time-guard`);
      with the step on the check is the `--from-snapshot` run of 3.2.
- [x] 2.4 `tools/step_checks.py` in the worktree: everything identical with the setting off; the register's
      difference additions only. Verify: its summary in the hand-back.

## 3. Confirm and close

- [x] 3.1 Merge after the ownership check, the conclusion reviewer and the step checks on the main tree (no number
      changes with the setting off).
      Merge 80f011b1; the 44 and 44_short manifests' params TOML hash 98353e8b (the user's yes); step checks on
      master: 457 C++ tests, 681 tool tests, guards and replays identical, 44_short identical in 11 files; the
      register recorded 915a2535 (additions only).
- [x] 3.2 One reprocessing from the snapshot per member with the setting on (seven runs, in one background script),
      read with run health, the wall pairs and the seams. Verify: every run's exit and health.
      Done 2026-12-10 (`p2c/confirm`, `confirm.sh` / `confirm.out`): seven exits 0. Run health reads the odometry's
      window lines, which a `--from-snapshot` run does not have: not measured here (the odometry is the members' own,
      judged with the noise floor). The numbers equal 1.3's (the C++ against the prototype 0.000 m on the four
      members compared); the four members without an edge taken out are byte-identical with the rule off; the
      fine-time step moved no node in any of the seven.
- [x] 3.3 **Stop: the numbers to the user.** The user decides whether a settings file turns the rule on.
      The user, 2026-12-10: on in `settings/livox-vertical.toml` only; the passage settings stay as measured; no new
      Livox 3 end run.
- [x] 3.4 As decided: the settings file and its baselines; `docs/regions/back-end.md` (the Livox 3 stairs entry),
      the roadmap's P2c, `CLAUDE.md` (Run, the loop closure rules); archive.
      `settings/livox-vertical.toml` on; `settings/livox-vertical-passages.toml` names it off; `tools/passage_chain.py`
      switches it off for its runs. Two checks changed with the user's yes: the settings test compares seven
      differences (was six), the passage chain's settings test takes the new setting as off. The Livox golden TOML
      regenerated. The Livox 3 manifest: only the params TOML's hash, worked out from the rule-on base run (34 of 35
      files equal the manifest; the same construction without the new line gives the manifest's old hash). Guide
      (`docs/index.html`), `tools/README.md`, the knowledge file (experiment, three weaknesses, one open question),
      the roadmap, `CLAUDE.md`.
