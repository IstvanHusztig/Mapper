# Tasks

Release only. Numbers before verdicts; a **Stop** waits for the user. Design work and the stops on Fable high, runs and
checks on Opus medium. No run, replay or batch starts without the user's go. Time estimates are for machine runs only,
each with its basis.

## 1. The prototype (Python on saved data; no C++ before its stop)

- [x] 1.0 `docs/roadmap.md`, "In work now": this step.
- [x] 1.1 `tools/surface_pattern.py`, grown from `walls.py`: the picture (D2), the search over 0.8 m, `V` and `L` (D3),
      the three forms of the covariance, `q`, the edge rule (D4). It saves every answer's score surface, so the forms
      and constants are compared without a new search. `tools/test_surface_pattern.py` on made-up scenes: a patterned
      floor and wall (a known shift found in all three directions), stripes along a wall (no information along them),
      a scene without pattern (no information), a shift outside the box (no information).
- [x] 1.2 Before measuring: which value Livox 4's saved `intensity` is; where the "about 10 m" of Livox 4's passage
      comes from; the steps on Livox 4 and recording 9 (`tools/gait.py`, step length on walking the scans hold, the
      scatter of its 10 s blocks): a check there or not (design D12).
- [x] 1.3 (10 cm cells; the 5 cm cells were not run) The planted test on the four sections, raw and normalized values, 10 cm cells; 5 cm cells on 60 answers per
      recording. Gates P1-P4, the reports of P6. About 1 h per recording on one core, in the background (basis: today's
      runs did about 160 matches of 1 331 shifts per minute, by their files' times; here 1 400 matches of 4 913
      shifts, and the 5 cm set).
- [x] 1.4 The chain test, gate P5: forest 300-380 s once, 30-82 s from three starting speeds. About 25 min (about
      1 000 matches).
- [x] 1.5 (before the two rules) The conclusion reviewer on the tables.
- [x] 1.6 **Stop: the numbers to the user.** P1-P6 as one table per recording; which form of D4 passes; the cell size;
      the cell visits per window as time. No verdict before the user has seen them. If a falsifier of D1 is met, the
      change stops here or is redesigned.

## 2. The measurement and the term (C++, branch from master after the floor version's merge)

- [x] 2.1 `src/domain/surface_pattern.{h,cpp}`: picture, search, information (D2-D4). Tests: the prototype's made-up
      scenes; a port check on scans exported by the prototype (shift within 1 mm, information within 1 %).
- [x] 2.2 The term `add_surface_pattern_hold`, target and information in `WindowNoiseModel`, the source
      `surface_pattern` in the per-term table and `--term-scale` (D5); tests of the term on its own equations and of
      the table's sum against the solve.
- [x] 2.3 The loop (D10): the reference in `WindowLoopCarry`, the measurement in `prepare_window`, the fill in
      `finish_window` and `rebuild_window_loop`, the capture's refusal; the search over the cores with a result that
      does not depend on their number (a test). Settings, hash, `setting_reach`, descriptions; refused with
      `use_ground_pattern` also on; golden TOML files in their own commit.
- [ ] 2.4 The reading (D10): `pattern_sigma_weak_m` in the readings, record schema 5, snapshot and loop closure
      capture formats (older files still load), feature columns, the summary line; the fine-time rule reads the sigma.
      not done as written: a yes/no mark (`pattern_measured`, sigma along the weak axis 0.10 m or less) is stored instead of
      the sigma (record schema 4, snapshot, capture) with a summary line, no feature columns; kept in design D10.
- [x] 2.5 (build, tests and the clean-code reviewer done 2026-12-22; the step checks hold 2026-12-23, 44_short identical: `docs/PERFORMANCE.md` section 14) Build; tests; the clean-code reviewer; step checks with the setting off: every guard IDENTICAL (about
      45 min, its usual time).

## 3. Replays of sections (gates R)

- [x] 3.1 (2026-12-22: **passed** after the repair of the between-cells rule: four variants 51.54-52.02 m, ends 0.56 m
      apart; missed with the fault, 34.14 m; design, "Measured in C++") R1: the forest's windows 60-230 from the record, four variants (damping 5.0 / 5.5, stop rule on / off).
      About 5-6 min each (basis: the floor version's 4 min plus 170 windows x 0.1-0.5 s).
- [ ] 3.2 (2026-12-22, repaired: Livox 3 at most 1.1 mm; the forest's 300-380 s and the time not run) R2 and R5: forest 300-380 s and Livox 3 100-130 s, setting on against off; time per window; the per-term
      table's weights.
      not done: the forest's 300-380 s replay and the time per window not run; the time was measured on the whole of
      Livox 3 (`docs/PERFORMANCE.md` section 14).
- [x] 3.3 (2026-12-22, repaired: 9.68 m, without a pattern 9.64 m) R3: Livox 4, 100-110 s and windows 288-292, with the per-term table. Needs a record of a Livox 4 run; if
      none is kept, one run first (about 40 min; basis: the seven-run family's 4.5 h).
- [ ] 3.4 R4: `--replay-from` with the record's settings bit for bit.
      not done on a recording: kept by the unit test `window record: with the surface pattern on, the rebuild gives the
      points the run matched against, and its replay repeats the run`.
- [ ] 3.5 The forest's weak section once more with a `/fp:fast` build of the same code (scratch worktree, outside the
      presets): the end at most 1.0 m from 3.1's. A larger difference means a decision that flips is left somewhere.
      not done: no `/fp:fast` run recorded; the check is described in `CLAUDE.md` (Testing, position check).
- [x] 3.6 **Stop: the numbers to the user.** (2026-12-22; the user: always on when accepted, it replaces the floor version;
      the go for the full runs is asked)

## 4. Full runs (gates F; each on the user's go)

- [x] 4.1 (2026-12-22: design, "Full runs": 51.7 m on 30-82 s; accepted by the user) The forest. About 80-90 min (basis: 74 min with the floor version, `gp_full.log`, plus 1 763 windows x
      0.1-0.5 s). `verify-run`; the result's folder for the user's look.
- [ ] 4.2 Livox 4. About 45 min. Its weak sections against the steps if 1.2 let them count; wall pairs; `verify-run`.
      not done: a whole new Livox 4 run was left out by the user (similar to Livox 3); sections were replayed (3.3).
- [x] 4.3 (2026-12-22: the same map as without a pattern, 0.37 m at most, its largest loop correction 0.8 -> 3.2 m; design, "Full runs"; the stations and stage D's limits are not recorded) Recording 9 with `livox-vertical-passages.toml`. About 50 min (basis: 44 min measured 2026-12-08). The blind
      stretches as the odometry leaves them against the stations; stage D's limits.
- [x] 4.4 (2026-12-22: within 6 mm of the floor version, new baselines f60121f7; wall pairs not recorded) Livox 3: difference from its baseline, wall pairs (about 15 min).
- [x] 4.5 (2026-12-22: the user accepted it; merged 9423027d, on in the Livox settings, the floor version removed) **Stop (Fable high): the numbers and the maps to the user. The user decides:** this one replaces the floor
      version and is switched on in the Livox settings (new baselines), or it is not merged.

## 5. The fine-time rule without a yes/no limit (back-end; after 4.5, its own numbers)

- [ ] 5.1 not done: the stricter fine-time rule is roadmap P16 (January). Prototype on the forest's loop closure capture (`tools/loop_graph.py`, `tools/loop_fine_time.py`): the
      pattern's sigma in the size of a weak run; 30-82 s must stay as the odometry placed it.
- [ ] 5.2 **Stop: the numbers to the user**, then build or leave D10's first step.
      not done: follows 5.1, roadmap P16.

## 6. Close (after the user's yes in 4.5)

- [x] 6.1 (2026-12-22) The floor version removed: `ground_pattern.*`, `ground_pattern_step.*`, its term, source, reading, settings
      and tests; what a settings file with the removed keys does; golden TOML files in their own commit.
- [x] 6.2 (2026-12-22: switched 3cd68d05, baselines f60121f7, register 36745147; step checks hold 2026-12-23) The Livox settings switched, new baselines in their own commit; step checks and end runs (about 45 and
      50 min); the check register (changed checks go to the user).
- [x] 6.2b The search's time (the user's go, 2026-12-22): on Livox 3 it takes 112 ms per window, 67 of them to clear and walk
      through a grid of 2.1 million cells of which about 5,900 are filled. One grid per search, only the filled cells visited
      and cleared; every window bit for bit as before. **Stop: the times to the user** before the merge.
      Done 2026-12-23: the whole of Livox 3, odometry 149 -> 98 s (73 s without the pattern), all 36 files identical with
      the baseline; step checks all hold; merged on the user's go.
- [x] 6.3 (2026-12-23, the documentation pass; R73 stays open in the tracker) Knowledge files (lidar-matching, noise-budget, front-end, back-end), the guide, `CLAUDE.md`, the roadmap,
      tracker R73, the docs index.
- [x] 6.4 The master reviewer after the push; archive (with a delta that removes `ground-pattern-hold`'s requirements
      if that change is archived by then).
      The master reviews ran (91fc195a..c78dd5cc 2026-12-21, 7360d3d3..36745147 2026-12-22, 2026-12-23); archive: done with
      the archive of 2026-12-23. not done: the delta removing `ground-pattern-hold`'s requirements (that change's spec is not
      made a main spec, so there is nothing to remove).
- [x] 6.5 The pattern matching stays an option beside the consistency pass (shown in the run panel), **on by default**: the
      user, 2026-12-20, who also accepted its time cost. A sensor it was not tried on says so in its settings file.
      done 2026-12-23: on in the built-in defaults and written as off in `settings/l2-vertical.toml` (never tried on an L2
      recording; most of its points have the highest reflectivity value). Before that day it was on only in the Livox
      settings files.

## 7. Only where it is needed (decided by the user, 2026-12-20)

- [x] 7.1 (dropped by the user, 2026-12-22: always on, nothing switches it off by itself; too slow means a faster search) The match over all surfaces is computed only in windows the scans' shape holds weakly (design D-needed); the
      reference is kept for every window. The limit is set from the prototype, with room: forest 344 of 1826 windows below
      0.1, 196 below 0.05. Checked against always on: the forest's weak section, switching between windows, the time.
