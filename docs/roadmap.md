# Roadmap

<!-- docs-nav -->
> [dMapper docs](README.md) › Plans and research · [All documents](README.md) · [User guide](index.html)

Terms used here: [trajectory](index.html#t-trajectory), [window](index.html#t-window),
[portion](index.html#t-portion), [blind stretch](index.html#t-blind-stretch).

The plan the user set on 2026-12-08. **By the end of 2026:** dMapper robust and precise, and the new UI. **In 2027:**
merging scans of several sessions, also from other teams. Every step waits for the user's go. Each step's details are
in its OpenSpec change (`openspec/changes/<name>/`); this page gives the order, what each step needs, and where it
stands. The status column is updated when a step starts or finishes; the days are estimates, not promises.

## Where we stand

As of 2026-12-11 (night): 14 of 26 steps of this plan done (P1, P2, P2b, P2c, P3, P3b, P6a, U0 to U6). The passage fit runs inside dMapper, has passed its gates on three recordings, and is archived with the master review's findings R53-R56 fixed. The new UI is on master and pushed (62d87e63): the user's test, the master review's findings fixed, the step checks and a GUI run of the short recording identical; the GUI starts with the Livox Mid-360S's settings. P3b (the fit's scatter) and the L2's lever arm sign are recorded as weaknesses. P6a (the odometry's solve snapshots for the probes) is merged. Next: P4a, whose first task (the acceleration over the gap) is decided on Fable / high.

## The calendar

23 days are left (9 to 31 December; the user works every day). Two lanes run side by side: **M** (this plan's main
session: main tree and the worktree `region-a`) and **U** (the UI, a second session in the worktree `region-b`, branch
`feature/gui-target-layout`). One PC: one heavy job at a time, so long runs go into the nights and the UI builds into
the days.

| Days | Lane M: precision and robustness | Lane U: the UI | Nights (long runs) |
|---|---|---|---|
| 9 | P1 close the passage stage | U0 the three confirmations, U1 starts | |
| 10-11 | P2 a portion walked once | U1 the base | P2's recordings |
| 12-14 | P3 the fit's three flaws | U2 layout, U3 log panel | P3's reference fits, once |
| 15-18 | P6a the odometry's probes, P4 the two inertial biases | U4 view, U5 picking | P4's full runs |
| 19 | V1 new baselines, the user's look | U6 merge | the end runs |
| 20-21 | P5 settings audit | (rounds after the user's looks) | |
| 22-24 | P6 the other probes that are left; reserve | reserve | |
| 25-27 | V2 the year's freeze | | the full verification |
| 28-31 | D documentation | D documentation | |

## Rules that keep it efficient

1. **Nothing twice.** A step whose result a later step gives anyway is dropped. Before a run: does a later run cover it?
2. **Baselines once.** Every step that changes the odometry's numbers (P4) is measured on its own by replay and one
   run; the new baselines are set once, at V1.
3. **Reference fits once.** P2 and P3 both change the passage stage; the Python reference and the C++ draws are made
   again once, after P3, and answer the open question on the stations' cost at the same time.
4. **Documentation last** (the user, 2026-12-08): one pass at D. Only `CLAUDE.md` gets the few lines a merge needs,
   because every session works from it.
5. **Long runs at night, one heavy job at a time.** A run beside another job changes its timing, and through the
   per-window time limit its result.
6. **Settings audit after the last change of a number**, so its table is made once.
7. **One Debug build**, at V2, for everything that needs one (the passage stage's memory and threads, the UI's
   threads): decided by the user, 2026-12-08.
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
| P6a | The probes on chosen odometry windows (tasks 4.2 and 4.3: the snapshot file for a range, the Python probes on it). Moved ahead of P4a (the user, 2026-12-11), to show what P4a and P4b change in a window | `per-term-probes` | U6 | 1 day | **done** 2026-12-11 (merged e7af88f0): `probe_snapshot_*` writes `solve_snapshots.bin`, `term_probes.py run` and the probe `window_pull` read it; on the 44_short replay all 6,552 rows of the C++ table reproduced within its 9 digits; results unchanged, step checks on master hold. 4.3's check changed with the user's approval (`share` is not the table's pull). Left: the full-44 manifest's params hash, at task 4.5's end run |
| P4a | The start velocity over a gap | `start-velocity-over-gap` | P1, P6a | 1.5-2 days | todo |
| P4b | The tail re-propagation's acceleration | `tail-repropagation-acceleration` | P4a | 1.5-2 days | todo |
| P5 | Settings audit: the table against today's settings, the user's decisions, dead settings removed | `settings-audit` | V1 | 1-2 days | todo |
| P6 | The other solve probes that are left (groups 3 to 6, without P6a's tasks 4.2 and 4.3). Moved behind the precision steps (the user, 2026-12-08) | `per-term-probes` | | 2-3 days | todo (12 of 27 tasks done) |
| P7 | The wall pattern as a measure of travel: the along yardstick (which already places 164 of 231 moments of the corridor recording within 4 cm, as a check only) read against earlier returns only, with finer patterns, the reflectivity, and the controls; then the decision on a route into dMapper | `wall-pattern-travel` | | 1-2 days | **rejected** 2026-12-09 (the user): measured on the corridor recording, the bars not met (planted slides right 76-78 % against 95 %; earlier returns only: wrong 14-18 % against 2 %, the last 8 s 26 %; density control 11-14 % against 5 %; reflectivity no agreeing moment). No route into dMapper; the tool options not merged (branch `region/verification/2026-12-09-wall-pattern-yardstick`); result `experiments\passages\wall_pattern\result.md`; change archived |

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
| U6 | Close: checks, the canvas brought in line, the user's decision, merge | group 6 | U3, U5 | 0.5 day | **done** 2026-12-11: merged and pushed (62d87e63), step checks, check register recorded, a GUI run of the short recording identical with the per-term table off and on (+4.5 % time). Left: the canvas's look, the by-hand ticks the user's test did not take one by one, the archive of `gui-target-layout` and `separate-app-settings` at D3 (after V2's Debug build and D1's guide) |

## Track V: baselines and the year's freeze

| ID | Step | Needs | Est. | Status |
|---|---|---|---|---|
| V1 | New baselines after P4 (manifests and baseline folders, the old ones kept with a date); map quality on the L2 recording's three inputs; the user's look at the clouds | P4b | 1 day | todo |
| V2 | The year's freeze: every recording through the frozen code (the end runs, the passage recordings with the passage settings), the run and map checks, the one Debug build, the master review; the version raised to 0.2.0, since results changed (the user, 2026-12-08) | P2, P3, P5, U6 | 2-3 days | todo |

## Track D: documentation (last)

| ID | Step | Needs | Est. | Status |
|---|---|---|---|---|
| D1 | The guide reworked in one pass: the pipeline with the passage fit, the settings from the audit's table, the UI's sections (with app settings and the Analysis menu; the open tasks of the archived `gui-target-layout` 6.4 and `separate-app-settings` 4.2), `ARCHITECTURE.md`, `tools/README.md` | V2 | 2-3 days | todo |
| D2 | The recording procedure for every user and team (best practices: rests at the start and the end, pace, passages walked out and back, what a refused recording means) | D1 | 0.5-1 day | todo |
| D3 | The open changes' specs synced and the changes archived; this page closed for 2026 | D1 | 0.5 day | todo |

## 2027: merging sessions, also from other teams

Not planned in days yet. What it needs, in the order that avoids rework:

| ID | Step | Prepared by |
|---|---|---|
| M1 | Open a finished result in the UI, without processing | U4 (the scene is apart from a run and holds a list of sessions) |
| M2 | A result format another team's dMapper can read next year: version, sensor and units inside | V2 (the version), the results JSON |
| M3 | Aligning two sessions: a rough placement by hand or by common points, then the loop closure's registration between sessions | the loop closure's capture and replay |
| M4 | A joint solve that keeps each session's own shape and adds the links between sessions, with honest uncertainties | P2 to P4 (the precision and the readings each session brings) |
| M5 | The UI for it: the session list, colour and visibility per session, the placement by hand | U2, U4 |
| M6 | A recording check with clear messages as part of the product (today the skill `verify-recording`) | D2 (the procedure it checks) |

**The wall pattern in dMapper's solution** (the user's idea of 2026-12-08: cracks, joints and edges displace the
measured points, and that fine pattern fixes the position along a passage; brightness as a second source).
Measured as step P7 above and rejected by the user on 2026-12-09: the pattern is the wall's (the shuffle control
reproduces 0.6 %) and reads a slide of 0.2 m right in 93-96 %, but it reads wrong too often to steer the map (from
earlier returns only 14-18 %, from the last 8 s 26 %), and the reflectivity gave no agreeing moment. No test
recording is asked for; a cave may not need it (the user). The along yardstick stays the gate's check, unchanged.
Codex's review of the brightness idea: `experiments\passages\codex_reflectivity_answer.md`.

Also for 2027, each its own change: stopping a run from the UI, measuring, sections and 2-D contours, the map
quality report, georeferencing as a module, level of detail for very long recordings, the tools' shared code as a
library, the learned tuner, a fly-through render.

## Waiting and parked

- **The passage fit on by default** (A.5): waits for a second passage recording (a cave, or a passage that is not
  straight). Each new scan adds evidence; nothing in this plan waits for it.
- **`blind-stretch-zigzag`**: parked (the user, 2026-12-08). The fine-time step it repairs is off with the passage
  stage on, but a stretch walked once is not fitted by the stage; decided again after P2.
- **The final retune of the settings**: waits for a cave recording.

## Done before this plan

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
