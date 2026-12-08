# Roadmap

<!-- docs-nav -->
> [dMapper docs](README.md) › Plans and research · [All documents](README.md) · [User guide](index.html)

Terms used here: [trajectory](index.html#t-trajectory), [window](index.html#t-window).

The order of the work, agreed with the user on 2026-12-03. Every step waits for the user's go. Each step's details are
in its OpenSpec change (`openspec/changes/<name>/`); this page only gives the order and where each stands. Update it
when a step finishes or the order changes.

## Where we stand

As of 2026-12-08: stage A (`passage-fit-stage`) has passed its gates on recordings (see Next); its close (group 8)
is under way.

As of 2026-12-06:
- Stage D (`passage-fit-portions`) is closed and archived (2026-12-06): on recording 9 the portion fit (margin 20 s) gives
  the accepted map within its limits but two narrow misses (the trajectory 0.353 m against 0.35 m, the yardstick
  8 moments off against 6), accepted by the user with the stairs near 3 m a bit noisier; the passage chain fits
  portions by default, `--whole-walk` gives the whole-walk fit. The master review's R31, R32 and R34 fixed, R33 and
  R35 recorded.
- Stage C (`passage-chain-tool`) is closed and archived: the chain from the repo reproduces recording 9's accepted
  result (the user's look: "excellent"); the master review's R21 and R22 fixed, R23 and R24 recorded.
- The narrow-passage work (`passage-bridge-placed-first`) is accepted and archived.
- `check-register` is archived.
- The Livox 3 baseline is renewed for the 100 m range.
- Group 1 of `per-term-probes` and of `reflectivity-normalization` is merged (Python only).
- Housekeeping is done: the old branches, worktrees and experiment data are removed, and so are the Hungarian pages.

## 0. Finishing (done 2026-12-03)

Step checks on master: all hold; `per-term-probes` 1.8 and `reflectivity-normalization` 1.3 ticked; pushed; the
master review's findings R6-R12 are in the [code-review tracker](code-review-tracker.md) (R6, a query range that
reads the neighbouring stretches, is to be fixed before `per-term-probes` group 3); `livox-range-100m` archived.

## 1. The passage work into dMapper (main track)

Today the stations, the revisit joint fit with reversal damping and the bridge placed first run only through the Python
chain after dMapper (`experiments\passages\chain\scan_chain.py`). A normal dMapper run does not place the recess and the
stairs of recording 9 correctly. This track is the largest gain for caves.

Decided 2026-12-03 (`revisit-joint-fit` 3.1 written and reviewed, 3.2 decided by the user): the order **C, then D, then
A** of `experiments\passages\rec9\results_fit.md` section 4. Each stage is its own OpenSpec change.

### Stage C: the chain as a supported tool (done, archived 2026-12-04)

| Step | What | Kind |
|---|---|---|
| C.1 | `scan_chain.py`, `extend_and_cloud9.py` and what they use moved into the repo (`tools/`); paths as arguments, not written into the code | Python, agent |
| C.2 | What is tied to recording 9 (the straight-axis yardstick, the recess and stair measures) split off into a recording-9 check, apart from the general chain | Python, agent |
| C.3 | The chain's tests in the suite; `passage_stations.py`, `along_check.py` and the chain reviewed line by line (R5); R3 and R4 fixed | Python, agent and reviewer |
| C.4 | Gate: the chain from the repo reproduces today's recording 9 result (one run, about 2 h) | run, the user's look |

### Stage D: the fit on portions, in Python (about a week)

| Step | What | Kind |
|---|---|---|
| D.1 | Design: which stretches become portions (the blind stretches the loop closure flags), their size and margin, the joins (criterion R25 of `revisit-joint-fit`) with a limit on the step at a join; recording 9's limits fixed before any run. **Written 2026-12-04:** change `passage-fit-portions`, revised after the conclusion reviewer's reading and after a second review by Codex (a portion is one range: the blind stretches of one place, what lies between them and 20 s on either side, fitted as the whole-walk fit; the walk beyond moved rigidly with the last 10 s of the fitted walk; a held-out check decides whether a result is published; revised a third time after the conclusion reviewer read that version; what is put off to stage A is in the design's table of recorded weaknesses); the gate limits wait for the user's answer | judgment (Fable high) |
| D.2 | Built with tests on made-up scenes (a portion with relief, one without, a join with a planted offset) | Python, back-end agent |
| D.3 | A sparse solve tried; the time per update measured (where the time goes) | Python |
| D.4 | Gate: recording 9 with portions only holds its limits; the user's look | runs, the user's look |

**Done 2026-12-05.** D.2 and D.3 built and merged (the sparse solve above 12,000 unknowns, with the memory guard
counting its reservation). D.4: margin 20 s accepted with the two narrow misses recorded, margin 5 s not taken
(`experiments\passages\chain\portions\gate.md`); portions with 20 s are the chain's default. Stage A takes over
the design's table of recorded weaknesses (`passage-fit-portions` design, "Recorded weaknesses"). Archived
2026-12-06: `openspec/changes/archive/2026-12-06-passage-fit-portions`; main spec `openspec/specs/passage-portions`.

### Stage A: the C++ stage in dMapper (weeks)

Change `passage-fit-stage` (written 2026-12-06, not yet reviewed by the user). Its design found that the Python
chain starts from the odometry's trajectory, not from the loop closure's: the start after the loop closure is
measured in Python first (its task 1.3). `per-term-probes` group 2 is merged (its 2.3 partly open).

Measured 2026-12-06 (its tasks 1.3, 1.4): on recording 9 the loop closure leaves the odometry's trajectory (its pose
graph's result, 15.45 m, is discarded by the size limit), so `gate_m20` is the port's reference. The discarded result
was wrong along the passage (up to 27.9 m from the accepted fit): loop edges in a blind stretch claim a position
along that they do not have (`docs/regions/back-end.md`, Known flaws). The user: fixed at the right time and place,
that is in the loop closure, as its own change, after the port is checked against the Python (gate 2) and before the
gates on recordings (`passage-fit-stage` task 7.0).

| Step | What | Kind |
|---|---|---|
| A.1 | Design: after the loop closure, settings off by default, inputs, failing safe; the standing hold (R1, R2) fixed or dropped | judgment |
| A.2 | Built in parts: the stations; the patches and pairs; the fit with reversal damping and the per-knot cap; the joins | C++, region agents |
| A.3 | Each part checked against the Python version with the solve probes (`per-term-probes` groups 2-5) | Python and C++ |
| A.4 | Recording 9 through dMapper alone matches stage D's numbers; Livox 3 and 4 without a new failure; off means bit for bit unchanged | runs, the user's look |
| A.5 | On by default only after a second recording (a cave, or at least a passage that is not straight) | runs, the user's look |
| A.6 | Close: `revisit-joint-fit`, `passage-stations-and-standing-hold` and `blind-stretch-zigzag` (decided after D) archived | docs |

## 2. Solve probes (`per-term-probes`)

The debugging tool over every solving stage. It also checks the port of stage A probe by probe against the Python fit; group 2 is needed before A.3.

| Step | What | Kind |
|---|---|---|
| 2.1 | Group 2: the revisit fit's probe point, live and from saved runs (back-end agent) | Python |
| 2.2 | Group 3: the questions of 148 s on the saved fits; the user's decision on the warnings' limits | Python, no new fit |
| 2.3 | Groups 4-5: the probe points in the odometry, the loop closure and the consistency stage | C++, off by default |
| 2.4 | Group 6: the stations; close | Python |

## 3. Normalized reflectivity (`reflectivity-normalization`)

| Step | What | Kind |
|---|---|---|
| 3.1 | Task 2.1: the reference tool on Livox 3, readings and pictures for the user's look | Python, minutes |
| 3.2 | Group 3: the setting in dMapper, on by default; new baselines after the user's look | C++, runs |

Done 2026-12-04, level A only (levels B and C later, the user): merged, new baselines (old `*_2026-12-04`), pushed,
archived `openspec/changes/archive/2026-12-04-reflectivity-normalization`; main spec
`openspec/specs/reflectivity-normalization`. Known weakness R25 (the normal grid's memory on long caves; remedy chosen:
region by region) in `docs/code-review-tracker.md`.

## 4. The two inertial biases

`start-velocity-over-gap`, then `tail-repropagation-acceleration`. Both are C++ and change numbers: region agent work,
full runs, and the user's look.

## 5. Settings audit (`settings-audit`)

Its table redone against today's settings, then the user's decisions. It comes before step 6, because its tables feed
the docs.

## 6. Documentation rework

The whole guide reworked once the work above has settled (the user, 2026-12-03).

## Next

1. Stage A, A.1: the design is written (2026-12-06, change `passage-fit-stage`); the user's answers of 2026-12-06: the
   standing hold is removed; the per-update bias and offset are saved in the Python fit's moves.
2. `passage-fit-stage` groups 1 to 6 are done (2026-12-06 to 2026-12-08): the frame, the rests, the stations and
   portions, the fit's parts, the whole stage wired. Each part matches the Python (one update within 2.6e-13
   from the Python's inputs); the whole fit on recording 9's gate capture is published with the witness supported,
   in 33 min against the Python's 107, holds every position limit and six of seven cost rows (the stations term
   accepted as open by the user).
3. Group 7 done (2026-12-08): `loop-edges-blind-stretch` merged and measured; recording 9 through dMapper alone
   meets every limit of stage D's gate; Livox 3 (one pass, not fitted) and Livox 4 (contradicted, not published)
   without a new failure; the user's look: the maps look good. Recorded: a one-pass portion keeps the stations'
   placement, worse than the loop closure's at Livox 3's stairs (fixed later in its own change);
   `blind-stretch-zigzag` stays parked (the user, 2026-12-08).
4. Now group 8: the docs, the weakness table, the register, the step checks and end runs, the master review, archive
   (A.6). A.5 (on by default) waits for a second passage recording.
5. Carried for later, in the Python and the C++ together: the gyro bias derivative, the fit's gyro without the
   measured scale, the stations rounded as printed (`docs/regions/back-end.md`, Known flaws).

## See also

- [Narrow passages: roadmap](narrow-passages-roadmap.md): the earlier plan of the passage work
- [Code-review tracker](code-review-tracker.md): the findings and their status
- `openspec/changes/`: every open change with its tasks
- [All documents](README.md)
