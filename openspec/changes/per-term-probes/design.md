# Design

## Context

The motivation, the user's decisions and the ten points P1-P10 are in `proposal.md`. What exists today:

- **The revisit fit** (`tools/revisit_fit.py`, Python, back-end region):
  - Per update it builds the normal matrix `N`, the per-source gradients and the solved step. It splits the step into
    per-source shares (`term_shares(N, gradients)`) and groups them into 2 s stretches (`term_reading`).
  - It writes `revisit_terms.csv` with the columns `level, iteration, take, t0, t1, term, along_cm, side_cm, up_cm,
    turn_deg`. `turn_deg` is the norm of the turn, and `take` is the multiplier of the cap and the reversal factor.
  - A test checks that the shares add up and that the result is identical with the table off.
  - Each stage saves `revisit_state.npz` (cumulative `u` / `theta`) and `revisit_moves.npz` (each update's wanted and
    applied move). `chain\bench\coarse_read.py` already rebuilds every update's path from them (fixed 2026-12-02), so
    an update's state can be recovered exactly.
  - The pairs exist inside the update (patches, normals, weights, classes), but no output keeps their identity.
- **The odometry** (C++, noise-budget region):
  - `window_term_table.{h,cpp}` builds, per window state, each term's weight and pull for 4 motions × 3 world
    directions; the turn is about the world axes, so its sign is kept.
  - It is handed through the port `window_term_sink.h` to `window_terms.csv` / `window_features.csv`.
  - A window capture's replay writes it too, in seconds. The step checks hold a replay reference of it, and the reader
    is `tools/window_terms.py`.
- **The loop closure** (C++, back-end): a pose graph of odometry steps and loop edges. Its replay (`--replay-loop-closure`)
  repeats the graph solve from the capture in seconds, without points.
- **The consistency stage** (C++, back-end): one solve over the whole trajectory, run again in minutes from an odometry
  snapshot (`--from-snapshot`).
- **The stations** (`tools/passage_stations.py`, Python, orchestrator): views joined by faces across the passage and
  placed along it, run on a loop closure capture.
- **Prototypes outside the repo:** `rec9\bias\split_code\terms_read.py` (the reader of the fit's table),
  `chain\bench\cap_fixed.py` (what the cap took) and the 148 s pair script of 2026-12-02.

## Goals / Non-Goals

**Goals:** P1-P10 of the proposal. In short:
- one probe point per stage;
- every probe written once, in one folder, usable on every stage;
- questions asked of finished runs;
- one reader whose questions are plug-ins too.

**Non-Goals:**
- Changing any term, weight or step rule.
- Deciding the warnings' limits: the user does that from a reading.
- The learned tuner itself.
- A GUI view (in scope since the revision of 2026-12-12, D21).

## Decisions

### D1. The snapshot: one shape for every stage (P1, P8)

A snapshot is the linear problem of one solve, split by source:
- for each source: its normal matrix `N_s` (or its rows `J_s`, `r_s` where that is smaller) and its gradient `g_s`;
- the solved step and the applied step, and each limit's factor per knot or node (the cap, the per-knot cap, the
  reversal damping, the damping);
- the unknowns' layout: which time and which unknown each column is;
- the times, and the travel direction per time;
- per source, optionally, the identities of its rows (pairs, edges, joins).

| Stage | Sources | Solve | Row identities |
|---|---|---|---|
| revisit fit, an update | pair classes, gyro, accelerometer, stations, priors | the update's step, the per-knot take | pairs: patch, visit, counterpart surface, class, weight, support |
| odometry, a window state | NDT per grid, motion edges, accelerometer, priors, origin fix, damping | the LM step | — (points are many; counted per term) |
| loop closure, the graph solve | odometry steps, kept loop edges | the correction per node | edges: segments, try, overlap |
| consistency, an iteration | its terms | its step | — |
| stations, the placement | joins, priors | the placement along | joins: views, faces |

**Why one shape:** with it a probe such as "share" or "fight" is written once and works on every stage (P1, P8). Every
stage has these pieces, because each one solves a linear problem from sources.

### D2. Read-only by construction (the probe-never-changes-a-result requirement)

**Python stages (fit, stations):**
- The snapshot refers to the arrays the solve already has, with `setflags(write=False)`, so a probe that writes raises
  an error.
- It is not a copy: the fit's normal matrix is the largest object of an update, and an update already peaks at 7.5 GB.

**C++ stages (odometry, loop closure, consistency):**
- The snapshot is built from const inputs, as the per-term table is today.
- It is handed to the sink, which writes it to a snapshot file for the chosen range (D4).
- Nothing flows back.

**The test for every producer:** a run with every probe on against none, every result file compared byte for byte.

### D3. Probes and queries are Python files in one folder (P1, P2)

*Revised 2026-12-12 by D13: C++ owns the questions used in practice; this folder is the bench.*

- **Probes** live in `tools/probes/`, one file per probe. Each file declares its name, what it reads (the snapshot, or
  other probes' rows) and a function `probe(snapshot, wanted) -> rows`.
  - The registry finds the files by name. The order follows from what each probe reads: "fight" reads "share", so
    "share" runs first, even if it was not switched on.
- **Queries** of the reader live in `tools/probes/queries/`, one file per query, declared the same way, with
  `query(rows, options) -> table`.
- **Stateful probes:** a probe class may keep its own state between solves (`partner_switch` keeps the previous
  update's partners).
- **Rejected alternatives:**
  - C++ probes compiled in: each new probe would mean a build, and the C++ and Python probes would be two sets of the
    same thing.
  - An inheritance hierarchy: more code, no gain.

**Why all probes in Python:**
- One probe works on every stage, because the C++ stages hand their snapshot over as a file (D4).
- A new question is a new file, with no build.

**The exception:** the existing C++ per-term table stays C++ and becomes the sink's first built-in probe, because its
output and the step checks' reference must stay bit for bit (D7).

### D4. C++ stages write snapshots for a range; Python stages run probes live or from saved states (P3)

**C++ stages:**
- Settings outside the settings hash, as `log_window_terms` today: `probe_snapshot_from_s`, `probe_snapshot_to_s` and
  `probe_snapshot_stages`.
- With them, the stage writes `solve_snapshots.bin` for the solves in the range: one record per solve in D1's shape,
  with its stage, solve id and time span.
- A window capture replay or a loop closure replay writes the same file in seconds, so no full run is needed. The
  consistency stage writes it from an odometry snapshot (`--from-snapshot`, minutes).
- `tools/term_probes.py run <snapshot file> --probes ...` runs the Python probes on it.

**The revisit fit:**
- Live: `--set probes=... probe_range=t0,t1 probe_stretch_s=...`, as the table runs today.
- From a saved run: `tools/term_probes.py fit <run folder> --update L.I`.
  - It rebuilds that update's state from `revisit_state.npz` and `revisit_moves.npz`, the way `coarse_read.py` does.
  - It assembles that update's `N`, gradients and pairs with the fit's own functions, imported read-only, and runs
    the probes.
  - It fits nothing: one assembly, minutes.
  - A test compares the rebuilt snapshot's rows with the live rows of the same update.

**The stations:** live, on their capture (minutes), with the same settings.

### D5. Ranges and resolution (P4)

- Every run of probes takes a range (`t0,t1`) and a stretch length (`stretch_s`, default 2 s, as today).
- Probes write rows per knot or per node (the finest the stage has). The grouping into stretches is one shared
  function, so every probe groups the same way, and sums over stretches add up exactly.
- Probes with many rows (`pairs`, `partner_switch`) warn without a range, and write at most 10,000 rows per solve.

### D6. One row form, long format (P5, P9, P10)

- **Columns:** `producer, run, settings_hash, commit, stage, level, update, window, state, iteration, t0, t1, probe,
  source, item, unknown, quantity, value, unit`.
  - `item` is a row identity (a pair, an edge, a join) where the probe reports single items; empty otherwise.
- **Unknowns:** `along, side, up, roll, pitch, yaw, bias_x, bias_y, bias_z, offset_x, offset_y, offset_z`.
  - Roll, pitch and yaw are about the travel, the side and the up axis. The C++ table's turn about world "along /
    sideways / vertical" maps to them.
  - The fit's turn is split from its rotation vector instead of its norm.
- **Absent values:** no row; the reader reports "not measured".
- **File:** `probe_rows.csv` per run. New probes add rows, never columns, so the file is stable learning data (P10).
- **Converters:** the reader turns old `window_terms.csv` and `revisit_terms.csv` into this form. Old fit files have
  no signed turn.

### D7. Today's tables stay byte for byte

- **The fit:** the `term_share` probe produces `revisit_terms.csv` with today's code (`term_shares`, `term_reading`)
  unchanged, in the same order. The test compares files byte for byte, and the signed turn goes only to
  `probe_rows.csv`.
- **The odometry:** the C++ table becomes the sink's first built-in probe. `window_terms.csv`, `window_features.csv`
  and the step checks' replay reference must stay bit for bit.

### D7b. Completeness: the sources add up to the solve

*Revised 2026-12-12 by D22: the standing hold was removed on 2026-12-06; the test is made whole.*

Each stage's snapshot is checked against the solve's own equations: the sum of the sources' `N_s` and `g_s` must
equal the `N` and `g` the solve used, within rounding. One test per stage. It finds a source the table leaves out, as
the odometry's table leaves out the standing hold today (master reviewer, 2026-12-03: `add_standing_hold` is added by
`add_velocity_priors` in `accelerometer_term.cpp` but has no row in `window_term_table.cpp`'s `term_rows`). The
standing hold gets its row. With the hold off (the default) the table's output is unchanged, so D7's byte identity
holds.

### D8. The probes (P1)

| Probe | Reads | Writes per stretch and unknown |
|---|---|---|
| `share` | the snapshot | each source's share of the applied move, signed |
| `fight` | `share` | the largest positive and the largest negative source, their shares, the net; fight = min(|pos|, |neg|) / max(|net|, 1 mm) |
| `step_taken` | the snapshot | wanted, applied, taken = wanted − applied, and each limit's factor by name: cap, per-knot cap, reversal damping (the fit's D29, per knot), the odometry's LM damping. Today's `take` mixes the cap and the reversal factor; here each is a row of its own |
| `partner_switch` | the snapshot's pair identities, the previous update's | each pair whose counterpart changed: both counterparts, its weight (within one level: patches are rebuilt per level) |
| `pairs` | the snapshot's pair identities | each pair's pull along / side / up, its surfaces, visits, class, support check |
| `term_share` | `share` | `revisit_terms.csv` as today (fit only) |

The first set is the one asked for on 2026-12-01 and 2026-12-02. Further probes are new files (D3).

### D9. The reader's queries (P2, P6, P7, P10)

`tools/term_probes.py <query> <rows or run folders> [options]`. Each query is a file in `tools/probes/queries/` (D3).
The first set:

| Query | Answers |
|---|---|
| `who` | which sources move a range and which hold it, per unknown |
| `fights` | where sources fight in a range |
| `dominates` | the moments a chosen source dominates |
| `taken` | how much the step limits took, where and by which limit |
| `compare A B` (P6) | per source, the share difference; per pair, kept / dropped / new / switched partner. Refused for different recordings or times |
| `course T` (P7) | one moment through the updates and levels: each source's share, the wanted and applied move, and each limit's factor (the reversal damping by name) in order, with the turns of direction marked, so the damping is seen building up and easing off |
| `warn` (P10) | the whole walk ranked by fight, by taken / wanted over the last updates of the finest level, and by back-and-forth (changes of direction per moment across updates); no pass or fail |

### D10. The warnings' known answer and planted fault (P10)

- **Known answer:** the span-fix fit of 2026-12-02 must rank a moment within 147-150 s. The rank is reported, and
  nothing is tuned to reach it.
- **For comparison:** `fit_d29` is read the same way.
- **Planted fault:** a made-up walk with one stuck stretch at a known time must rank it first, and one with one moment
  that goes back and forth must rank that moment first in back-and-forth.
- Both go into `checks/instruments.toml` before the first real use.
- Limits come only by the user's decision on recording 9's reading.

### D11. Ownership and order

*Items 1 and 2 are done. The order of the open work is D25's since 2026-12-12.*

1. **The probe folder, the registry, the row form, the reader with its queries and converters:** verification agent
   (`tools/**`). It shares no code with the producers, so it can judge them.
2. **The revisit fit's probe point, live and rebuilt from saved states, with `term_share` byte-identical:** back-end
   agent.
3. **The known answer on recording 9**, then a stop for the user.
4. **The odometry's snapshot file and the table as the sink's first probe:** noise-budget agent.
5. **The loop closure's and the consistency stage's probe points:** back-end agent.
6. **The stations' probe point:** orchestrator.

Python comes first because the questions came from the fit and a probe file is cheap to change. The C++ stages follow
once the row form and the probes have held on real fits.

## Revision of 2026-12-12: one instrument (D12-D30)

Reviewed twice by Codex on 2026-12-12 (`C:\workspace\probes_p6a\codex\analysis.md`, `review2.md`); the second
review's defects are folded into the decisions below.

**The user's direction after the reviews (same day):** the instrument's first purpose is one run and one map: how the
map was built and where it went wrong. In the GUI it serves the person who made the scan, who is no expert in the
method and cannot fix the code: they see where things went wrong, mark what looks wrong, and send a report that the
developer and an agent use, with the recording, to find the cause quickly. What does not help that person is not
shown in the GUI; it stays on the command line. D26 to D29 hold this; D21 and D25 are rewritten for it; comparing two
results (D15) and the paired experiment (D18) become tools for judging a change, built when a change needs them.

**Codex's third review (`review3.md`) and the user's decisions on it** are folded in as well: the instrument helps
the developer too (the user marks a section of the map, and the cause is read from that run's recorded data without
a new full run, D28); the GUI loads the end result, the final map with every stage applied; the
Analysis menu moves to the result view, asked of a marked section (revised 2026-12-14, D28); and the per-term tool this change was started for stays the
engine under all of it and is built as agreed (D30).

The reasons are in `proposal.md` (Revision of 2026-12-12). The case D12 to D24 were checked against (the report's real case, D26, is the first of its two runs, alone) is the
Livox 4 pair of that day (`C:\Users\User\Downloads\dLidar\experiments\p4a_gap\livox4_turn\run` and `run_after`):

| Event | Value |
|---|---|
| First odometry hand-off more than 1, 5, 10, 20 cm apart | windows 297, 462, 491, 496 |
| Where the difference starts to grow | windows 455 to 462 (0.6 to 5.0 cm); information ratio 0.005 at window 455, 0.002 at window 491 |
| Largest single increase | window 501, +35 cm |
| Largest odometry difference | 1.365 m at the end of window 503 |
| Largest difference of the final maps | 0.435 m at 181.44 s; 91 against 107 accepted loops |
| Window 498 | entering 23.9 cm apart, priors 89 mm/s apart, the change's own advance 2.85 mm/s, jumps 372 / 818 mm/s |

### D12. Four actions on one selection

- **Selection:** the recording, one result or a pair of results of it, the stage (odometry hand-off, final map; later
  the other stages), the windows by their numbers, and for a per-term question the motion and direction. One type in
  the application layer (`ProbeSelection`); the command line parses it, the GUI builds it from a click or a marked
  stretch. Times are accepted and turned into window numbers once, with the windows named in the output.
- **Record** answers what every window did; **Locate** where two runs part and which stretch is unsettled;
  **Explain** which term, and whether the change or the inherited state; **Stress** how much the stretch amplifies.
- Each answer carries its scope (which stage, which windows, from which state) and what it could not measure, by name.
- **One run comes first** (D26): Record, the one-result part of Locate and the observation part of Explain together
  are the report of one run. A pair of results is the selection of the tools that judge a change.

### D13. One place per question (replaces D3's "all probes in Python")

- **C++ owns** every question used in practice: Record, Locate, the per-term table and its readings, the comparison of
  experiment members, the queries the GUI shows. They live in the application layer (physics in the domain, files in
  the infrastructure) behind one registry found by name, and are reached through `dMapper --probe <action> ...` and the
  GUI. Queries work on rows in the row form (D6), whoever produced them.
- **The Python bench** keeps what does not exist in C++: a new question tried on `solve_snapshots.bin` or on saved rows
  (a new file in `tools/probes/`, no build), and the probes and queries of the Python prototype fit
  (`tools/revisit_fit.py`), which leave with that prototype.
- **Promotion:** a bench question that is needed in the GUI or in routine use is ported; the same commit deletes its
  Python file and moves its test fixtures to the C++ test. A test compares the two registries' names and fails on a name
  that exists on both sides.
- **Ported in this change:** `who`, `fights`, `dominates` for the odometry's table (the report's part 4 and the card's
  "why" part call them, D30). They are ported with an explicit quantity, phase, motion and producer: on the table they read the
  projected contribution (D17). The Python `who` reads the applied share and returns nothing on a converted
  `window_terms.csv` (review 2), so the port is not a copy; it is tested on native rows that are not empty, on
  imported share rows, on mixed producers and on a quantity that is not there.
- **Deleted without a port:** `tools/probes/window_pull.py` (it recomputes the C++ table; its check is the C++
  completeness test of D22) and `tools/window_terms.py` (replaced by `dMapper --probe table`).
- **Staying on the bench:** `share` (the coupled share), `fight` (the probe; the C++ `fights` reads its rows),
  `step_taken`, `taken`, `course`, `pairs`, `partner_switch`, `term_share`, and `compare` and `warn`: they compare shares and pair changes and rank fights, limits and reversals
  of the fit, which are other questions than Locate's trajectory events (tasks 3.1 and its spec text stay as they
  are).
- **A name check is not enough.** Two tools can answer one question under two names; D24 lists each overlap with its
  consumers, and a question moves only with its meaning, its fixtures and its consumers in the same commit.
- **Why reversed:** D3 rejected C++ probes because a new probe would need a build and there would be two sets. The GUI
  cannot call Python, so with a GUI use the choice is two sets or C++; the bench keeps the cheap first try.
- **Rejected:** C++ only, no bench (every first try of a question costs a build); a C++ engine with Python bindings
  (build, packaging and lifetime work for a gain not measured); the GUI starting a Python helper (a Python environment
  and a process protocol inside the GUI).

### D14. The record every run writes

- **Files:** `window_record.csv` (one row per window) and `run_manifest.json`, in a diagnostics folder of their own
  per invocation, named with an invocation id (under the output folder; for a replay beside the capture). The folder is
  reserved before the work starts (the GUI chooses its result folder only after processing today, and two replays of
  one parameter name write to the same files). The result folder's own file set stays as it is, so
  `tools/compare_baseline.py`, which compares that set, is not touched.
- **Manifest:** recording identity, time origin, frame, executable commit and build, settings hash, the record's schema
  version, the stage, the expected number of windows, the verdict limits used, and how the run ended (complete,
  cancelled, failed, capture only). A record without a complete manifest is a partial record and is read as one.
- **Row:** window number, first and last timestamp, node count, at rest, accelerometer term on, eligible for the
  weak-window readings; the prepared and the solved first pose, the solved last pose and the handed-on one; the start
  velocity prior, the solved start and end velocity, the handed-on end velocity, the prior minus the carried end
  velocity; the jump (solved start minus prior), the velocity chi-square, the prior's sigma along the weak axis (from
  the full covariance); gyro bias (three components); speed; heading, roll and pitch bend; the solver's information
  ratio and weak axis; iterations, why they stopped, rejected steps, steps not applied, big-jump nodes; the verdict's
  flags; hand-off done or cancelled; map rebuilt. A value a window does not have is empty, with availability kept apart
  from zero. Doubles are written so that they read back exactly.
- **Names:** a reading that `window_features.csv` already has keeps that column name, so Locate reads the record and
  the feature table of an older result by the same names.
- **Not in the record:** the per-term rows, the noise summaries, the remaining step and the LiDAR's weight share (they
  need the table), the weak-axis stiffness and cost profile (three plus 81 cost evaluations per eligible window). These
  are Terms and Deep (D20).
- **Cost rule:** nothing is added inside the Levenberg-Marquardt loop. The row has its own fixed slots, apart from
  the Terms path: the solve's readings are filled in `report_window`, the hand-off and the map rebuild in
  `finish_window`, and the finished row is published as an immutable value **before** the window is announced as done
  (today the progress report comes before the map rebuild and the table's row). Rows are kept in memory and written
  after the stage; the manifest's completion is written last, after the final save, in one step, with the first and
  last window and the count of this invocation; a reader refuses a count that does not match the rows. D23 measures
  the cost.
- **A test control, not a permanent default yet:** until the user has decided on D23's measurement the record is off
  by default and a debug setting switches it on; on a yes it becomes the default and the control is removed.
- **`tools/run_health.py`** reads the record and the log's lines that are not per window (limits, stages, loops,
  warnings). What the record cannot give (stiffness, profile) it reports NOT MEASURED by name. Its reader of the old
  `window diagnostics` lines stays for old logs. The weak-window rule (which windows count) is carried by the record's
  eligibility flag, not re-derived.

- **`run_health.py` does not judge again:** it takes the verdict's flags, the eligibility, the limits and the counts
  from the record and the log, with a denominator per reading. `tools/honesty_report.py` takes the jump and the
  weak-window selection from the same place and keeps its own grouping.

- **For every window, exactly:** the record holds a compact comparison row for every window: its timestamps as
  integers, the handed-on translation, rotation, velocity and bias as doubles that read back exactly, the stop
  reason, the iteration count, validity, and a digest of the solved nodes (an intermediate pose can change the map
  while the hand-off stays). The jump's sigma along the weak axis is taken from the prior's full covariance; the
  diagonal alone overstates it (window 502 of the saved Livox 4 run: 47.96 against a bound of 41.40).
- **One folder per invocation:** the diagnostics folder carries an invocation id, not the parameter file's name.
- **What the later stages did is saved at the end of the run**, in the same folder: the loop edges that were
  applied, with the ranges of their two ends (from `LoopClosureReport`, before it goes out of scope; "kept" in the
  first log lines is not "applied"), each stage's outcome and duration (also skipped and failed), the passage fit's
  outcome per portion. Today these are in the log only, and a result folder does not hold its log.
- **The recording's identity** in the manifest is a content hash of the files the run read, in their order and by
  their role (the LiDAR and IMU pairs `pair_recording_files` selected), never a path.

### D15. Locate

- **Input:** one result, or two results of the same recording (refused otherwise: recording identity, timestamps of
  every window).
- **One result:** the windows ranked by the record's readings and grouped into stretches; this is the report's
  second part and is specified there (D26).
- **Two results, per stage, never mixed:**
  - odometry: the distance between the two handed-on last poses per window; final map: the distance per node at equal
    timestamps (as `tools/trajectory_seams.py`, no fitting of one to the other);
  - the events: the first window with any difference, the first crossings of stated thresholds (descriptive), the
    largest single increase, the peak, the recovery, the longest stretch above a threshold;
  - per window, the incoming difference (the two priors, the two first poses) apart from the response (the two jumps,
    the two hand-offs), so that a response is not read as the gain of a local change;
  - the loop closure's part named: the accepted loops of both logs, and that an early difference of the final maps
    cannot date an odometry fault.
- **Known answer:** the table at the head of this revision, from the saved Livox 4 pair
  (`checks/instruments.toml`); a planted fault in a unit test (two made-up runs that part at a known window, with a
  later, larger difference that must not be named as the start).

- **Results made before the record exists** have no manifest. Their identity is bound by explicit evidence (the
  result's parameters file and log, named on the command line, and node timestamps that are equal node by node).
  The feature table prints nine digits, so 946 of 1,016 window starts of the saved Livox 4 runs differ from their
  node's time by up to 500 ns: each row is matched to exactly one node within the printed precision; an ambiguous
  or missing match is refused. A result without a feature table gives the final-map stage only, with the odometry
  stage reported as not available. A partial result is read and labelled partial; no judgment of a complete run is
  made from it.
- **The one-result ranking** pairs the prior's sigma along the weak axis with the jump's projection on that same
  axis (a jump across the axis scores zero there); without an axis the reading is not measured. The information
  ratio is named by where it comes from (the solver's, or the table's at the result).
- **The known answer keeps values apart:** entering window 498 the hand-offs are 0.2387 m apart and the prepared
  starts 0.2389 m; each is asserted on its own.
- **The command line:** `--probe` is dispatched before the argument-count rules of `src/main.cpp` (today one result
  folder as the only argument would open the GUI, three arguments would start a run); an unknown action or name
  ends the process before any input is opened.

### D16. Captures for a selection, and the capture-only run

- A capture names its windows exactly (`capture_windows = 'w448-w515'`, beside the seconds form; the seconds form keeps
  the windows that start inside the range, so a window that covers the range's first moment is left out).
- `--capture-only` on a CLI run: once the capture is written, the run ends with its own outcome (exit code, log line,
  manifest), without the rest of the odometry, post-processing or saving. An empty range, a failed write or a partial
  capture is an error (today the run goes on after a failed write).
- Cost on Livox 4, from the logs of 2026-12-12: the windows through 515 sum to about 460 s and loading to 70 to 77 s,
  against about 1800 s for the whole run.
- A capture states its format and what its carry holds. A build that reads a capture without a value it needs says so
  for the first window, and an experiment that depends on that value is refused as exact (D18).
- Checkpoints of a run: the light checkpoint of D32 (the record carries the loop's state; the map is rebuilt), replacing the earlier "not until measured as a need" (the user's decision of 2026-12-12).

- **Which windows a range means:** a capture's window form names the solved windows by number; its seconds form
  keeps the windows that start inside the range, as today; a query's range keeps the stretches that overlap it (the
  spec's range requirement). Each output names the windows it took.
- **The outcomes are distinct all the way out:** completed, capture only, cancelled and error are told apart in the
  window loop, `optimize_windows`, the pipeline and the command line's exit code. The loop's stop is a boolean today,
  a discarded solve is recovered from, and a failed capture write is logged and passed over. Tests use spies to show
  that post-processing and the map save did **not** run, for a load failure, a short range and a write failure.
- **Counts are checked:** windows 448 to 515 are 68 solved windows with 68 outcomes; the windows before and after
  that the range reads are context and are not solved (no solve of window 516). The reader checks the counts before
  it indexes; the file's name is unique per range and is never written over.
- **The capture keeps each window's original stop reason** (iteration limit, time limit, converged), which the
  experiment's controls need (D18).

### D17. Explain: what was observed

- For the selection, the per-term table at guess and result (`window_term_table`), in the row form.
- Three quantities, never mixed in one column or one colour:
  1. the **projected contribution** of a source to a motion and direction, `w p / sum(w)` with `w = m^T N_s m` and
     `p = m^T g_s / w` (the table's);
  2. the **coupled share** `N^-1 g_s` (the bench's `share`);
  3. the **motion the solver took** (guess to result, and with Deep the iterations as they were tried and kept).
- A ranking is by contribution, not by raw pull (window 498: a position edge pulls -673 mm with weight 0.26 against
  5391 for the velocity prior).
- Two runs are compared on a common basis only where the projected block and gradient are kept: weights that are
  diagonal in one run's directions cannot be turned into another basis without the cross terms. Where the two travel
  directions differ by more than 10 degrees (window 508: 30 degrees), or the basis is a fallback (less than 1 cm of
  horizontal travel), both are shown in their own axes, the mismatch is flagged and no common ranking is given.
- The contribution's denominator holds only the rows that are in the total; a zero or suppressed pull is named, and
  cancelling contributions are shown as such.
- The answer names what it does not show: opposing terms with a small net (window 503) mark a conflict, not which side
  is wrong.

- **Stiffness beside the pull:** a source's share of the projected stiffness is shown apart from its signed
  contribution. A restraint with no pull is otherwise invisible: in the saved Livox 4 run, window 489, guess,
  stretch along travel, the velocity prior holds 15,939 of 18,374 (87 %) with a pull of zero. "What held it" is
  answered by stiffness, "what pushed it" by contribution; the guess's net direction is set against the change the
  solve made, and a residual at the result does not explain the step already taken. Every source that is in the
  total is mapped (origin, rest, continuity and end ties too); diagnostic rows, damping and totals are not counted.

### D18. Explain: the paired experiment

- **Two codes that can be compared:** the experiment needs two codes that read the same capture completely. Builds
  from different revisions often cannot (2026-12-12: master refuses the candidate's capture format; the candidate reads
  master's but skips its first advance, 2.1 mm/s at window 448). So the two codes are **one revision with the policy
  under test behind a test control**, and its capture holds every value either policy needs, also with the policy off.
  A member whose capture cannot be read is a missing cell and the experiment is incomplete; a member that reads its
  capture but lacks an input is inexact, with the windows it affects named.
- **Members:** a member is an executable, a policy, a settings file, a capture and a label. `dMapper --replay <capture>
  <params> --experiment <folder>` runs one: no time limit, the settings' iteration cap, normal convergence, and it
  writes per window the poses of every node, the handed-on state, the iteration count and why it stopped, with a member
  manifest (executable hash, policy, effective settings, recording, capture digest, windows and node times, how it
  ended). It does not compare with the capture and does not fail on a difference. The strict `--replay` is unchanged.
- **Controls first:** each history's own code reproduces its capture in the strict replay (AA and BB). Then the same
  two cells in experiment mode are compared with those controls. They can differ, because the experiment has no time
  limit and a recorded window may have stopped at it. If they do, the experiment is reported as a clock-free
  counterfactual and no cause is assigned to the recorded runs.
- **The four cells and the signed response:** cells are named code then history: AA, BA, AB, BB. The response is a
  signed quantity in one fixed frame, with a stated tolerance and equal timestamps (a distance hides the sign).
  Reported: the code's effect on each history (BA - AA and BB - AB), the history's effect under each code (AB - AA and
  BB - BA), and the interaction (the difference of the two code effects), each with the first window where it exceeds
  the tolerance.
- **Scope, printed with the result:** it tells a policy's effect from the first captured window on, given these two
  histories. It does not date the original split (on the Livox 4 pair the hand-offs are 1 cm apart at window 297 and
  the prepared starts 0.43 mm apart at window 448), and the history includes the map, so no single carried value is
  singled out. The differences the two histories start with are reported beside the first new response; the start is
  moved earlier when the reading depends on it.
- **Running the members** is orchestration: `tools/run_replay.py --members <list>` through the gate. It pins each
  member's executable and working folder, and checks what ran against what was planned (binary, policy, effective
  settings, recording, capture digest, windows) before any comparison. The comparison is `dMapper --probe experiment
  <member folders>` (C++).
- **Known answers** (made-up responses in the order AA, BA, AB, BB): (0, 1, 2, 3) is a code effect and a history effect
  with no interaction; (0, 1, 2, 1) is a code effect that reverses with the history; (0, 0, 2, 2) follows the history
  only; (0, 0, 0, 0) is no effect; each with its first affected window. On a made-up one-dimensional blind stretch of
  2 s, a start velocity error of +0.01 and -0.01 m/s ends +0.02 and -0.02 m from the unchanged member (0.04 m apart);
  a doubled gain planted in policy B shows in B's cells only. Negative cases: two executables swapped, a cell run
  twice, a capture one code cannot read, a member that did not finish, a window that had stopped at the time limit.
- **Not in this change:** which point matched which cell (stable ids of returns and cells would be needed), and the
  iterations as tried and kept (D20's Deep; deferred, D25).

### D19. Stress: a local screen

- The experiment's machinery with a member family: per code, on one history, the base and the sweep's settings members
  that apply to a capture, one factor at a time: `imu_acceleration_span_s` x 0.95 and x 1.05, the three motion-model
  translation sigmas together x 0.9 and x 1.1. The two decimation members stay with the full-run sweep: a capture's
  points are already reduced.
- **One definition:** `dMapper --probe members <params> <folder>` writes the family's settings files;
  `tools/perturbation_sweep.py` takes its settings members from it. The five effective settings are compared with the
  sweep's present ones on frozen fixtures, after overrides and with the resume fingerprints.
- **Frozen before the run:** the reference, the measure (which distance, on which windows), the windows and the family.
  Lower is better. Reported: the base, every member, the extremes.
- **A member must reach the solve:** that a change arrives is read from the equations (the number of accelerometer
  anchors, the edge weights), not from equal outputs. If a member of the family did not reach the solve, the family was
  not exercised: every member is still reported, and no winner is named.
- **On one code** (the usual case, D29): the screen reports every member and the spread, which says how far the
  stretch moves under changes that mean nothing physically. No better or worse is stated.
- **The rule for two codes:** B is better only if its largest value is below A's smallest, with the whole family exercised and every
  member complete, and the reverse for worse; touching or overlapping ranges are inconclusive; a missing, cancelled or
  timed-out member makes the screen incomplete.
- **Perturbing the captured state** (the carried velocity along the weak axis by its own sigma, then the bias) is a
  separate, labelled experiment, deferred (D25).
- **Scope, printed with every result:** one stretch from one state. It decides which explanation deserves a full test;
  it does not replace the seven-member sweep of full runs where a map decision needs it.
- **Tests of the rule:** five-member sets [10, 14] against [4, 8] mm (B better) and the reverse; touching sets; a
  missing member; a timed-out member; equal outputs with changed weights (still exercised); a member that did not reach
  the solve (no winner); an extreme left out that would reverse the verdict (incomplete).

### D20. One Analysis control

- **Levels:** Summary is the record (D14): on by default once the user has decided on D23's measurement, with its
  test control until then. **Terms**: the per-term rows, the feature table's table readings
  and the noise summaries, for the whole run or a range. **Deep**: for a range only, the solve snapshots (the bench's
  input), the iterations as tried and kept, and the weak-axis stiffness and profile.
- **Settings** (`[lidar_odometry_debug_info]`, outside the settings hash): `probe_terms` and `probe_deep`, each empty
  (off), `'all'` (Terms only) or a range in seconds (`'120-135'`) or windows (`'w448-w515'`); `probe_stages`.
  `log_iteration_convergence` and `log_stage_timing` stay as they are.
- **Old keys** are read as aliases and never written: `log_window_terms = true` is `probe_terms = 'all'`;
  `log_window_noise = true` the same; `log_window_verdict` and `log_window_diagnostics` say in one log line that their
  readings are in the record and that the profile needs `probe_deep` with a range; `probe_snapshot_from_s` / `_to_s` /
  `_stages` become `probe_deep` and `probe_stages`. An old and a new key that disagree stop the load with both named.
- **GUI:** the Analysis menu moves to the result view (D28, the user, 2026-12-14): its odometry options are asked of a
  marked section and filled from the saved rows or a replay from the record; before a run remain the record, the
  stage timing and, until I4 and I5, the options of the later stages, each with its measured cost beside it. Ranges,
  Deep and the stage stay settings keys.
- The per-window log lines of the old switches go; `dMapper --probe` prints a window or a range on request.

- **Existing contracts change with the aliases:** `openspec/specs/processing-pipeline/spec.md` (the old log lines
  and the saved keys) and `openspec/specs/gui-workflow/spec.md` (the Analysis menu's precedence over a loaded file)
  are amended by delta files written at the start of that group and shown to the user before any code. In the GUI
  the Analysis menu decides, as today; the alias rules are the command line's.
- **The loader** translates an alias that is explicitly present and has the right type before it rejects unknown
  keys; aliases are not in the written settings and not in the settings hash. An old key that now starts more work
  (noise only, snapshots) is measured as its own case in D23.
- **Deep's iteration record** is taken in replays only at first, as read-only copies of what the solver tried,
  clamped and kept, with a planted rejected step and a planted final roll-back in its test. It touches the timed
  solver, so it is deferred until an experiment's result asks for it (D25).

### D21. The instrument in the GUI (rewritten twice: the result view)

What the GUI shows and why is D28. The rules that hold for all of it:

- **The existing contract changes first:** `openspec/specs/gui-workflow/spec.md` says today that the result is a run's
  only output, what a pick is and how the trajectory is coloured. Its delta (the result loader, the report file as a
  second output, the mark of a section and its card) is written and shown to the user before the group's code. Picking a
  node stays as it is.
- **Threads:** loading a result, the report and the search for passes run off the main thread on immutable copies; a
  worker's answer that arrives for a result no longer shown is dropped. A run in progress is read only through
  `GuiProgress::read_finished_windows`.
- **Budget:** the instrument's work on the main thread stays below 2 ms per frame on the largest recording at hand (the
  number is confirmed with the user when the delta is shown).
- **Tests** are on the scene's own data, not only on the view-model, and include the process started again with no
  recording cache.
- **Not in the GUI:** the comparison of two results, the paired experiment, Stress, background jobs.

### D22. Completeness (replaces D7b's example)

The standing hold was removed on 2026-12-06, so its row is no longer a case. The test stays and is made whole: every
coefficient of the normal matrix and the right-hand side summed from the table's included sources equals the window
problem's own linearization (`WindowProblem::linearize`) at the same state, before damping, in the same coordinates, on
windows that take every branch: origin fix, both grids with the degeneracy projection, the priors, the weak end
velocity tie, a window at rest with the zero-velocity term, a disabled term, and one source left out on purpose (must
fail and name it). The list of sources the test expects is written independently of the table's visitor, and two
sources with their labels swapped must fail (a total alone still matches). The snapshot file's round trip keeps its
test. `tools/probes/window_pull.py` and its checks in `checks/instruments.toml` are withdrawn only after the user has
seen the list of withdrawn checks.

### D23. Neutrality and cost are measured

- A level is measured on **one Release build** with its test control switched on and off in alternating, repeated
  trials (a table of two builds would mix the build into the result). Checked: every pose, every stop reason and
  iteration count, the guards that apply, the legacy CSV bytes for the same range. Measured: elapsed time, the margin
  to the time limit per window, peak memory, bytes written; once also with the GUI active on a timed run.
- The limits for the overhead are agreed with the user **before** the numbers are looked at. A window at the time limit
  in any trial stops the step. A zero count of windows at the limit alone says nothing about the margin.
- The strict replay switches the time limit off and cannot show a timing effect; it shows the numbers' identity only.
- The record becomes every run's default only on the user's decision after this table; the control stays until then.

### D24. What is removed, and when

A part goes only when its last consumer and its last distinct test have moved, and where a check is withdrawn or an
instrument changes, the user decides before the removal, not after it. A reader of old files may stay without a second
judgment.

| Part | What overlaps | Condition for removal or change |
|---|---|---|
| `tools/probes/window_pull.py` | recomputes the C++ table | D22's test in place; the user has seen the withdrawn checks |
| `tools/window_terms.py` | reads the table | `dMapper --probe table` gives its single-window and range outputs on fixtures |
| Python `who`, `fights`, `dominates` | ported (D13) | in the port's commit, once the C++ queries also read the fit's share rows; fixtures and consumers moved. `fight_rows` / `fight_moments` in `tools/probe_lib.py` stay: the bench's `warn` and the `fight` probe use them |
| `tools/trajectory_seams.py` | Locate's final-map stage | Locate also gives its inside / outside split and the stretch durations; its loader's users (`snapshot_trajectory.py`, `map_quality_lib.py`, `cloud_context.py`) and its callers (`passage_port_check.py`, `run_livox4_gain_comparison.py`, the tests) are moved; the user decides (`CLAUDE.md` names it as the position check) |
| `tools/run_health.py`, `tools/honesty_report.py` | judge again what the C++ verdict judges | they consume the record's flags, eligibility, limits and counts (D14); the old-log reader stays for old logs |
| `tools/perturbation_sweep.py`'s settings members | Stress's family | it takes them from `dMapper --probe members` (D19); the decimation members and the full-run judgment stay with it |
| `tools/convergence_summary.py` | the stop counts | new data uses the native counts; its histogram and top cases stay |
| `tools/compare_window_traces.py`, `tools/trace_*.py` | older trace comparisons | marked as readers of old traces; not ported |
| the per-window log lines of `log_window_diagnostics`, `log_window_verdict`, `log_window_noise` | the record | `run_health.py` gives the same result from the record on fixtures (the first window, a missing eligible value, a ratio printed as 0.450, a bend of 3.0004 degrees, a duplicate, a timeout, a default run); the user decides |
| `window_terms.csv` / `window_features.csv` as written today | the rows and the record | each value is computed once and written in both forms while D7 holds; removal after `tools/step_checks.py`, `perturbation_sweep.py`, `passage_chain.py` and `honesty_report.py` read the new forms; the user decides (the step checks' reference changes) |

### D25. The order (rewritten; replaces D11's items 4 to 6 for the order)

**The first cut.**

1. **The per-term tool's C++ core** (group 8): the completeness test, the rows in the row form, `who`, `fights`,
   `dominates` with stiffness beside the pull, their Python copies removed (D13, D17, D22, D30).
2. **The report of one run, from saved results** (group 9): built on that core, from the command line (D26, D27). No
   run. Real case: the saved Livox 4 run of 2026-12-12, alone. Stop: the report to the user.
3. **The result view in the GUI** (group 10): the loader, the coloured final trajectory, the places, the mark, the
   report saved and opened again, the card of a marked section with what was recorded there (D28), on saved results
   that already hold the tables. The user's look.
4. **What a run saves for it** (group 11): what the later stages did, the recording's hash, the record in every run
   with its measurement and the user's decision (D14, D23).
5. **The later stages' probe points** (group 12, the earlier group 5): the loop closure's and the consistency stage's
   solves in the tool, so that a mark names the stage that moved a wall (P8).

**Then, each on the user's decision:** replay checkpoints measured, and `--probe reproduce` (group 13); the one
settings control (group 14); Stress (group 15); judging a change, with the comparison of two results and the paired
experiment (group 16, which needs the capture-only run of 13.4 and the member replay and runner of 15.1 and 15.2,
whichever group brings them first); the fit's open questions and the stations' probe point (2.3, group 3, group 6); what is deferred
(group 17); the close (group 7).

**Checks per group:** `tools/step_checks.py` in the worktree before the merge and on the main tree after it; its hole
(the per-term table check can pass on files of an earlier run) is closed first, in group 8. The full recording 44
(`tools/end_runs.py --only 44`, about 25 minutes) runs once per group that changes code on a run's path (groups 8, 11,
12, 13, 14), after that group's merge, on the user's go. No group changes a result number.

**Owners:** the application layer's new code, the command line and the GUI are the orchestrator's; `window_term_table`
and `window_solve_snapshot` the noise-budget region's; tests of the window problem's equations the solver region's; the
loop closure's and the consistency stage's probe points the back-end region's; the tools and their tests the
verification region's (`docs/regions/owners.toml`). A group that crosses regions is split into one branch per owner.

### D26. The report of one run

- **One implementation** in the application layer, used by `dMapper --probe report <result>` and by the GUI. Its input
  is one result, with its sources named explicitly (the parameters file; the log where one was kept): the record (D14)
  once it exists; before that the feature table and the per-term table of a result made with the per-term table on.
  The reader takes the result's own pair of tables (a folder can also hold a replay's prefixed tables) and refuses
  rows of mixed invocations; each window is matched to exactly one node within the precision its time was printed
  with. Every part names its source and what is missing.
- **Part 1, the run:** the version, the settings, the recording's identity, how each stage ended and how long it took.
- **Part 2, where:** every window's readings, and the **places to check**. A place comes from evidence that has a
  limit already: a weak run of the readings rule, computed by the loop closure's own function (it bridges one readable
  gap and splits where the axis turns; consecutive windows alone do not give those runs), or windows the verdict
  flags. **Ranked observations** (the first windows of each ranking: the jump along the weak axis against its sigma,
  the velocity chi-square, the bends, the information ratio) are listed apart and are not places by themselves; a
  response next to a place (windows 501 and 502 beside the weak run 482 to 498) is attached to it. The order is fixed
  in writing before any real result is read: the evidence groups, the sort key, the tie-break, what happens when
  places overlap, missing values, and a clean run (no place). How many are displayed never changes which windows
  belong to a place, its boundaries or its id.
- **Part 3, what was measured, in plain words:** sentences that say what a reading shows, with the reading and its
  value, and no more:
  - "fewer features to track movement here" (the information ratio and the weak axis; with a valid direction of
    travel the report adds whether the weak axis lies along it; a jump along it is a separate line);
  - "the scanner rotated at ... degrees per second" (no "fast": no limit exists);
  - "the scanner moved faster than 2.5 m/s" (the verdict's flag; the scanner, not the person's pace);
  - "the estimated gyro correction was above 0.5 degrees per second" (the verdict's flag, in the details);
  - "processing ran out of time for this section" (only where the stop reason is the time limit);
  - "the speed at the start was adjusted by ... against what was carried over" (the value and where the prior came
    from; no "far").
  A sentence whose reading the window lacks is not said, and the report names the reading as not measured. A place
  with none of them is listed with its readings.
- **Part 4, what held and what pushed, where the per-term rows exist for the place:** the per-term tool's own answers
  (D30): `who` and `dominates` by stiffness and by contribution, `fights` for sources that oppose each other, per
  direction, with the sources grouped for reading as LiDAR, gyro and motion edges, accelerometer, carried priors, and
  the opposing sources kept visible inside a group. Without the rows: not recorded.
- **Part 5, what the later stages did:** per window the distance between the odometry's hand-off (the feature table's
  `handed_last_*` where `handoff` is done) and the final trajectory (each chunk's local poses placed by
  `session_poses.mrp`, times as recorder time from the first stamp); the loop edges applied at the place and the
  passage fit's outcome, from what the run saved (D14) or, for an older result, from a log named on the command line,
  labelled as read from the log. It is how far the map was moved, not an error against the truth.
- **Part 6:** what the report could not measure, by name, and its scope: it says where the run was weak and what the
  windows relied on there; it does not say where the true wall is, and a section without a warning is not thereby
  right.
- **Known answers** (made-up results): two competing places come out in the stated order, and with two display
  counts their boundaries and ids are the same; a weak run with one readable gap is one place and two touching runs
  with axes more than 30 degrees apart are two; a clean run has no place; the jump turned across the weak axis, with
  the geometry held, drops the line for the jump along it; a stop reason other than the time limit never gives the
  time sentence; a result without the per-term rows gives parts 1 to 3 and 5 and names part 4 as not recorded.
- **The real case:** the saved Livox 4 run of 2026-12-12 (`...\p4a_gap\livox4_turn\run`), alone. Codex's
  exploratory look (review 3) found the stretch in the existing readings: the five lowest information ratios of the
  run at windows 484 to 490, the weak run 482 to 498 the strongest of 21, the chi-square of windows 499 to 502 among
  the eight largest, the largest hand-off to final distance 1.2726 m at window 495. So the case is no blind test any
  more; it is the check that the report shows these values, where the stretch stands in the fixed order, and the first
  place that overlaps windows 455 to 510 with how much of it. The rule is not adjusted afterwards without the user's
  decision.

### D27. The report as one file to send

- **One file:** `dMapper_report_<version>_<date-time>.json` (nlohmann json), written by `--probe report --out` and by
  the result view's "Save report", in the result's `reports/` subfolder (not among the top-level files that
  `tools/compare_baseline.py` compares), in one step, and read back once to check it.
- **What it holds:** a schema version; the report's parts as data; the effective settings as typed values from an
  allow-list; the build's facts (version, commit, compiler, floating-point mode); the recording's content hash (D14);
  a compact row for **every** window (D14), so that a reproduction can be compared from the first window; for the
  places and the marked stretches the full rows and the per-term rows; the places and the marks with stable ids; the
  person's marks (D28). No points, no cloud.
- **Nothing personal by construction:** only allow-listed fields are written. Paths enter today's outputs through the
  parameters file's `[paths]`, the results JSON's `directory_info`, `session.mjs` and the log's first lines; none of
  them is copied. File names of the recording are left out (the hash identifies it). The person's notes are their own
  text: the outgoing text is shown before saving.
- **After saving** the view names the file, its size, what detail it holds and lacks, and which recording files to
  send with it. Nothing is uploaded.
- **Readers:** the result view opens it; `dMapper --probe report --read <file>` prints it; an agent reads the JSON. A
  file of another schema version is refused with the reason.
- **Size:** measured, with a stated budget. As compact JSON the saved Livox 4 run's features are 6.4 MB, all its
  per-term rows 26 MB, those of windows 455 to 510 alone 1.4 MB. Overlapping marks share their rows; detail left out
  for size is named.

### D28. The result view: mark a section first, the card shows what was recorded

Revised 2026-12-14 with the user: there are no "simple" and "advanced" levels, modes or switch in the UI. The person
marks a section first, at any time, with or without a warning there; the card of a marked section shows everything the
run recorded about it. Someone who never wants the cause never opens the Analysis menu and never starts a replay.

**The Analysis menu belongs to the result view** (the user's idea, 2026-12-14, after the record became every run's
default). Every run writes the window record (I11, on by default since 2026-12-14), and a replay of a section from it
gives that section's windows bit for bit (D32). So what the odometry's diagnostics say about a section (the per-term
table, the window verdicts, the window noise, the window diagnostics, the iteration convergence) need not be chosen
before the run: the Analysis menu in the result view asks for them for a marked section, and they come from the rows
the run saved or from a replay of the section on that request. A replay forces the run's iteration counts, so it
reports "forced" where the run stopped at the iteration or time limit: each window's stop reason (time limit, converged, iteration limit) is taken from the record's
row, and the verdicts and their counts are those of the run; every other reading is the replay's, bit for bit. Nothing
is lost because an option was forgotten, and a run records no more than its record. **Before a run** there remains
only what a replay cannot give: the record itself (the run panel's option, on by default; the GUI takes it from the
app settings, never from the settings file), the stage timing (the run's own clock), and, until I4 and I5 are built,
the options whose evidence lies in the later stages; the per-term table for every window of a run stays a setting for
the command line's work on a whole run (`--probe report`). An app settings file saved on 2026-12-13, when the option
was new and off, keeps the record off until it is switched on; the GUI logs it at the run's start, and such a result
takes the card's "no record" branch.

**After a run, or at any later time,** a click on the result loader opens the end result: the final map with every
stage applied, which is the map that shows the defect. Today "open result" only opens the folder in Explorer, and the
recording's point cache is deleted when the window closes; so the view is built from the saved result alone: the final
cloud (`scan_lio_merged.laz`, in world coordinates, or the chunks with `session_poses.mrp`), the final trajectory, the
window readings, the record and the per-term rows where the run saved them. The run that has just finished is shown
through the same loader. What the saved clouds cover is named (a last chunk can be left out by the save).

**A large result is not loaded whole** (the user, 2026-12-14: a Livox 4 result is slow in a general viewer). The view
first shows an overview of the whole map, thinned by the cloud's shape (below), built once from the saved
cloud and saved with the result, so a result opens fast the second time. Full density is loaded for what the person
works on: a marked section of the trajectory is a time range, and only the output chunks that cover it are read; a
marked spot's passes are the times the walk came near it, found from the trajectory, and only those chunks are read, so
every pass over the spot is loaded, never only the nearest. The overview is built from the saved final cloud at a
result's first opening (the live preview is not used for it: it stops adding points at its own cap) and is saved in a
subfolder of the result; it is made coarser when it would exceed the budget while moving. Full density is loaded
only for the sections marked for analysis (the user, 2026-12-15, after seeing parts of the view vanish at every move,
as in CloudCompare): an option of the result view, on by default, with at most the marked points (5 million) in all;
above them the least recently used section goes, and a single section larger than them is thinned evenly in time. The
overview's own points inside a loaded section give way to it and come back when it goes. Nothing else is loaded at full
density, and nothing is loaded whole in the background.

**The overview is thinned by shape** (the user, 2026-12-15: thin harder on walls and large surfaces, less on small
objects such as rails and toward edges, between a finest and a coarsest grid that are app settings). A uniform grid
spends most of its points on walls and floors, and at a grid where a wall still reads well a rail or an edge is a few
dots. So the grid is chosen place by place, from the cloud's own shape there:

1. *The fine cloud.* The saved cloud is thinned to the finest grid while it is read (each chunk on its own thread,
   then the chunks in order on one grid, as the loader does since 2026-12-15). Everything after works on this fine
   cloud: its density is even (one point a voxel), so a place scanned in two passes does not weigh twice, and it is
   several times smaller than the saved cloud.
2. *A cell and the ball around it.* The cells are the voxels of the coarsest grid. Each cell that holds points is
   judged from all the points of the fine cloud within a ball of 1.5 times the coarsest grid, and at least 3 times
   the finest (0.15 m at the provisional defaults), around the centroid of the cell's own points. A ball, and not the
   cell's own points or a block of cells: a plane cuts a ball in a disc whatever its direction and wherever the
   lattice lies, while it cuts a cube in slivers (the design review's first simulation, 2026-12-15: judged alone, 13
   to 40 % of the cells inside an oblique wall hold too few points, and whole walls on a cell boundary read as rim).
   Around the cell's own points, and not the cell's centre: the surface then passes through the ball's middle, so the
   disc is full and a second surface up to the ball's radius away is seen whole (the second simulation: with the
   ball at the cell's centre a third of the cells of an oblique doubled wall saw one image only). From the ball's
   points, their centroid and the principal axes (the 3 x 3 covariance, as the reflectivity normals' `voxel_normals`
   does), four numbers, and a fifth from its neighbours:
   - the **thickness**: the RMS distance of the points from their best plane (the root of the smallest eigenvalue).
     An absolute length in metres, not a ratio: it is compared with the sensor's noise, and two images of a wall are
     thicker than one;
   - the **share off the plane**: the part of the points farther from that plane than twice the flat limit. The
     thickness alone does not see a few points that stand off a wall (a rail close in front of it) and reads a crease
     as a rough wall (the second simulation: a right-angled crease is only 0.030 to 0.037 m thick in the ball);
   - the **spread**: the root of the middle eigenvalue. A full disc has half the ball's radius, half a disc 0.26 of
     it, a strip or a line less;
   - the **offset**: how far the points' centroid lies, within their plane, from the ball's centre. Zero inside a
     surface, 0.42 of the radius where the surface ends at the centre;
   - the **lift**: how far the ball's centre (the cell's own points) lies off that plane, in metres. A cell of
     outliers off a rough face has a ball that sees only the thin tail of the scatter and reads thin, but it lies off
     the plane (the first test runs, 2026-12-15: a 5 cm rough face's outlier cells 9.1 to 9.5 cm, a clean wall's
     cells at most 3.2 cm, those on a lattice boundary holding a one-sided sample of the noise);
   - the **bend**: the largest angle between its plane's normal and the normals of the neighbouring cells (of the 26)
     that have a plane of their own (filled, centred and at most twice the flat limit thick, below). A crease is a
     change of direction, and nothing measured inside one ball sees it at every noise: a right-angled crease is as
     thin in the ball as a noisy wall (the third simulation: 0.027 to 0.034 m, with 3 to 5 % of its points off the
     plane), while its cells' planes stand 45 degrees off their neighbours'.
3. *Three kinds of cell.* A ball is **filled and centred** when it holds at least 12 points, its spread is at least
   0.3 of the radius and its offset at most 0.2 of it; a cell is **straight** when its bend is at most 15 degrees.
   - **flat, inside its surface:** filled and centred, straight, thin (its thickness at most the flat limit), on
     its plane (its lift at most twice the flat limit) and clean (at most 5 % of its points off the plane). These take the coarsest grid: one point a cell.
   - **rough:** filled and centred, straight, not flat, its thickness at most twice the flat limit and at most 20 %
     of its points off the plane: a rough or noisy wall, a gently curved face, two images of a wall some centimetres
     apart, a cell behind a rail close to its wall. These take the grid halfway (the geometric mean of the two:
     0.05 m at the provisional defaults, today's grid).
   - **detail:** everything else, at the finest grid: a line or a strip (a rail, a cable, a beam's face), a scatter,
     a ball with fewer than 12 points, a crease's cells and those beside it (they are not straight), a column or
     another tightly curved face, and **the rim of a surface**, where the ball is not filled or not centred: the
     border of a wall, of an opening or of a step. So detail is kept toward edges without a search for edges: in a
     band of one to two cells along a border, and over the crease's cells and one to three cells on either side of
     it (how many depends on where the lattice lies).
   What the bend sees, simulated (2026-12-15, 15 degrees): a fold of 90 degrees and one of 135 always (the bend there
   is 25 to 87 degrees); a fold of 150 degrees in about three cells of four; one of 165 degrees not. A clean wall
   bends at most 4 degrees between cells at 1 cm of noise and 5.3 at 2 cm, so noise is not taken for a crease. A face
   curved tighter than about 0.6 m of radius (a column, a pipe) is detail; a wall curved at 2 m is flat.
   The coarsest grid is the strict one: a cell takes it only when nothing in its ball speaks against a single clean
   surface. A mistake between the other two kinds costs a factor of two in the grid, in either direction.
4. *The thinning.* A point of the fine cloud is kept if it is the first of its voxel on its cell's grid, in the
   points' order; the voxels of every grid lie on one lattice from the map's origin, never on a cell's own. The kept
   points stay in time order, and each is a measured point with its own time and reflectivity (no averages). With the
   finest and the coarsest grid equal, the result is the uniform grid's, point for point: that is the known answer of
   the code, and the way to switch the thinning by shape off.

**A doubled wall keeps today's density, down to a gap the flat limit sets.** Two images of a wall are thicker than
one: 8 cm apart their thickness in the ball is about 4 cm, so their cells are rough (or detail) and take the halfway
grid or the finest, never the coarsest. A gap below about 1.7 times the flat limit reads as one wall and goes to
the coarsest grid, where one point a voxel survives and the doubling mostly does not show (simulated with a limit of
0.03 m and 1 cm of noise: gaps of 3 and 4 cm all flat, 5 cm 11 to 22 % of the cells, 6 cm and more none); the uniform
0.05 m of today hides gaps below about 5 cm in the same way. In the same way a rail nearer to a wall than about twice
the flat limit cannot be told from the wall (simulated: told at 0.10 m, lost at 0.06 m). So the flat limit is set as low as the measured thickness of clean walls allows,
and the gap it hides is measured and stated with the result; the full density of a marked section shows every gap.

**The cap with two grids.** Above the points drawn while moving, the grids are raised from the fine end: the finest
grid in use grows by 1.25 a step, and a kind is taken along once that grid reaches its own, first the rough cells'
halfway grid, then the coarsest; beyond the coarsest the whole cloud goes on by 1.25 a step (the even thinning of
2026-12-15). So the details give way first and step by step, the rough cells (where a doubling shows) keep their grid
as long as the details are finer, and no part of the walk is ever dropped. The view names the grids used whenever
they are not the two asked for. Each step thins the fine cloud again, never the points an earlier step kept: grids
1.25 apart do not nest, so thinning what is left would not give the coarser grid's points (master review).

**Its constants come from measurement, and the two grids from the user's look.** The flat limit starts at 0.03 m and
is set, before any look, from the thickness of the balls on the reference results (the bulk of the walls: the
sensor's noise and what the registration leaves), as low as that allows; it becomes a setting only if the two sensors
need different values. A wall reads about 1.5 times its noise thick on the fine cloud (one point a voxel favours
the tails), so a limit of 0.03 m is used up at 2 cm of noise (simulated: all cells flat at 1 and 1.5 cm, 21 % rough
at 2 cm). The other numbers (12 points, 0.3 and 0.2 of the radius, 5 and 20 % off the plane, 15 degrees, a lift of twice the flat
limit) follow from the disc's geometry and the simulations and the first test runs of 2026-12-15 (an offset limit of
0.25 left cells 3 cm inside a plate's border flat; 0.2 makes the band half a cell), and are held by the made-up cases
below; a sparse ball (under about 40 points)
fails the offset by chance in a few cases of a hundred and is then detail, which costs points and hides nothing. The two grids start at 0.025 m and 0.10 m, provisionally, and **the look of
the walls is the open question**: the inside of a clean wall would be on 0.10 m, the grid the user found too thin as
a uniform one (2026-12-15), with the details four times finer than that. Whether that reads better or the walls must
stay at 0.05 m is theirs to see, in the view, where both grids are settings; they get the points shown, the opening
time and the memory for the pairs 2.5/5, 2.5/7.5, 2.5/10 and 5/10 cm beside the uniform 5 cm.

**What it costs.** The saved cloud is read at the finest grid instead of 0.05 m: for the Livox 4 result an estimated
8 to 11 M points held and hashed instead of 2.74 M (from its counts at 0.10 and 0.05 m), which at the loader's
measured 120 bytes a point while reading is 1.0 to 1.3 GB at the peak, and an estimated 16 to 22 s (the time is
mostly the files' decoding). The balls take one pass over the cells (about a million for that result, some hundred
points each), in parallel, each cell on its own, and need the fine cloud ordered by cell (an index of its 8 to
11 M points, whose memory is part of what is measured). All of it once per result, since the overview is saved. Measured on
the three reference results before it is built on; a first opening of the Livox 4 result above 30 s or 1.5 GB (today
14.3 s and 0.33 GB on the uniform 0.05 m) goes to the user with its numbers. The result does not depend on the number
of threads. The logic has no file (`src/application/overview_thinning.{h,cpp}`; the cells' work goes through the
`ParallelExecutor` port), the loader calls it after the chunks are on one grid, and the saved overview holds the two
grids, the cap and the constants it was built with: another value builds it again from the saved cloud, once.

**Known answers, on made-up clouds,** each with 1 cm of noise unless it says otherwise:
- a wall larger than the cloud's box, in 50 directions and at 50 places against the lattice (through cell centres,
  on cell boundaries, through corners): every cell that holds points is flat inside and keeps exactly one point (so
  a pattern of fine patches inside a wall fails the test);
- a plate: the coarsest grid inside, the finest in a band along its border between half a cell and two cells wide,
  whatever the plate's place against the lattice;
- a rail 0.3 m in front of a wall: the rail on the finest grid; 0.1 m in front: no cell of the rail on the
  coarsest; and the nearest distance at which it is still told from the wall is measured and written down;
- two plates meeting at a right angle, and at 135 degrees, along the lattice and oblique to it: the crease's own
  cells and those within a cell of it on the finest grid, the cells from four cells away on the coarsest; a wall
  with 2 cm of noise: no cell on the finest (the bend does not take noise for a crease); a column of 0.3 m radius:
  mostly on the finest; a wall curved at 2 m: on the coarsest inside;
- a face with 5 cm of roughness: not on the coarsest;
- two plates 8 cm apart (a doubled wall), axis-aligned and oblique: no cell on the coarsest; and the widest gap that still reads as one wall is
  measured and written down;
- equal grids: the uniform thinning, point for point;
- over the cap: the grids raised in the order above, the grids used named, the walk's end as dense as its start;
- the serial executor and the parallel one give the same points (and the loader's own test with the chunks in
  parallel).

**Not known, and said so:** natural rock is rough at the size of a ball, so in a cave few cells may be flat inside;
then almost everything is rough or detail, the cap sets the grid from the fine end, and the overview is an even grid
no coarser than the halfway one where it fits, which is no worse than today. The share of each kind is logged per
result, so the first cave scan shows it. Two neighbouring cells on different grids can keep two points closer
together than either grid at their border; the look decides whether that line shows.

**Not taken:** the saved clouds' own `mark` and `incidence_deg` (the reflectivity normals): only in results saved with
that option, at another scale, and they know no rim, so the view would depend on an output option. Normals from each
point's neighbours over the saved cloud: 56 M neighbourhoods at every first opening, where cells on the fine cloud
cost a fraction. Dropping points at random or by density: it leaves no even spacing on a wall.

**Moving the view over a large cloud stays smooth, and nothing in it vanishes.** The points stay on the graphics
card once uploaded (as the renderer does today), and every frame draws everything shown: the overview (at most 5
million points) and the marked sections (at most 5 million more), whether the camera moves or not. Bounding what is
shown, not what is drawn while moving, keeps the frame time: no layers, no wait before full detail, no spatial tree.
Rejected (the user, 2026-12-15): a whole result loaded in the background, drawn while moving in 16 layers in time order
as far as the budget allows and whole after a wait. It was built (task 10.2b) and its measurements are kept below, but
parts of the view vanished at every move, as in CloudCompare.

**While marked sections are loaded the overview is thinned harder** (the user, 2026-12-15: option 2 of the 10 M
measurement below, with its estimate taken from the camera close to the section). Each overview point carries on how
many of seven raised grids it is still kept (`coarser_levels`: the finest grid times 1.5^l, 3.75 cm to 43 cm, nested,
one point per voxel; the grids rise from the fine end as the cap raises them, so lines and small objects thin first and
the inside of flat surfaces last). Each chunk is uploaded in the order of that level, so a level is the start of its
buffer and choosing one costs nothing. The view draws the first level at which the overview and the sections stay
within the points that draw in 33 ms at the point size (`points_within_frame`: 6.6 M at 1.4 px, 5.9 M at 4 and 6 px,
the worse of the two cameras with a 4.5 M section on Livox 4), the coarsest when none does; without sections the
overview is whole. The level changes only when a section is loaded or dropped or the point size changes, never while
the camera moves. Measured close to the section (95 % of frames): the overview whole 45.4 / 46.5 / 43.7 ms at 1.4 / 4 /
6 px, at the coarsest level 23.6 / 25.2 / 26.3 ms; at level 2 (1.6 M) 34.0 ms at 4 px. The levels cost 2.1 s at
opening on Livox 4 (2.2 -> 4.2 s); storing them in the saved overview would take that back.

**The limits, measured first and approved by the user (2026-12-14),** on the reference machine (this workstation:
integrated graphics, 1920 x 1080, the default point size). The values behind them are app settings, so that a stronger
machine can draw more (the user, 2026-12-14):

| Limit | Setting (default) | Measured |
|---|---|---|
| Every frame, moving or not, 95 % within 33 ms | the overview's points (5 million) and the marked points (5 million) | at 5 M in time order 11.7-26.2 ms for 95 % of the frames at 1.4 to 6 px (10.2b); 10 M drawn whole (10.2b, 2026-12-15, with the step checks running beside it): 95 % of the frames 29.2-30.8 ms at 1.4 px, 31.4-46.6 ms at 4 px, 40.0-71.0 ms at 6 px (the two paths), so above the limit at 4 and 6 px; close to a section the overview whole was over it at every size (45.4 ms at 1.4 px), hence the overview thinned harder while sections are loaded (above; the user, 2026-12-15) |
| Full density for marked sections, an option (on) | marked points (5 million in all; least recently used section first, a larger section thinned evenly) | 5 M points: about 0.12 GB in memory and as much on the graphics card |
| The overview's grids, by shape (above): large flat surfaces toward the coarsest, lines, small objects, creases and rims at the finest; above the points drawn while moving, coarser in the cap's order, never a part of the walk dropped (master review 2026-12-15) | the overview's finest grid and its coarsest grid (0.025 m and 0.10 m; the user's look on the Livox 4 result, 2026-12-15: kept) | on the uniform 0.05 m: 2.74 M points for the Livox 4 result, 1.62 M for the full L2 one (at 0.10 m: 0.93 M and 0.46 M); by shape at 0.025 / 0.10 m (10.2a): 4.89 M and 3.00 M, the first opening 25.1 s and 1.24 GB, 12.8 s and 0.78 GB (the even 0.05 m: 14.0 s and 0.52 GB, 7.0 s and 0.36 GB); on Livox 4 23 % of the cells flat, 3 % rough, 74 % detail |
| Full density of a marked trajectory section within 6 s | | 2.0-2.2 s a chunk file on one thread, the file cache warm; a section covers one or two |

Measured in 10.2b (2026-12-15): the opening with a saved overview 2.93 s for the full L2 result and 2.23 s for the
Livox 4 one (estimated under 2 s; the overview file read in one block, the rest the trajectory and the record; 0.38 s
for 44_short), the first opening 12.7 s / 0.55 GB and 25.7 s / 0.83 GB; 16 layers at larger point sizes on the Livox 4
result, 95 % of the frames at 5 M points 11.7-13.9 ms at 1.4 px, 15.7-18.2 ms at 4 px, 17.7-26.2 ms at 6 px, the
largest full frame of 56 M points 110, 209 and 297 ms (with the 0.1 s wait 0.40 s at 6 px, at the limit). Not
measured yet: the first opening of an older large result, which reads the whole cloud once
(38 s on one thread for 56 M points; with the chunk files read in parallel measured 2026-12-15: 14.3 s and 0.33 GB for the Livox 4 result, 7.2 s for the full L2 one, the same points as on one thread); a marked spot's several passes (the same
parallel reading); another machine or screen; a cold file cache; the thinning by
shape is measured (10.2a, the row above; the filled balls' thickness 8 to 41 mm between the 10th and the 90th
percentile on Livox 4, so the flat limit stays 0.03 m). The
look of the thinned cloud, still and while moving, is the user's judgment.

**What the view shows without a mark:**

1. **The final trajectory coloured by trouble** (the verdict's good, warning, bad). A place to check on a green
   section has its own marker: green is no promise that the map is right there.
2. **Places to check:** the report's places (D26) as a list in plain words. A click moves the view there and opens
   its card (below).

**Mark a section,** in a mark mode, in one of two ways, each with a symptom from a short list (pose error, doubled
wall, bent passage, blurred or missing surface, other) and a note; it can be undone, and the view confirms that it was
saved. A mark is the person's observation: pose errors and doubled walls are not always flagged on the trajectory, so a
mark needs no warning from the readings, and "no automatic warning here" is kept with it.
- **A spot on the map** (a doubled wall): a click on a visible point of the cloud (the hit comes from the rendered
  depth or point id, not from the node picking, and respects hidden layers and the point size). The marked section is
  every pass over the spot: the returns inside the marked region, read from the saved cloud's point times and grouped
  into passes, with their times and windows; the person can widen the region to take in both images of a doubled
  wall. Until that search has run, the path sections that passed nearby are offered under that name (a scanner behind
  a wall is near it without seeing it). The mark is kept when the search fails.
- **A section of the trajectory** (a jump, a bend): picked on the trajectory from one node to another; its windows are
  the section's.

**The card of a marked section (or of a place) holds everything recorded about it, the history of the map there,** in
the order the stages worked, for the section's windows:
- **What was recorded:** the Analysis options of that run, each with what it recorded; an option that was off is named
  as not recorded, never left blank.
- **The odometry:** each window's solve (iterations, why it stopped, the readings, the verdicts), its pose after the
  odometry and what it handed on.
- **The loop closure:** the loop edges touching the section, applied or not and why, and each node's correction.
- **Consistency, the passage fit and any later stage that ran:** what each moved there.
- **The final pose** (the one the map is drawn from) and the distance from the odometry's pose to it, stage by stage:
  which stage put this wall where it is.
- **Why: what held the windows, what pushed them, what fought** (the per-term tool's answers, D30: stiffness beside
  pull, P5's signed unknowns). Filled at once when the run saved the per-term rows. Otherwise, from the record (every
  run since 2026-12-14), this part is one line, "see why in this section: replay it", with its time (about 1-2 min a
  pass), and the replay (D32: the section's windows from the record with the per-term table on, the iteration counts
  forced, so the rows are bit for bit those of the run whose map is shown) starts only on that click; the Analysis
  menu's other odometry options for the section are filled by the same replay. A result without a record (made
  before, or with the record switched off) names the setting a later run needs.

The later stages' parts need what a run saves of them (I4, group 11) and their probe points (I5, group 12); until those
are built the card shows the odometry and the final pose and names the later stages as not recorded.

**A mark belongs to its result,** and everything found on it is saved with the result, in its own folder, so that it
is there when the result is opened again, by the person or in a session with Claude, without a rerun. A mark is stored
with the result's id and the digest of its final trajectory, its kind (spot or trajectory section), its position and
radius in the map's frame or its first and last node, the view it was made from, the symptom and note, every pass with
its windows, nodes and their final poses, the spot's offset in each pass's own frame, and the later stages' corrections
there; a replay made from it is kept with it. The same recording can give other final surfaces: on another result a
mark is shown as text and never drawn.

**The command line is for the developer and the agent:** `dMapper --probe report | table | who | fights | dominates |
reproduce | members | stress | locate | experiment` and the bench. The result view uses `report` and the three queries
through the same code.

### D29. Trying a fix: from a report to its stretch

The cause is read from the report first (D26 to D28): that needs no run. A re-run is needed only to try a fix on the
stretch.

- **Replay checkpoints** (the run saves its state at intervals, so that any stretch is replayed at once) are measured
  before they are decided: the size and the write time of the state at several points of one run. One capture at
  window 367 of Livox 4 is 600 MB, most of it the map. The numbers go to the user.
- **`dMapper --probe reproduce <report> <recording> <output> --place <id> | --mark <id>`** checks the recording's
  content hash, takes the report's effective settings and keeps its own overrides apart (the report's capture range
  is replaced, not inherited), names every build fact that differs, reserves the recording's cache for itself, and
  makes a capture-only run (D16) to the chosen stretch. It never picks a place by itself where a mark exists. A mark
  late in the walk costs almost the whole odometry.
- **What was reproduced is said exactly.** The reproduction's windows are compared with the report's rows from the
  first window, at full precision (an older report: "consistent at the saved precision"). "Odometry reproduced" is
  one statement; "the reported map reproduced" is another and needs the later stages too (`--full`), because a mark
  sits on the final map (the saved Livox 4 run's later stages move it by up to 1.27 m). A difference is reported with
  its first window and size. A run depends on timing where windows stop at the time limit, and on the machine's
  threads only through that.
- **From there:** the strict replay of the capture (it verifies the new capture, not the person's run); the detail is
  collected in the replay, not over the whole prefix; a candidate fix is replayed in seconds before any full run.

### D30. The per-term tool is the engine, and it is built as agreed

The change was started for the per-term tool (goals P1 to P10). Everything above is a use of it, and none of it is a
second computation:

- **One code path:** the report's part 4, the card's "why" part and the command line's `who`, `fights`, `dominates` and
  `table` are the same queries on the same rows in the row form (D6), with the ranges of D5 and the signed unknowns
  of P5.
- **Its open C++ work comes first** (group 8), before the report is built on it.
- **Working rule:** every analysis in this work is done with the tool. A question it cannot answer becomes a probe or
  a query of it, not a script that is thrown away. Every stop to the user states the tool's condition: what is built,
  on which case it was used, what is open.

| Goal | Served by, after this plan | State |
|---|---|---|
| P1 any question is a plug-in | the Python registry; the C++ registry of `--probe` | Python built (1.2); C++ in group 8 |
| P2 the reader's questions plug in | the queries, by name, on both sides, no name twice | Python built (1.6); `who`, `fights`, `dominates` move to C++ in group 8 |
| P3 no new run to ask | the report and the result view on a saved result; the bench on the snapshot file | snapshot file built (4.2, 4.3); report in group 9; the fit's saved runs open (2.3); checkpoints measured in group 13 |
| P4 any range, any resolution | one window, a place, a mark's passes, the whole walk | grouping built (1.3); selection in C++ in group 8 |
| P5 every unknown, signed | the rows' unknowns, the two velocities among them | row form built (1.1); C++ rows in group 8 |
| P6 two runs side by side | the bench's `compare` for the fit; `--probe locate` for two results | bench built; `locate` when a change is judged (group 16) |
| P7 a moment through time | the bench's `course` for the fit; the iteration record | bench built; the questions on recording 9 open (3.1, 3.2); iteration record deferred (group 17) |
| P8 every stage | the odometry's table; the loop closure's and the consistency stage's solves; the stations | odometry built; loop closure and consistency in group 12; stations open (group 6) |
| P9 one form, one reader | the row form from every producer; the report file | built for Python; C++ in groups 8 and 9 |
| P10 from looking to warning, learning data | the places to check and the ranked observations; the bench's `warn` for the fit; the rows kept | `warn` built; places in group 9; the rows are kept with every result that has the option on |

### D31. Cause tracing: a replay with one change, against a clock-free base (decision of 2026-12-12)

- **The goal (the user):** flexibility without overcomplicating, and tracing what changed what in a run. The parts
  before this one show what was present in a window; they do not say that one thing caused another, and a run cannot
  be prepared for every question. A replay repeats a section exactly, so a difference after one change is caused by
  that change and nothing else. The watch list (conditions at a run's start that record more) was weighed and
  dropped: it helps only with questions known before the run.
- **Scope, agreed:** the odometry first (the later stages after); agents first (the GUI later); checkpoints switched
  on per run (D32); two kinds of change only: one setting, or one term scaled.
- **The command:** `dMapper --replay <capture> <params> [--clock-free] [--set <key>=<value> | --term-scale
  <source>=<k>] [--out <folder>]`, dispatched before the argument-count rules as `--probe` is (today any option after
  `--replay` falls through to the GUI, `src/main.cpp`). One change per replay; a list of changes is a list of replays.
  An unknown option, a malformed value or two changes: exit 2 before anything is opened.
- **Clock-free:** a replay with other settings runs today with the per-window time limit on (`run_lm_iterations`,
  `src/application/run_odometry.cpp`), so its result depends on the machine's load. `--clock-free` ends the iterations
  only by the count of the settings or by convergence, never by time; a replay with `--set` or `--term-scale` is
  always clock-free, and so is its base: the same capture and settings without the change. The diff is taken between
  those two, never against the capture's time-limited outcomes. How far the clock-free base lies from the capture is
  printed as a control (it is the time limit's share in the run). The same mode is Stress's member replay (D19,
  15.1); it is built once, here.
- **The reach of a setting:** a key read before the window loop (the IMU's scale and filters, the AHRS gain, the
  start-up bias) changes the settings hash and nothing in a window replay; a key whose effect is already in the
  captured state (the map's resolution, decimation, the window cut) mixes old and new. A table in the code gives
  every key of the TOML its reach: replayable, mixed, needs a full run, later stage, no effect on the odometry. A key
  that is not replayable is refused by name with its reach (exit 1), so an agent never reads "no effect" where the
  replay could not show one. A test fails when a key has no entry.
- **Term scale:** `--term-scale <source>=<k>`, the source named as the per-term table names it (`ndt_indoor`,
  `velocity_prior`, ...), k >= 0; k = 0 switches it off, k = 1 is the base, bit for bit. The weights are scaled where
  they are made, in the window's noise model (`build_window_noise_model`), so the solve, the per-term table and the
  weak-axis reading all see the scaled term. A window that the change leaves undetermined (the origin fix or both
  NDT grids off, the only prior of a weak window off) is an outcome, reported as undetermined with its window, not a
  number.
- **Naming:** a changed replay's run is named `<capture>/<params>/<change>` (`.../set:lm_factor_initial=10`,
  `.../scale:velocity_prior=0`) in its rows and files, so two replays are never mixed by the per-term tool.
- **The diff:** `dMapper --probe diff <base> <changed>` over the two replays' outputs (each replay writes its windows'
  final poses beside its per-term rows): the first window that differs, at exact equality; per window the move of the
  position and the heading, split into what came in (the prepared start, D15) and the window's own response; per
  source the change of stiffness and contribution where the directions agree (8.6's comparison). The size of a move
  is read against the section's spread under meaningless changes (Stress, D19), which the diff does not supply.
- **The map:** a window replay ends at its range, and `--from-snapshot` refuses other odometry settings, so the final
  map after a change is not a matter of minutes: it needs the replay to run from a checkpoint to the end of the
  odometry and then the later stages (D32). Version 1 answers on the odometry only, and says so.
- **The loop closure:** `--replay-loop-closure` with other loop settings, or with rejected tries, is already cause
  tracing for loop edges; the docs name it so. No new code for it here.

### D32. Light checkpoints: the carry per window, the map rebuilt (decision of 2026-12-12)

- A capture is heavy because it holds the NDT maps and the points (73 MB for 21 windows of one recording, about 600 MB
  in the middle of a long run). The map is a deterministic function of the windows' cached points, their final poses
  and the settings; the window loop's carry (`WindowLoopCarry`) is small.
- **The checkpoint is the record:** the per-window record of D14 (11.3) carries, exactly, everything the loop hands
  from window to window, with each window's final poses and iteration count. A replay from any window rebuilds the
  map from the recording's cache by adding the earlier windows at their final poses, without solving them, and
  starts from the carry. No separate checkpoint file.
- Known answer: the map and the carry rebuilt at the start of the guard captures' ranges equal the captures' own, bit
  for bit. The cost (record size, write time, rebuild time; the rebuild needs the recording's `cache/`) is measured on
  one run, and whether the record is on by default stays the user's decision (11.7).
- With it a replay can run to any later window, also to the end of the odometry, and then the later stages: the map
  question of D31.

### D33. Order and what cause tracing makes thinner (decision of 2026-12-12)

- **Order:** group 9 (the report's "where" as text and CSV) → group 18 (cause tracing) → group 19 (light checkpoints
  with the record) → group 10 (the result view) → group 12 (the later stages' probe points) → the rest on the user's
  decision.
- **Moved to the result view (group 10):** the plain-words sentences (9.3) and the one file to send (D27, from 9.5):
  they serve a person sending a report; an agent reads the text and the CSV.
- **Thinner:** Stress (group 15) is a list of `--set` replays with a spread on top; its member replay is 18.2.
  `--probe locate` (16.1) is 18.6's diff on two full results. The paired experiment (16.2) waits in group 17. The
  checkpoint measurement (13.1, 13.2) is replaced by group 19; 13.3 and 13.4 stay as the path without a record; 13.5
  `reproduce` waits for the report file. The settings control (group 14) waits until after group 10: it rewrites the
  golden files and hashes, which 19.1 also does; that is done once.
- The record of group 11 is built in group 19 (11.3, 11.6, 11.7 there); 11.1, 11.2, 11.4, 11.8 stay in group 11.

### D34. The places to check: the order, fixed before any real result is read (task 9.2)

Input: one result's feature table (`window_features.csv`) and the run's own settings file. Every rule below reads only
those; nothing is tuned on a real result.

- **The evidence (a place comes only from evidence that already has a limit):**
  - **E1, a weak run:** the runs of the loop closure's own calculation (`loop_odometry_step_information` in
    `src/application/loop_closure.cpp`, called with no segments), with the rule from the run's settings
    (`loop_closure_odometry_weak_ratio`, `_axis_tolerance_deg`, `_accelerometer_error_mps2`). A window is weak below
    the ratio; a run bridges one readable window that is not weak and ends where the weak axis turns by more than the
    tolerance. The readings come from the table: `information_ratio`, `weak_axis_*`, `at_rest`, `result_move_*` (the
    solved last minus first node, as `placed_move`), `duration_s`.
  - **Which readings:** the loop closure reads the solver's own LiDAR information at its last iteration
    (`window_readings`, `src/domain/window.h`); the feature table's `information_ratio` and `weak_axis_*` are the
    per-term table's at the result (`src/infrastructure/window_term_csv.cpp`), a related but not the same matrix. So
    the report takes the solver's readings where the result holds them (`odometry_snapshot.bin`,
    `loop_closure_capture.bin`; later the record, D14), and its weak runs are then exactly the loop closure's.
    Without them it takes the table's and says so on the place ("weak run from the table's readings; the loop
    closure's own may differ"). The saved Livox 4 run holds neither file: its places will carry that label.
  - **E2, a flagged window:** any of the verdict's four flags `TRIGGER` (`verdict_bent_severely`, `verdict_bent`,
    `verdict_fast`, `verdict_bias_high`), with the limits the run logged.
  - **E3, a window stopped by the time limit:** `stop` is `time limit` (its limit is the run's
    `real_time_threshold_seconds`).
- **From evidence to places:**
  - Each weak run is one place, its windows from its first to its last (bridged windows included).
  - Windows of E2 or E3 that are consecutive, or apart by one window without them, form one flag place.
  - A flag place that overlaps a weak run, or touches it (no window between), is merged into it: the place keeps the
    weak run's kind and takes the union of the windows. Two weak runs are never merged (the calculation split them).
    The windows of a weak run are its own: a flag group is cut where weak runs lie, and each piece outside every run
    merges into the run it touches (the run before it first), else it is a flag place; so no two places share a window
    (the master review of 2026-12-13: two touching runs and a flag between them, or a bridged group across a gap).
  - Nothing else changes a place's windows: not the rankings below, not the display count.
- **The order (most suspect first), in three groups:**
  1. places that hold a window bent severely (heading, roll or pitch more than 10 degrees against the gyro);
  2. the other weak runs;
  3. the other flag places.
  Within group 1 and group 3: more flagged windows first, then the largest bend. Within group 2: the run's sigma along
  its axis first (`sigma_m` of the same calculation: how far the run's placement is uncertain, in metres, the number
  the loop closure itself uses). Ties: the earlier first window first.
- **Ids:** a place's id is `P<first window>-<last window>` (for example `P482-498`). It depends only on the place's
  windows, so the same result always gives the same ids, whatever the display count or the order.
- **The ranked observations (listed apart, not places):** the first five windows of each of four rankings:
  - the jump along the weak axis against its sigma: |(solved start velocity - prior) . axis| / sigma along the axis,
    the sigma from the prior's per-axis sigmas (`prepared_velocity_prior_sigma_*`), labelled "from the diagonal"
    until the record carries the full covariance (D14; the diagonal overstates it); a window at rest or without an
    axis is not ranked;
  - the velocity chi-square (`velocity_chi2`), largest first;
  - the largest bend of heading, roll and pitch, largest first;
  - the information ratio, smallest first, readable windows only.
  Each observation names the place it lies in, or the place it follows within five windows (a response next to a
  place, like the windows just after a weak run, is attached to it), or "no place".
- **Missing values:** a window without readable readings is never weak (the calculation's own rule) and is not
  ranked; a flag `NOT MEASURED` is not a flag. The report gives the coverage: readable windows N of M, each flag
  measured N of M, each ranking over how many windows.
- **A clean run:** no place. The report says "no place to check: weak runs 0, flagged windows 0, windows stopped by
  the time limit 0", lists the ranked observations as such, and keeps the scope line: a run without a place is not
  thereby right.
- **Frozen on 2026-12-12** (the user left the five choices to the orchestrator):
  - a severe bend ranks first: more than 10 degrees of heading turns every later wall, by metres over tens of metres;
  - the time limit is evidence (E3): a window cut short by the clock is both under-solved and timing-dependent;
  - flag places bridge one window, as the weak runs do, so one quiet window does not split one event in two;
  - a response is attached within five windows after a place (about two seconds of walking: the carried velocity
    and bias settle within that);
  - five per ranking, for display only (membership and ids never depend on it).

### D35. Marking a spot of the cloud, undo, and what a mark says about its neighbourhood (task 10.4, 2026-12-16)

What 10.4 still owes after the trajectory way (right-click menu on a node: a place, a section): the cloud-point way,
undo, the confirmation, "no automatic warning here", and the path sections that passed nearby. Decided here; the
trajectory way, the boxes, the symptom choice and the saving (`places_to_check.json`) stay as built. In the result view
only: during a run (the live preview) nothing is marked, as today.

**A spot is a place of the same list.** A right click without a drag on the cloud opens the menu with "Mark this spot"
when no trajectory node is within 10 px (a node keeps the priority it has today; with the toolbar's Trajectory off no
node is hit, so a spot under a dense trajectory is marked with the trajectory hidden) and a drawn point is hit. While
a section is started the menu also offers "Cancel the section"; "Start a section here" and "End the section here" stay
node-only. The mark is a place like the others (one box, one ring, one card, one file), a third kind beside a node
place and a section: it holds the point's position (map coordinates, as drawn) and its time on the recording's clock
(`Session::start_s + CloudPoint::time_s`; the point's time is a float from the first node, about 0.5 ms apart at two
hours, enough to find its window). Its ring is drawn at the spot. Its windows (`first_window = last_window`) are the
window whose nodes span the point's time: the one that measured it, so on a doubled wall the click says which copy.
The file keeps schema 1 and gains an optional `spot: [x, y, z]` (and `passes`, below); an older build reads such a
place as an added place at its time and, if it saves the list, drops the spot's position (a schema change would make
every older build refuse the whole list, so the loss on an old build's save is the smaller harm).

**Which point is hit.** `pick_point` (`picking.{h,cpp}`, beside `pick_node`, in `lo_gui_view_model`, without OpenGL),
given the scene, the overview level drawn now (the App passes it: the level is chosen from its own buffers) and the
toolbar's Cloud: of the points drawn in this frame (shown sessions; the overview's points with `coarser >= level`,
the ones inside a loaded section are already out of the chunks; every loaded section's points), those whose pixel lies
within the drawn square (half the point size) plus 2 px of the cursor; of them the one nearest the camera (clip depth),
ties to the one nearest the cursor. A point cloud has no surfaces, so "nearest within the radius" stands for the depth
buffer; a stray return in front of a wall wins over the wall: the ring then shows the spot taken, and undo takes it
back. Not the depth buffer itself: the CPU pick is tested without a window, gives the point's time and position, and
costs nothing per frame. One pass over the drawn points on a click, timed first with `render_bench` on the largest
result at hand (Livox 4: 5 M overview points and a full section limit); budget 100 ms a click; if it is slower, each
chunk's bounding box (kept beside the chunk when it is built) is tested first.

**The passes near a spot, and its full density** (D28: every pass over the spot is loaded, never only the nearest).
The spot's passes are the parts of the walk whose nodes come within `spot_near_m` (an app setting, 10 m) of it: the
nodes within it, in node order, form runs; two runs whose gap in time (the last node of one to the first of the next)
is under 2 s are one pass. Each pass is its time range. The box lists them under the note, "Passed within 10 m:" with
their times, the one that measured the point marked; a click on one moves the view there. Full density is asked for
every pass, each as a section (`load_section`, under the one limit), so a place has a list of loaded ranges
(`ScenePlace::full_density` becomes a list: one for a section, one per pass for a spot; `go_to` asks again for any
that went). The file keeps the passes' times, so a reopened result loads the same ranges. From the trajectory alone the
list says "within 10 m" and nothing more: a wall the walk passed behind is listed too; which passes saw the spot (the
returns inside the region) is 10.5's, which narrows this list and keeps its place.

**No automatic warning here.** A box of a section or a spot whose windows (a spot: those of its passes) overlap no
found place says "No automatic warning here" under its title; one that overlaps names them ("Found here too: place 2").
A result that was not judged (no record, or a record before schema 3: `places_note` set, `found_places` empty) says
"Not judged: <why>" instead. A mark is kept whatever the report says.

**Undo and redo instead of a confirmation.** 10.4 asks for "the confirmation"; the window has no message boxes (the
GUI's rule), so nothing is asked before a change and every change can be taken back: a mark is confirmed by its ring
and its box appearing, a deletion by the line "Place 3 deleted. Undo" under the list until the next change.
`PlaceMarks` keeps `before_`, the list as it was after the last change it applied, and a stack of such lists (at most
100), redo until the next change. A change that is not a field edit pushes `before_`; a field edit (the panel reports
which place's title or note, `PlaceRequest::edited_field`) pushes it only when the field differs from the last one
edited, so typing into one field is one step, without relying on ImGui's activation and deactivation (typing inside a
field keeps ImGui's own undo while it is active). The symptom choice is one step. The lists on the stack hold no
loaded ranges: after an undo or redo, a place still there (same id) keeps its ranges, the ranges of a place that went
are dropped, and a place that came back asks again; the selection and a started section are cleared. Ctrl+Z / Ctrl+Y
when no text field takes the keys (`WantTextInput`), two more actions in the Shortcuts list (changeable, under the
rule that a key goes to one action). Every undo and redo saves the list as any change does (the same retry and
refusals). The stack belongs to one result: `PlaceMarks::forget` empties it when another result is opened and, newly,
when a run starts.

**Bound to its result** (D28): already so: the list is the result folder's file, saved only for the result the
session holds (`Session::result_number`).

**Tests** (without a window): two points at one pixel and different depths give the nearer; an empty pixel, a hidden
session and Cloud off give nothing; a point of a coarser level than drawn is not hit, a loaded section's point is, the
overview's point inside a loaded section is not; nodes are picked as before (the existing cases); a spot gets the
window whose span holds its time, its passes from a made-up trajectory (two passes, a gap under 2 s joined, one over
not), each pass asked for at full density, and is saved and read back with its position and passes, and an older
reader's view of it (an added place at its time); a trajectory section gives exactly its nodes' windows; a mark with
no found place says "No automatic warning here", one in a result not judged says "Not judged"; undo and redo of add,
delete, the found places again, a symptom and a note (typing in one field one step, another field a new step), ranges
kept, dropped and asked again as above, the stack emptied by `forget`, at most 100 steps. Planted faults: the depth
comparison reversed fails the first case; the field rule removed fails the typing case. The user's look closes the
task.

**Changes to 10.4's text** (for the user): "schema 2" there is wrong (the file is schema 1, kept); "the confirmation"
becomes undo; "a mark with no place nearby" is read as no found place in the mark's windows or passes.

### D36. The surface under the cursor, and the placing mode (task 10.4b, revised 2026-12-17)

The user: a spot and a rotation point are hard to place, as the mouse moves in 2D; a small crosshair should lie on the
nearest surface like the cursor's shadow, and the next click places it. Started from the right-click menu.

**Why today's pick misses.** `pick_point` takes a drawn point within the drawn square plus 2 px of the cursor (3 px at
the default size). Flat walls are thinned to 10 cm (D28): from 3 m, at 1080 px of height (60 degrees), that is 31 px
between points, so a click on that wall lands within 3 px of a point in about 3 % of the cases; otherwise it takes
nothing, or a point of something behind. The first plan's narrow cone has the same fault.

**The points, sorted by where they are on the screen.** While placing, the camera stands still when the user aims. Once
per stop of the camera (and per change of what is drawn) every drawn point is put into a tile of the screen with its
depth, the tiles laid out one after the other; a lookup reads only the tiles near the cursor. No thread of its own, no
index kept beside the cloud, and only the points drawn now count. Not the depth buffer: it holds no second surface,
shows the wall behind through the gaps above, and its step at 200 m is about 24 cm (24 bits, near plane 1 cm).

**The rule**, in metres, so that it does not depend on the distance or the zoom. For a place h on the line of sight
(tried from near to far, at the depths where the cloud has points within R_max of the line): R is the distance to the
16th nearest point, at least 0.10 m. h is on a surface when
- R is at most R_max, three times the spacing of flat surfaces as drawn now (fewer points: stray ones);
- no hole: a point within R/2 of h (with 16 points evenly over the patch none is there in 1 % of the cases);
- not beside an edge: the points' centroid within 0.42 R of h (half a disc, the line exactly on the edge: 0.424 R).
h itself is moved along the line onto the plane fitted to the patch (where the patch is flat: its thickness at most 0.3
of its middle spread), else to the depth of its centroid, and judged there. Roughness decides only the tilt (a rough
patch faces the viewer), never whether it is a surface: a cave's rock is rough. Two places nearer to each other than
R/2 across the surface are one; so a wall doubled by less than about 10 cm is one surface in the thinned overview (to
be measured). The mark's time is that of the measured point nearest to h.

**The limits, set before the first measurement.** A lookup at most 2 ms (95 %); the sorting at most 100 ms (the click
budget of D35); a wrong surface (more than 0.3 m off, across the surface) in at most 5 % of the lines of sight and in
at most half as many as `pick_point`'s. Reference: the whole walk's raw points (never thinned), those within 3 cm of the
line of sight: the first five within 15 cm along it are the first surface; a line without such five, or with three or
more scattered points in front of them, is counted as undecided, not judged. Views from 3, 8 and 25 m around places of
the walk and over the whole map. Lines without an answer
are counted on their own. The rule is tuned on Livox 4 only and then read once on Livox 3. **Stop here**: the numbers go
to the user.

**Measured 2026-12-17** (`render_bench <result> --surface 5`, 78 views x 24 cursors, the overview alone and with a 120 s
section at full density; tables in `experiments/surface_pick/`):

| | Livox 4 (tuned on) | Livox 3 (read once) |
|---|---|---|
| wrong surface, the rule / `pick_point` | 7.9 % / 50.6 %; with a section 9.5 % / 45.6 % | 6.1 % / 44.8 %; 5.5 % / 39.8 % |
| no answer, the rule / `pick_point` | 0.2 % / 8.5 %; 0.2 % / 9.3 % | 0.1 % / 14.2 %; 0.1 % / 8.3 % |
| lookup of the first surface, 95 % (largest) | 1.6 (4.3) ms; 2.2 (5.7) ms | 1.9 (4.9) ms; 3.3 (9.3) ms |
| lookup of two surfaces (Tab), 95 % | 2.2 ms; 3.5 ms | 2.5 ms; 4.1 ms |
| sorting, 95 % (largest) | 73 (80) ms; 99 (113) ms | 40 (43) ms; 90 (101) ms |

The limits of 5 % wrong and 2 ms missed; between a fifth and a third of the wrong lines are views whose eye stands in or
at a surface. **The user's decision of 2026-12-17: the measured values are the limits**: wrong at most 10 % and at most
a quarter of `pick_point`'s, a lookup at most 4 ms (95 %), the sorting at most 115 ms.

**The mode** (step 2, after the user's go): menu, crosshair, Tab / Shift+Tab to the next surface and back (the layer is
followed while the mouse moves, by its depth, not its number), Esc or a right click to cancel; a drag or the wheel
still moves the view, the crosshair hidden until it stops. Fixed keys (the shortcut list holds letters, digits and
function keys only); ImGui's keyboard navigation, which uses Tab and Esc, is off while placing. In the result view
only, so it never slows a run. It replaces "Mark this spot".

### D37. The cloud drawn by cubes, as densely as its distance can show (task 10.6g, 2026-12-18)

**Why the measured point limit (10.6e) fails.** "Points a card draws within 33 ms" is not one number. Measured on this
workstation (`render_bench --card`, tables in `experiments/render_bench/2026-12-18_card_and_tiles/`): about 2 ms a frame
whatever is drawn, 1 ms per million points sent even when none is on the screen, 1.4 to 3.6 ms per million on it,
by the scene and the points' order in memory. The estimate followed the view and the level drawn, the level followed the
estimate: 80 changes between 2.0 and 10.8 million in 12 minutes, a section of 2.84 M points loaded with 0.71 M.

**What games and point cloud viewers do** (Unreal's Nanite and dynamic resolution, Potree, Schuetz et al. 2019 to 2021):
detail by what a pixel can show, nothing outside the view, a regulator on the measured frame time, full detail at rest,
no jumps of the density.

**Decided (the user's go, 2026-12-18):**
- The cloud's points lie in cubes of 3 m; a chunk of 100,000 points holds whole neighbouring cubes (the loader orders the
  overview by cube, the saved overview too). In a cube the points kept on the coarsest grids stand first, within a level
  in even passes: any first part is an even, thinner picture, and neighbours stay near each other in memory.
- A cube outside the view is not drawn. Of the others the first points are drawn that give one point per pixel at the
  cube's nearest place; between two grids in proportion, beyond the coarsest a part of it: no jump anywhere.
- The crosshair reads the same points (one rule, `for_each_drawn_run`), its spacing growing with the distance.
- Step B: the regulator (while the view moves and the card's time is over 33 ms, wider spacing at once, back slowly; at
  rest always one point per pixel), the sections in cubes too, limited by memory only, the messages in the log.

**Measured with the window's own renderer and edge shading, one point per pixel** (median / worst view, ms):

| | forest, 40.7 M | building, 4.9 M |
|---|---|---|
| whole map, 2 / 3 / 4 / 6 m cubes | 14 / 8 / 7 / 4 | 4 / 3 / 3 / 3 |
| inside, worst view, 2 / 3 / 4 / 6 m | 29 / 29 / 30 / 32 | 14 / 15 / 17 / 19 |
| inside, median, 3 m | 20 | 8 |

3 m: as fast inside as 2 m, half its cost over the whole map.

### D38. Tab types and tabs: a type dropdown, a row of tabs, "+" for a new tab (task 10.6d, 2026-12-21)

The user's idea (2026-12-17), go 2026-12-21, layout given by the user the same day. Today the window shows one thing:
the run's preview, replaced by the one saved result open. A second result cannot be looked at without losing the
first, and everything of 10.6 and 10.6c would be built into the run panel beside the controls of a run.

**The layout (the user, 2026-12-21).**
**Changed by the user on 2026-12-22, over the text below:** "+" adds a tab of the type the dropdown shows, and the
dropdown can be used with any tab in front (it is not greyed). With an empty tab in front it also sets that tab's type.

- **The type dropdown**, in the upper left corner of the window (the left end of the toolbar). It lists the tab
  types: **Processing** and **Results** now, **Download** later. It shows the type of the tab in front; choosing
  from it gives the tab in front that type.
- **The row of tabs**, under the toolbar. **"+"** at its end adds a new tab of type Processing (the default) and
  brings it to the front. The window starts with one Processing tab.
- **The type of the tab in front decides the left panel and the view:**
  - *Processing:* parameters with what they switch on, recording, Start, the stages, Pause, the result card of the
    tab's last run; the view shows that run's live preview.
  - *Results:* the result's path with Load..., the overview density, the places to check with their boxes, and the
    cards of 10.6 when built; the view shows that result. A tab just set to Results shows Load... and an empty view.
  - *Download:* later; added as one more type (below), not in the dropdown until it does something.
- **Only an empty tab changes its type** (the user, 2026-12-21). A tab is empty while nothing is picked in it: no
  recording, no parameters file, no result, no run. Once something is, the dropdown shows its type and is greyed;
  for another type the user closes it or adds one with "+".
- The log panel and the status bar are the window's, the same in every tab.
- A tab is named by its type and what it holds, "Processing-MyPointcloud", "Results-lio_result_3" (the user,
  2026-12-22); only the type while it is empty.

**A type is a row of one table** (its name, what a tab of that type holds, the function that draws its left panel),
so Download and any type after it is one more row and one more panel, with nothing else rebuilt. No more framework
than that table.

**What a tab keeps as its own:** its type, its camera (place, direction, rotation point, projection), its colour
mode, its picked node, and per type its content: a Processing tab its parameters and recording (and its run, while
one goes); a Results tab its result, places and notes with their undo history, its full-density sections and which
of them are hidden. Changing tabs changes none of these in any other tab. **The window's, the same in all tabs:**
point size, edge shading, hiding behind surfaces, the theme, the shortcuts, the result view's settings. A colour
mode chosen in a tab is also what the next new tab starts with (the app setting, as today).

**Several Processing tabs: a batch, one run after the other** (the user, 2026-12-21). Each Processing tab has its own
parameters and recording. Runs never go at the same time (one pipeline, and a second run would change the first's
result through its time limit):
- Start in a tab while another tab's run goes puts it in the queue; its panel says "queued, n-th" with a button to
  take it out. The queue runs in the order Start was pressed; when a run ends (finished, failed or cancelled) the
  next starts by itself.
- A queued or running tab's parameters and recording are fixed; to change them it is taken out of the queue first.
  The run takes the Analysis options as they are when it starts.
- Pause pauses the running run; the queue waits with it. A failed run leaves its reason in its tab and the queue goes
  on.
- A running tab cannot be closed (Pause or Cancel first); closing a queued tab takes it out of the queue.
- The status bar names the running tab and how many wait.
- A tab's settings are those of the file it names: changed since the tab loaded it (another tab's Apply), the file is
  read again when the tab comes to the front and at its Start. Edits that could not be saved stay with their tab
  ("(edited)"). A queued tab keeps the settings it had at Start (2026-12-23).

**A finished run's result opens in a new Results tab** (the user, 2026-12-21), next to the run's tab. It comes to the
front only if the run's tab was in front (the user was watching it); otherwise its tab is marked new and the user
stays where they were. The run's tab keeps its setup and the result card, and gives up the preview cloud once the
result's tab shows its own. In a batch each run gives its own Results tab.

**Several Results tabs working at once.**
- *Loading a result:* one loader, the loads in a queue, the tab in front first; a tab waiting shows "waiting to
  load". One at a time because the overview's size is set from the memory free when its load starts: two loads at
  once would each take a quarter of the same free memory. A load is no longer overtaken by a newer one (today's rule
  for the one shown result): each tab's load runs to its end, or until its tab is closed.
- *Full-density sections:* one reader (one disk) serving the requests of all tabs, the tab in front's first; one
  limit for all (Memory, below).
- *Exports of a place:* one exporter, in a queue; each export writes into its own result's folder.
- *Notes:* each tab its own `places_to_check.json`. A result already open in a tab is brought to the front when
  loaded in another, not opened twice (two tabs would write the same file).
- *During a run or a batch:* the results already open can be looked at, their notes edited and saved; nothing is
  read from disk while a run goes, as today (`open_result` and `load_section` refuse then): reading an overview or a
  section would slow the run, whose time limit would change its result. A load or a section asked for meanwhile
  waits, marked so in its tab or box, and is read when the batch ends. A section being read when a run starts is
  stopped and read again afterwards (2026-12-23; before, the sections asked for were read on). (Corrected 2026-12-21: the first draft said a
  result could be opened during a run "as today"; today it cannot.)

**Other rules.**
- Loading a result shows the loading bar in its tab at once; a failed load leaves the reason in the panel.
- Every tab has a close button. Closing frees its points (memory and graphics card); a Results tab's notes are
  already saved (after every change, as today), so nothing is asked. Closing the last tab leaves a new Processing
  tab.
- The toolbar's Analysis dropdown (the options for the next run) shows only with a Processing tab in front.
- Not kept across a restart in this step (the user, 2026-12-21): the window starts with one Processing tab.

**Memory.** The limits stay measured on this computer, now shared:
- An overview takes at most a quarter of the memory free when it opens, as today; with several tabs open each
  later one gets a quarter of what is left, so the rule needs no change.
- Full-density sections share one limit (half of the free memory). At the limit the sections of tabs not in front
  go first, the longest unseen tab's first; the notes stay, and the box says "unloaded, memory". A section of the
  tab in front is never dropped for one of a hidden tab.
- Graphics card: the tab in front and the one before it keep their buffers (flipping between two results is
  immediate); an older tab's are freed and sent again when it comes back. Measured with `render_bench` before the
  rule is called right (the time to bring back a 5 million point overview).

**In the code.** The pieces exist; what is single today becomes one per tab.
- `Scene` already holds a list of sessions. It keeps one per tab that shows something (a run's preview or a
  result). A tab shows its session (`Session::shown`), so everything that draws, picks or measures
  (`for_each_drawn_run`, the crosshair, the legend's ranges) follows without change. Sessions get a number that never
  changes; tabs and picks refer to it, not to the place in the list.
- `GuiViewModel` holds one shown result with its loader thread, its `SectionBook` and its notes stamp, and one set
  of parameters and recording. The result part moves out into `OpenResult` (folder, loader, the `SavedResult`, the
  section book, the notes), the run's setup into `ProcessingSetup` (parameters, their source, the recording); the
  view-model keeps the tabs' contents, the one run, and the shared section reader thread (one disk, one reader: it
  serves the tab in front first).
- `TabBook` (new, in `lo_gui_view_model`, no ImGui): the tabs in order, which is in front and which was before, and
  the rules above (new tab, type change of an empty tab only, the same result twice, close, the last tab, where a
  finished run's result goes, whose sections go first). All of it tested without a window.
- `RunQueue` (new, in `lo_gui_view_model`): the batch: the tabs waiting in order, the running one, taking one out,
  starting the next when a run ends. Tested with a fake run.
- `LoadQueue`: the result loads in order, the front tab first; the section reader's requests ordered the same way.
- `Tab`: type, title, session number, `Camera`, colour mode, `PlaceMarks`, the pick, its content per type.
- `tab_types` (new, in `lo_gui_view_model`): the table of types; the panel functions are joined to it in `app` (a
  second table by type), so the view-model's part stays free of ImGui. The dropdown is `panels/toolbar`'s, the row
  `panels/tab_strip`'s; `run_panel` loses the result part to a new `panels/result_panel` (path, density, the places
  list that is already a function of its own).
- `RunView` keeps only the live preview of the running tab. A `ResultView` per Results tab does what
  `take_saved_result` and `take_sections` do today, for its own session.

**As built (2026-12-22).** `ProcessingSetup` and `RunQueue` as above; the results are `OpenedResults` (one `OpenResult`
per tab and the loads waiting, the front tab's first); one `ReadTurn` lets one tab read sections at a time;
`RunFollower` (in `lo_gui_view_model`, called also while the window is minimized) starts the next run, gives an ended
one its Results tab and brings it to the front if its run's tab still is. `RunView` keeps a session per tab, so there is
no `ResultView`. The results of a batch are read when its last run has ended. **Left open:** at the memory limit the
sections of hidden tabs do not go first yet (the limit is shared, a section that does not fit is named in the log);
sections asked for in several tabs are read in the order asked, not the front tab's first; the time to switch to a tab
whose buffers were freed is not measured.

**Order of the build** (each step leaves a working window):
1. `OpenResult` out of `GuiViewModel`, still one of it: no change on screen; the existing view-model tests pass
   unchanged in meaning.
2. `TabBook`, `Tab`, sessions by number, the type table, the dropdown, the row of tabs with "+" and close: one tab
   of each type at a time, the same abilities as today, laid out as tabs.
3. Several Results tabs: the list of `OpenResult`, the load queue, the shared reader and limit, the exporter's
   queue, the graphics card rule.
4. `ProcessingSetup` out of `GuiViewModel`; several Processing tabs and the batch (`RunQueue`); the finished run's result in a new Results tab.

**What it prepares and leaves out.** Two results in one view (side by side or one over the other) needs only a tab
that shows two sessions; the scene and the drawing already allow it. It is not part of this step, and neither is
aligning two results to each other, nor what Download does (decided when it is built).

**Verify** (tests on `TabBook`, `RunQueue`, `LoadQueue` and the view-model, no window): "+" adds a Processing tab in
front; the dropdown sets the type of the front tab only, and only while it is empty; a type added to the table (a
test's own) is offered, chosen and kept per tab with no other change; two results in two tabs keep their places,
notes, undo, camera and colour mode apart; two loads started together both finish, one after the other, the front
tab's first; the same result loaded again brings its tab to the front; closing a tab leaves the other's
`places_to_check.json` untouched and frees its sections; the last tab closed leaves a Processing tab; three
Processing tabs started run one after the other in the order of Start, a failed one does not stop the rest, one taken
out does not run, a running one cannot be closed; each finished run gives a Results tab, in front only when its run's
tab was; at the section limit a hidden tab's sections go before the front tab's. Then `render_bench` for the time to
switch, a batch of two 44_short runs whose results equal the CLI's, and the user's look.

**Decided with the user (2026-12-21):** only an empty tab changes its type; several Processing tabs run as a batch,
one after the other, each with its own setup; a finished run's result opens in a new Results tab; the tabs are not
restored at the next start in this step.

### D39. The passes that saw a spot (task 10.5, 2026-12-23)

D35's list says from the trajectory alone when the walk was within 10 m of a spot. This one says which of those times
the sensor really measured it, from the points themselves, and shows which point came from which pass.

**From the points already loaded.** A spot's ranges are loaded at full density within `spot_detail_m` (1.5 m) of it
(D35, 10.2b). The passes are computed from those points, without a file read of their own: no thread, nothing to wait
for beyond what the box shows today. The limit this keeps: a pass that saw the spot from farther away than
`spot_near_m` (10 m) is not looked for; the box says "within 10 m", and the setting widens it.

**A pass.** Of the loaded points within the region's radius of the spot, in the order of their time: a gap of 2 s or
more (D35's limit) starts another pass. A group of fewer than 5 points is stray and is counted, not listed. A pass is
the time of its first and last point and its number of points. So one walk past a wall is one pass however many windows
it has, and a walk that stays within 10 m, turns the scanner away and comes back is two. The honest limit: a wall seen
without a gap on the way there and back (the sensor looks all around) is one pass; the two images of it are then told
apart by the colour of the time, not by the pass.

**The region.** Its radius is the spot's own (0.5 m at first; both images of a doubled wall have to be in it), widened
or narrowed in the box from 0.1 m up to `spot_detail_m`, saved with the place (`spot_radius_m`, an optional key; an
older build ignores it, the file stays schema 1). Never farther than the points are really loaded (the setting may have
been another when they were read, or when the radius was saved): then the smaller one counts and the box says so.

**What the box says.** Under the note: "Seen in 3 passes, within 0.5 m:" with each pass's times, its points and its
colour, the pass of the point clicked marked; a click shows that part of the walk, as today. Below it the times the walk
was near and saw nothing there ("near, not seen"), so nothing of D35's list is lost. While a range is still being read,
or could not be, or the points are unloaded, the list says so and D35's list stands. A range whose chunk cloud is
missing is named ("no cloud saved for 12:30 to 13:10"): the reader counts the chunks of its time that gave no point,
as the export does. The mark itself never depends on any of it.

**Colour by pass.** A switch in the spot's box, off until clicked, one spot at a time: the loaded points of this spot
take their pass's colour (eight colours that differ, repeated after the eighth; the points outside the region too, by
the pass whose time they lie in or are nearest to, so a whole wall shows its two images), the rest of the cloud keeps
its colours. In the shader from the time every point carries already; no new data for the graphics card. Not saved.

**Where it lives.** `spot_passes_seen` in the application (`src/application/spot_passes.{h,cpp}`): the times of
the points around the spot in, passes out, tested alone. The list's marks keep the result per spot (`SpotSeenBook`) and compute it again only when a range arrives or
goes, or the radius changes, never per frame.

**Tests** (without a window): a wall seen in two passes and one in three; a wall the walk passed behind gives no pass and
stands as "near, not seen"; two floors (the other floor's points outside the region); neighbouring windows of one pass
are one; a gap of just under and just over 2 s; a stray group; a wider region takes in the second image; a missing chunk
named; the radius saved and read back, a list without it read as 0.5 m; a failed read leaves the mark. Measured: the time
of the computation for the largest spot at hand, and the memory it adds.

### D40. The card of a place: what the run recorded there (task 10.6, 2026-12-23)

**Where.** In the place's box, under its passes, a part of its own that opens and closes: "What the run recorded here",
closed at first. No second window, no levels (D28). The same for a found place, a section and a spot.

**Whose windows.** A section and a found place: their own. A spot: those of the passes that measured it (D39), pass by
pass, and as long as they are not known those of the times the walk was near.

**What it says,** in the order the stages worked, in plain words, a number always with its unit and the time it belongs
to (a click shows that window):
1. *The odometry.* How many windows; of them flagged, by flag; the largest bend against the gyro, the highest speed, the
   lowest hold of the LiDAR (information ratio), each with its window; how many windows were held by the scans, by the
   surface pattern, by nothing, or were at rest, and whether the place was found again; why the iterations stopped
   (converged, iteration limit, time limit), counted. From the record's rows.
2. *What moved it afterwards.* The record keeps every node as the odometry left it, the trajectory every node as the map
   is drawn from: the distance between them at the place's first and last window, the largest, and the largest change
   from one window to the next. For a spot per pass: two images of a wall that the odometry had apart and the later
   stages left apart read differently from two that a later stage pulled apart. In one coordinate frame: both are the
   map's, so nothing is fitted. (The poses the lost-hold rule moved after the odometry are recorded before the move:
   its part is in the distance, and the line says so where a window has the mark.)
   The stages that ran are named from the run's settings. Where only one ran the distance is its; where several ran it
   is all of theirs together, and the card says that the result does not keep them apart.
3. *Not recorded.* One line for each thing the run did not keep: which loop edges touch the place (not in a result until
   I4), each later stage's own part, the per-term rows when the option was off, everything when there is no record. Never
   a blank.

**Where it lives.** `place_card` in the application (`src/application/place_card.{h,cpp}`): the record's windows, the two
trajectories, the settings and the ranges of windows in; numbers and marks out, no text, tested alone. The words in
`src/presentation/gui/card_words.{h,cpp}`. The loader keeps of each recorded window where the odometry left its last
node. `CardBook` (`card_book.{h,cpp}`) says which windows a place's card is about and keeps the card: made when it is
opened or its windows change, not per frame.

**Tests.** Made-up results: every part present where recorded and named where not; two passes, one of them moved by 0.5 m
by a later stage; a distance carried in unchanged from before the place (no step inside it); a result without a record,
with a schema-2 record (not judged), with one and with several later stages. On a real result (a case run by hand,
`DMAPPER_CARD_RESULT`) the distance of every window equals the one of `--probe report`, which reads it from another file.
The largest change from one window to the next is not the report's number: the card takes the length of the change of the
moved vector, the report the change of its length, which misses a move that turns.

### D41. The card's "why": what held and what pushed (task 10.6b, 2026-12-23)

**Where.** The card's last part, "Why it went there", closed at first; opening it is what asks for the rows.

**What it says.** For the place's windows (a spot: per pass), at the result, for a shift along the walk, sideways and in
height, and for the turn of the heading, one line each: what held it (the largest share of the stiffness), what pushed it
(the largest contribution, with its sign and size) and what pulled against it; the sources in plain words. The numbers are
`term_who`'s and `term_fights`' (`term_queries`), as `--probe who` and `--probe fights` give them; the card computes none
of its own.

**From where.**
1. The run had the per-term table on: the result's `window_terms.csv` with `window_features.csv` (the directions). Read
   once per result on a thread of its own, at the first opening. Measured with `--probe who`: Livox 3 2.3 s, the forest
   4.9 s; `probe_rows.csv` holds the same values exactly instead of rounded and takes 7.1 s and 17.0 s, so the card
   does not read it. Kept as moments of the result state only, not as rows.
2. Only the window record: a line with what it costs and a button; a replay of the place's windows from the record with the
   table on (D32, the iterations forced), its rows kept with the place. Nothing is replayed before the click. It needs the
   recording and its cache: the folder the result lies in, else the user picks it. While a run goes it waits, as the export
   does (D39): it would slow the run, and a slower run gives another result.
3. No record: the setting a later run needs, by name.

**Steps.** First 1 and 3, which need no replay; then 2 as a step of its own, shared with 10.6c (one replay fills both).

## Risks / Trade-offs

- **[A probe slows a run]** → probes are off by default except today's tables. Only the chosen range is computed, and
  each run's log states the probes' time.
- **[`revisit_terms.csv` loses byte identity through reordered sums]** → `term_share` reuses today's functions
  unchanged, and the test compares files, not numbers within a tolerance.
- **[A rebuilt snapshot differs from the live one]** (the moves are saved as float32) → the test states the tolerance,
  and the reader marks rows from rebuilt snapshots.
- **[C++ snapshot files grow large]** (the consistency stage's normal matrix over a whole trajectory) → a range is
  required. The file stores each source's rows sparse, and the run logs its size.
- **[Pair identities are not stable between levels]** → `partner_switch` and `compare` match pairs within one level
  only, and say so.
- **[The warnings' ranking is read as a verdict]** → the report states it is a ranking without limits, and the known
  answer and the planted fault are recorded before the first real use.
- **[A C++ probe point changes the numbers]** → the step checks' per-term table reference, the stage's own tests,
  44_short against its manifest and, per merge, `tools/end_runs.py --only 44` must stay identical, or the step is not
  merged.
- **[The record slows every run and so changes results through the time limit]** -> nothing is added inside the
  iteration loop; D23's table is shown before the record becomes the default; a window at the time limit in that
  comparison stops the step.
- **[Locate is read as a verdict on the map]** -> it reports events and differences per stage with their scope; which
  result is nearer the truth is not its answer.
- **[The experiment is read beyond its scope]** -> every result prints its windows, its starting state and what it
  leaves unknown; the screen's rule knows only better, worse, inconclusive and incomplete on that stretch.
- **[A capture made by one build is not read exactly by the other]** (format 3 against 4 on 2026-12-12) -> the member's
  manifest says what was missing, and the experiment is reported as not exact.
- **[C++ and the bench drift apart]** -> one row form with a schema version, the registry test of D13, and fixtures
  that move with a ported question.
- **[Removing a reader breaks a consumer]** -> D24's conditions: a part goes only when its consumers read the new one
  and parity is shown on fixtures.
- **[The GUI reads a window the run still changes]** -> only inside `GuiProgress::read_finished_windows`, as copies;
  the record's row of a window is published before the window is announced as done.
- **[The guards pass on stale files]** (review 2: the step checks do not read the table replay's exit status and
  compare file names that an earlier run left) -> closed first in group 8: a fresh folder per check, the exit status
  and the number of replays required, a test with planted stale files.
- **[An experiment's reading is taken further than it reaches]** -> its scope is printed with it (from the first
  captured window, given these histories), and a difference between the strict controls and the experiment's own
  diagonal withholds the cause.
- **["Per merge, the full 44" above]** -> for the revision's groups it is once per group that changes code on a run's
  path, after the merge (D25).
- **[The plain words are read as a diagnosis]** -> each sentence is printed with the readings and values that
  triggered it, the report states its scope, and a stretch that fits no sentence is still listed.
- **[The report misses the place that matters]** (the readings may not flag it) -> the person's mark does not depend
  on the readings; the Livox 4 case is run before the GUI is built, and its outcome goes to the user (D26).
- **[A report without the detail]** (the per-term table option was off) -> the record alone gives parts 1 to 3 and 5; the
  developer adds the rest by `--probe reproduce` with the recording (D29).
- **[The reproduction is not the person's run]** (time limits) -> compared with the report's rows and labelled (D29).
- **[The GUI grows expert controls again]** -> no levels, modes or switch (D28, revised 2026-12-14): one card per marked
  section, filled with what the run recorded; the Analysis menu in the result view asks for more of a section, and a
  replay starts only on the person's click; comparison, experiment and Stress stay on the command line.
- **[A large result is slow to open and to move]** (the user, 2026-12-14) -> an overview saved with the result, full
  density only for the marked sections, levels of detail with a point budget while the camera moves; measured first
  (D28).
- **[A mark is looked for on another map]** (review 3) -> a mark is bound to its result and to the passes' final
  poses, drawn only on that result, and "odometry reproduced" is never reported as "map reproduced" (D28, D29).
- **[The result view is built on data that is gone]** (the point cache is deleted at exit) -> it reads the saved
  result only, and is tested after a restart without the cache (D28).
- **[The per-term tool is pushed aside again by its own uses]** -> its C++ core is the first group, the report and
  the view call it, and every stop states its condition (D30).
- **[The thinning by shape hides or invents something in the overview]** (a wall too sparse to read, a doubling
  thinned away, a seam between cells) -> a doubled wall is thick and keeps its density by construction; equal grids
  give the uniform thinning point for point; the kinds' shares are logged; the two grids are settings and their
  defaults wait for the user's look; a marked section is always loaded at full density (D28).
- **[The result view's loader is the largest new piece]** -> it comes third, after the report has shown on the real
  case that it points at what matters; its memory and time are measured on the largest recording at hand.
