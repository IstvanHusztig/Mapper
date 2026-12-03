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
- A GUI view.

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
