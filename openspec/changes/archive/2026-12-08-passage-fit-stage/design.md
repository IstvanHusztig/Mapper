# Design

Stage A of the passage work (roadmap, section 1): the accepted Python chain as a stage of dMapper. This file is task
A.1. It fixes where the stage runs, what it reads, what is ported and what is not, how the port is checked, and how it
fails safe. It contains no result: every number below is from stages C and D.

## Context

**What exists.** `tools/passage_chain.py` runs, after dMapper: the rests from the IMU and a corrected copy of the
recording (the gyro minus the rests' bias); an odometry run with the running bias estimate off and the acceleration
offset held; a second dMapper run from the snapshot that writes the loop closure capture; the stations
(`passage_stations.py`, 1,250 lines); the list of portions; per portion the fit in three stages (`revisit_fit.py`, 4,000
lines with its check, its probes and code paths the accepted chain does not use); the witness; the cloud and the
measures. Recording 9: one portion (16.3-215.4 s of a 232 s walk), published, witness supported; 107 min, 7.3 GB.

**Three facts the design rests on, read from the code on 2026-12-06:**

1. **The chain does not start from the loop closure's result.** The loop closure capture holds the windows as the
   odometry left them, and the stations and the fit read those (`loop_graph.read_capture`, `load_track`). The capture
   run's loop closure only produces the file. `results_fit.md` 3.1 says the stage is "shown only on the loop closure's
   output": that is not so. A start from the loop-closed trajectory has never run. The archived design lists it for
   this stage ("the loop-closed start", table of earlier requirements).
2. **The fit's memory is its pair rows**, kept for every update (7.5 GB on recording 9); the normal matrix is 0.4 GB.
   A row touches at most four knots.
3. **dMapper already has part of what the stage needs**: every window's readings (`Window::readings`: information
   ratio, weak axis), the windows' points in the `PointStore` (the same `intermediate_points` the Python reads from
   `cache/`), the gait reading (`src/domain/gait`, the rule of `tools/gait.py`), the loop closure's replay from a
   capture, and Eigen with a dense and a sparse Cholesky.

**Constraints.**
- Precision before speed; the time is reported, not avoided.
- Off means bit for bit unchanged (the step checks, the end runs).
- The method was shown on one recording, a straight corridor walked out and back. Nothing here may claim more.
- No field routine beyond a short rest at the start and the end (the user, 2026-11-28).
- The regions' rules: agents edit only their region's files; at most two at once; nothing merges without the step
  checks; a number changes only by the user's decision.

## Goals / Non-Goals

**Goals:**
- Recording 9 through dMapper alone gives the map stage D gave, within limits fixed before the runs.
- Each part of the port is checked against its Python part on the same input, before the next part is built on it.
- With the stage off, nothing changes. With it on and nothing to do, or anything failing, the loop closure's result
  stands and the run says why.
- The stage's result does not depend on the number of threads, on the free memory or on the machine's speed.
- The cost on recording 9 is measured and reported (time, peak memory), in C++ against the Python chain.

**Non-Goals:**
- Any change to the method. The table "Recorded weaknesses" of `passage-fit-portions` stays as it is, with one
  exception (D6: the memory read live). A common solve over portions with the loop closure's edges, grouping by seen
  surfaces, a stretch walked once, a portion split: each is a later change, judged on a recording.
- On by default (roadmap A.5: after a second recording).
- The code paths the accepted chain does not use: the coarse ties along the travel, the free-space round, `--hold`,
  `--gauge`, the whole-walk fit, the `motion` tool, the recording-9 checks, the cloud and measure steps. They stay
  Python tools.
- The L2. The stage is built and judged on the Mid-360S recordings.
- Removing the Python chain. It stays the reference and the place where the method changes first.

## Decisions

### D1. What is ported: the accepted chain, nothing else

The stage is these parts, each the C++ form of a named Python part, with the same constants:

| Part | Python | What it gives |
|---|---|---|
| The rests | `passage_chain.find_rests`, `corrected_gyro` | the gyro bias at the start and end rest, taken out of the IMU at load (D3) |
| The stations | `passage_stations.py` | the blind stretches, the faces across each, the ties and joins, the placement along; the list of stretches with their directions |
| The portions | `passage_chain.list_portions` | the ranges to fit, and why a range is not fitted |
| The fit | `revisit_fit.fit` as the chain calls it | patches, pairs with confirmed normals, weights and held directions; the gyro, accelerometer, station and prior terms; five levels; three stages (4 updates per level whole, 12 at level 5 with the per-knot cap, 30 with reversal damping) |
| The carry | `carry_with_handle`, `written_pose` | the walk beyond the range moved rigidly with the handle (10 s) |
| The witness | `check --between`, `judge_witness` | published or not, per portion |

The constants (the two `Rule` classes and `PortionRule`, about 120 values) become named constants in the domain code,
with the Python values. Only these are settings (D7). *Why:* none of the constants has been read on a second
recording; a hundred settings would invite tuning without evidence, and the settings audit is still to come.

*Alternative considered:* port and improve at once (shared ends, the loop closure's edges in the solve). Rejected: a
part that differs from the Python by design cannot be checked against it, and an improvement cannot be judged on the
one recording that exists.

### D2. Where it runs: after the loop closure, from its trajectory, if a Python run shows that this holds

The intended order is: odometry, loop closure (the fine-time step off), **the passage stage**, saving. The stage starts
from the loop closure's trajectory and moves the windows' poses; the saving then writes the corrected map.

This order has never run (Context, fact 1). So before any C++ of the stage is wired into the run, the Python chain
runs once on recording 9 from the loop-closed start: the stations and the fit start from the trajectory the loop
closure's replay writes for the gate's capture, with the Livox settings' loop closure rules and the fine-time step
off. The result is read with the gate's own table against `gate_m20`. It needs a small addition to the tools (a start
trajectory for the stations and for the chain), and one chain run (about 2 h).

- **It holds the limits:** the order stands, and that run becomes the port's reference.
- **It does not:** stop. The numbers go to the user. The alternatives (the stage from the odometry's trajectory with
  the loop closure's result set aside where a portion is published; the stage before the loop closure) are not
  designed here, because each changes what the loop closure does and needs its own evidence.

**Measured 2026-12-06 (task 1.3; `experiments\passages\chain\portions\loop_closed_start.md`):** on recording 9 the loop closure leaves the odometry's trajectory
(0.000 m): its pose graph's result moves a segment by 15.45 m, above the size limit of 12.72 m, and is discarded. So
the loop-closed start is the odometry's start, `gate_m20` is the port's reference (the user, 2026-12-06), and no
second chain run was needed. Two things follow:
- **The order is not tested by recording 9** beyond "the loop closure changed nothing". The stage on a trajectory a
  loop closure has changed is not measured.
- **The discarded result was wrong, not only large.** Against the accepted fit it lies up to 27.88 m off (the
  odometry: 16.98 m), and from about 40 to 160 s it moves the walk the other way than the stations do. The kept edges
  with a segment in a blind stretch (52 of 72) are no better along the passage than the odometry's own relative pose
  (error along, median 7.9 to 10.7 m against the accepted fit), while the graph holds each to 0.05-0.25 m along: the
  registration's information is scaled so that its best direction has 5 cm. With the readings rule off the same
  edges still pull the wrong way (9.30 m, under the size limit, in the Python solve). Not measured: whether a
  shorter passage stays under the limit and is published. This is a flaw of the loop closure, recorded in
  `docs/regions/back-end.md`; it is fixed in its own change before the gates on recordings (task 7.0), not here:
  the port is compared with the Python chain from the same start, which a fix would change.

*Why after the loop closure at all:* a cave walk closes loops through sound places, which only the loop closure
holds; the stations read the nodes' rotations and the steps of the windows that are not weak, which the loop closure
changes little; and the stage's last word on a blind stretch then stands in the saved map.

*Known and recorded, not solved here:* the carry moves the walk beyond a portion rigidly, so a loop the loop closure
closed beyond a portion is not held closed (weakness table, row 1). The stage reports each carried piece's shift, turn
and lever, as the Python does.

### D3. The pre-step: the gyro bias from the rests, as a setting of the load

`[gyro_bias_estimation] gyro_bias_from_rests` (new, off by default, inside the odometry settings hash). On: when the
recording is loaded, the rests are found with the chain's rule (blocks of 1 s; gyro scatter under 2 deg/s on every
axis and the force's size scattering under 2.5 %; at least 4 s, within 3 s of the start or the end), and the gyro of
every sample loses the bias: the rests' means, linear between the rests' middles; with one rest, that rest's mean,
held constant, and the log says so. The corrected samples are what every later stage sees, as with the chain's
corrected copy.

- **No rest at either end:** the load fails with a message that names the setting and what to do (process the
  recording with the sensor's plain settings file). It does not go on uncorrected: with the running estimate off that
  would be a worse map than today's, silently. This is the chain's own refusal.
- The other two odometry settings of the chain's list exist already (`use_gyro_bias_estimation = false`,
  `imu_acceleration_offset_rw_mps2_sqrt_s = 0.0001`).
- `settings/livox-vertical-passages.toml` is `livox-vertical.toml` with exactly the listed differences (the three
  above, the fine-time step off, the stage on). A test compares the two files setting by setting, as the chain's test
  does for its derived files.

*Not the same bits as the chain:* the chain writes the corrected gyro to a text file and dMapper reads it back;
dMapper corrects in memory. The odometry of the two therefore differs in the last digits, and, being an iterative
process with a time limit, later by more. This is why the port is checked on the chain's own capture (D8), and
recording 9 from the raw files is judged by limits, not by identity (D9).

### D4. The stage in the code

- **Domain** (pure, Eigen only, tested on made-up scenes): `passage_rests`, `passage_faces`, `passage_stations`,
  `passage_portions`, `revisit_patches`, `revisit_pairs`, `revisit_terms` (the rows of every term), `revisit_solve`,
  `revisit_fit` (levels, the cap, reversal damping), `revisit_carry`, `revisit_witness`.
- **Application:** `passage_stage.{h,cpp}`: `run_passage_stage(windows, config, points, imu, logger, progress,
  report)`. It reads points only through the `PointStore`, writes no file, and changes the windows' poses only when a
  portion is published. `passage_stage_replay.{h,cpp}` for D8.
- **A new port** `PassageReport` (output ports): the stage's tables (D7). Its adapter writes the CSV files into the
  output folder; the results JSON gets a `passage_fit` block.
- **The pipeline:** `post_process` calls the stage between the loop closure and the consistency stage;
  `RunStage::PassageFit` with progress per update and a checkpoint per update (Pause works).
- **Regions:** the stage and the fit are the back-end's ("a correction after the odometry, like loop closure"); the
  rests are the inertial region's; the pipeline, the settings, the CLI and the report adapter are the orchestrator's;
  the comparison tools are the verification's. `docs/regions/owners.toml` names the new files before the first agent
  starts.

**The solve.** Up to `dense_max_unknowns` (12,000) a dense Cholesky, above it Eigen's sparse Cholesky; the matrix is
symmetric and positive definite (every update adds 1e-3 to its diagonal). The Python uses a general dense solve and
SuperLU: the results agree to rounding, not bit for bit (D8 states the tolerance). The sigmas at the end: the full
inverse (dense) or the knots' blocks by solves (sparse), as in the Python.

**The pair rows are not kept** (Context, fact 2). Each chunk of pairs adds its rows' products straight into the normal
matrix and the right-hand side, in a fixed order, and is dropped. With probes on, each pair class is summed apart, as
the snapshot needs. *Why:* 7.5 GB becomes well under 1 GB on recording 9 by estimate, to be measured; a 30 minute
walk's portions fit a normal PC. The numbers change only by the order of the sums.

**Threads.** Parallel loops go through the `ParallelExecutor`; every sum that reaches a result is reduced in a fixed
order (per chunk, then over the chunks in order), so the result is the same for any number of threads. A test runs
the fit's first update with one thread and with many and compares bit for bit, as `scan_to_map_test` does.

### D5. Published or not: the Python rules, and nothing moves unless published

Per portion, in the order of the walk, each from the trajectory the one before left:

| Outcome | When | The trajectory |
|---|---|---|
| `not fitted` | the portion passes its place once | unchanged |
| `refused` | its size is above the stage's limit (D6) | unchanged |
| `stopped` | the fit stops by its own rule (the start too far off, no pairs, no confirmed pair) or runs out of memory | unchanged |
| `contradicted` | a judged direction of the witness is worse | unchanged |
| `published` | otherwise; the witness is `supported` or `not judged along` | the fitted range and the carried walk |

**The base the stage writes (the user, 2026-12-07; code-review R49):** as the Python chain does, the stations'
trajectory is the stage's base. Once the stations have placed the stretches, their trajectory is written to the
windows, whether or not a portion is published afterwards; "unchanged" in the table above then means "as the
stations left it", and a published portion refines it. Only when no stretch is found or the stations fail does the
loop closure's trajectory stand. (Before this decision the stations' placement reached the map only when some
portion was published, so one portion's witness switched the placement of unrelated stretches.)

The stage works on a copy of the poses and writes the windows once for the stations and once per published portion. If no stretch is found, or
the stations fail, the stage ends with one line and the loop closure's trajectory stands. An exception inside the
stage is caught at the stage's edge: the run goes on to the saving with the loop closure's trajectory, the log
carries the error, and the CLI's exit code is 0 only if the stage was not asked to be strict
(`passage_fit_strict`, default off; on: such a failure exits 1 without saving, for the checks).

### D6. No result depends on the free memory (the one weakness taken over: code-review R33)

The Python reads the free memory before each portion and inside each update; the same inputs can give another map.
The stage does not read it. A portion is refused when its number of unknowns exceeds `passage_fit_max_unknowns`
(default 60,000, about a 33 minute range; an estimate, to be set from the measured cost), known before any fit. A
failed allocation stops that portion (`stopped: out of memory`), the trajectory unchanged. Both are in the report.

### D7. Settings and reports

`[passage_fit]`, outside the odometry settings hash, so a snapshot serves any of its values:

| Setting | Default | |
|---|---|---|
| `use_passage_fit` | false | the stage |
| `passage_fit_margin_s` | 20 | the margin of a portion (the user's decision of 2026-12-05) |
| `passage_fit_updates_whole` / `_capped` / `_damped` | 4 / 12 / 30 | the three stages of the schedule |
| `passage_fit_dense_max_unknowns` | 12000 | dense up to it (the user's rule D8 of stage D) |
| `passage_fit_max_unknowns` | 60000 | a larger portion is refused (D6) |
| `passage_fit_strict` | false | a failure exits 1 (D5) |

**Refused before the run starts** (the CLI exits 1, the GUI shows the message; nothing is processed): the stage on with
`use_loop_closure` off, with `loop_closure_fine_time_placement` on (the stations place the blind stretches), with
`use_consistency` on (never run after the stage), with `use_gyro_bias_estimation` on or `gyro_bias_from_rests` off (the
accepted result rests on them), or with a schedule value below 1.

**Reports** (through `PassageReport`; the Python files' columns, so the same tools read both):
`passage_stretches.csv`, `passage_portions.csv` (the list with `to_fit` and `reason`), `passage_result.csv` (status,
witness per direction with its numbers, time, peak memory), per published or stopped portion `passage_fit_p<n>.csv`
(the knots: correction, sigma, held by the prior per axis), `passage_updates_p<n>.csv`, `passage_pieces_p<n>.csv` (the
carry: shift, turn, lever, warnings). The log carries one line per stretch, portion, level and update, the motion
reading per level, and a closing `passage fit summary` line; `tools/run_health.py` learns to read it. What the stage
cannot do stays visible: the knots held by the prior along, per stretch, and "not judged along" beside a result.

### D8. The port is checked on the chain's own capture, part by part

`dMapper --replay-passages <loop_closure_capture.bin> <recording folder> <params.toml> <output folder>` runs the loop
closure's replay (its nodes bit for bit, as today) and then the stage, with the points from the recording's `cache`
and the IMU from the recording folder. No odometry: minutes plus the fit. `--passage-parts stations|portions|fit`
stops after a part; `--passage-state <file> --update L.I` starts the fit at a state exported from a Python fit and
runs one update.

*The rests setting in the replay (found at task 2.4):* the replay takes the capture's odometry and the recording
folder's IMU as they are, so `gyro_bias_from_rests` is whatever the capture was made with (the capture refuses another
value, as for every odometry setting), and the refusal "the stage needs `gyro_bias_from_rests`" (D7) applies to runs
from a recording only. The chain's capture was made from the chain's corrected copy of the recording with the setting
off; it is replayed with its own settings and the stage switched on.

Both programs then read the same capture and the same start, and each part is compared before the next is built:

| Part | Compared | Tolerance |
|---|---|---|
| The rests | the rests' times and means on recording 9's IMU | times equal; means 1e-9 rad/s |
| The stations | stretches (times, windows), directions, faces, joins, placement | the lists equal; directions 1e-9; placement 1e-6 m |
| The portions | the list | ranges 1e-9 s; `to_fit` and reasons equal |
| Patches and pairs | per level, from the same poses: the patches, the pairs and their classes | the sets equal; values 1e-9 |
| One update | from an exported Python state: each source's matrix and gradient, the solved step, the cap and reversal factors (the probes' snapshot, `per-term-probes` D1) | relative 1e-9 on the sums, 1e-6 m on the step |
| A whole fit | the trajectory, the moves per update | **the Python fit's own floor**, below |
| The carry and the witness | from the same fitted poses | 1e-9 m; the witness rows 1e-6 m |

**The floor.** The fit chooses pairs by gates and repeats 46 updates; two runs that differ in the last digit drift
apart. How far is not known. Before the whole fit is compared, the Python fit of recording 9's portion runs once more
from a start moved by 1e-9 m (about 107 min), and the difference of the two results (largest and 90th percentile
position difference, per stretch) is the floor. The tolerance for the whole fit is fixed from it, by the user, before
the C++ fit's whole run is read. If a tight tolerance fails at "one update", the cause is found there with the probes'
`compare` query, per source.

This needs from `per-term-probes`: the snapshot file a C++ stage writes (its group 4) and the per-update gyro bias and
accelerometer offset in the Python fit's saved moves (its task 2.3: saved since 2026-12-06, in runs made from then on).

**The floor measured, and the tolerance fixed by the user (2026-12-06, tasks 1.5 and 1.6;
`experiments\passages\chain\portions\floor.md`, read by the conclusion reviewer).**

Two fits of recording 9's portion, the second from the start moved by 1e-9 m, part at the first update by 3 pairs of
230444 and end up to 0.419 m apart (172 s; 90th percentile 0.026 m, median 0.005 m). All of it is along the passage
inside the blind stretch (13 of 100 stretches of 2 s above 5 cm); sideways the two differ by at most 6.2 mm, in height
3.5 mm, in turn 0.07 deg, and outside the blind stretch by at most 7 mm. After the coarse stage alone they are 0.231 m
and 0.61 deg apart. The two are not one converged solution read twice: the fit stops after a fixed number of capped,
damped updates, and the two end at costs 0.7 % apart (48088 and 48410). The floor is the fit's reproducibility from
runs of the fit; it is not the map's accuracy, and 0.42 m is one draw, not a bound.

Two more runs the same evening (the same start unmoved on the code of 2026-12-06; the start with y moved by 1e-9 m)
make four runs and six pairs. The x-moved run is the one far run (0.41 to 0.43 m from each of the others, and the
largest cost: total 48410, accelerometer 377 against 222 to 227). The other three have the same pairs at the first
update, lie within 1.5e-10 m of each other after the settle stage (beside the 1e-9 m of the y move), and end 0.028 to
0.036 m apart: the final stage of 30 updates alone spreads runs that enter it 1e-10 m apart to about 3 cm. The unmoved
run is not the gate run bit for bit (4.9e-12 m after the coarse stage); whether that is the three commits between them
or the fit not repeating to the last digit is not separated. Over all pairs: sideways at most 7.4 mm, height 3.5 mm,
turn 0.073 deg, along outside the blind stretch 7.1 mm. The cost before the last update spreads by 1.0 % in total
(47911 to 48410; pairs 0.7 %, gyro 1.3 %, accelerometer 59 %).

So the C++ fit cannot be expected to follow the Python fit along the passage in the blind stretch closer than the
Python follows itself, and the whole-fit comparison is fixed in this form:

| What, on the final trajectory, C++ against the Python reference from the same start | Limit |
|---|---|
| sideways and height, everywhere | 2 cm |
| turn, everywhere | 0.2 deg |
| along the passage, outside the blind stretch (the carried walk included) | 2 cm |
| along the passage, inside the blind stretch, per stretch of 2 s | the larger of 5 cm and 3 times the largest Python-against-Python difference in that stretch |
| the Python fit's cost, in total and per term, assembled at the C++ fit's final state | at most the largest value of the Python runs plus their spread (largest minus smallest), the runs' costs assembled the same way; a lower cost passes |

The per-stretch limits are in `experiments\passages\chain\portions\floor\floor_limits.csv` (of the 80 stretches of 2 s
touching the blind stretch 57 have 5 cm, 23 more, 9 above 30 cm, 2 above 1 m: 170 to 174 s). The limits apply to the
final result only (the stages in between differ more). A limit exceeded is a stop with the
numbers to the user, not a failure by itself. The position limits catch a gross error (a term missing, a sign) and
have little power along the passage in the blind stretch, which is the stage's own work; the cost row is there for
that: it asks whether the C++ result is as good a solution of the same problem as a Python result. It needs the
state exchange of task 5.4 read the other way (a C++ state assembled by the Python fit, its matches made anew there).

**Measured at gate 2 (tasks 6.3, 6.4; 2026-12-08):** the whole stage on the gate's capture holds every position limit
and six of the seven cost rows; the stations term is above its limit in one of two C++ draws (85.5 and 81.5 against
82.2), from shifts of under 1 cm at the eight tightest stations and a few centimetres at the start of the blind
stretch, which the position limits allow. The limit rested on two independent Python results (three of the four runs
are one path). Accepted by the user with the question left open whether the C++ leans to a higher stations term
(`experiments\passages\chain\portions\stage_fit.md`). The two C++ draws end 0.346 m apart: the C++ fit scatters as the Python does, and repeats bit for
bit only from identical input.

What this moves onto "one update", which is exact and therefore carries the proof that the port is right:
- **More states:** the first update of every level and three updates at the finest level, not one coarse and one
  finest.
- **Exported live, in double precision.** A state rebuilt from a saved run reaches about 1e-7 m, not 1e-9: the saved
  moves are single precision. The Python fit exports the states it is asked for while it runs.
- **On the same pairs.** A last-digit difference can move a pair across a gate (3 of 230444 here, from the x move of
  1e-9 m). The exported state carries its pair list; the sums are compared on
  the common pairs at relative 1e-9, and the pairs only one side has are listed with their distance to the gate that
  decided them. The same holds for the row "Patches and pairs".
- **The reference run** for these checks is a run of the Python fit made on or after 2026-12-06 from `gate_m20`'s
  start (its saved moves hold the per-update bias and offset; `gate_m20`'s own do not).

### D9. The gates

1. **Off is unchanged:** the step checks and the end runs with the stage off, IDENTICAL.
2. **The port on the chain's capture** (D8): every part within its tolerance; the whole fit within the floor.
3. **Recording 9 through dMapper alone:** one run of `dMapper` on the raw recording with
   `livox-vertical-passages.toml`. Read with stage D's measures (`passage_check_rec9.py`, the trajectory against
   `gate_m20`). The limits are fixed by the user before this run, from stage D's table and the floor; then the user's
   look at the cloud.
4. **Livox 3 and 4** with the same settings file: no new failure (the run check; the stage's outcomes listed), and the
   user's look. What "failure" means there is fixed before the runs, with the limits of 3.
5. **Debug build:** asked of the user before it runs, once, for the stage's tests (new memory handling and threading).

The cost is read at 2 and 3: time and peak memory of the stage against the chain's 107 min and 7.3 GB.

### D10. The standing hold, and the older changes

- **The standing hold** (`use_standing_hold`, off): it is not in the accepted chain, it has a known fault (R1: its
  weight counted per node) and no row in the per-term table (R2). Removed with its settings and tests in
  this change's first group (the user, 2026-12-06); the C++ gait reading (`src/domain/gait.*`) was removed on 2026-12-07: nothing in `src/` called it after the hold went,
  and the fit's terms do not need it (code-review R37, the user). R1 closes as removed, and
  `per-term-probes` task 4.1b loses its subject.
- `passage-stations-and-standing-hold`: its C++ tasks (3.1-3.3, the stations before the loop closure) are replaced by
  this change; it is archived with a note at this change's end.
- `revisit-joint-fit`: closed at this change's end (its open tasks 2.26-2.29 were replaced by stage D).
- `blind-stretch-zigzag`: it repairs the fine-time step, which is off whenever the stage is on. Kept parked until gate
  4 shows what the stage does on Livox 4's stall; decided by the user then.

## Risks / Trade-offs

- **[The loop-closed start does not hold]** → Measured first, in Python, before the stage is wired (D2). A stop, not a
  workaround. Measured 2026-12-06: on recording 9 the loop closure changes nothing, so the start holds there.
- **[A loop closure that publishes a wrong pull along a blind passage, and the stage starts from it]** → Not met on
  recording 9 (the result is discarded by its size). The loop closure's edges in a blind stretch are fixed in their
  own change before the gates on recordings (task 7.0); until then the stage's reports say what the loop closure
  did (its outcome and largest correction are in its own log).
- **[The port drifts from the Python and nobody can say why]** → Part by part on the same input, one update from an
  exported state, the probes per source (D8). No part is built on an unchecked one.
- **[The floor is large]** (two Python fits differ by decimetres in the stretch without relief, as two starts did:
  0.7 m) → Then the whole-fit comparison is weak there, and the weight lies on "one update" and on the gates' measures.
  Said in the result, per stretch.
- **[Weeks of C++ on a method shown on one recording]** → The user's decision of 2026-12-03, with this named. The
  stage stays off by default until a second recording (A.5); the Python chain stays for changes of the method.
- **[A later change to the method must be made twice]** → Python first, then the port, checked by the same
  comparison. The comparison tools are kept as part of the kit.
- **[Rounding differs between numpy and Eigen]** → Tolerances, not identity; fixed sums' order makes dMapper's own
  result repeatable.
- **[No rest in a recording]** → The load fails with the reason (D3). What a default-on form does then is a question
  for A.5.
- **[The time is unknown]** → Measured at gate 2; reported in the log and the results file. Not traded against
  precision.
- **[Settings grow]** → Nine new settings, the rest constants (D1); the settings audit reads them later.

## Migration Plan

Nothing migrates: the stage is off by default, the baselines do not change, and no file format changes (the results
JSON gains a block only when the stage is on). Removal of the standing hold, if decided, removes two settings from the
TOML tables (a file that still names them: the loader's usual handling of an unknown key, checked in the task).
Rollback is the setting.

## Open Questions

For the user, before the tasks start:
1. **The standing hold:** remove it (proposed), or fix R1 and R2 and keep it?
   **Decided by the user, 2026-12-06: remove it** (task 1.7).
2. **The per-update gyro bias and accelerometer offset in the Python fit's saved moves** (`per-term-probes` 2.3):
   save them? D8's "one update" check needs it. Proposed: yes; one result file of the Python fit gains two arrays.
   **Decided by the user, 2026-12-06: save them** (done under `per-term-probes` 2.3).

Decided later, at their stops: the tolerance of the whole fit (from the floor); the limits of gates 3 and 4; what
happens if the loop-closed start fails; `blind-stretch-zigzag`.

`blind-stretch-zigzag`: stays parked (the user, 2026-12-08, at 7.4): the fine-time step it repairs is off with the
stage on, but a one-pass stretch (Livox 3, Livox 4) is not fitted by the stage, and the fine-time step may be what such
a stretch needs.

## Recorded weaknesses after the gates

As stage D's table ("Recorded weaknesses, and what stage A has to add", archived `passage-fit-portions`), carried as it
stands after the gates of 2026-12-08. Stage A ported the Python method and added nothing to it; the rows stage D left
for stage A are open unless a row below changes them.

| Weakness | What happens meanwhile | Where it is recorded / what would fix it |
|---|---|---|
| Stage D's rows: no common solve over portions, grouping by walked lines, a room or stretch too long for one fit, the far end of a long carried piece, shared biases, a weak window outside a stretch, a vertical passage, the recess on frozen returns, the handle in a short margin (R35) | As in stage D | Stage D's table; unchanged by the port |
| Whether a portion is fitted depends on the free memory (R33, stage D) | **Closed by D6:** a portion is refused by its size, known before the fit; a failed allocation stops only that portion | D6, R51 |
| A stretch walked once (stage D: "measured on a recording, then decided") | **Measured on Livox 3:** not fitted; the stations' placement is written (R49) and is worse there than the loop closure's: wall pairs median 8 mm (loop closure with every edge) to 20 mm, one wall piece 0.42 m apart against 0.22 m | `docs/regions/back-end.md` Known flaws; to fix in its own change: a portion that is not fitted keeps the loop closure's result and its loop edges (the user, 2026-12-08) |
| Loop edges in a blind stretch are not used (`loop_closure_skip_blind_edges`) | Fewer edges hold a one-pass stretch (Livox 3: 77 -> 52 loops, wall pairs median 8 -> 16 mm) | Same change as the row above |
| No stations where no two views tie a stretch (Livox 4) | The stretch stays as the loop closure left it; the portion is fitted from there and was contradicted in height (-2.0 -> -5.6 cm), not published | Stage D's row "a stretch walked once"; the next passage recording |
| The revisit fit's gyro bias derivative is an approximation, about 2x off on z in a turn | Followed as the Python has it | back-end Known flaws; fixed in the Python and the C++ together, reference runs again |
| The fit reads the gyro without `gyro_scale_*`, the stations rounded as the Python prints them, the witness on 4-decimal values | Followed as the Python has it (step differences 1.3-4.7 mm per update) | back-end Known flaws; same fix as the row above |
| The C++ fit's stations cost above the Python runs' (85.5 / 81.5 against 60.7-71.5 on recording 9) | Positions within the tolerance; accepted as open by the user (2026-12-07) | More C++ draws (a night's run) |
| The fit's own floor: starts 1e-9 m apart end up to 0.43 m apart along inside a blind stretch | The port is judged within that floor (D8), not bit for bit | D8; a method change |
| A recording with one rest | The gyro bias is held constant from that rest (Livox 3: start only; Livox 4: end only) | D3; the field procedure asks for both |
| Not on by default | A user turns it on with `livox-vertical-passages.toml` | Roadmap A.5: a second passage recording |
