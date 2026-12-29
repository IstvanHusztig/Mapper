# tools

## complexity_check.py

The complexity ratchet for C++ changes (the user, 2026-12-16). Measures with lizard every function of the C++ files a change touches, before and after: cyclomatic complexity (limit `--ccn 15`), lines of code (`--nloc 100`), parameters (`--params 8`). A change fails when it adds a function over a limit or makes one that is already over a limit worse in that measure; old functions over a limit that it leaves as they were are listed, and one brought within is named. `python tools/complexity_check.py` compares the working tree with HEAD (before a commit), `--range a..b` a branch before its merge, `--all` lists every function over a limit under `src/` (130 on 2026-12-16). Exit 0 / 1 (added or made worse) / 2 (bad use, or lizard missing). Needs lizard (`python -m pip install --user lizard`; an exception to "pure Python", the user's decision). Used by the `clean-code-reviewer` agent before a commit that changes C++ code. Tests `tests/test_complexity_check.py`.

## eval_odometry.py

Quality metrics for dMapper results. Pure Python 3, with no extra packages.

### 1. Export the point cloud to ASCII (optional, needed for the cell metrics and PNG)

With the CloudCompare command line, from Git Bash:

```
"/c/Program Files/CloudCompare/CloudCompare.exe" -SILENT -AUTO_SAVE OFF \
  -O "<result_folder>/scan_lio_0.laz" \
  -C_EXPORT_FMT ASC -SEP SPACE -PREC 4 \
  -SAVE_CLOUDS FILE "\"<result_folder>/scan_lio_0.asc\""
```

The escaped inner quotes are required: `-SAVE_CLOUDS FILE` splits its argument on spaces, so a path such as `raw data/43/...` would otherwise be read as two file names and nothing is saved. The export has the columns `x y z intensity gps_time`.

### 2. Run the metrics

```
python tools/eval_odometry.py "<dataset_folder>" "<result_folder_A>" "<result_folder_B>" --png compare.png
```

- `<dataset_folder>` is the input folder of the run (the one containing `imu*.csv`).
- Pass any number of result folders. The PNG shows their top views side by side: red is before `--tsplit` seconds (default 10.5), cyan is after.
- `--zmin/--zmax` select the Z section used for the cell metrics (default -0.3..0.7 m).
- `--window` sets the nodes per optimization window (`threshold_nr_poses`, default 360).
- `--json` prints the metrics as JSON.

| metric | meaning | better |
|---|---|---|
| jitter | median / p99 yaw change between consecutive trajectory nodes [deg] | lower |
| win diff | mean per-window LiDAR-vs-gyro yaw difference [deg], and windows > 3 deg. The gyro is bias-corrected when the results JSON holds `gyro_bias_per_window` | lower |
| end spikes | yaw of each window's last node vs the median of nodes 30..60 before it [deg], and count > 3 deg | lower |
| final yaw | total LiDAR yaw vs total (bias-corrected) gyro yaw [deg] | closer |
| cells 3/5/10cm | occupied top-view cells of the Z section, for the same scene | lower = sharper |

The IMU timestamps must be strictly increasing. Recordings from dLidar builds before the timestamp fix must be repaired first.

## convergence_summary.py

How many Levenberg–Marquardt iterations the windows of a run needed. Pure Python 3. Run dMapper with `log_iteration_convergence = true` in `[lidar_odometry_debug_info]` (a copy of the settings file is enough), and keep the console output:

```
dMapper-cmd "<input>" "<params_with_the_setting.toml>" "<output>" > run.log
python tools/convergence_summary.py run.log [--top 10] [--bin 5]
```

It prints:
- the median, p90 and max of two counts per window: **settled after**, the iteration after which the poses stay within 0.1 mm / 0.001° of the window's result, and **delta < 1e-2 after**, where `convergence_delta_threshold = 1e-2` (fast mode) would stop the window;
- a histogram of each;
- the windows with the largest pose error at that fast-mode stop.

The run's results are the same with the setting on or off; only the parameter file in the output records it.

## stop_rule_table.py

What `window_settled_step_m` would save and leave out, from one run with all iterations. Pure Python 3. A run or a replay with `log_iteration_convergence = true` writes `window_iterations.csv`; with `log_window_terms = true` also the `window_features.csv` that `--weak` reads:

```
python tools/stop_rule_table.py <result>/window_iterations.csv [--limits-mm 0.1,0.03,0.01] [--weak <result>/window_features.csv]
```

Per limit: the iterations (mean, p95), the windows that never settle, the error left per window (median, p95, largest) and the largest signed sum of it along the travel over a run of weak windows. Each window is judged from the run's own start, so what the following windows make of the difference is not in the numbers: a run with the limit shows that. Tests `tests/test_stop_rule_table.py`.

## fix_imu_timestamps.py

Rebuilds a steady sample clock for an `imu*.csv` whose timestamps are arrival times (bursts of samples ~0.02 ms apart followed by gaps, or clock corrections applied as jumps). Pure Python 3.

```
python tools/fix_imu_timestamps.py "<input_folder>/imu.csv" -o "<new_folder>/imu.csv"
```

- Every sample is acquired no later than its own arrival and no later than any later arrival minus the periods in between. The new time of each sample is the tightest such bound over the next `--window` seconds (default 0.5). Dropped samples only make the bound looser, so they need no special handling.
- The sample period is fitted from the lower edge of the arrival times over the whole file.
- `timestamp` gets the new time, `timestampUnix` is shifted by the same amount; all other columns are copied verbatim. A partial last line (recording cut off) is dropped. The original file is never modified.
- It prints the step statistics before and after and how much later the samples arrived than their new time.
- Write the output into a **new** input folder together with copies of the LAZ files: every `.csv` in an input folder is read as IMU data.

## imu_time_offset.py

Measures how far the IMU timestamps of a recording are off against its LiDAR timestamps, and how well the accelerometer agrees with a result's trajectory. Pure Python 3.

```
python tools/imu_time_offset.py "<raw data>/44" "<raw data>/44_baseline" [--shift-ms S] [--from T0 --to T1] [--no-prediction]
```

- The trajectory files are chunk-relative; the tool places them with `session_poses.mrp`. The accelerometer is rotated into the world with the trajectory's rotations (one node per IMU sample).
- **Prediction:** from p(t0), v(t0), the error of predicting the trajectory h = 0.1 to 5 s ahead, by constant velocity and by integrating the accelerometer.
- **Coherence:** per frequency band and axis, the coherence and gain between the trajectory's acceleration and the accelerometer. A good trajectory follows the walk at 0.3 to 2 Hz (vertical coherence about 0.9).
- **Delay:** from the cross-spectrum phase slope at 0.5 to 4 Hz. Negative means the IMU stamps are late against the LiDAR's.
- `--shift-ms` tests an offset (the prediction error is smallest at the true one); `--from/--to` restricts the analysis to a time range, so running it per segment shows a drift.
- **Found with it on 2026-10-09:** the IMU of recording 44 was 79 ms behind the LiDAR at the start and 52 ms at the end. A per-window yaw check with `eval_odometry.py` against shifted gyro data agreed (minimum at 80 to 100 ms). The recording was corrected with `restamp_imu.py`.

## restamp_imu.py

Corrects the IMU timestamps of a recording by a measured lag d(t) = A + B·t against the LiDAR (from `imu_time_offset.py`). Pure Python 3.

```
python tools/restamp_imu.py "<original>/imu0001.csv" "<raw data>/44/imu0001.csv" --offset-ms 79.4 --drift-ms-per-s -0.0983
```

- `timestamp` and `timestampUnix` [ns] are reduced by d(t), t in seconds from the first sample. Samples that would fall before zero are dropped; the timestamps must keep increasing. All other columns are copied unchanged.
- The output must be a new file. Keep the original **outside** `raw data`, so a wrongly timed file can't be processed by accident. The originals of all unsynchronized recordings are in `dLidar/unsynced_archive` (35, 42, 43 and 44's original IMU file; see its README).
- `fix_imu_timestamps.py` is a different repair: it removes bursts by rebuilding a steady clock from the arrival times. It doesn't align the IMU with the LiDAR, and its fitted period can drift.

## merge_chunks.sh

Merges the chunk clouds of a result folder into one LAZ in world coordinates, using the CloudCompare command line. Each `scan_lio_N.laz` is stored relative to its chunk's first pose; `session_poses.mrp` holds those poses.

```
tools/merge_chunks.sh "<result_folder>" ["<output.laz>"]
```

The default output is `<result_folder>/scan_lio_merged.laz`. Set `CLOUDCOMPARE` if CloudCompare is not installed in `C:\Program Files\CloudCompare`.

## trajectory_seams.py

Shows where two results of the same recording disagree in position, which `eval_odometry.py` (yaw only) can't: a stretch of the path that lags or leaps by decimetres draws a ghost wall where the path passes the same place again. Pure Python.

```
python tools/trajectory_seams.py "<raw data>/44/lio_result_2" "<raw data>/44/lio_result_3"
```

- The first folder is the reference; each further folder is compared pose by pose (same recording and settings, same number of poses).
- Strict (2026-11-21): timestamps are read exactly from the CSV text (Decimal nanoseconds). A result with another number of poses, a timestamp that differs from the reference's, timestamps not strictly increasing, a malformed row or a non-finite value is refused (`refused: <reason>`, exit 2), not compared with a warning as before. Two timestamps are the same when they are less than half a nanosecond apart (2026-12-09; the clock counts whole nanoseconds, and a writer may print 1001548910 as 1001548909.9999998808; one nanosecond is still refused). `validate(rows)` is the check; `compare` also returns `seconds_above_<cm>` per threshold (the time spent above it). `snapshot_trajectory.load_snapshot` reads an `odometry_snapshot.bin` into the same rows, so `perturbation_sweep.py` compares the odometry stage and the final stage this way.
- Per result it prints the route length, the largest position difference with its time and the reference position, the first time the difference exceeds each threshold (`--thresholds`, default 5, 20 and 50 cm), and the longest stretch above the first threshold.
- `--window T0 T1` (repeatable; `passage-fit-portions` D9): T0 and T1 are seconds on the clock of the stamps as they are (the
  chain's clock, the capture's node times), **not** seconds from the first pose, which is what the other times of this tool
  count. Per result it then also prints the largest 3-D position distance of the nodes inside the windows (T0 <= stamp <= T1,
  the union of the windows) and of the nodes outside them, each with the number of nodes compared, its stamp and the
  reference position; a part without a node is `NOT MEASURED`, not zero. `compare(ref, res, thresholds, windows)` returns the
  same as `['windows']['inside' | 'outside']`. A window with T0 > T1 or a non-finite bound is refused (exit 2). Without the
  option the output and the returned keys are those of before. Test: `tests/test_verification_tools.py` (`SeamsWindows`:
  stamps that do not start at zero, a planted difference inside and another outside a window, the union of two windows, an
  empty part, the output without the option).
- Used for `odometry-stall-fix`: a `/fp:fast` and a `/fp:precise` build of the same code should stay within a few centimetres over the whole 44.
- Positions are world positions: each chunk's rows are placed with its pose from `session_poses.mrp`. Before 2026-10-10 the tool compared the chunk-relative rows, so it missed what loop closure moves (the chunk poses) and mixed frames in the route length. Earlier comparisons of loop-closure variants with it understate the differences.

## wall_pairs.py

Measures how far apart two visits of the same wall lie, from trajectory poses and a set of wall returns frozen once, so every trajectory of a recording is judged on the same walls and no cloud is read. Pure Python plus numpy and scipy (laspy for `freeze`).

```
python tools/wall_pairs.py freeze <result> <result>/map_quality_cache/wall_precision_+0.50.csv set.npz [--plan-walls]
python tools/wall_pairs.py measure set.npz <result or replay folder | odometry_snapshot.bin | label=path>... [--threshold 0.08] [--before T1] [--after T2] [--csv out.csv]
```

- `freeze` takes the returns of each `wall_precision.py` piece's visits (same side of the piece's line only) from the result's cloud and trajectory and stores, for each return, its time, trajectory node and position relative to that node. Pieces and pairs that do not match the table are left out and counted. `--plan-walls` keeps only pieces on the plan's walls (the table must come from `wall_precision.py --plan`).
- `measure` places each return with the trajectory, brings each pair into the earlier visit's node frame (a rigid move of the whole trajectory gives zero) and takes the difference of the two visits' median positions along the piece's normal. Per trajectory: median, 90th percentile and the number of pairs at or above the threshold, for all pairs and with `--before` / `--after` for pairs by time; then the pairs that cross the threshold between trajectories. A trajectory whose node times differ from the set's is refused.
- Not accuracy: it is agreement between visits on the frozen set. A set chosen on one result favours that result's walls, so freeze the set before the variants are run; its origin is printed with every table.
- Use: a loop closure replay's trajectory (`--replay-loop-closure` writes it) and the run's own, in seconds each.
- Not tied to one map (2026-11-23): a set frozen on one map only admits wall pieces whose visits lie within 0.2 m there, so that map cannot show a gap above about 0.37 m while another variant can (the count favours the map the set was chosen on). `freeze-union <out.npz> [label=]<result>=<piece csv>...` freezes several results (each with its own cloud and piece table, one node grid) and merges them: a pair of a later origin is the same wall pair as a kept one when its two visits share at least 50 % of the smaller visit's returns (by point time; the returns are the same measurements in every map) with the kept pair's two visits, and is then counted once; every origin is stored and `measure --by-origin` prints the pairs found in, and only in, each map. A piece split differently in two maps and overlapping by less than half is kept twice. `measure` also prints, per class, the count at or above `--severe` (30 cm) and the largest |gap|; the first three numbers are unchanged.
- Plan-independent contacts: `python tools/contacts_to_wall_pairs.py <contacts.pkl> <sample.npz> <trajectory> <out.npz> [--local-shift X Y Z] [--node-ties ties.npz]` turns the 852 revisit contacts of the earlier Livox 4 study (four storeys, found without a plan) into a set `measure` reads (one pair per shared cell, a contact's gap the median of its cells', a class per storey; `--before/--after` use the contact's own time ranges). Checked against that study's own gaps: equal to 4e-15 m on 852 contacts for three trajectories (96 / 6, 9 / 0, 63 / 2 at 8 / 30 cm).
- One identified wall: `python tools/landmark_check.py freeze|from-cohort|measure` (a cohort of returns with the expected line of the wall in the reference result's world frame, from a plan fit; per trajectory the signed median and 90th percentile of |distance| and the change of the median against the first trajectory). The absolute value depends on the plan alignment (fixed for all trajectories compared); the change between trajectories does not. One wall is one feature, and a wall that helped choose a variant is a selection check.

## run_health.py: the limits, stage durations and time limit

The limits a run is judged by are the run's own: every run, replay and cancelled run logs `window verdict limits: bend
3 deg, severe bend 10 deg, speed 2.5 m/s, gyro bias 0.5 deg/s, bent share 0.01, chi2 median 5, chi2 p95 20, weak ratio
0.45` (the values of `VerdictLimits` in `src/domain/window_verdict.h`), and `run_health.py` judges with them. A
`--max-*` option given on the command line beats the log; a log without the line (an older build) gets the defaults,
which a test requires to equal `VerdictLimits`. The row `limits` says which: `from the run's log`, `defaults (the log
has no limits line)` or `command line: ...`, and lists the eight values in use; the row labels carry the values
(`windows faster than 2.5 m/s`). With several limits lines the last counts and the row says so; a malformed one is an
error.

Besides the odometry readings, the table has two rows from the log: `stage durations` (the `stage durations: loading .. s, odometry .. s, loop closure .. s, consistency .. s, saving .. s` line every run logs; a stage that did not run prints `n/a`) and `windows stopped at the time limit` (0: the result does not depend on the machine's load; n > 0: it does, since the per-window time limit ended iterations). The count comes from the dedicated line, or from the `time limit` count of the window verdict summary when the line is missing; a log with neither is NOT MEASURED. Both rows are descriptive: no trigger, no change to the exit code.

## cloud_from_trajectory.py

A point cloud for a trajectory that has none of its own: a loop closure replay (`dMapper-cmd --replay-loop-closure`) or an odometry
snapshot (`odometry_snapshot.bin`). It carries the points of a result's `scan_lio_merged.laz` from that result's trajectory to the
other one; each point keeps its position relative to its own node (the last node at or before its time). Both trajectories must have
the same node times (same recording, same cut); the output keeps the source cloud's header and attributes.

```
python tools/cloud_from_trajectory.py <result folder> <result/replay folder or odometry_snapshot.bin> <out.laz>
```

Checked on a loop closure stage against dMapper's own cloud of that stage: within 0.2 mm (the file's resolution); about 25 s for
56 million points. It moves points; it does not register them again. Tests: `CloudFromTrajectoryTests` in
`tests/test_verification_tools.py`.

## reflectivity.py

The normalized reflectivity of a finished result (change `reflectivity-normalization`, level A): the reference the later
dMapper setting is checked against, and the tool for the reading on a real recording. It reads `scan_lio_merged.laz`
(`intensity`, `gps_time` in ns), the trajectory (`trajectory_lio_*.csv` with `session_poses.mrp`) and the lever arm
(`lidar_imu_lever_arm_*` of the written `dMapper_params_*.toml`), and writes a copy of the merged cloud to another folder:

- the sensor's origin per point: the node at or before the point's time, its pose applied to the lever arm; the range is
  the length of the beam;
- the normal: the cloud thinned to a voxel grid (centroids), a PCA over the voxels within the radius (the voxel itself
  included); fewer than the minimum of such voxels or a flatness (smallest eigenvalue over their sum) above the limit
  leaves the voxel without a normal;
- normalized = raw / max(cos(incidence), cos(max incidence)) / (range / range_ref)^k (off by default, k = 0; the range
  factor divides, so correcting a raw value that falls with range needs k < 0), scaled so that its median equals
  the raw median over the reliable points under the near-normal limit (the factor is printed); written rounded to
  `intensity`;
- the copy's extra fields: `raw_intensity` (uint16), `range_m` (float32), `incidence_deg` (float32, NaN without a normal),
  `mark` (uint8). Positions, times and every other field are as read.

```
python tools/reflectivity.py <result folder> <output folder> [options] [--range-reading] [--views-reading]
```

| Option | Default | |
|---|---|---|
| `--min-range-m` | 1.0 | nearer points: mark 1 |
| `--max-incidence-deg` | 75 | more grazing points: mark 2 |
| `--normal-radius-m` | 0.10 | PCA radius |
| `--normal-voxel-m` | 0.02 | thinning grid of the normals |
| `--min-neighbours` | 10 | voxels within the radius, itself included |
| `--flatness-max` | 0.05 | above: mark 3 |
| `--saturation-value` | 151 | raw at or above: mark 4 (Livox: 151; the L2: 255) |
| `--range-k`, `--range-ref-m` | 0 (off), 10 | the range factor: divides by (r / r_ref)^k, so a fall-off with range needs k < 0 |
| `--near-normal-deg` | 30 | points of the scale and of the range reading |
| `--lever-arm X Y Z` | from the settings file | |
| `--range-reading`, `--range-bin-m` | off, 1.0 | median raw and normalized per range bin, reliable points under the near-normal limit |
| `--views-reading`, `--views-voxel-m`, `--views-gap-s`, `--views-min-points` | off, 0.05, 20, 3 | per voxel seen in two passes more than the gap apart, the difference of the passes' medians, raw and normalized |

**Marks** (the first that applies wins): 0 reliable, 1 near, 2 grazing, 3 no stable normal, 4 retroreflected or
saturated. A marked point keeps its raw value in `intensity`. The tool prints the parameters, the share of voxels with a
normal, the scale factor, the share of each mark and the readings asked for.

It refuses (exit 2, before writing) a result without its merged cloud, trajectory, settings file (unless `--lever-arm` is
given) or point times, and an output folder that is the result folder or inside it; the result folder is only read.
About 15 s for 2 million made-up points (the normals take most of it, about 23 µs per voxel).

**What it is not:** it changes nothing in dMapper's output; the setting `[output] normalize_reflectivity` comes later
(the change's group 3) and is checked against this tool. It is a reading of the reflectivity, not a statement about the
map. Tests: `tests/test_reflectivity.py` (a Lambertian plane seen from several positions equal within 1 %, two materials
at a factor of 2 within 2 %, a point at 80° marked grazing, a saturated value marked, the copy's points and fields with the
source folder unchanged, missing inputs refused).

### The measured response (`--response fitted`)

Change `reflectivity-fitted-response`: instead of the cosine and the scale, the value is divided by the factors of range
and of angle **measured on the result itself**. The fit is `tools/reflectivity_response.py`, the reference of dMapper's
`reflectivity_response = 'fitted'`.

- **What is compared:** the points of one piece of surface (a 5 cm voxel of one output chunk) seen from several places.
  `log(raw) = level(piece) + f(range) + g(angle)`; the pieces' levels are eliminated, so a dark floor that is always near
  is not taken for an effect of range.
- **The table:** range in bins of 2.5 cm from 0.3 to 3 m and 10 % wider each above, to 60 m; angle in bins of 2.5° to 80°.
  The range factor is 1 at 2-2.5 m, the angle factor 1 at 0-2.5°. Between the bins' centres the factor is interpolated; the
  angle is fitted as that line itself.
- **Measured or not:** a bin is measured with at least 2000 points of the fit and a standard error of at most 5 %; a bin
  that no piece connects to the reference is not. The others take the nearest measured bin's factor. At most 20 million
  points enter (whole pieces, drawn by a hash of their place: the same ones in every run).
- **What is written:** `round(raw / (range factor × angle factor))`. Near and grazing points are corrected too, a point
  without a normal for its range alone; only a raw value at or above the saturation value is kept. No scale: the
  reference is fixed, so two results of one sensor are comparable.
- **The fallback:** with fewer than half of all points in measured range bins the response is not used. The log says
  `response NOT USED, the cosine instead` with the reason.

Two kinds of result, told apart by the tool:

| The result's chunk clouds | What the tool does | Output folder |
|---|---|---|
| carry `raw_intensity`, `range_m`, `incidence_deg`, `mark` (a run with `normalize_reflectivity`) | **the converter of older results:** reads those fields, computes nothing again; the saturation value from the result's settings file | a whole result folder dMapper opens: every chunk cloud and the merged cloud with the new `intensity`, every other file copied, the saved overview left out (dMapper builds it at the first opening) |
| do not | the merged cloud as above (origins, normals, marks), each point's chunk from its time | the merged cloud's copy |

```
python tools/reflectivity.py <result folder> <new folder> --response fitted [--no-merged | --response-only]
```

- `--no-merged` leaves the merged cloud out of a converted result; `--response-only` measures and writes the table alone.
- Both write `reflectivity_response.csv`: per bin `kind` (`range_m` or `incidence_deg`), `from`, `to`, `points` (all
  points there), `fit_points`, `factor`, `standard_error` (empty: not connected), `measured` or `nearest`, and `applied`
  (`fitted`, or `cosine` when the response was not used).
- Exit 0 written, 1 measured but not used (the table is written, no cloud), 2 refused (also `--range-k` with it, and an
  output folder that exists and is not empty).
- The log's three `response:` lines: the points and pieces of the fit, the bins measured, the share of the points in
  measured range bins; the references and how far the last round still moved the table; one piece's scatter as recorded
  and corrected.

**What the table says, and what not:** it says how this recording's values change with range and angle for the same
surface. It does not say why (a jump may come from the sensor, its firmware or the recorder), and its standard errors
take the points as independent, which they are not: they sort bins, they are no accuracy. The scatter in the log is
that of the fit's own points; a smaller number there does not prove more contrast in the picture. A near point's value is
rounded before the division: a raw 3 and 4 become 13 and 18 at a factor of 0.22, so dark, near places show coarse
steps.

Tests: `tests/test_reflectivity_response.py` (a planted step of 0.22 below 1.5 m found within 5 % on both sides, and
missed with the range left out of the model; a dark material seen from near and a bright one from far kept apart;
nothing to correct; range and angle going together; a bin no surface connects; no surface seen from two ranges; the
draw of the cap; the lookup) and the `FittedResponseTests` of `tests/test_reflectivity.py` (the converter's copy, the
near, grazing, normal-less and saturated points, the options, the refusals, the fallback).

## surface_pattern.py
The Python reference of the surface pattern (`use_surface_pattern`, OpenSpec change `surface-pattern-hold`, design
D2-D4) and its planted test with a known answer, on a saved result; no dMapper run.

    python tools/surface_pattern.py measure <result> --from T0 --to T1 --out answers.npz
    python tools/surface_pattern.py judge <answers.npz>...
    python tools/surface_pattern.py export <result> --from T0 --to T1 --every S --out <folder>
    python tools/surface_pattern.py chain <result> --from T0 --to T1

`export` gives the scans of the C++ port's check (`tests/surface_pattern_test.cpp`, the skipped case). `measure`, `judge`
and `chain` still read without the C++'s places between the cells; `export` has them. The file's head describes every
command. Test: `tests/test_surface_pattern.py`.

## place_after_lost_hold.py
The Python reference of finding the place again after a section without hold (`use_place_after_lost_hold`, OpenSpec
change `place-after-lost-hold`, design D1-D3), and the test with known shifts. Needs numpy, scipy and laspy.

    python tools/place_after_lost_hold.py section <result folder> <from s> <to s>
    python tools/place_after_lost_hold.py planted <result folder> <from s> <to s> --count 40 --seed 1 --out rows.csv

`section` prints what the windows after the section answer; `planted` moves the later windows by a known 0.2-1.5 m at
random times and counts the answers that bring them back. Seconds are of the recording's clock. The points come from the
result's clouds, placed with the odometry's own poses (the window record). The tool has no counterpart of the C++'s
check of the second window's later half (design D3, tracker R76). Test: `tests/test_place_after_lost_hold.py`.

## loop_graph.py

dMapper's loop closure pose graph in Python, to prototype a rule in minutes before any C++. It reads a loop closure capture
(`loop_closure_capture.bin`), builds the graph of `optimize_loop_pose_graph` for a list of kept edges (default: a replay folder's
`loop_closure_edges.json`; an edge is `i-j`, or `i-jx` cross floor; also a json or a text file of `i j [x]` lines), solves it, and
puts the correction onto every node as `close_loops` does.

```
python tools/loop_graph.py solve <capture> <replay folder or edge list> <out folder> [--drop i-j]... [--loop-scale i-j=s]... [--odo-sigma M DEG] [--kernel-scale K]
python tools/loop_graph.py loo   <capture> <replay folder or edge list> [--csv file] [--top N]
python tools/loop_graph.py check <capture> <replay folder>
```

- `solve` writes a trajectory folder (`session_poses.mrp`, `trajectory_lio_0.csv`) that `wall_pairs.py measure` and `cloud_from_trajectory.py` read like a replay's.
- `loo` prints, for each kept edge, its innovation predicted from the rest of the graph (weighted norm, and in metres) and the cost change. A disputed edge is not thereby a false one.
- `check` solves the replay's kept edges and reports the largest node difference to the replay's own trajectory.
- Hooks in the module for prototypes: a scale per loop edge's information, a sigma or a 6x6 per odometry edge, a given 6x6 per loop edge, the robust kernel.
- `read_capture` reads capture formats 1 to 4. Format 4 (a run with `loop_closure_fine_time_placement`) adds the fine-time step's score curves as `Capture.fine_time` (None when absent): the pose graph's segment poses and the eligible runs they were computed for, and per run's support the offset grid, the reference patch count and per window the training and held-out curves with their patch and matched counts; a replay with the step on uses them only for the same graph result and runs (else it exits 1, naming the cause). Format 2 carries the windows' readings (`Capture.readings`: information ratio, weak axis, at rest, placed move, duration, indexed by window from 0; `present` is false for a format 1 file), which the blind-stretch rule (`loop_closure_odometry_from_readings`) uses. Format 3 adds each try's information per source window: `tries[key]["Hw"]`, shape (windows of segment j, 3, 3), the translation block of the try's `H` summed over each window's points in the same refinement iteration (their sum is `H[:3, :3]` to rounding; shape (0, 3, 3) for a try not registered); a try of format 1 or 2 has no `Hw`. `check` and `solve` use fixed odometry sigmas unless the caller passes the steps' information.

Checked on a real capture (182,880 nodes): `check` 0.005 mm, 2.4 s; `loo` about 27 s. Limits: no registration (the transforms are the
capture's), no choice of edges, no pruning or dropping by residual, no consistency, no replay; it takes the kept edges as given. Jacobians
are central differences and the solve a sparse LU, not dMapper's analytic ones and Cholesky. The result is dMapper's solution for those
edges, not a statement about the map; a rule that survives is built into dMapper and confirmed by the replay and one reprocessing.
Tests: `LoopGraphTest` in `tests/test_loop_graph.py`.

## loop_fine_time.py

The prototype of the loop closure's fine-time placement (OpenSpec change `loop-closure-fine-time-guard`), written to the frozen rule
`experiments/consistency/livox4_lever/fine_time/RULE.md`. For each weak run of the readings rule with a sigma of at least 1 m it
compares the scans of every window of the run, and of 6 windows on either side, with surfaces across the run's axis that windows at
least 12 s away saw, fits a smooth profile of offsets along the axis (zero at both ends), reads every kept loop edge that touches the
stretch at the times of its own information, and applies the profile if the held-out points improve and no edge is contradicted.

```
python tools/loop_fine_time.py <capture> <trajectory folder> <replay folder or edge list> <recording>/cache <out folder>
                               [--coupling C] [--min-matched N] [--min-sigma M] [--rebuild-information]
```

- Inputs: a capture of format 2 or later (it carries the readings), the trajectory after dMapper's loop closure **without** the fine-time
  step (a result or replay folder; for a capture of a run with the step on, a replay with `loop_closure_fine_time_placement = false`),
  the kept edges as `loop_graph.py` takes them, and the recording's `cache` folder (`intermediate_points_<w>.cache`; any run or
  `--from-snapshot` run on the recording writes it, a GUI run clears it; the points do not depend on the odometry's settings).
- Outputs: `trajectory/` (read by `wall_pairs.py measure` and `cloud_from_trajectory.py`), `windows.csv` (each window of a stretch: offset,
  supported or not, patches, scores before and after, the offset its curve prefers alone), `edges.csv` (per edge: residual at the first
  pose, time-support residual before and after, limit, informed share, class, share of the information per source window),
  `summary.json` (each eligible run: applied, unchanged, not timed or not applied, with the cause).
- The first three options are readings beside the rule, not settings to tune.
- The edges' information per source window is dMapper's own when the capture carries it (format 3 on: its last refinement pass's);
  otherwise, or with `--rebuild-information`, it is rebuilt from the points at the registered pose (on a real capture the two give the
  same time-support residuals within 0.007 m).
- Checked against dMapper's step on a real capture (37 windows, 22 edge rows, 182,880 nodes): the same offset in every window, the same
  classes, node positions within 1e-9 m. About 30 s.
- Limits: no registration, no pose graph, no pruning (the trajectory and the kept edges are taken as given). The reference shares the
  map's errors: the result is agreement between visits, not accuracy.

Tests: `tests/test_loop_fine_time.py` (the pieces on constructed numbers; a synthetic corridor walked out and back: an error inside the
blind stretch is taken out to one grid step, a right trajectory stays, a corridor without anything across it is not timed, equal door
jambs at equal spacing move nothing).

## loop_time_support.py

The prototype of the loop closure's time-support limit (`loop_closure_time_support_limit`, OpenSpec change
`loop-edge-time-support-limit`). A kept loop edge whose source segment lies in a weak run of the readings rule is read along the run's
axis at the times of its registration's information (the time-support residual, as dMapper's `loop_edge_time_support`); among the edges
beyond their limit (the edge's sigma along the axis × `loop_closure_max_residual_m` / `loop_closure_edge_sigma_m`) the one furthest
beyond it is taken out, the pose graph is solved again and the rest read again, until none is beyond.

```
python tools/loop_time_support.py <capture> <replay folder or edge list> [--out folder] [--json file] [--rule-off]
```

- The edges are the kept ones (after dMapper's pruning and match check), as `loop_graph.py` takes them. It prints every reading with the
  rule off, what each round takes out and the readings left; `--out` writes the trajectory folder after the rule (`--rule-off`: with
  every kept edge) for `wall_pairs.py measure` and `trajectory_seams.py`; `--json` the readings and the edges taken out.
- No registration, pruning, match check, fine-time step or consistency: dMapper's solution for the edges left, not a statement about
  the map. An edge read by its target segment only is not read. A capture without per-window information (format 1 or 2) is refused.
- The C++ rule gave the prototype's trajectory (0.000 m) on the four of one recording's seven noise-floor runs that were compared.

Tests: `tests/test_loop_time_support.py` (a stall as one weak run; an edge wrong inside its source segment is taken out and the others
kept; one right where its information lies is kept; one without information along the axis is kept; the refusal).

## passage_stations.py

Places each blind stretch of a walk along its passage from the faces across it (OpenSpec change
`passage-stations-and-standing-hold`); the chain's `stations` step runs it. It reads a run's loop closure capture and the
recording's `cache` (the windows' points), no dMapper run.

```
python tools/passage_stations.py <loop_closure_capture.bin> <recording folder> [--out FOLDER] [--trajectory]
                                 [--stretch N] [--leave-out T0 T1] [--cache PKL] [--speeds] [--at T ...] [--set NAME=VALUE]
                                 [--start FOLDER]
```

- The blind stretches come from the capture's window readings (information ratio below 0.05, axes within 20 degrees,
  joined over at most 10 s of windows that are not weak, at least 5 s of weak windows). Each is placed along its own
  direction, over its times plus 5 s on either side.
- `--out` writes per stretch `faces_<n>.csv`, `ties_<n>.csv` and `placement_<n>.csv`, and with `--trajectory` a trajectory
  folder (`trajectory/`) with the nodes moved along the direction, for `cloud_from_trajectory.py` and the fit.
- **`stretches.csv`** (`passage-fit-portions` D1; written with `--out`, whatever else is asked): one row per blind stretch,
  `stretch` (its number), `t_first` and `t_last` (the first window's start and the last window's end, seconds on the
  capture's clock), `direction_x`, `direction_y` (the direction the placement applied, after the faces turned the weak axis,
  written with `repr` so that reading the text back gives the same floats), `weak_windows` and `placement_file`. A recording
  without a stretch gets the file with its header only; the chain and the fit tell that from a stations run that did not
  finish (no file). With `--stretch N` only that stretch is placed and only its row is written. The placement, the other
  files and the trajectory are as before (a test compares them with the code before the change).
- **`--start FOLDER`** (`passage-fit-stage` D2): the nodes' poses come from a trajectory folder of the trajectory tools (one
  row per node, read by `revisit_fit.py`'s `load_track`, which refuses another node count or stamps more than 1 us off)
  instead of the capture's; the rays, the increments, the gauge and `--trajectory` follow it, the readings and the points
  stay the capture's. Without it every output is as before; with a start equal to the capture's nodes, byte for byte the same.

Tests: `tests/test_passage_stations.py` (the stretches, the faces, the joins, the placement on made-up readings) and, for
`stretches.csv`, `tests/test_passage_chain.py` (`StretchesFile`: `main` on a stand-in run with two stretches and with none).

### revisit_fit.py: a portion's fit and the check between two sides
`fit ... --stations F --stretch N [N ...] [--trajectory START] --set end_handle_s=10 [--last-level L] [--force-memory]`.

Each knot takes the direction of the stations' stretch it lies in, or of the nearest stretch outside them. The stretches come from `stretches.csv` (columns `stretch, t_first, t_last, direction_x, direction_y, weak_windows, placement_file`; the placement file relative to the stations folder). Each direction is turned by the start's yaw against the stations' trajectory, and only those stretches' placements are read.

With `end_handle_s > 0` (one range only), the walk before and after the range moves rigidly with the mean rotation and shift of the first and last `end_handle_s` of fitted nodes, blended in over that time. The pose across each end of the range equals the start's.

`trajectory/` is the whole walk. `revisit_pieces.csv` gives, per side: the shift, the turn, the rotation's spread, its lever to the farthest node, the blend's largest rate, and the pose across the end. A warning is printed above `piece_move_warn_m` (1.0) and `piece_turn_warn_m` (0.10).

`revisit_state.npz` names its start key, range and stretches. `--resume` refuses a state of another start, range or stretch list. It also refuses a state written before these names existed, naming the file; run such a fit again without `--resume`.

Before each update, the size of the pair rows and the normal matrix is compared with the free memory. If it does not fit, the fit stops with the sizes and writes nothing, unless `--force-memory` is given.

Above `--set dense_max_unknowns` (12000) an update's normal matrix is solved sparse (SuperLU) and the sigmas at the end come from solves for the knots' blocks; up to it, the dense solve and the full inverse. Above the size the memory guard counts SuperLU's reservation, 750 bytes per matrix entry (2000 entries per unknown before the matrix exists), and checks it again just before the factor using the matrix's own entries. The whole need is compared with the free commit (RAM and page file not yet committed), and the need without the reservation with the free physical memory.

`check --range A B --range C D --between`: only pairs with one view in each range count. `revisit_check.csv` gains the columns `sigma_m` and `voxels` and three `between` rows (along, sideways, vertical): the later range's displacement, each direction from the pairs facing it. The sigma treats voxels as the independent units: a sandwich over them with the small-sample factor G/(G-1) for G voxels. `n` is the number of pairs facing that direction and `voxels` the distinct voxels (of the earlier view) they come from; a direction with fewer than `min_voxels` (5, `--set min_voxels=`) voxels has value and sigma `nan`. `nan` means NOT MEASURED (in `voxels`: the rows other than `between`).

Without these options, the outputs and the results are unchanged.

### revisit_fit.py: probes, live and from a saved fit

Change `per-term-probes`, group 2. The fit is a producer of the solve probes (`term_probes.py`, `tools/probes/`, the row
form in `probe_lib.py`).

**Live:** `fit ... --set probes=share,pairs --set probe_range=146,150 --set probe_stretch_s=0.2`.
- `probes`: names of `tools/probes/` (a misspelled one stops the fit before any file is read, listing the known names),
  and `term_share`, the fit's built-in probe: `revisit_terms.csv` as before (also on with the rule's `term_table`, the
  default).
- `probe_range` (default: the whole walk) and `probe_stretch_s` (default 2 s): as `term_probes.py`. The probe settings
  are not part of the rule: the saved state is the same with or without them.
- Each update hands the probes a read-only snapshot (design D1, D2). Its sources are the five pair classes, `gyro`,
  `accelerometer`, `stations and ties`, `other priors`, `the start's prior` and `the stay` (1e-3 on every unknown's
  diagonal); each has its normal matrix and gradient, and together they add up to the update's own (D7b). The snapshot
  also holds the solved and the applied step; the limits `cap` (or `knot_cap` with `local_cap_s`) and `reversal_damping`
  per column, apart, whose product is each knot's take; and the columns per knot (rotation, translation), the gyro bias
  knots (each with the time span it reaches) and the accelerometer offset.
- Pairs are row identities only when a probe with many rows is on (`pairs`, `partner_switch`). There is one item per end
  of a pair whose nearer knot lies in the range. Its id is `block:ix:iy:iz>block_b@a|b` (the earlier patch, the later
  patch's knot interval, the end); its partner is the later patch's voxel. It also carries the two times, the normal and
  the weight; its support is always 1 (every pair kept has its plane confirmed).
- The rows go to `probe_rows.csv` in `--out`. Run and stage are the folder's parent and the folder, as the converter
  names an old `revisit_terms.csv`. Solve: level and update. With a free-space round, the first round's rows have the
  stage `<stage>, before the free-space round`. The log gives the rows and the probes' time.
- With probes on, every other file is the same as without them; `revisit_terms.csv` is byte for byte the code before
  (tests `Probes`).
- Cost:
  - every source's normal matrix is held dense while the probes run, so the memory guard counts 15 more n x n
    matrices;
  - above `dense_max_unknowns` probes are refused;
  - `pairs` over a wide range is slow and stops at 10,000 rows per update.

**From a saved fit:**
```
revisit_fit.py probes <capture> <recording> --saved <fit folder> --update 5.3 [--update 2.1 ...] --out <folder>
    --set probes=share,pairs [--set probe_range=...] [--stations F] [--trajectory F] [--hold T0 T1 ...]
```
- Each named update is assembled again by the fit's own code, without fitting.
- The corrections before it are the stage's final ones with the update's and every later update's applied move taken
  back (`revisit_moves.npz`, float32).
- The level's reversal factor and last direction are rebuilt from the level's earlier wanted moves; each earlier applied
  move is checked against them.
- The rule, ranges, stretches and gauge come from `revisit_state.npz`. Give the fit's own `--stations`, `--trajectory`
  and `--hold`: the holds are not saved and not checked.
- `probe_rows.csv` gets a `run_info` row `rebuilt`, and per update `rebuild` rows `wanted_gap`: how far the rebuilt
  wanted move lies from the saved one (m, deg).
- **The gyro bias and the accelerometer offset** before the update are taken from `revisit_moves.npz` (`bias_before`,
  `offset_before`, float64, saved per update). A fit saved before 2026-12-06 has none; the stage's final ones are then
  used, and the log and the `run_info` row say so.
  - Without the gyro, rebuilt rows equal the live ones within 5e-9 m and 4e-9 deg on the test walk.
  - With the gyro, the bias and offset rows of an early update are not those of the live update, and the shares along
    differ by up to a few µm (`experiments/regions/back-end/2026-12-06-probes-group2/`).
- Refused:
  - another start;
  - a fit that tied its start (coarse or free-space ties: their views are not saved; the chain fits without ties);
  - an update the moves do not hold;
  - rule settings in `--set`;
  - `term_share`.
- `term_probes.py fit <run folder> --update L.I` (design D4) is not built: that file is the verification's. Until then
  this command is the entry.

## passage_chain.py

One command that corrects a recording's blind stretches after dMapper (OpenSpec change `passage-chain-tool`): the chain
accepted on recording 9 on 2026-12-02 (`passage-bridge-placed-first`), moved from the experiment's `scan_chain.py` with
its steps, outputs and skip rule unchanged.

```
python tools/passage_chain.py <recording folder> <work folder> [--exe <dMapper.exe>] [--sensor-settings <toml>]
                              [--settings <toml>] [--settings-lc <toml>] [--steps rests,imu,odometry,capture,stations,fit,cloud,measure]
                              [--level5-whole 12] [--level5 30] [--local-cap-s 1] [--fit-set NAME=VALUE] [--force-memory]
                              [--portion-set NAME=VALUE ...] | [--whole-walk] [--start FOLDER]
```

`--start FOLDER` (`passage-fit-stage` D2): the stations, and through their trajectory every portion's fit, start from the
trajectory in FOLDER (the loop closure's replay of the chain's capture as `dMapper-cmd --replay-loop-closure` writes it, chunks
placed with `session_poses.mrp`, or a trajectory folder) instead of the capture's nodes; it is written into `stations/start`
(refused for another node count or stamps more than 1 us off), its files enter the stations' stamp and the face cache's key
(stations kept from another start or from none stop the chain naming `stations` to delete), and it is refused with
`--whole-walk` (whose fit reads the stations' moves against the capture's nodes). Without it nothing changes.

The fit is per portion by default (margin 20 s; `passage-fit-portions`, decided 2026-12-05), and the steps below with `--steps`
default `rests,imu,odometry,capture,stations,portions,fit,cloud,measure`. `--whole-walk` fits the whole walk, with the steps
`rests,imu,odometry,capture,stations,fit,cloud,measure` described first, bit for bit what the chain gave before portions
became the default; `--portion-set` is refused with it.

- **Steps**, each writing into the work folder and skipped (logged `kept`) when its output exists: `rests` (the start and
  end rest from the IMU; `rests.csv`), `imu` (a copy of the recording, `recording_two_rest/`, with the gyro bias of the
  rests taken out, linear between them), `odometry` (dMapper; `odometry/odometry_snapshot.bin`), `capture` (dMapper
  `--from-snapshot` with the loop closure on; `capture/loop_closure_capture.bin`), `stations` (`passage_stations.py`;
  `stations/trajectory`), `fit` (`revisit_fit.py` in three stages `fit_coarse`, `fit_settle`, `fit`: 4 updates at every
  level taken whole, 12 more at the finest level, then 30 with a reversing update shortened), `cloud` (the ends outside
  the fitted times carried rigidly with the first and the last fitted node, `fit/trajectory_whole`; `scan_fit.laz` and
  `scan_stations.laz`), `measure` (`summary.md`). Every step's log is kept next to its output; `chain.log` lists the runs.
- **Kept outputs are checked (R13, R14):** each output is written under a temporary name (`.partial`) and renamed when
  its step succeeded (dMapper writes its own folder: there the snapshot or capture is the output); each step's stamp
  (`stamps/<step>.json`: its inputs' sizes and times, the settings' content, its arguments) is written after it. Before
  the first step a kept output whose stamp differs from its inputs and arguments now, or has none, stops the chain naming
  the folder to delete, and so does a kept later output when a step before it is to be redone (a redone `fit_coarse`
  refuses a kept `fit_settle`). The stations' face cache lies in `stations/`, keyed by the capture. A work folder of the
  chain before these stamps has none: its kept outputs are refused.
- **Clocks (R18):** the chain's times are seconds from the first IMU sample, read as the recorder's clock; it refuses a
  recording whose first IMU stamp and first point time differ, or start from zero, by more than 0.1 s (recording 9:
  1.4 ms and 10 us). The first node time is not the measure (recording 9: 0.63 s, the first window's start).
- **The measure step (R20):** run_health's exit code is its verdict only with its closing `result:` line; a traceback
  or a missing odometry log is an ERROR in the summary.
- **No written-in path:** the repo is the tool's own; dMapper is `--exe` or the repo's x64-Release build.
- **Settings derived, never copied:** `odometry.toml` and `capture.toml` are written into the work folder from
  `--sensor-settings` (default `settings/livox-vertical.toml`) with a fixed list of changes (`CHANGES`, printed in
  `chain.log`; each changed line carries a comment): gyro bias estimation off, the acceleration offset held (random walk
  1e-4), the loop closure off for the odometry run, the fine-time step off for the capture run, the odometry snapshot,
  the loop closure capture, the window diagnostics and verdicts on. From `settings/livox-vertical.toml` they equal
  recording 9's two files in every setting (test). A kept settings file that differs from the one derived now stops the
  chain. `--settings` / `--settings-lc` take another file instead (logged as an override).
- **Refusals:** before the first step, a missing recording, executable (when a dMapper step will run), sensor settings
  file or repo tool, each named; after the rests step, a recording without a rest of 4 s at either end (with one rest
  its bias is held constant, and the log says so); the fit below 10 GB of free memory (`--force-memory`).
- **General measures** (`summary.md`, valid on any recording): the odometry's run health (`run_health.out`), the stations'
  joins, bridges and views not joined, the fit's updates and motion reading per level and stage, the knots held by the
  prior instead of the points per axis, the share of the walk's 2 s slices the fit could not judge per axis, and the
  walked line's departure from one straight axis. Where that departure is beyond 0.5 m the summary names the
  straight-axis measures (`passage_check_rec9.py`) as not valid.
- **Cost:** about 2 h and up to 7.5 GB for 3.5 min of walk (recording 9: odometry 14 min, capture 5 min, stations 3 min,
  fit 106-148 min).
- **Limits** (revisit-joint-fit design D34): a stretch without relief is not held along; the length came out 0.6 % short
  on recording 9; the ends are carried rigidly (anchored joins are stage D); one IMU file per recording.
- **Portions** (the default; `passage-fit-portions` D1-D8; the default steps are `rests,imu,odometry,capture,stations,portions,fit,cloud,measure`; `--portions` is still accepted and does nothing, and is refused with `--whole-walk`):
  after the stations a step `portions` reads their `stretches.csv` and the stations' trajectory (the start of any fit) and
  lists the portions before any fit, the step `fit` fits each portion and decides whether it is published, `cloud` and `measure`
  work on the last published trajectory. With `--whole-walk` nothing of this runs and the chain is the one above, bit for
  bit (the whole-walk steps `fit` and `cloud` and the units `fit_coarse`, `fit_settle`, `fit`, `cloud_fit` are not used with portions).
  - *Grouping by place:* two stretches belong together when at least a fifth (`same_place_share`) of the shorter one's path
    has the other's walked line within 3 m in plan (`same_place_m`) and 1.5 m in height (`same_place_height_m`); the share
    is over path length (the walked line read at equal steps of 0.25 m), so a pause is not a place. Stretches that share a
    group, and groups whose first-to-last spans overlap in time, are one portion (visits A, B, A, B).
  - *One range per portion:* from its first stretch to its last, widened by the margin on either side: 20 s
    (`portion_margin_s`), lengthened until the walk has covered 5 m there (`portion_margin_min_m`; 0 = not lengthened), at most
    60 s (`portion_margin_max_s`), and never beyond the walk between the rests (the fit's range).
  - *Neighbours:* where only the margins of two neighbouring ranges overlap, the sound walk between them is cut in its
    middle when it is at least twice the handle (`end_handle_s` 10 s: 20 s; each half at least the handle), else the two are one portion;
    so the portions of a walk are disjoint in time.
  - *Passes a place twice:* a portion is to be fitted only when at least a fifth of its stretches' path has another part of
    the range's walk within the same distances and at least `visit_gap_s` (12 s, the fit's own) away in time and at least `same_place_path_m` (10 m) away along the walked path (a pause or a very slow walk is not a second visit; the same rule applies to the grouping by place); else it is
    listed `one pass: not fitted`.
  - *Output:* `portions.csv` (written under a temporary name and renamed, rewritten at each run, not stamped:
    `portion, range_t0, range_t1, span_t0, span_t1, margin_before_s, margin_after_s, stretches, to_fit, reason, pass_share,
    memory_gb, note`) and one log line per portion with the free memory beside the estimate (0.036 GB per second of range
    times 1.3, the same estimate as the whole walk's 7.5 GB for 207.5 s). The list does not refuse a portion for memory.
  - *No stretch:* header-only `portions.csv` and a line "no blind stretch: no portion, nothing is fitted"; *no
    `stretches.csv`* (stations made before it, or not finished) or no stations result: the chain stops and names the
    stations folder to delete.
  - `--portion-set NAME=VALUE` (repeatable, refused with `--whole-walk`; logged) changes a constant of `PortionRule`, e.g.
    `--portion-set portion_margin_s=5 --portion-set portion_margin_min_m=0` for the 5 s margin of design D10.
  - **The fit per portion** (`fit` step; design D2, D3, D5, D7): the portions to be fitted, in the order of the walk, each
    from the trajectory the one before published (the stations' for the first). Per portion three stages, `fit_p<n>_coarse`,
    `fit_p<n>_settle`, `fit_p<n>`, with the schedule of the whole-walk chain (4 updates per level taken whole; 12 at the finest
    level taken whole with `local_cap_s`; 30 there with reversal damping; `--level5-whole`, `--level5` and `--local-cap-s` apply)
    and the settings written out: `--range` the portion's range, `--stretch` its stretches, `--trajectory` its start,
    `stay_from_stations=1`, `tie_reach_m=0`, `free_space_round=0`, `end_handle_s=10` (the listing's `end_handle_s`: set it with
    `--portion-set end_handle_s=5`; `--fit-set end_handle_s=...` is refused), `--force-memory` when the chain's is given.
    `fit_p<n>/trajectory` is the whole walk, written once by the fit (the walk beyond the range moved with the handle); **the
    chain carries nothing a second time** (`carry_ends` is the whole-walk chain's). Logs `fit_p<n>_coarse.log` ... `fit_p<n>.log`.
  - *Published or not:* the three stages and the witness are published together or not at all. A stage that stops by the fit's
    own rule (`STOPPED, nothing written` in its log, also its memory guard) leaves the portion at its start, the chain goes on
    with the next portion from the same start, and `portions_result.csv` (`portion, range_t0, range_t1, stretches, status,
    witness, reason, wall_s, peak_gb`), the log and the summary name the portion and the reason; `status` is `published`,
    `contradicted`, `stopped`, `refused` (memory) or `not fitted` (one pass). A crash or a refused argument (not the fit's own
    stop) stops the chain. A stopped portion is tried again at the next run; the stages kept before it are resumed.
  - *Memory:* before a portion's fit its estimate (the list's `memory_gb`) is compared with the free memory; more than free:
    refused and named, no fit, unless `--force-memory`. The fit has its own guard inside (before the pair rows and the normal
    matrix). Peak memory is the child's peak working set (Windows), kept in the stage's stamp.
  - *The witness* (design D6): `revisit_fit.py check --between --no-gyro` on the walk up to `witness_s` (20 s) before the
    range and after it, cut at the walk between the rests and at the neighbouring portions' ranges (a side shorter than
    `witness_min_s`, 1 s, is none: then no check runs and the outcome is "not judged along"), on the start and on the result
    (`witness_p<n>_start/`, `witness_p<n>_result/`). Per direction (along, sideways, vertical): *judged* when both readings have
    at least the tool's `min_pairs` pairs and a displacement and a sigma; *worse* when the displacement's size after the fit
    exceeds its size before by more than `witness_worse_m` (0.03 m) and by more than `witness_sigmas` (3) of its sigma (the
    larger of the two readings' sigmas: a choice the design does not state). Any judged direction worse: `contradicted`, not
    published, the start stands. Along judged and none worse: `supported`. Otherwise `not judged along`: published, never counted
    as support.
  - *Kept steps:* every stage and witness reading has a stamp (`stamps/fit_p<n>*.json`, `witness_p<n>_*.json`: the capture,
    the recording, the stations' trajectory and stretches, the start it was made from, whether the portion before was
    published, the state it resumes, the command with its range and stretches; plus the cost, not compared). A kept unit
    made for another list of portions or from another start stops the chain and names the folders to delete; so does a missing
    early stage with a later one kept, and stations to be redone while portions made from them are kept.
  - *The summary* (`summary.md`): per portion its range, stretches, status with the reason, the pieces' motions and levers (the
    fit's `revisit_pieces.csv`) with their warnings, the witness per direction with its numbers, time and peak memory, the
    stages' levels and the fit's report; the speed of the written trajectory (largest over the fit's knot interval, read on the
    trajectory that is written, design D9); and what the recording did not exercise (more than one portion, a range with two
    directions, a room between two visits, a refusal for memory, a contradicted witness, a fit that stops).
    The cloud (`scan_fit.laz`) is made from the last published trajectory; `--steps cloud` or `measure` without `fit` in the same run
    stops (the published state comes from the fit step, which only reads kept portions).

Tests: `tests/test_passage_chain.py` (the rests and the gyro correction on made-up signals; the IMU copy on a made-up IMU
file; the refusals; a kept step logged and the later steps' commands; the derived settings against recording 9's two
files, `tests/data/passage_chain/rec9_settings.json`; the ends carried; the measures' readers and the summary of a bent
walk; these run with `--whole-walk`, the default being portions). No test runs dMapper. For the portions: `Portions` (the list on made-up stretches and walked lines: out and back, a slow
walker, a stretch walked once, two stretches 80 s apart, visits A, B, A, B, two places 80, 30, 20 and 12 s apart, a walker who
stands beside another passage, no stretch), `StretchesFile` and `PortionsStep` (the step with the stand-in programs: the list,
the stop, the refusals, `--portion-set`, the default being portions and `--whole-walk` the chain of before).
For `--start`: `StartTrajectory` (the real stations on a made-up capture and point cache: from a start equal to the capture's nodes
the files of a run without it, byte for byte; another start moves the placement; a start of other nodes refused; a replay folder
in dMapper's chunks written as the capture's nodes; the stamps refusing stations kept from another start or from none; without
it the stations' command and stamp of before).
For the fit per portion: `PortionsFit` (two portions in the order of the walk with the second from the first's trajectory and
the first range's relative poses unchanged, the first portion's fit stops, the last stage stops after two finished, the memory
refusal and `--force-memory`, a kept fit for another list or another start, the written-out settings and the stamp, the
summary, the witness outcomes and ranges; the fit and the check are stand-ins that write what the real ones write, the
trajectory by the fit's contract, `revisit_check.csv` by `revisit_fit.write_rows`) and `WitnessReading` (the judgement on the
numbers, the reading of the rows, the ranges, the speed reading).

## passage_port_check.py

```
python tools/passage_port_check.py stations <python stations folder> <replay output folder> [--python-log F] [--replay-log F]
python tools/passage_port_check.py portions <python chain folder> <replay output folder>
python tools/passage_port_check.py pairs <python tables folder> <replay output folder> [--portion N] [--list N]
python tools/passage_port_check.py update <python state_L.I.bin> <replay passage_update_L.I.bin> [--list N]
python tools/passage_port_check.py fit <python trajectory folder> <replay output folder> --limits floor_limits.csv
        [--stretches F] [--cost-cpp F --cost-python F...] [--list N]
```

The passage stage in dMapper (`use_passage_fit`, change `passage-fit-stage`) against the Python chain it was ported
from, part by part (design D8). The C++ side comes from `dMapper-cmd --replay-passages <loop closure capture> <recording>
<params> <out> [--passage-parts stations|portions|fit] [--passage-state F --update L.I]`; the Python side from
`passage_stations.py`, `passage_chain.py` and `revisit_fit.py` (`--export-update L.I --export-dir F` writes the
DMPSTATE file the replay resumes from).

- **stations**: the stretches, faces, ties, placement and joins equal; directions within 1e-9, the placement within
  1e-6 m (values the Python prints rounded: within half a unit of the last place plus the tolerance).
- **portions**: the list made again at full precision from the chain's files against `passage_portions.csv`: ranges
  within 1e-9 s, `to_fit`, reasons and stretches equal.
- **pairs**: the fit's patches, pairs and held directions at the start per level within 1e-9; a patch or pair only
  one side has is listed with its distance to the gate that decided it.
- **update**: one update from the same exported state: the inputs, the pairs, each source's normal matrix and
  gradient within relative 1e-9, the applied step within 1e-6 m.
- **fit**: the whole fit against the tolerance of D8: sideways and height 2 cm, turn 0.2 deg, along outside the blind
  stretch 2 cm, along inside per 2 s within `floor_limits.csv` (the Python fit's own scatter from starts 1e-9 m apart
  reaches 0.4 m there); the Python cost per term at the C++ result at most the Python runs' largest plus their spread
  (without the cost files NOT CHECKED).

One line per item (largest difference and its limit, or what differs first); exit 1 when an item does not hold or is
NOT CHECKED (unless `--allow-not-checked`). Numbers, no verdict. Stamps printed by dMapper as a float a hair off the
whole nanosecond are read to the nearest nanosecond.

## passage_check_rec9.py

Recording 9's own check of a chain result: the measures that assume one straight passage and recording 9's places,
moved from the passage experiments (`rec9/wall_shape.py`, `along_moments.py`, `four_places.py`, `stairs_sections.py`,
`report_card.py`, `fixed_places.py`) into one tool with paths as arguments. Valid for recording 9 only; its limits are
the ones accepted there (`passage-bridge-placed-first` D4).

```
python tools/passage_check_rec9.py axis <trajectory> ...
python tools/passage_check_rec9.py wall-shape <reference trajectory> <out prefix> <name>=<cloud.laz> ...
python tools/passage_check_rec9.py along-moments <reference trajectory> <out prefix> <name>=<cloud.laz> ... [--plant t0 t1 m]
python tools/passage_check_rec9.py four-places <out.png> <name>=<cloud.laz>,<trajectory> ...
python tools/passage_check_rec9.py stairs-sections <out.png> <name>=<cloud.laz>,<trajectory> ...
python tools/passage_check_rec9.py report-card <stations/placement_0.csv> <out.txt> <name>=<trajectory>,<cloud.laz> ...
python tools/passage_check_rec9.py fixed-places freeze <frozen.npz> <reference.laz> <reference trajectory>
python tools/passage_check_rec9.py fixed-places measure <frozen.npz> <name>=<trajectory> ... [--csv out.csv]
```

- **The frame:** origin at the sensor at 5 s, the walked line's main direction (the far end positive), way out / way
  back split at the farthest point along.
- **The refusal:** each subcommand refuses a trajectory whose walked line leaves one straight axis beyond 0.5 m (the
  90th percentile of the line's sideways median per 0.5 m along, against the straight line fitted to those medians: a
  start rest beside the line is not a departure, R15), unless `--force` (then it says the numbers do not hold). `axis`
  prints the departure. On recording 9's kept stations trajectory (`chain\full_rec9`) it is 0.13 m (largest 0.53 m;
  single nodes up to 3.4 m); measured from the sensor's place at 5 s, before R15, it read 0.41 m there.
- **The measures:** `wall-shape` (each wall's line in plan against a straight line: centre line rms and largest, wall
  direction per 6 m, width per 4 m, the return against the walk); `along-moments` (each 4 s of the walk against the rest
  from the surfaces' small relief: agrees, off or unjudged with the reason); `four-places` and `stairs-sections`
  (pictures of the recess and the three flights per pass, with the recess's place and the far stair's tread spread);
  `report-card` (end pose, travel, walk, wall angle, floor slope, stairs against references that no stage optimises,
  pass / FAIL / NOT MEASURED per row); `fixed-places` (the recess's back wall and the stairs' treads frozen once and read
  for any trajectory: the gap between the passes, each pass's move against the first trajectory).
- The gap between passes is agreement, not placement (the fit minimises it). A repeating pattern (stairs) can read a
  moment off by a tread's length; the yardstick leaves about a third of recording 9's walk unjudged.

Tests: `tests/test_passage_check_rec9.py` (every subcommand on a made-up corridor of recording 9's shape: a straight
corridor's walls and width, a doubled wall read at its size, the recess on both passes, a pass moved along read on the
frozen returns, the report card's travel and walk; a bent walk refused by every subcommand; the yardstick's
known-answer cases from the experiment, about 50 s).

## spot_check.py

Checks one place of a result for a structure drawn twice (a doubled railing or wall) and tells which passes draw which copy. `eval_odometry.py` and revisit checks that fit walls and floors don't see thin structures. Pure Python, plus CloudCompare for the export.

```
python tools/spot_check.py "<raw data>/44_lc_s0" -3.0121 -5.4233 -0.1179 0.8
```

- The arguments are a point picked in `scan_lio_merged.laz` (CloudCompare point picking) and a radius (default 0.8 m).
- Each chunk LAZ is exported once to `scan_lio_<n>.asc` in the result folder and placed with the chunk poses of `session_poses.mrp`, so the coordinates are those of the merged cloud.
- The points within the radius are split into passes at time gaps over 2 s. Each pass is compared with the largest one: median distance to its nearest neighbour, the share farther than 5 cm, and the median offset vector.
- Passes within a few centimetres draw the same surface (the L2's noise); a pass 10+ cm off draws a second copy, and its time range points to the stretch of the trajectory that is off.
- Found the doubled stairwell railings of 44 (`robust-loop-closure`): seen from floor 0 every pass agrees within 2–5 cm, seen from floor −1 at 139–149 s the railing is 24 cm off.

## stairwell_check.py

Measures the drift between floors on a round stairwell. The shaft is plumb, so its railing circle has the same centre on every floor; an offset between the circles is drift of the trajectory between the floors (the doubled railings of 44). Pure Python, plus CloudCompare for the export (as `spot_check.py`).

```
python tools/stairwell_check.py "<raw data>/44_lc_s0" -4.7 -4.9
```

- The arguments are a rough guess of the shaft's centre in the coordinates of `scan_lio_merged.laz` (within half a metre is enough). Options: `--radius` (points within this of the guess, default 3.5 m), `--ring` (starting railing radius, 1.5 m), `--band` (railing band relative to the sensor's level on a floor, default −0.55..−0.05 m), `--min-storey` (1.8 m).
- Floors are the heights where the trajectory dwells; each point belongs to the pass it was seen from (a stretch with the sensor on one floor). In each floor's railing band, a circle is fitted per pass.
- Per band it prints every pass's centre, radius, median residual and arc, and the offset from the floor's own first pass. The summary gives, for neighbouring floors, the stack (each floor's railing seen from its own floor) and the upper railing seen from the floor below. A few cm is the noise; the railing of 44 fits with 1–3 cm residuals.
- On 44 with the shipped settings (input `44_s0`): floor −1 is 30 cm off floor 0 (stack), floor −2 31 cm off floor −1 (seen from below; floor −2 has no railing of its own).

## facade_check.py

Checks that a long façade is straight. A straight façade with a parapet at a known distance from the building plan must appear at one position along its whole length. Pure Python, plus CloudCompare for the export (as `spot_check.py`).

```
python tools/facade_check.py "<raw data>/44_lc_s0" --facade 2.15 --spacing 1.135 --window 35 95
```

- The points seen in the time window (the pass along the gallery) are turned into the room frame (`--angle`, the direction of the building's walls in the map, 10.55° on 44).
- In each 1 m slice along the gallery, the façade and the parapet are found as the pair of histogram peaks across it whose spacing matches the plan (`--spacing`, ± `--tolerance`).
- The façade's position in each slice is compared with `--facade`, here the façade's outer face seen through the Wohnen windows at the start.
- On 44 (the gallery in front of flat 56, building plan Haus 47 LG): shipped +29 / −52 / +39 cm mean deviation on `44_s0/s1/s2`. Few slices find the pair (1–7), so the numbers are rough.

## floor_shape_check.py

Checks the shape of the floors of a multi-storey result: the tilt of the slabs, the lift shaft's walls on each floor, and a 2-D ICP between floors. Pure Python, plus CloudCompare for the export (as `spot_check.py`). The defaults are the floors of recording 44.

```
python tools/floor_shape_check.py slabs "<raw data>/44_x6_s2" --levels -1.1 -4.0 -6.8
python tools/floor_shape_check.py lift "<raw data>/44_x6_s2"
python tools/floor_shape_check.py floors-icp "<raw data>/44_x6_s2" --box -7.35 -2.15 -1.2 4.0 --band 0.3 2.3
```

- Floors are `--floor=SLAB_Z:T0-T1[,T0-T1]` (slab height and the pass times in seconds on it, repeated; write the `=` for a negative height). Default `-1.1:1-92,220-280`, `-4.0:99-158,201-212`, `-6.8:165-194`. Each floor's points come only from its own pass times.
- `slabs` fits a plane to the points near each slab height (trimmed least squares) and prints the tilt about y and x. A level slab gives 0; on 44 floor −1 tilts about +1 degree.
- `lift` fits a line to each wall box (`--wall name:x0,x1,y0,y1`, repeated; default the lift shaft of 44: `bottom`, `right`, `long`) in the wall band above each slab (`--band`, default 0.3..2.3 m), and prints the direction and the offset against the first floor. `long@shaft` is the `long` wall over the seconds in which `bottom` was seen.
- `floors-icp` moves each floor's wall points (`--band`, default 0.8..1.8 m) onto its neighbour's over the 0.5 m cells both cover, from starts at −6/0/+6 degrees, and prints rotation, shift, rms and matched share. `--box x0 x1 y0 y1` or `--radius R --centre x y` (from `--radius-min`) restricts it to a region. A rotation that every start finds is the floors turned against each other; starts that disagree mean no reliable fit.
- Each run takes a few minutes (it reads every point).
- On `44_x6_s2`: slab tilt about y −0.11 / +1.03 / +1.06 degrees; the bottom wall of floor −2 is 12.9 cm and 2.19 degrees off floor 0; whole-floor ICP from +0: floor −1 onto 0 +0.02, −2 onto −1 +0.39, −2 onto 0 +0.65 degrees.

## evaluate_floors.py

The evaluation suite of `floor-alignment-diagnosis`: one table over the perturbed 44 inputs (and 45f), against reference results. It runs `stairwell_check.py`, `facade_check.py` and `spot_check.py` one after the other, and reads the loop summary from the run logs.

```
python tools/evaluate_floors.py --results 44_s0=<folder> 44_s1=<folder> 44_s2=<folder> [45f=<folder>]     --reference 44_s0=<raw data>/44_lc_s0 44_s1=<raw data>/44_lc_s1 44_s2=<raw data>/44_lc_s2 --logs <folder with <result>.log>
```

- **Columns:**
  - floor −1 against 0 (stack and seen from below), floor −2 against −1 (seen from below), floor 0's start against its end;
  - the **storey heights** (the sensor's levels on neighbouring floors; the loop closure must not squeeze or stretch them);
  - the gallery façade (mean and spread), the worst railing pass at the railing spot;
  - loops, largest correction, cross-floor edges accepted, edges dropped, jump warnings.
- **Fixed parameters** (constants at the top), specific to 44: shaft centre (−4.7, −4.9); façade 2.15 m, spacing 1.135 m, window 35–95 s; railing spot (−3.0121, −5.4233, −0.1179), radius 0.8 m. 45f gets only the log columns.
- About 2–3 minutes per result folder.

## map_quality.py

Judges results of recording 44 on the three map-quality measures of equal weight (change `map-quality-harness`): global geometry, consistency, sharpness. Needs numpy (and pymupdf for `--overlay`), and CloudCompare for the one-off ASCII export of the chunk LAZ files (as `spot_check.py`).

```
python tools/map_quality.py [--floors] [--overlay] [label=]result_folder ...
```

- One row per result, plus a `spread` row (max − min over the results): give s0, s1 and s2 of the same code to see how fragile it is.
- **Global geometry:** `facade out` / `facade back`: the gallery façade's line angle along the gallery (way out / way back) minus its angle seen through the windows at the start [deg]. The building plan makes them parallel, so 0 is right.
- **Consistency:** `revisit |yaw| med` / `worst` / `offset med`: heading [deg] and offset [m] between two passes of the same place (2D registration of 2.5 s slices, 11 fixed pairs on 44, pairs with quality ≥ 1.08 counted in `pairs`). 0 means no doubled wall.
- **Sharpness:** `jitter p50` / `p99`: rotation over 10 trajectory nodes (11 ms) [deg]; with `--floors` also the railing NN and the largest stairwell offset of `evaluate_floors.py` [cm] (labels must then be `44_s0` / `44_s1` / `44_s2`).
- `--overlay` writes `<result>/map_quality_cache/plan_overlay.png`: the first 100 s in red over the building plan (`haus47_LG_plan.pdf`), anchored at the stairwell centre.
- A measure that recording 44 always allows but that cannot be computed (the façade or the stairwell not found) is shown as `FAIL`: the map is broken there, it is not missing data. A revisit heading at the ±8° search limit is shown as `>=8.00` (saturated: the true error is at least that). `pairs` is registered / all pairs; the noise floor registers 4–6 of 11 on s0–s2, so fewer means more places that can't be matched.
- The placed points are cached in `<result>/map_quality_cache/points.npy`. The constants of recording 44 (room angle, façade bands, revisit pairs, plan anchor) are at the top of `map_quality_lib.py`.
- Reference (2026-10-13): shipped final `44_wd_s0` façade −0.40 / −0.73°, revisit 1.33° / 2.29° / 0.11 m (4 pairs), jitter 0.94 / 4.49°; odometry only `44_odo_h0_s0` −3.87 / −4.19°, 0.18° / 1.52° / 1.00 m (10 pairs), 0.40 / 1.29°.

## plan_fit.py

Fits the top floor of a result of recording 44 onto the building plan (`haus47_LG_plan.pdf`, scale 1:50 fixed) and draws the map over it. Needs numpy, scipy, laspy (with lazrs) and pymupdf; reads `scan_lio_merged.laz` directly (no CloudCompare export).

```
python tools/plan_fit.py <result_folder> [out_prefix] [--start ROT_DEG X Y] [--z-band LO HI] [--no-parts]
```

- A recording with another world frame than 44 (another start room or sensor) needs `--start`: the map → plan rotation [deg] and the stairwell centre in its map [m], read off the map; the search around them is the same. `--z-band` is the world z of the storey's walls (default −0.5 1.5, the top floor of 44; about 0.6 to 2.6 m above the floor), and `--no-parts` leaves out the start room and gallery fits, whose times are 44's. Livox 3 (start storey, floor at −0.70 m): `--start 195.84 0.96 -6.46 --z-band -0.1 1.65 --no-parts`, then `plan_section.py --height 1.3`.

- The walls (world z −0.5…1.5 m, 5 cm cells with ≥ 8 points) are placed by the 2D rotation and shift that bring them closest to the plan's drawn lines; the start is `map_quality_lib`'s plan anchor.
- Prints the whole-floor fit (rotation, mean distance to the plan, share within 10 / 25 cm) and the start room (0–15 s) and the gallery (49–71 s) fitted on their own, with their rotation against the whole fit.
- Writes `<out_prefix>_whole_fit.png`, `_start_fit.png` (placed by the start room's own fit), `_full_sheet.png`, `_zoom_gallery.png`, `_zoom_core.png`; default prefix `<result>/map_quality_cache/plan_fit`. Red the whole floor, green the start room, blue the gallery.
- Reference (2026-10-18): `44_baseline` (after D4, D3, D1, D5) whole floor 256.34°, 9.9 cm, 71 % / 89 %; start room +0.93°, gallery +0.47° against it (gallery − start −0.46°). The previous `44_baseline_2026-10-15`: 256.78°, 6.9 cm, 80 % / 94 %; start room +0.55°, gallery +0.50° (−0.04°). The first version of the tool (cost in whole pixels, turned about the map origin) gave that map's start room −2.18°, a wrong local fit.

## plan_section.py

A horizontal cross-section of a result of 44 at world height H, drawn as lines over the building plan: the points within ±`--half-thickness` (default 5 cm) of H are counted in 2 cm cells, smoothed, and a line is drawn along the ridge of highest density across each wall. The lines are placed with the whole-floor fit that `plan_fit.py` saves to `<result>/map_quality_cache/plan_fit.json` (run it first).

```
python tools/plan_section.py <result_folder> [--height 0.0] [--threshold 0.03] [--half-thickness 0.05]
```

- `--height` is the world z of the section [m]; the top floor's slab of 44 is at about −1.1 m, so the default 0 cuts it about 1.1 m above the floor.
- `--threshold` is the lowest density drawn, as a share of the 99th percentile of the density (default 0.03; at 0.15 the walls seen only from far away disappear).
- One 1-pixel line per wall (smoothing `--sigma` 3 cells merges a wall's faces); pieces spanning less than `--min-length` (0.5 m) are dropped.
- Writes `<result>/map_quality_cache/plan_section_<H>_t<T>.png` (top floor) and `_sheet.png` (whole plan sheet).
- `--threshold` takes up to 5 values (e.g. `--threshold 0.01 0.03 0.1 0.3`): one image per value, plus `plan_section_<H>_sweep.png` (and `_sheet`) with each line in the colour of the highest threshold it survives: red (only the lowest: a faint wall, seen briefly or from far away), orange, green, blue, purple.

## cavemap2svg.py

Turns a scan of an old cave map into a clean, scalable SVG whose walls a program can match with a measured map (the
matching itself: change `old-cave-map-matching`). Needs numpy, scipy, pillow, scikit-image and potracer
(`python -m pip install --user pillow scikit-image potracer`); potracer is GPL, so it stays in this tool and never goes
into dMapper.

```
python tools/cavemap2svg.py <map image> [-o <map.svg>] [--upscale 4 --faint --trim-border] [--rotate 90]
```

- Coordinates are pixels of the source image (after `--rotate`, y down), whatever `--upscale` is. Everything drawn is in
  `<g id="map">`: one transform there scales, turns and moves the whole map. `<metadata>` holds a JSON with the source,
  the units and `metres_per_unit`, which is `null`: the tool does not read the scale.
- Groups: `walls` with `walls-1`, `walls-2` ... (one per connected drawing, the largest first; a line is one stroke, and
  breaks up to `--gap`, 0.6 % of the longer side, are joined), `straight` (scale bars and level marks, two points each),
  `other` (lettering, arrows, symbols, small drawings), `inset-N` (what stands in a drawn frame, which may have another
  scale; the frame itself is left out).
- `--faint` keeps thin grey lines, `--trim-border` removes black scanner edges, `--upscale 3` or `4` helps small images,
  `--flatten` evens out a photo, `--colors N` adds filled colour layers, `--mode outline` draws filled shapes closest to
  the original. `--wall-size` (0.15) is the share of the longer side from which a drawing counts as walls.
- The sorting is by size and shape, so look at the result: a small cross-section can be in `other`, the lines inside a
  passage (steps, boulders) are in its `walls-N`, and a wall broken by more than the gap is several drawings.
- Tests: `tests/test_cavemap2svg.py` (a drawn map with known walls; skipped where a package is missing).
- Reference (2026-12-22, the Látó-hegyi-barlang's plan and profile, 600 px images in
  `dLidar/experiments/old_maps/lato-hegyi`): the plan's 5 m bar is 71.8 px long, the profile's level marks from -5 to
  -15 m lie 71.0 px per 5 m apart, so both are about 7 cm per pixel. Small lettering is not readable at that size.

## wall_precision.py

How precise each wall of a result is at height H, from the map and the trajectory alone (no plan needed; caves). The section line (`section_lib.py`, shared with `plan_section.py`) is cut into ~0.5 m pieces, and for each piece the slice points near its line are measured.

```
python tools/wall_precision.py <result_folder> [--height 0.0] [--threshold 0.03] [--plan]
```

- Columns of `<result>/map_quality_cache/wall_precision_<H>.csv`, one row per piece:
  - `sides`, `faces_m`: the side of the line the sensor was on. A wall seen from both sides shows two faces (`faces_m` apart), which is not an error, so each side is centred on its own median and visits are compared only within a side.
  - `thickness_m`: the wall's spread across the line (1.4826 MAD); a precise wall is about the sensor noise.
  - `visits`, `visit_times_s`, `visit_offsets_m`, `visit_sides`: per side, the point times split at gaps over `--gap` (2 s), each visit's median offset.
  - `pair_diff_m`: the median, over the pairs of visits from the same side, of the difference of their offsets: how far two visits typically disagree. Use it rather than `visit_spread_m` (largest minus smallest offset per side), which grows with the number of visits.
  - `half_split_m`: the longest visit's two halves against each other, the noise floor of the visit offsets.
  - `pair_excess_m`: the median over the pairs of their difference minus the noise their two medians alone would give (1.25 √(s₁²/n₁ + s₂²/n₂)); what is left is the pose (or scene) part.
  - `incidence_deg` uses the 3D ray; `length_m` is the line's extent (a zigzag or diagonal ridge has a cell count that doesn't match its length).
  - The summary also prints the visit pairs of all pieces by the time between the two visits (with the pairs' own noise and the excess over it): drift between visits shows as a difference that grows with that time; the correlation of a pair's difference with how far apart along the piece its two visits lie (the piece's shape); and `plan_dist_m` by the number of sides.
- `--cell` / `--sigma` set the section line's grid (as `plan_section.py`). Without gyro-bias estimation the results JSON has no window times and the `windows` column stays empty.
  - `seen_s`, `points`, `range_m`, `incidence_deg` (0 head-on, 90 grazing), `windows` (odometry windows from the results JSON), and with `--plan` `plan_dist_m`.
- Images `_thickness.png` and `_visits.png` (`pair_diff_m`): each piece's line in 1 px, blue / green / orange / red by the class limits printed (grey = no two visits from the same side); on the plan with `--plan` (after `plan_fit.py`), else on a map canvas with a 1 m grid.
- Prints quantiles and Spearman correlations of thickness, pair difference and plan distance against seen time, points, visits, range and incidence.
- Reference (2026-10-18, `44_baseline`, H = 0): 295 pieces; thickness p50 2.6 cm; pair difference p50 3.0 cm against a noise floor (`half_split_m`) of 1.1 cm; by time between the visits 1.3 cm (< 10 s), 2.7 cm (10–30 s), 2.9 cm (30–100 s), 3.0 cm (> 100 s); by same-side visit count 2.1 / 4.0 / 4.1 / 3.1 / 2.4 cm for 2–6 visits (the max-minus-min spread grows 2.1 → 8.5 cm).

## holdout_sharpness.py

Map sharpness on the points no stage ever fitted. Results made with the hold-out mode (`[evaluation] holdout_block_s` > 0) leave the points of odd time blocks out of the odometry's, the loop closure's and the consistency pass's maps and point terms, but save them; this tool measures only those. Sharpness on all points rewards a stage that fits its own points without placing the walls better (overfitting); on held-out points that shows as worse.

```
python tools/holdout_sharpness.py [--block 0.01] <reference> <result> [<result> ...]
python tools/holdout_sharpness.py [--block 0.01] --sets <ref_s0>,<res_s0> <ref_s1>,<res_s1> <ref_s2>,<res_s2>
```

- Planar spots (PCA within `--r` 0.12 m, at least 12 neighbours) of the held-out points, chosen on the reference and kept for all results; thickness `sqrt(smallest eigenvalue)` all-time (the whole map at the spot) and within ±0.05 s (slice: node-to-node jitter), paired spot by spot [mm], with a bootstrap interval over the spots.
- `--sets`: one pair per repeat run; prints each set and the mean, with an interval from the lowest to the highest set's bound (the spot bootstrap alone misses the run-to-run spread). `--fitted` measures the even blocks instead.
- All results of a set must hold the same points (same recording and hold-out), else it stops.
- Reference (2026-10-18, 44_short at `holdout_block_s` 0.01, research runs): consistency +1.85 mm all-time against odometry only, the scratch gyro term (s = 3) −0.87 mm.

## The verification kit (step_checks.py, end_runs.py, run_replay.py)

The checks that say whether a change changes a number, as commands. They work on the worktree their file lies in (its
`out/build/x64-Release`), so a region agent's branch is checked in its worktree and the main tree again after a merge.
This workstation's paths (recordings, captures, `vcvars64.bat`, the gate's limits) are in `tools/local_paths.toml`; the
captures, the reference files, the gate's locks and the kit's run folders are outside the repo, in its `guards` folder.
Shared code: `tools/kit_lib.py`. Windows only.

### step_checks.py

```
python tools/step_checks.py            # the checks of a commit, one line each; exit 0 only if all hold
python tools/step_checks.py --record   # write the reference files from this commit
python tools/step_checks.py --build-only   # only the Release build of this worktree
```

In this order: the Release build, the unit tests, the Python tool tests (`python -m unittest discover -s tests -p
"test_*.py"`, about 35 s), the check register (below, about 1.5 s), the characterization guard and the loop guard
against their reference files (exact hexadecimal doubles), the replays of the two captures (44_short 20-40 s, Livox 3
100-130 s: every window identical with its capture), the per-term table of the 44_short replay against its reference,
the loop closure replays (`loop_replay_check.py`, below),
and 44_short and `livox8` against their manifests, with the count of windows stopped at the time limit (above 0 with a
difference: the result depended on the machine's load, run again). About 45 minutes. `livox8` (`livox/8`, about 1 min,
0.7 GB) is the one short walk processed with the shipped `settings/livox-vertical.toml`. "IDENTICAL" everywhere means the change changes no number; that is this command's word, not
its author's.

- `--record` refuses when `src/`, `tests/` or `CMakeLists.txt` have uncommitted changes, runs each guard twice (they
  must agree), and notes the commit in `<guards>/refs/recorded.json`. Record again only after a change that is meant to
  change the references (a new feature column, a new guard case), from the commit that makes it.
- The first line prints the worktree and the commit, so a result can't be mistaken for another tree's.

### loop_replay_check.py

```
python tools/loop_replay_check.py            # every capture against its reference; exit 0 only if all are identical
python tools/loop_replay_check.py --record   # write the references (each capture replayed twice, both must agree)
```

Replays the six kept loop closure captures (`[[loop_capture]]` in `local_paths.toml`: Livox 9 implausible, 44, Livox 9
blind stretch, Livox 3 time-support limit, Livox 3 fine time, Livox 4 match check) and compares every file written, the
log and the edges' JSON (durations left out) with the references in `<guards>/refs/loop_*`; about 1 minute. The
registrations themselves are not made again, and the height-drift edges are not reached (only unit tests do).

### The check register (checks/check_register.py)

```
python checks/check_register.py                # compare the tests with checks/tests.register (and checks/instruments.toml)
python checks/check_register.py --print        # the register the sources give, to stdout
python checks/check_register.py --instruments  # the table: what proves each measuring instrument
python checks/check_register.py --record       # write the register (the orchestrator, main tree, clean tests/)
```

`checks/tests.register` lists every test case of the unit tests and the Python tool tests with its markers (skip,
should_fail, unittest skip / expectedFailure), every assertion as one line, every call of a test helper that asserts,
and the values with a number in them (constants, struct member defaults such as the loop world's tolerances, case
tables, constants in the generators). The comparison names each difference with its kind: case, assertion, call or
value added, removed or changed; marker added or removed (on the case, its suite or class, or a `skipTest` call); case
moved. Any change of an assertion's text is a change, not only of its numbers. Exit 0: identical; 3: additions only;
1: a change (a moved case counts as one); 2: a source it cannot read to its end, a macro count that disagrees with a
plain count, or no recorded register. The step checks hold on
exit 3 in a region's worktree and fail on it in the main tree (an unrecorded addition must not stay); the full
listing goes to `<guards>/runs/<worktree>/check_register.txt`.

What it does not see: a limit computed while a test runs, an assertion the flow never reaches, limits in `src/`, the
meaning of a test, constants without a number. It does not say whether a changed number is looser or tighter: it shows
the old and the new line. `checks/instruments.toml` gives, per measuring instrument, its known-answer check, smallest
detected effect, planted-fault check, range of validity and guards, each with the test cases that prove it or as not
established; the comparison checks that every named case exists, is not expected to fail, and, when it is skipped in
the regular run, names the date and file of its last measured result. Reference reading (2026-11-25, master
d3eb0cf): 292 cases (7 should_fail, 25 skip), 1,933 assertions, 168 Python tests; 15 instruments.

### end_runs.py

```
python tools/end_runs.py [--debug] [--only 44,livox3] [--no-build]
```

The runs that end a change: the full 44, Livox 3, 44_short and `livox8` with their shipped settings, one after the other,
each against its manifest, with its odometry time, wall time, CPU time and peak memory; `--debug` adds the Debug build and
`ctest`. About 35 minutes, so start it in the background; one line per run goes to `<guards>/runs/<worktree>/end_runs.log`.
It holds the gate for itself (no replay runs beside a full run) and starts nothing when a dMapper process runs that did
not come through the gate.

### run_replay.py (the gate)

```
python tools/run_replay.py <capture.bin> <settings.toml> [--log <file>] [--label <text>]
python tools/run_replay.py <loop_closure_capture.bin> <settings.toml> --out <folder> [--reject-tries i-j,...]
python tools/run_replay.py <capture.bin> <settings.toml> [--clock-free] [--set key=value | --term-scale source=k] [--replay-out <folder>]
```

The window replay's options of cause tracing (`dMapper-cmd --replay ... --clock-free`, `--set`, `--term-scale`, `--out`; see
"Cause tracing" below) pass through the gate; `--replay-out` is the replay's `--out`.

With `--out` the capture is a loop closure capture: the gate runs `dMapper-cmd --replay-loop-closure` into that folder (a few
seconds and about 0.1 GB on a Livox capture) and prints its summary line in the same way.

Starts a replay when the workstation has room for it, and reports what it cost. A replay's peak memory is about three
times its capture file (0.2 GB for the 44_short capture, 1.6 GB and 5.5 cores for the Livox 3 one), and several jobs
share the machine: the region agents' worktrees, the step checks, a full run. The gate lets at most two replays run at
once, none beside a full run, and a replay only when its estimated memory plus a reserve is free (`[gate]` in
`local_paths.toml`). A job waits before it starts and says what it waits for; a running replay is never paused (a pause
frees no memory, and a paused window would run into the wall-clock time limit and change the result). A holder whose
process has ended is ignored.

- It prints the replay's summary line, then `cost: wall ..., CPU ..., peak memory ...; windows stopped at the time limit:
  N`. With N above 0 the result depended on the machine's load: run the replay again.
- The replay's own output goes to `<settings name>_replay.log` beside the settings file. dMapper writes the table files
  of `log_window_terms` next to the capture, named after the settings file, so give your settings file a name of its own.
- Exit code: the replay's.

## region_owners.py

```
python tools/region_owners.py                                    # is the ownership list consistent?
python tools/region_owners.py --owner src/application/run_odometry.cpp
python tools/region_owners.py --diff <base>..<branch> --region map
python tools/region_owners.py --survey                           # what is new since the last check, how big is each region?
```

Checks `docs/regions/owners.toml` (who owns each file and function; see `docs/regions/README.md`): every named file
exists, nothing is named twice, every named function is found in its file. With `--diff` it lists what a branch touches
outside its region: other owners' files, and in files with function entries (`run_odometry.cpp`) the functions the
changed lines lie in. A shared test file is listed for the orchestrator to read and does not fail the check. Exit 1 when
the branch leaves its region. An agent's definition cannot restrict paths; this check does it after the fact.

`--survey` (read-only; the weekly region check, `docs/regions/README.md`) lists per region its source files and lines now
and at the commit `checked_to` of `owners.toml`, the lines of its knowledge file, and the files added, renamed or removed
since that commit with their owners. It measures and decides nothing.

## Regression baseline (compare_baseline.py, cut_recording)

Refactors must reproduce `44_short` and the full 44 bit for bit (see `docs/ARCHITECTURE.md`). Two reference datasets live next to the raw data, outside git:

| dataset | what | run time (Release) | manifest |
|---|---|---|---|
| `raw data/44_short` | first 30 s of 44, made with `cut_recording` | about 1.5 min | `tools/baseline/44_short.manifest.json` |
| `raw data/44` | the full recording (loops on every floor) | about 10 min | `tools/baseline/44.manifest.json` |
| `raw data/livox/8` | a short walk with `settings/livox-vertical.toml` (`livox8`) | about 1 min | `tools/baseline/livox8.manifest.json` |

Workflow: check **every intermediate commit on `44_short`**, and run the **full 44 once at the end of each change** (only the full recording exercises loop closure). Always run with the Release build and `settings/l2-vertical.toml`, into a new output folder outside the input folder. Never run two jobs on the same input folder at the same time: they share its `cache/`. A stale `cache/` from an older build is harmless (every run rewrites it).

```
out/build/x64-Release/bin/dMapper-cmd.exe "<raw data>/44_short" settings/l2-vertical.toml "<raw data>/44_short_check"
python tools/compare_baseline.py "<raw data>/44_short_check" tools/baseline/44_short.manifest.json
```

**Since 2026-10-09 the datasets are the corrected recording 44:**
- its IMU was re-stamped by `restamp_imu.py` (79.4 ms − 0.0983 ms/s · t), because it lagged the LiDAR;
- `44_short` was cut again from it (`cut_recording`, 0 to 30 s);
- the baselines were made from it by the code of that day.

All earlier baselines came from the unsynchronized data and were deleted, together with the other recordings' results.

**2026-12-27:** new baselines for 44, 44_short and Livox 3, because the results JSON gained the `loop_closure` block
(the loop closure's outcome and edges). Every other file was identical; in the results JSON only the new block (and
the date, run time and commit) differs. The old folders carry the suffix `_2026-12-27`.

The folders `raw data/44_baseline` and `raw data/44_short_baseline` hold the output the manifests were written from. Keep them: a change that deliberately alters numbers compares its output with them to measure the effect, with `--tolerance`, before it writes new baselines:

```
python tools/compare_baseline.py --tolerance 1e-6 "<raw data>/44_check" "<raw data>/44_baseline"
```

To set new baselines after such a change: rename the two folders with a date suffix, move the new output folders in their place, and write the manifests from them with `compare_baseline.py --write-manifest <out> <manifest> --dataset <44|44_short> --params settings/l2-vertical.toml`.

**The Livox manifests** (`livox3`, `livox8`) are made with `settings/livox-vertical.toml`. A deliberate change of that file
or of a number needs new ones for both, and so does a version change:

```
python tools/compare_baseline.py --write-manifest <result> tools/baseline/livox8.manifest.json --dataset livox8 --params settings/livox-vertical.toml
```

There is one build and one floating-point mode (`/fp:precise`), so an exact refactor is bit-identical on both datasets; no second "precise" build is needed.

### compare_baseline.py

Compares an output folder with a baseline output folder or a manifest. Pure Python 3.

```
python tools/compare_baseline.py <new_out> <baseline_dir | manifest.json> [--verbose]
python tools/compare_baseline.py --write-manifest <out_dir> <manifest.json> --dataset 44 --params settings/l2-vertical.toml
```

- Every file is compared by SHA-256. The only things normalized are the values that change on every run:
  - the date-time in the `dMapper_params_*`/`dMapper_results_*` file names;
  - `elapsed time seconds`, `elapsed_time_seconds`, `processing_date` and `build_date`, plus the `# Created on` line of the params TOML;
  - the results JSON's `git_commit` and `git_uncommitted_changes` (`build_info`: the build's flags and definitions are compared);
  - absolute paths of the output and input folders, which become `<OUT>` and `<IN>`.

  Everything else, including every LAZ and trajectory byte, must match.
- The run's log, `dMapper_log_*.txt`, is left out of the comparison.
- It prints one line per `different`, `missing` or `extra` file. Exit code: 0 identical, 1 different, 2 usage or input error.
- `--tolerance <abs>` (needs a baseline folder) re-checks each differing text file (trajectories, session, poses, JSON, TOML) number by number. Text outside the numbers must match, integers must match exactly, and other numbers may differ by at most `<abs>`. It prints `tolerance <file> (max |difference| …)` for each accepted file. A differing LAZ can't be read here; it is listed as `derived` (its points are the raw points placed with the trajectory) and passes only if every text file passes. Exit code 0 then means identical or within tolerance.
- `--write-manifest` records the dataset, parameter file, commit and `HD_CPU_OPTIMIZATION` (`--cpu-optimization`, default `AUTO`). Only write a new manifest for a change that deliberately alters the numbers, and do it in that change's own commit.

### cut_recording

Cuts a time range of a recording into a new input folder. It is built with the app (CMake target `cut_recording`, LASzip only).

```
out/build/x64-Release/bin/cut_recording.exe "<raw data>/44" "<raw data>/44_short" 0 30
```

- Arguments: `<in_folder> <out_folder> <start_s> <duration_s>`, measured from the first IMU sample. It cuts every `.laz`/`.las` and `.csv` of the input folder and keeps their names.
- Kept points are unchanged: the input header (point format, scale, offset) is reused, so the stored coordinates and every attribute are identical. After writing, every kept point is re-read and compared. IMU lines and the header line are copied byte for byte.
- It refuses an output folder that already holds `.laz`, `.las` or `.csv` files. The input folder is never modified.
- The range starts at the first IMU sample, and LiDAR points recorded before it are dropped (about 3 900 on 44). The full run keeps them, so a cut from 0 s builds a different initial map and shifts every window. For a cut that reproduces the full run's windows exactly, start before the first sample: `cut_recording "<raw data>/44_s0" "<raw data>/44c95b_s0" -10 105` (checked 2026-10-16: identical trajectory up to the cut's end).

## rename_identifiers.py

Renames C++ identifiers in code only, never in comments, string or character literals. Used for the refactors' mechanical renames, so the compiler and the baseline check are the only things left to verify. Pure Python 3.

```
python tools/rename_identifiers.py app -r worker_data=windows -r WorkerData=Window --dry-run
python tools/rename_identifiers.py app -m intermediate_trajectory=poses -m gyro_bias=gyro_bias.mean
```

- `-r OLD=NEW` renames every whole identifier `OLD`: variables, types, functions and parameters, but not member accesses (`obj.OLD`, `p->OLD`; use `-m` for those). `NEW` may be dotted (`-r intermediate_trajectory=window.poses`).
- `-m OLD=NEW` renames `OLD` only as a member access, right after `.` or `->`, so a parameter or local with the same name is left alone. `NEW` may contain a dot (`gyro_bias.mean`).
- `--lines A-B` limits the renames to lines A..B of a single file, for example one function's body, when a name like `timestamps` is used elsewhere too.
- `--dry-run` lists every hit as `file:line: old -> new | code`, without changing anything; review it before a real run.
- **Paths:** files or folders (`.cpp,.cc,.c,.h,.hpp`; `--ext` changes the list, `--recursive` descends into sub-folders).
- **Output:** line endings are kept. A summary per file and in total is printed.
- **Exit codes:** 0 done, 2 usage error.
- **Known limit:** raw string literals (`R"(...)"`) are treated as code.

## function_sizes.py

Lists the functions of a source tree longer than a limit, largest first: the "huge functions" of
`docs/code-split-and-region-agents-plan.md` (stage 6), as a number that can be tracked.

```
python tools/function_sizes.py [src] [--min 80]
```

- A function runs from its header line to the brace that closes its body, at any indentation: functions inside a
  namespace or a class and the ones in headers are counted too. A rough reader (no preprocessor, a lambda counts inside
  its function); the length includes blank lines and comments, so it is approximate.
- `src` may be a folder (its `.cpp` and `.h` files) or a single file.

## The per-term window tables and `dMapper-cmd --probe`

The per-term window tables that a run or a replay writes with `log_window_terms = true`
(`[lidar_odometry_debug_info]`; stage 3 of `docs/code-split-and-region-agents-plan.md`) are read by the per-term tool
in dMapper itself (change `per-term-probes`, group 8; `tools/window_terms.py` was removed, its outputs are `table` and
`summary`):

```
dMapper-cmd --probe table   <result folder | window_terms.csv | probe_rows.csv>... --windows N [--state result|guess] [--motion M] [--unknown U]
dMapper-cmd --probe summary <input> [--seconds t0-t1 | --windows a-b] [--state result|guess] [--motion M] [--unknown U]
dMapper-cmd --probe who     <input>... [selection] [--by stiffness|contribution]
dMapper-cmd --probe fights  <input>... [selection] [--top n]
dMapper-cmd --probe dominates <input>... --source S [--by stiffness|contribution] [--min 0.5]
dMapper-cmd --probe report  <result folder> [--params <settings the run used>] [--log <run log>] [--top n] [--csv]
dMapper-cmd --probe diff    <base window_poses.csv> <changed window_poses.csv> [--motion M] [--top n] [--csv]
```

- The files: a CLI run writes `window_terms.csv`, `window_features.csv` and `probe_rows.csv` to its output folder;
  `dMapper-cmd --replay <capture> <params.toml>` writes `<params name>_window_terms.csv`, `_window_features.csv` and
  `_probe_rows.csv` next to the capture. `probe_rows.csv` holds the same tables in the row form (below, exact values,
  the settings hash and the commit, each window's travel direction); a result folder is read from it, or from its
  `window_terms.csv` with the directions of its `window_features.csv`. `--csv` prints any answer as CSV.
- What is read: per source the weight `w`, the pull `p`, the **stiffness share** `w / sum(w)` (what holds the window
  along a motion) and the **contribution** `w p / sum(w)` (what pushes it; the contributions add up to the net). Only
  the sources in the solve's total count. A restraint without a pull can hold most of a window and push nothing (the
  velocity prior in a weak stretch). Two runs of one window are compared per source only where their travel
  directions are within 10 degrees and neither is a fallback (less than 1 cm of horizontal travel); otherwise flagged.
  `who`, `fights` and `dominates` also read the Python fit's share rows (means per node, no stiffness).
- Per window, state (`guess`: before the first iteration, `result`: after the last) and term (NDT indoor and outdoor as
  solved, NDT before the degeneracy projection, edge positions and rotations, gyro-bias prior, velocity continuity,
  accelerometer, velocity prior, zero velocity, weak end-velocity tie, offset prior, origin fix, total, damping): the cost,
  the residuals, and for four motions (shift, stretch, curve, turn) along travel, sideways and vertical the weight
  `m^T H m` and the pull `m^T b / weight`. Each motion has amplitude 1 at the window's last node; turn is in degrees.
- `summary`: per term over the range, how often the term holds the window most, its median hold (1 / sqrt(weight), a
  sigma), its median and largest pull, and the remaining step (the total's pull: near zero when the terms balance,
  large when the damping froze the window).
- Read the pull with its limits: it is one linear step with everything else held, on the cells the points match now
  (NDT reaches about 85 % of a 1 cm offset in the unit test, less beyond). Cost per residual is about 1 only for terms
  whose weight is a noise model (gyro rows, accelerometer, the carried priors); compare NDT, the scaled edge positions and
  the weak tie with their own usual values.
- `report` (group 9, design D26, D34): the report of one run from its saved result folder alone. The windows are read
  from `window_features.csv` where there is one, else from the window record; the folder's own `dMapper_params_*.toml`
  and `dMapper_log_*.txt` are read unless `--params` / `--log` name others. In six parts: the scope
  (what was read: the tables, `odometry_snapshot.bin` for the solver's own readings, the log; what was not), the places
  to check, the ranked observations, the readings at each place, what held and what pushed (`who` over the place's
  windows, the largest holder per window, the fights), and what the later stages did (the distance between each
  window's hand-off and the final trajectory: before, after and the largest step across a place, and the loop edges
  applied there). The loop closure's outcome and edges are read from the results file's `loop_closure` block ("read
  from the results file"; CSV `loop_closure_from_results`, `loop_edge_from_results`). A result without the block
  (older builds) is read from the log's sentences, the edges checked against its accepted count ("read from the log";
  CSV `loop_closure_from_log`, `loop_edge_from_log`); a broken results file is named under "not recorded" and the log
  is used. The passage fit's summary line and the stage durations still come from the log. Places: runs of weak windows (the loop
  closure's own readings rule, one readable window bridged) and windows the verdict flags or the time limit stopped;
  ordered with a severe bend first, then the weak runs by sigma, then the flag places; ids `P<first>-<last>` do not
  depend on the order. Observations: the top 5 of the jump along the weak axis, the velocity chi²,
  the largest bend and the smallest information ratio, each attached to the place it lies in, follows within 5
  windows or directly precedes. `--top` (default 10) is the number of places shown and changes nothing else: a hidden place with flagged windows is named, an
  observation in a hidden place names that place's rank. `--csv` gives `part,place,window,item,value,unit`. Exit 2 for
  a wrong command line, 1 for a result that can't be read (no feature table and no window record, no settings file, no
  trajectory). The order is where to look first, not a cause.
- `window_features.csv`: one row per window (time, iterations, damping, moves, velocities, gyro bias, acceleration
  offset, information ratio and weak axis, matched points, and the window's change from guess to result in the twelve
  motion numbers): the per-window features for a future learned tuner. Since stage 4 also the window verdict: the four
  flags (`verdict_bent`, `verdict_bent_severely`, `verdict_fast`, `verdict_bias_high`: CLEAR / TRIGGER / NOT MEASURED),
  the bends, speed, bias, velocity chi², why the iterations stopped, the solver's events, the remaining step and the
  LiDAR's weight share (empty where NOT MEASURED). Since stage 5 also the window's noise model as sigmas (`noise_*`: the
  motion edges' translation and rotation sigmas, smallest / median / largest per axis, the velocity-continuity and
  accelerometer sigmas, the three priors' sigmas, the zero-velocity sigma, the NDT scale and Huber cutoff; empty where
  the window has no such weight).

### Cause tracing: a window replay with one change (dMapper-cmd --replay ... --set / --term-scale, --probe diff)

```
dMapper-cmd --replay <window capture> <params.toml> [--clock-free] [--set <key>=<value> | --term-scale <source>=<k>] [--out <folder>]
dMapper-cmd --probe diff <base window_poses.csv> <changed window_poses.csv> [--motion shift|stretch|curve|turn] [--top n] [--csv]
```

- Which one change moves a section, and through which source: replay a window capture once clock-free (the base),
  once with the change, and diff the two. One change per replay; a change makes the replay clock-free.
- `--clock-free`: the iterations end by `nr_iter` or by convergence, never by `real_time_threshold_seconds`, and the
  captured iteration counts are not forced. The replay's first line against the capture shows what the time limit did
  in the captured run (the control). A replay with other settings and without `--clock-free` still runs with the time
  limit, so its result depends on the machine's load.
- `--set <key>=<value>`: one setting, typed as the TOML loader types it (exit 2 for a value of the wrong type). Only a
  replayable key: every key of the parameters file has a reach (`src/domain/setting_rules.cpp`: replayable, mixed,
  needs a full run, later stage, no effect on the odometry), and any other is refused with its reach (exit 1). Mixed
  keys (the map's cells, `decimation`, the map horizon, `imu_always_on`, `use_gyro_bias_estimation`) have part of their
  effect in the captured map or carried state, which the replay cannot redo.
- `--term-scale <source>=<k>`: every weight of one source of the per-term table times k >= 0 in every window (the
  sources: `ndt_indoor`, `ndt_outdoor`, `edge_position`, `edge_rotation`, `gyro_bias_prior`, `velocity_continuity`,
  `accelerometer`, `velocity_prior`, `zero_velocity`, `end_velocity_tie`, `offset_prior`, `origin_fix`; an unknown one
  exits 2 with the list). The scale applies in every window, and for a carried prior it compounds: a window's
  velocity, gyro-bias or offset prior is the covariance the window before solved, so with `velocity_prior=0.5` the
  prior is half as strong in the first window and can be ten times weaker a dozen windows later (the diff prints the
  weight ratio per window). The covariances the normalised moves read are the model's, unscaled. A window none of whose
  steps can be solved under the change is logged and written as undetermined (one where only some fail is logged with
  its count); a window that no longer fixes its end velocity without
  any solve failing shows in the diff as LEFT OPEN.
- The files: `<params name>_<change or clock-free>_window_poses.csv` (every node's final pose, 17 digits, the rotation
  as its matrix, an undetermined flag) beside the per-term files with the same prefix, next to the capture or in
  `--out`; the rows' run is `<capture folder>/<params>/<change>` (`set:<key>=<v>`, `scale:<source>=<k>`, `clock-free`).
  A plain replay writes `<params name>_window_poses.csv`.
- `diff` reads the poses, the per-term rows and the `window_features.csv` beside each file (same prefix) and prints:
  - the change and the base, from the rows' run names (a change is read against the clock-free base);
  - for a `--term-scale` change, the scaled source's weight changed / base per window and unknown: k where nothing
    came in, smaller where a carried prior compounded;
  - the first window whose poses differ at exact equality; per window the move of the first node (what came in), of
    the last (the hand-off; also along, sideways and up of the base window's travel) and the window's own response
    (the change of its move from first to last node), in mm and heading degrees;
  - per window the velocity prior it was given (how far its mean moved, its sigma in both) and the sigma it handed
    on; LEFT OPEN where the handed-on sigma grew ten times or more against the base;
  - per source the weight, the stiffness share and the contribution before and after along the motion (`stretch` by
    default; result state), compared only where the travel directions agree (as `table`); rows where none of the
    three changed are left out and counted. A share changes when another source's weight changes: read the weight.
  Without per-term rows (`log_window_terms` off) or the features file the parts they feed are NOT MEASURED. A move is
  read against the section's spread under meaningless changes (for example `--term-scale <source>=1.000001`), which
  the diff does not supply.
- The loop edges have their own replay with one change: `dMapper-cmd --replay-loop-closure ... --reject-tries`.

### The record of a run and the replay from it (write_window_record, dMapper-cmd --replay-from)

```
dMapper-cmd <recording> <params.toml> <output>          # writes the record (write_window_record, on by default)
dMapper-cmd --replay-from <result or record folder> <recording folder> <params.toml> --windows a-b
        [--clock-free] [--set <key>=<value> | --term-scale <source>=<k>] [--out <folder>] [--to-end]
dMapper-cmd --replay-from <result or record folder> <recording folder> <params.toml> --against <window capture>
```

- The light checkpoint (per-term-probes D32): a run with `write_window_record = true` (on by default since 2026-12-14, outside the settings hash; the
  GUI's Analysis menu "Window record") writes, after the odometry, a folder `record_<date-time>` in its output folder:
  `window_record.csv` (one row per window: iterations, stop reason, rejected and unsolved steps, the hand-off, the map
  rebuild, the window's gyro bias, velocities and readings, its verdict (the four flags and the readings they were judged from; schema 3 since 2026-12-14, a schema-2 record still reads, its windows without a verdict), and everything the loop hands on: bias, gravity, offset,
  velocity and their covariances, the distances and counters), `window_record_nodes.bin` (every node's final pose,
  binary since schema 2: twelve doubles a node, its header holding the record's schema; a record of schema 1 is refused and made again by a run. A
  window's motion-model poses are not kept: its own solve reads them and nothing after it, so a rebuilt window has
  them equal to its poses, and `--against` leaves that one field of the windows before the range out of its
  comparison, saying so) and `run_manifest.json` (schema, version, commit, settings hash, window count, how the odometry
  ended; written last, so a folder without it is a partial record and is refused). In `window_record.csv` doubles are
  written in the shortest form that reads back exactly; a value a window does not have is empty. Results unchanged.
- The manifest's key `recording` holds each recording file's role, name, size and SHA-256 (as
  `certutil -hashfile <file> SHA256` prints it; not in a record from before 2026-12-24). `--replay-from` says whether
  the recording is the one the run read, and warns when it is another.
- `--replay-from` loads the recording (its `cache/`, as a run does), adds windows 1..a-1 to the map at their recorded
  poses without solving them, takes the recorded carry and runs windows a..b as `--replay` runs a capture: the same
  options, the same files (`<params>_from_<a>_..._window_poses.csv` and the per-term files, beside the record or in
  `--out`), so `--probe diff` reads them. Any section of any recorded run, without a capture made in advance. With the
  record's own settings the iterations are forced from the record and every window must come out bit for bit (exit 1
  if not). The rebuild checks itself against the record's distances and map rebuilds and refuses a record of another
  recording or one that ends before window a.
- `--windows a-end --to-end --out <folder>`: to the run's last window, then the later stages; the result is saved into
  `--out` as a run saves it (the map question: what a change in one section does to the final map).
- `--against <capture>`: the known answer. The state rebuilt before the capture's first window is compared, part by
  part and bit for bit, with a capture the same run wrote (`capture_windows_from_s/_to_s` together with the record):
  windows, points, reference points, both NDT maps, the carry and its map points, outcomes. Exit 1 naming the parts
  that differ.
- Cost: the rebuild reads every earlier window's points from the cache and adds them to the map (no solve).

## term_probes.py: solve probes and their reader

Plug-in probes on the linear problem of a solve, and one reader whose questions are plug-ins too (OpenSpec change
`per-term-probes`, design D1-D10). Pure Python with numpy; it imports no producer's code. The library is
`probe_lib.py` (the row form, the snapshot, the grouping); the probes are `probes/*.py`, the queries
`probes/queries/*.py`, one file each, found by name.

```
python tools/term_probes.py probes                    # the probes found, with what each reads
python tools/term_probes.py queries                   # the queries found
python tools/term_probes.py convert <old table> --out probe_rows.csv [--run R] [--stage S] [--recording NAME]
python tools/term_probes.py run <solve_snapshots.bin> --probes NAME[,NAME...] --out probe_rows.csv [--range T0,T1]
python tools/term_probes.py <query> [query arguments] <input>... [--range T0,T1] [--unknown U]
```

The questions `who`, `fights` and `dominates` are the per-term tool's in C++ (`dMapper-cmd --probe`, above): the Python
writes the rows (`run ... --out probe_rows.csv`) and dMapper reads them. A name is a Python query or a C++ action, never
both (a test checks it); asked here, a ported name points to `dMapper-cmd --probe`.

- **Inputs:** a `probe_rows.csv`, an old `revisit_terms.csv` or `window_terms.csv` (converted on the fly), or a folder
  holding one. Exit 2 for an unknown probe or query name (the known names are listed, nothing is read), a refused
  query or an unreadable input.
- **The row form** (D6), one value per row: `producer, run, settings_hash, commit, stage, level, update, window,
  state, iteration, t0, t1, probe, source, item, unknown, quantity, value, unit`. A probe adds rows, never columns.
  - Unknowns: `along, side, up` [m], `roll, pitch, yaw` [deg] (about the travel, the side and up; signed),
    `bias_x..z`, `offset_x..z`, `v_start_x..z`, `v_end_x..z` (the solve's units: rad/s, m/s2, m/s). Empty for a value of no unknown (a weight, a count). Along is the
    travel's horizontal part, normalised (a slope or stairs don't mix the vertical in); a node whose travel has no
    horizontal part (at rest, or vertical) has no along, side, roll or pitch rows: NOT MEASURED, not 0.
  - A value a solve does not have is no row; the reader says NOT MEASURED. The writer refuses nan and rows without the
    settings hash or the commit (an old file gets `not recorded`).
  - Per stretch a probe writes the SUM over the stretch's nodes and a `nodes` row; the reader shows means per node
    (sum / nodes). So rows of a finer stretch length add up to the coarser rows (to rounding; `math.fsum`). A limit's
    factor is summed over the nodes that have the unknown's columns only, counted in its own `factor_nodes` row, so a
    node without the column doesn't pull the mean factor below 1 (shares count it as a move of 0).
  - `item` names a single pair, edge or join as `key=value|...`. Each run has one `run_info` row naming its recording.
- **The snapshot** (`probe_lib.Snapshot`, D1) is what a producer hands the probes for one solve: per source its normal
  matrix and gradient (or its weighted rows), the solved and the applied step, each limit's factor per column by name
  and in the order applied (`cap`, `knot_cap`, `reversal_damping`, `damping`), the columns' layout (node and world
  component; rotations as rotation vectors), the node times and the travel per node, the row identities. Its arrays
  are read-only: a probe that writes raises. `probe_lib.completeness(snapshot)` checks that the sources add up to the
  solve's own N and g (D7b) and names the gap. Snapshots are built in Python (`run_probes`) or read from a C++ stage's
  file (below).
- **The odometry's snapshot file** (D4, tasks 4.2-4.3): with `probe_snapshot_from_s` / `probe_snapshot_to_s` (seconds
  as `time_s`) and `probe_snapshot_stages = 'odometry'` (`[lidar_odometry_debug_info]`, outside the settings hash) a CLI
  run writes `solve_snapshots.bin` to its output folder, a `--replay` `<params name>_solve_snapshots.bin` next to the
  capture: per window in the range two solves, `guess` and `result`, each with the per-term table's sources (the rows
  that count in its total), the undamped step (`solved`), the damped one (`applied`, limit `damping`) and the table's
  twelve motions. Columns: per node x y z and the world rotation vector (Tait-Bryan steps turned by the rotation
  Jacobian; a node within 3 deg of fi = +-90 deg makes the record a failure, listed by `run`), then bias, offset and
  the start and end velocity. Results are unchanged. Reader `solve_snapshot_file.py` (format in
  `src/infrastructure/solve_snapshot_file.h`); about 1.5 MB per solve on 44_short (61 MB for 21 windows).
- **Ranges and stretches** (D5): `run_probes(snapshots, names, t_range=(t0, t1), stretch_s=2.0)`. Only solves whose
  span overlaps the range are probed, and only their nodes in the range count. Stretches are `[i s, (i + 1) s)` of the
  recording's time; a node within 1e-9 s below a boundary falls after it, at every stretch length. **A query's
  `--range a,b`** keeps the stretches `[t0, t1)` with `t0 <= b` and `t1 > a` (half-open, one rule for every query: a
  moment `a,a` keeps exactly the stretch that holds it, as `course` does), and the rows of one time (pairs, windows)
  with `a <= t <= b`. `pairs` and `partner_switch` warn without a range and keep at most 10,000 rows per solve.
- **Probes:** `share` (each source's share N^-1 g_s of the solved step, `share_wanted`, and of the applied move,
  `share`), `fight` (reads `share`: the largest positive and negative source, the net, fight = min(|pos|, |neg|) /
  max(|net|, 1 mm or 0.01 deg per node); only stretches where both exceed that floor), `step_taken` (wanted, applied,
  taken, and per limit its factor and what it took from the move the limits before it left; an unexplained remainder
  is its own source), `partner_switch` (pairs whose counterpart changed since the last update of the same level),
  `pairs` (each pair's pull at its node, weight, support check). (`window_pull`, which recomputed the odometry's table
  from its snapshot, was removed: the table's check is the C++ test that its sources are the solve's.)
- **Queries:** `taken` (where and by which limit, with a sum per limit), `compare A B` (share differences and pairs dropped,
  new or switched; refused for different or unstated recordings and for no common stretch), `course T` (one moment
  through the solves: shares, wanted, applied, each limit's factor, the turns of direction marked), `warn` (the walk
  ranked by fight and by taken / wanted over the last `--last` updates of the finest level, the fight per stretch over
  the solves that cover it, and by back-and-forth over all solves; a ranking without limits, it judges nothing).
- **Old tables:** `revisit_terms.csv` gives `share` and `share_wanted` along / side / up (the file's stretch means,
  `nodes` = 1), the turn's size as `turn_norm_wanted` without an unknown (roll, pitch and yaw NOT MEASURED), and
  `step_taken` with the old `take` as the single limit `take_mixed` (the cap and the reversal factor cannot be told
  apart there). Its stretches are made contiguous, `[t0, t0 + step)` with step the file's stretch length (the old `t1`
  is the last knot, t0 + 1.8 s), so every moment of the walk is measured and old rows compare with new ones.
  `window_terms.csv` gives probe `window_terms`, one solve per window and state at `time_s`, quantities
  `weight_<motion>` and `pull_<motion>` with the turn's directions as roll / pitch / yaw.
- **Adding a probe:** a file in `tools/probes/` with `NAME`, `READS` (`["snapshot"]` or other probes' names; they run
  first), optionally `MANY_ROWS = True`, and `probe(snapshot, wanted) -> rows` (or a class `Probe` with that method, to
  keep state between solves). Rows are dicts of `t0, t1, source, item, unknown, quantity, value, unit`; the runner adds
  the solve's columns. `probe_lib.stretch_rows` reads vectors over the columns per stretch. **Adding a query:** a file
  in `tools/probes/queries/` with `NAME`, optionally `add_arguments(parser)`, and `query(inputs, options) ->
  probe_lib.Table` (inputs: one list of rows per input given).
- **Checked by** `tests/test_term_probes.py` on made-up solves with known answers (the planted tug of war, cap,
  reversal damping, partner switch, pair pulls, opposite turns, dropped pair, turn of direction, stuck and
  back-and-forth moments), and the old fit table against the prototype reader's numbers on 146-150 s
  (`tests/data/term_probes/`).

## honesty_report.py

Descriptive figures from one or more `window_features.csv` tables, side by side (one column per table): the
start-velocity move and the honesty readings of openspec change `consistency-harness` (design D10, D11). Pure Python 3,
standard library only. No verdict, no limits: the figures are for reading, and a table is a forced replay or a run
conditional on its own map and carried state.

```
python tools/honesty_report.py <window_features.csv> [<window_features.csv> ...] [--label NAME ...] [--no-definitions]
```

- **unavailable**: an input column of the figure is missing from that table (tables written before consistency-harness
  have no `prepared_*`, `handed_*`, `rotation_rate_mean_deg_s`, `start_acceleration_*` or `move_*` columns). The tool never
  rebuilds a quantity another way (for example a prior from the previous window's end velocity). **n 0**: the columns
  exist but the mask selects no window. **-**: the figure has no value (fewer than two values, zero variance).
- Percentiles are linear between the closest ranks (numpy's default, `percentile_linear` in `window_verdict.cpp`);
  numbers are printed with 4 significant digits. The definitions are also printed under the table.

| Figure | Mask | Definition |
|---|---|---|
| windows | all rows | the number of rows |
| hand-off | all rows | windows per value of `handoff` (`done`, `cancelled`; empty: not recorded) |
| move coverage | **move mask**: `acc_term = 1` and `velocity_start_{x,y,z}` and `prepared_velocity_prior_{x,y,z}_mps` all finite | windows in the mask / rows. d = velocity_start - prepared_velocity_prior [m/s, world]: the start velocity's move from the prior the window was prepared with |
| median \|d\| | move mask | median of the Euclidean norm of d (with p95 and largest) |
| median \|d_x\|, \|d_y\|, \|d_z\| | move mask | median of the absolute component |
| \|d\| rotation-rate Q1..Q4 | move mask with `rotation_rate_mean_deg_s` finite | median \|d\| per quarter, cut at the rate's 25/50/75 % percentiles over those windows (Q1 <= p25 < Q2 <= p50 < Q3 <= p75 < Q4); with n and the rate range [deg/s]. The rate is the mean rotation rate from the prepared attitude increments |
| \|d\| start-acc Q1..Q4 | move mask with `start_acceleration_{x,y,z}_mps2` finite | the same by quarter of the norm of the start acceleration [m/s^2, world, gravity removed, first 30 ms] |
| lag-1 autocorr d_x, d_y, d_z, \|d\| | move mask | r1 = sum over pairs of windows k, k+1 both in the mask of (v_k - mean)(v_k+1 - mean) / sum over the mask of (v - mean)^2, with v the signed component (or the norm) and the mean over the mask; a window outside the mask breaks its pairs. With the number of pairs |
| median \|d\| at rest / moving | move mask with `at_rest = 1` / `= 0` | median \|d\| and n |
| start velocity (n=3), start velocity + offset (n=6), gyro bias (n=3) | windows whose `move_*_reason` is `measured` (value finite) | the normalised move q = d^T P^-1 d / (n - tr(P^-1 P_post)) as the run wrote it (`move_start_velocity`, `move_joint`, `move_gyro_bias`): coverage of all rows, median, p95, largest. Expected value 1, descriptive |
| ...: not measured | the other rows | windows per `move_*_reason` (as the run names them: absent, not finite, failed factorisation, ill-conditioned, non-physical reduction, reduction below 0.5, last step above 1 % of prior sigma, clamped bias) |
| ...: reduction n - tr | measured windows | median of `move_*_reduction` |
| velocity chi2, all windows | `velocity_chi2` finite | coverage, median, p95, largest |
| velocity chi2, weak windows | the same and `information_ratio < 0.45` | the verdict's weak windows; 0.45 selects, it is not a limit |

## dlidar_check: the connection to a dLidar without the window

A C++ program (`tools/dlidar_check/dlidar_check.cpp`, CMake target `dlidar_check`), to try the Downloader's connection (change `scan-downloader`) and to measure its speed. It saves nothing and writes nothing on dLidar.

- `dlidar_check <host>`: who answers and the encryption agreed on; nothing is logged in.
- `dlidar_check <host> <user>`: asks for the password in the console (hidden, not stored; it is never given on the command line), lists the scans and reads parts of the largest point cloud in several ways, about a minute, to measure the speed and how busy the processor is with it.

## build_guide.py

Builds the guide, a static website opened by a double click on `docs/index.html`, with its search index (`docs/guide/search-index.js`). Standard library only. What is edited and what is made of it is in the head of the file: chapters `docs/guide/body/<chapter>.html`, pages of their own `docs/guide/body/pages/<name>.html`, the `.md` pages (converted by `docs_markdown.py`, which reads the Markdown the pages use, not all of it), diagrams, and the map `docs/README.md` (chapter, page, what it is for). The search index is made by `docs_search.py`: every page cut into sections at its headings. Never edit a made file.

    python tools/build_guide.py            write the pages and the search index
    python tools/build_guide.py --check    exit 1 if a file is stale, a link leads nowhere or a page has no chapter

Run it after adding or changing a page or an `.md` file, and commit what it makes.

## docs_diagram.py

Draws the guide's diagrams in one look, as SVG that follows the page's light or dark theme. A diagram is a text file `docs/guide/diagrams/<name>.toml`: a title, a size, boxes (`[[box]]`: id, `at = [x, y, w, h]`, kind, title, text, tag, link, tip), arrows (`[[arrow]]`: from, to, kind, text) and bands behind them (`[[band]]`); the kinds of boxes and arrows are listed in the head of the file. A box with a link can be clicked. A text that does not fit its box, a box over another and an unknown name are errors. A page holds it at a line `<!-- diagram: <name> -->`; `build_guide.py` draws it.

    python tools/docs_diagram.py docs/guide/diagrams/pipeline.toml [out.svg]     draw one, for a look on its own

## docs_cave_picture.py

Draws the guide's cave picture (a made-up cave seen from above, in points, with a survey drawn over it) as `docs/guide/pictures/cave-dark.webp` and `cave-light.webp`. Needs numpy and Pillow (the other guide tools need only the standard library). Run by hand, only when the drawing is to change; `build_guide.py` does not run it. A picture of a real cave can later replace the same two files.

    python tools/docs_cave_picture.py [folder]     write the two pictures (default docs/guide/pictures)

## blind_passage.py

A map-free detector of blind passages (no surface faces along the passage), from the points of one second alone: no
map, no pose, no IMU. It is the reference for the recorder's live advisory (change `blind-passage-reference`) and
readable by a recording check. Needs numpy, scipy and laspy with lazrs.

```
python tools/blind_passage.py windows <recording folder> <windows.csv> [--voxel 0.10 --radius 0.30 ...]
python tools/blind_passage.py events <windows.csv> <events.csv> --reading l_min --ratio-on 50 --ratio-off 100 --persist 5 --limit 30
python tools/blind_passage.py compare <windows.csv> <events.csv> <loop closure capture> <passage_stretches.csv>
python tools/blind_passage.py check <reference folder> <recording folder> <name>
```

- `windows`: per second of the recording's own time the points between 0.5 and 20 m are thinned to one centroid per
  0.10 m cube; a centroid with at least 8 centroids within 0.30 m whose smallest eigenvalue is at most 5 % of the sum
  is a surface piece with a normal. The scatter of the normals gives the ratio (smallest / largest eigenvalue), the
  along count (`l_min`, about the pieces facing along the weak direction) and the weak axis in the sensor frame. Fewer
  than 50 pieces: no reading. About 0.3 s per window.
- `events`: a stretch starts when the chosen reading stays below `--ratio-on` for `--persist` seconds of read windows
  and ends when it stays at or above `--ratio-off`. `--reading l_min` acts on the along count, which does not shrink as
  more of a tube comes into range (the ratio does; its thresholds belong to one `--voxel`). `--limit S`: a warning
  shown for S seconds ends (note `limit`) and nothing starts until the reading is back. Each event has its time and
  the time a live recorder knows it.
- `compare`: against dMapper's blind stretches and its windows' readings: coverage, delays, blind time outside the
  stretches, the angle between the weak axes. Refused (exit 1) when the capture's times do not match the recording's.
- `check`: reruns a frozen reference folder (`definition.json`, `windows_<name>.csv`, `events_<name>.csv`) row for row.
- Frozen 2026-12-09 as an advisory (`tools/baseline/blind_passage/definition.md`, with the tables a port must
  reproduce): along count on
  50 / off 100, 5 s, limit 30 s. On three recordings it starts 0.3-0.7 s after each of dMapper's long blind stretches
  and covers 93-95 %; it also warns 1 to 3 times per walk where dMapper has no stretch (mostly stairs; the bar of 1
  per 10 minutes is not met, accepted by the user). What it cannot see: a place that is weak for dMapper with many
  surfaces in view (fast motion, few points), and structure smaller than its 0.3 m pieces (steps, frames).

## render_bench: the renderer's frame time on a saved result

A C++ tool (target `render_bench`, built beside dMapper; it needs a display), for the result view's limits
(per-term-probes task 10.0, design D28).

```
render_bench <result folder or .laz> [--budgets 1,3,10,all] [--frames 120] [--size 1920x1080]
             [--edge 0.25] [--point-size 1.4] [--order time|shuffled] [--layers n] [--csv <file>]
```

- It loads the merged cloud (`scan_lio_merged.laz`) with LASzip on one thread, uploads it with the GUI's own
  `Renderer`, and draws it along two fixed camera orbits (the whole map in view; close inside it) once per budget: a
  random subset of that many million points, in the points' own order (`--order shuffled` shuffles it; `--layers n`
  lays it out as n layers, each in the points' order, as the result view keeps a loaded chunk).
- Each frame is timed from the start of the drawing to `glFinish`, without waiting for the screen. It prints the load
  and upload times, the peak memory, the graphics card's name and, per budget and orbit, the median, the 95th
  percentile and the largest frame time. It changes nothing in the result.
- It draws the cloud only (no panels, no trajectory), so the view's own frame is a little longer.
- `render_bench <result folder> --loader` runs only the result view's loader (`read_saved_result`, per-term-probes 10.2) on
  the folder: its time, the peak memory, the nodes and windows (judged), the points read and shown, and what the saved
  clouds do not cover. No window opens.

The other modes, each alone on the command line after the result folder:

| Mode | What it measures | Window |
|---|---|---|
| `--loader [<finest cm> <coarsest cm>]` | the opening of a result: time, peak memory, points | no |
| `--card [<csv>]` | the card: its time for a cloud against the points sent, where they are, their size on the screen, their size in memory and their order in the buffer (what the cubes of design D37 rest on) | yes |
| `--tiles [<csv>]` | the view as dMapper draws it: the overview and the walk's middle 120 s at full density, cut into cubes of 2, 3, 4 and 6 m, with a spacing of 0 (every point), 1 and 2 pixels; whole map, near and inside; the points in view and drawn, the time to choose them and the frame. dMapper uses the rows 3 m, 1 px | yes |
| `--hide [<picture folder>]` | the points behind surfaces hidden and the surfaces filled (per-term-probes 10.6m, 10.6n): every point drawn, hidden at gaps of 4 and 6 cm, filled at 4, 6 and 8 cm; per view (near, inside, whole map) the frame's time, the share of the picture with a colour and the share a surface covers; with a folder, the pictures (`.ppm`). Like an opening in the window it saves the overview in the result folder, so give it a copy of a baseline or delete `overview/` after | yes |
| `- --hide-check` | the hiding's and the fill's known answer, without a result: a wall of points with a hole and a missing point, points behind it, and a doubled wall seen along it; one line per claim, exit 1 if one fails | yes |
| `--surface <million> [<csv> \| times]` | the crosshair: its first surface against the first surface of all recorded points, along the same lines of sight, without and with a section of at most so many million points; wrong is more than 0.3 m off. `times` leaves the comparison out | no |

- **Run it alone on an idle computer, dMapper closed.** Another program on the card or the processor changes every time.
- A section, "near" and "inside" are taken from the walk of the result given, so compare a change on the same result only.
- The times are this computer's. What carries over is the comparison of two rows of one run.
- Its measurements for design D37: `render_bench/2026-12-18_card_and_tiles/` in the experiments folder beside the recordings, not in the repository.
