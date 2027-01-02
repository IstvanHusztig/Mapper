# Region: back-end

<!-- docs-nav -->
> [dMapper docs](../README.md) › Region knowledge files · [All documents](../README.md) · [Regions](README.md)

The corrections made after the odometry has finished every window: loop closure (cut the trajectory into segments, find
revisits, register them, solve a pose graph over the segments, drop false edges, spread the correction onto every node)
and the consistency pass (a whole-trajectory least-squares pass over all nodes with NDT point terms and a smoothness
term). It also owns the odometry snapshot, which lets both run again from a saved odometry in minutes instead of a full
run. The passage fit, the stage after the loop closure, is a region of its own since 2026-12-23 ([passage-fit](passage-fit.md)).

## Contract

The corrections after the odometry: loop closure and the consistency pass, the odometry snapshot they can run from, and
the fit of two results' clouds onto each other.

**Takes** (from the orchestrator's `OdometryPipeline::post_process`, `src/application/odometry_pipeline.cpp`, which runs
loop closure only with `use_loop_closure` and consistency only with `use_consistency`; that gating is the orchestrator's):
- `std::vector<Window> &windows` as the odometry left them: `poses` (world `Eigen::Affine3d`, one per node), `timestamps`
  (`first` = seconds), `imu_angles`, `gyro_bias.mean` (rad/s); window and node counts do not change.
- `PointStore` with `PointSet::WindowIntermediate` per window: points in the node's frame, `index_pose` = node index in its
  window. Loop closure places them with `windows[w].poses[p.index_pose]`; consistency recomputes each point's node from its
  timestamp against the whole trajectory.
- `const OdometryConfig &` (`[loop_closure]`, `[consistency]`, `holdout_block_s`, `in_out_params_indoor`,
  `min/max_distance_lidar`, `use_exact_ndt_bucket_statistics`), and a `Logger`; for loop closure optionally the run's
  `ParallelExecutor` (without one everything runs one by one).
- **The registrations run on all cores** (`loop-closure-parallel-fits`, merged 2026-12-29): the search names the fits it
  will ask for in groups of whole segments (at least 32, `LoopEdgeSearch::prepare_group`), `PointRegistrations::prepare`
  computes them at the same time, then the search asks in the old order. The result is bit for bit that of one fit after
  the other; a fit computed ahead and not asked for is in no log line, count, capture or result (the extra fits of
  `capture_loop_closure_max_tries` still run one by one). `checkpoint()` runs between groups, so Pause and closing a tab
  can wait about 8-12 s (3-4 s before). The log line `loop closure times:` gives the parts.

**Gives:**
- `run_loop_closure` (`loop_closure.cpp`) returns the number of kept loop edges and, if any, rewrites every node's pose in
  place (`tr[n] = C * tr[n]`) and sets `motion_model_poses = poses` per window. It returns 0 and leaves the windows
  untouched with fewer than 2 segments, no accepted loop, all edges dropped, or an implausible result
  (`loop_pose_graph_plausible`). With `loop_closure_hold_level` (on) the walk is levelled by gravity: in the last three
  cases (no loop, all dropped, implausible) it still returns 0 but writes the levelled poses; the summary says
  `held_level`. Up is not read across a gap in the walk of more than 0.2 s (a part too short gets none). With z down
  (NED) the walk is turned the right way. A fine-time step that can't run puts the earlier poses back, and `held_level`
  is then false. With `loop_closure_skip_blind_edges` it lists the walk's portions from its start and hands
  their protected ranges to the passage stage.
- `Consistency` (`consistency.cpp`) writes the solved poses back into `windows[].poses`; a failed Cholesky leaves them as
  they were. Its driver `run_consistency` (passes, timing lines; `consistency.cpp`) sets `motion_model_poses = poses` before each of the `num_constistency_iter`
  passes and shares one `ConsistencyData` between them.
- Snapshot: `OdometrySnapshot` (`src/domain/odometry_snapshot.h`: windows, `m_g`,
  `total_length_of_calculated_trajectory`, `consecutive_distance`); `write_odometry_snapshot` (called from
  `src/infrastructure/run_outputs.cpp`) / `read_odometry_snapshot` (from `src/presentation/cli/cli.cpp`). The restore (`OdometryPipeline::restore_odometry`: window count and every
  window's timestamps must match) is the orchestrator's.

**What the others rely on:**
- Order: loop closure, then the passage fit or consistency (never both); each stage is announced (`stage_started`) before it
  writes a pose, so the GUI stops reading windows (orchestrator side).
- Frames and units: world-frame poses; solvers work on Tait-Bryan parameters (`pose_tait_bryan_from_affine_matrix`);
  settings in metres and degrees, radians inside. Loop closure fixes the first segment's pose (diagonal 1e12); consistency
  holds node 0 (diagonal 1e6), nothing else.
- Determinism: the same input gives the same bits. Consistency merges its parallel chunks in chunk order and adds
  smoothness terms in node order; ties in `loop_edge_to_drop` keep the earlier edge. Tests check repeatability bit for bit.
- Hold-out: both stages drop held-out points with `remove_held_out(..., holdout_block_s)`.
- Snapshot format `DMSNAP01`, version 1, machine byte order, FNV-1a settings hash over the settings of every section
  whose stage is odometry in `src/domain/setting_rules.cpp` (not `loop_closure`, `consistency`,
  `lidar_odometry_debug_info`, `output`, `passage_fit`, `paths`, `misc`, `version_info`); a setting added later is hashed
  only when not at the value it came with (`holdout_block_s`, section `evaluation`, is one). A new setting therefore
  counts as an odometry setting unless its section's stage says otherwise. `tools/snapshot_trajectory.py`
  (verification) reads this format: a format change breaks it. Window serialization is `binary_io::write_window`
  (orchestrator's `binary_io.h`, shared with the window capture): the snapshot holds exactly the `Window` members it
  writes. A new `Window` member is missing from a snapshot until the orchestrator extends `write_window`, and a
  `--from-snapshot` run would then work on stale data.

## Owns

- `src/application/loop_closure.h` / `.cpp`: `run_loop_closure` and its public steps (`path_at_windows`,
  `same_floor_revisits`, `revisit_tries`, `revisit_slots`, `loop_edge_information`, `loop_edge_region_sigmas`,
  `optimize_loop_pose_graph`, `loop_edge_residuals`, `loop_pose_graph_cost`, `loop_edge_to_drop`, `loop_edge_drop_ratio`,
  `loop_pose_graph_plausible`). Also declares `close_loops`, `loop_edge_time_support` and `loop_fine_time_step`.
- `src/application/close_loops.cpp`: `close_loops` (class `LoopCloser`: odometry steps, find edges, solve, time-support
  limit, correct nodes, fine time).
- `src/application/loop_edge_search.{h,cpp}`: the search for loop edges (class `LoopEdgeSearch`).
- `src/application/loop_edge_reading.{h,cpp}`: the one reading of an edge at the times of its information, for the
  time-support limit and the fine-time step (`LoopEdgeReader`, `edge_time_support_readings`, `loop_edge_time_support`).
- `src/domain/cloud_registration.{h,cpp}`: the fitting of one piece of cloud onto another (voxel helpers,
  `crop_to_shared_footprint`, `information_ratio`, `overlap`, `coarse_search` (0.5 m then 0.2 m voxel overlap search),
  `ndt_refine` (0.5 / 0.25 m NDT, 15 iterations each)). Used by the loop closure and by the merge. `ndt_refine` damps its
  step as a move of the source's middle and a turn about it (`loop-fit-far-from-origin`), so the result does not depend on
  the distance from the origin; the information matrix handed on is the undamped one over the pose's parameters.
- `src/domain/cloud_merge.{h,cpp}` (`merge-two-clouds`): places a second cloud in a first one's map from two pairs of marked
  spots (`check_pairs`, `start_of`, `add_points`, `fit_clouds`, `state_of`). Takes the points of both clouds around the
  spots; gives a rigid move and what the fit says about itself (share on common surfaces, median distance, `held_to_m`: how
  exactly the shared surfaces fix the position in the direction they fix it least). Limits: `least_share` 0.45,
  `most_distance_m` 0.05 (set on Livox 3's walk cut in two), `most_held_to_m` 0.02 (over it the warning "not held"; design
  D3, 2026-12-25: 400 made-up smooth passages 5.0 cm at best, 300 round ones 8.2 cm; of 60 with two small rocks 57 to
  0.9 cm or better, 3 warned, one rightly; the 12 right fits of the cut recording under 0.1 cm). Not yet tried on two
  separate scans. Written into a result by the gui region's `merged_result.*`.
- `src/application/loop_closure_replay.{h,cpp}`, `loop_closure_capture.h`,
  `src/infrastructure/loop_closure_capture_file.{h,cpp}`.
- `src/application/loop_fine_time.{h,cpp}`: the fine-time placement (rule constants, patches, score curves, profile, edge
  classes, the scores port with its point and capture sources); the step itself, `loop_fine_time_step` (class
  `FineTimeStep`), is in `loop_fine_time_step.cpp`.
- `src/application/loop_height_drift.{h,cpp}`: the height-drift edges.
- `src/application/loop_level.{h,cpp}`: the walk's level by gravity (each segment's up, the pose graph's level terms,
  the turn upright).
- `src/domain/loop_closure_summary.h`, `src/infrastructure/loop_closure_summary_json.{h,cpp}`: the results file's
  `loop_closure` block.
- `src/application/consistency.{h,cpp}`: `ConsistencyData` (points with nodes, chunks of 1e6 points, kept Cholesky
  analysis), `Consistency`.
- `src/domain/odometry_snapshot.h`, `chi_square.h`, `src/infrastructure/odometry_snapshot_file.{h,cpp}`.
- Tests: `tests/loop_closure_test.cpp`, `loop_fine_time_test.cpp`, `loop_height_drift_test.cpp`, `consistency_test.cpp`,
  `odometry_snapshot_test.cpp`, `cloud_registration_test.cpp`, `cloud_merge_test.cpp`, `loop_level_test.cpp`.
- Not owned, though close: the passage fit (region passage-fit), the `[loop_closure]` / `[consistency]` members of
  `OdometryConfig` and the settings files (orchestrator), `restore_odometry`, `--from-snapshot` and
  `loop_closure_replay_cli.cpp` (orchestrator).

## How to check your work

- **Unit tests** (Release `lidar_odometry_tests`, from `out/build/x64-Release/bin`):
  - `-tc="loop closure*"`: path walked, revisit rule, tries and slots, leave-one-out drop order, pose graph (drift removed,
    implausible result refused, false edge stands out), information edges, plausibility independent of the distance from the
    origin. Three end-to-end cases on the synthetic two-lap recording are `doctest::skip()` (about 20 s each): add
    `--no-skip -s`. "a trajectory that is already right stays" is `should_fail` (moves 32 mm / 0.09°).
  - `-tc="loop closure at once*"` (`loop_closure_parallel_test.cpp`): several fits at a time against one by one, bit
    for bit.
  - `-tc="loop fine time*"`; `tests/loop_height_drift_test.cpp`; `-tc="loop level*"`.
  - `-tc="cloud registration*"` (a place 0 to 300 m from the origin) and `-tc="cloud merge*"` (a synthetic passage).
  - `-tc="consistency*"`: several chunks repeatable and reduce seams, offsets between windows reduced, and the
    `should_fail` truth case (moves the true trajectory up to 6.3 mm).
  - `-tc="odometry snapshot*"`: round trip bit for bit, refused for other odometry settings, damaged file, restore checks,
    post-processing after a restore equal to after the odometry.
- **Loop closure replay** (the way to test a loop rule): a CLI run (also `--from-snapshot`) with
  `capture_loop_closure = true` writes `loop_closure_capture.bin`; `dMapper-cmd --replay-loop-closure <capture>
  <params.toml> <output_folder>` runs `close_loops` on the recorded registrations (edge choice, pose graph, pruning, node
  correction) in seconds. With the capture's own settings every node equals the run's bit for bit (exit 1 otherwise). The
  capture holds no points, so it only chooses among recorded tries: settings that ask for another try are named as missing
  and write nothing; odometry settings, `loop_closure_segment_windows`, `loop_closure_max_correction_m` and
  `loop_closure_cross_floor_search_m` are refused. Measure with `wall_pairs.py measure` and `trajectory_seams.py`; a rule
  that looks better is confirmed by a full run. `capture_loop_closure_max_tries` bounds the tries kept. A setting a capture
  does not list counts as at the value it came with (`settings_when_added`, shared with the settings hash): captures from
  before the surface pattern replay with `use_surface_pattern = false` written in the settings file; captures made with the
  removed floor pattern stay refused (checked 2026-12-23: of 40 captures on this machine 36 replay, 3 are refused, 1 had no
  settings file beside it).
- **The fine-time step in a replay:** a capture of a run with `loop_closure_fine_time_placement` (format 4) holds the score
  curves; a replay with the capture's settings gives every node bit for bit and writes `loop_fine_time.csv` and the JSON's
  `fine_time`. A replay whose pose graph result or eligible runs differ is refused (exit 1): rule variants are screened with
  `tools/loop_fine_time.py` (reads the recording's `cache`) and confirmed by a `--from-snapshot` run. The JSON's
  `edge_time_support` is written from a format 3 capture on, with the step on or off.
- **The loop closure's replay check:** `python tools/loop_replay_check.py` (part of `step_checks.py`; about 1 minute)
  replays six kept captures and compares with references. It does not reach the registrations themselves nor the
  height-drift edges (only unit tests do); `dMapper-cmd --replay` runs only the window loop.
- **From a snapshot:** `dMapper-cmd <input> <params.toml> <output> --from-snapshot <odometry_snapshot.bin>` reruns loop
  closure, consistency and saving (44: 178 s against 1338 s for the full run, 2026-10-10). It loads the recording and uses
  its cache, so for the gate it is a full run: the orchestrator starts it and hands you the result folder and log.
- **Its own log lines:** `loop candidate segments i -> j (...)` (overlap, correction, ACCEPTED|rejected), `loop edge i -> j
  kept`, `loop segments i -> j dropped: residual ...`, `loop closure: loop edge residuals [m/deg]`, `loop closure: N
  loop(s) accepted, largest segment correction X m`, the implausible-result warning, `N of M cross-floor registrations
  accepted`, cross-floor edge sigmas; with `log_stage_timing` the `timing consistency` lines and step times.
- **Not its readings:** the per-term table, the `window noise` line and the window verdict are odometry readings.
  `run_health.py`'s row "consistency" is the start-velocity chi², not this pass; its row "loop closure" (loops, largest
  correction) is this region's, descriptive only (no 1 m fail rule, agreed 2026-11-12).
- **Tools:** `trajectory_seams.py`, `map_quality.py --floors`, `stairwell_check.py`, `spot_check.py`, `evaluate_floors.py`,
  `wall_precision.py`, `holdout_sharpness.py`, `snapshot_trajectory.py`, `wall_pairs.py` (the replay's yardstick),
  `loop_graph.py` (the pose graph in Python: prototype a weighting rule, read the leave-one-out table, `check` against a
  replay; no registration, no pruning). Skills: `verify-run`, then `verify-map`.

## Known flaws

- **Loop edges in a blind stretch claim a position along the passage that they do not have** (2026-12-06, recording 9;
  `experiments\passages\chain\portions\loop_closed_start.md`; read by the conclusion reviewer). Against the accepted passage
  fit the kept edges with a segment in a weak run of 5 s or more (52 of 72) are wrong along the passage by 7.9 m (one
  segment) to 10.7 m (both) in the median, up to 19.2 m: no better than the odometry's own relative pose. The graph holds
  each to 0.05-0.25 m along, because `loop_edge_information` scales the information so that its best translation direction
  has `loop_closure_edge_sigma_m`; sideways they are right within centimetres, in height 0.3-0.5 m off. With the readings
  rule on, the odometry steps there are loosened (17 m per step), the graph follows the edges (residuals under 0.3 m, so
  neither pruning nor match check drops any) and moves the far part 15.45 m, up to 27.9 m from the accepted fit (odometry:
  17.0 m); only `loop_pose_graph_plausible` stopped it (limit 12.72 m). Rule off: 9.30 m in the Python solve. The 15 edges
  between the open start and end areas are right within 1 cm. Not measured: a shorter passage, another recording, whether
  the scans can fix the position along. **Narrowed 2026-12-08:** with `loop_closure_skip_blind_edges` (off by default) such
  edges are not used; their information scaling is unchanged.
- **R74** (open, recorded): a weak window the surface pattern measured counts as measured even when its solve stalled after
  the match (the mark is the match at the guess, not agreement of the result with it); it then adds only 5 % of its small
  placed distance and none of its pace error.
- **R75** (open, minor): the weak rule's measured part takes 5 % of the full 3D placed move, not the move along the run's
  axis, so it comes out slightly large (the safe side).
- A section found again after a section without hold counts like a pattern-measured one and is still named "held by the surface
  pattern" by `--probe report` (R79, open; the report is the orchestrator's; the window's wording was fixed 2026-12-22). The stricter fine-time
  rule is roadmap P16.
- **C1** (verified): consistency adds pose jitter. One 6-DOF unknown per node, smoothness weights constant and not scaled
  by dt (x 1e6, y and z 1e8, rotation 1/(0.1°)²), no prior to the input poses, only node 0 held, 10 passes. Measured on 44:
  rotation per IMU sample p50 0.041° (odometry) → 0.167° (consistency), gyro 0.024°. No fix in the code (the gyro rotation
  term was removed, see Ideas rejected).
- **C24** (partly fixed): no robust kernel (removed, Ideas rejected); up to two edges per segment since G2b; coarse-search
  ties still go to the first candidate in loop order (strict `>` in `coarse_search`). G4 (yaw consistency vote, then kernel
  3.55) designed, deferred to the cave retune.
- **C25** (partly fixed): each loop edge is pinned at its segment's first node and the correction is interpolated by time
  between the segments' first nodes; the last segment takes its own correction unchanged. Segments of 6 windows (2.4 s)
  since 2026-10-15. Since 2026-11-25 the pinning is measured (the time-support residual, in the replay's JSON) and the
  optional fine-time step moves the nodes of a blind stretch where scans of another visit support it; the pinning itself is
  unchanged.
- **C35** (reported): each consistency chunk of `ConsistencyData::chunk_points` = 1e6 points gets its own NDT map
  (`compute_chunk`), so visits in different chunks never share a term; a chunk of ≤ 10,000 points (the trailing one) gets no
  NDT term.
- Accepted as they are: C9 (shift and plausibility measured as anchor and source-centre movement; the cross-floor 1.0 m
  limit is still a constant), C22 (path rule instead of the 30 s gap), C23 (same-floor edges weighted by registration
  information, fixed sigmas only as fallback; odometry edges by length rejected).
- Also hard-coded (not in the tracker): the same-floor acceptance limits `shift ≤ loop_closure_max_correction_m + 1.0` and
  `angle ≤ 15°`.

- Left by the review of the fitting code for P16 (`openspec/changes/archive/2026-12-25-loop-fit-far-from-origin/design.md`, D4):
  `ndt_refine` returns no outcome, ties of the coarse search, the cells of the information ratio, no distance gate.

- **Merge of two clouds, a wrong pairing can pass** (`cloud_merge`, 2026-12-25): the pairs are fitted once, as marked (the
  user). In a passage with similar walls a wrong pairing can still look like a fit (share 0.68 to 0.90 measured), and then
  there is no error.
- **Merge, the fit cannot be interrupted** while it computes (noted 2026-12-25).
- **Merge, direction readings at the join** (noted 2026-12-25; `merged_result.*`, the orchestrator's): the joined window
  record keeps cloud 2's direction readings unturned, so a place right at the join could be judged wrongly.

- **Level by gravity, two recordings with passes a little further apart** (`loop_closure_hold_level`, 2027-01-02; the
  user accepted merging with it). Livox 4's passes lie 0.75 mm further apart on average. About three quarters of that is
  one place (a ceiling seen at about 85 s from the upper floor and at 185-226 s from the stairs) where no loop was
  accepted: height between the visits 13 -> 31 mm, wall C 1.04 -> 1.44 cm. Why the levelling fits worse just there is
  not proven. Garage 1's passes lie 0.3 mm further apart.

## To split in the first job

From `python tools/function_sizes.py src --min 80` (2026-12-27, after the loop closure split): `Consistency`
(`consistency.cpp`, 292 lines), `write_loop_closure_replay_json` (162), `loop_fine_time_curves_from_points` (116),
`read_loop_closure_capture` (96), `replay_loop_closure` (80). The CLI's `loop_closure_replay` is the orchestrator's.

## Experiments

- **2027-01-02, the walk held level by gravity** (`loop-closure-level`; `loop_closure_hold_level`, on in the defaults
  and the Livox files, off in `l2-vertical`; sigma 4 deg). Without -> with: forest lowest point -11.39 -> -3.62 m (the
  user's estimate: roughly 4 m below the start), mean gap between passes 10.10 -> 10.08 mm, the walk's end 2.19 ->
  4.24 m (not checked against anything). Mean gap: garage 1 5.69 -> 6.00 mm, garage 2 5.23 -> 5.27, Livox 3 7.20 ->
  7.06, Livox 4 11.21 -> 11.96. Recording 9 (passage settings, same odometry snapshot): gap 10.48 -> 10.45 mm, over
  8 cm 1.10 % both, lean before the passage fit 0.94 -> 0.61 deg, fit published both times (the fitted path moved,
  see [passage-fit](passage-fit.md)). Step checks: 970 C++ tests passed; off, the map files of five recordings and
  `livox8` identical to master; on, `livox8`'s heights move up to 9 cm. The gap is agreement between passes, not
  accuracy; the known height is one place of one recording, from the user's memory.
- **2026-12-31, why loops make Livox 3 slightly worse** (roadmap P16 fix 2; closed: cause found, nothing built, the
  user's decision). Saved data and one loop closure replay, no full run; data and scripts in `experiments/p16_fix2`
  (`g.py`, `a1.py`-`a5.py`). Measure: mean distance between surfaces seen on two passes at least 20 s apart (flat 0.4 m
  patches, gap along the normal, clipped at 0.3 m): agreement between passes, not accuracy. The pose graph was solved in
  Python (`tools/loop_graph.py`) from the saved loop closure capture (against dMapper's trajectory: at most 3.6 mm,
  median 0.03 mm).
  - **Result** (76 loops, 18 between floors, the same 88,232 pairs): 6.83 mm with loops, 5.94 without any. With loops
    28.5 % of the pairs are worse by more than 2 mm, 17.1 % better; the worst 10 of 56 pass pairs (20 s bins) carry 72 %
    of the net loss.
  - **Cause** (likely, not tested with a rebuilding map): the odometry's map was never rebuilt (167 m walked, rebuild
    every 200 m), so every later pass was fitted against a map that still held the earlier one. At the loops' places the
    passes lie 4.8 mm apart as the odometry left them.
  - **The registrations do not bring the passes closer at their own place** (17 of the 76 loops have too few pairs to
    measure): same floor (45 loops with at least 40 pairs) 4.4 mm before, 5.0 mm as the registration wants (closer by more
    than 0.5 mm in 5, further in 15); between floors (14 loops, height left out because the graph leaves it free)
    6.2 -> 7.1 mm (closer in 1, further in 5).
  - **The harm is uneven.** One loop between floors, 47-63x (information ratio 0.175, new since the limit of 0.1; it wants
    12.5 cm horizontally where the surfaces agree to 7 mm), carries 0.37 of the 0.89 mm. Some loops help: without 51-62x
    the result is 0.58 mm worse, without 29-110 or 60-92 about 0.27 mm. Taking out the ten most harmful one after another
    gives 5.92 mm. The 16 loops whose registration wants over 3 cm or 0.3 degrees give 12.4 mm alone, the other 60 alone
    6.38 mm. Same-floor loops alone 7.35 mm, between-floors loops alone 19.6 mm.
  - **No weight helps:** loops x10 7.73, x1 6.83, x0.1 6.42, x0.01 6.08, x0.001 5.97 mm, never under the value without.
  - **Other recordings** (the loop review's saved loops), without -> with loops: garage 1 5.67 -> 5.66 mm; Livox 4
    124 -> 14.3 mm; forest 96.6 -> 10.3 mm. There the odometry left the passes far apart at the loops' places (Livox 4
    104 mm, forest 296 mm) and the registrations bring them to 12.5 / 14.4 mm.
- **2026-12-31, a lower limit on the information ratio of loops between floors** (roadmap P16 fix 1;
  `loop_closure_cross_floor_min_information_ratio` 0.1 in `settings/livox-vertical.toml`, built-in 0, the passage settings
  0). Screened in Python (loops taken out of the pose graph, nothing in their place) on seven recordings: Livox 3 2.2 mm
  and Livox 4 1.4 mm less between passes, in the other five no loop in use is below it; 0.07-0.1 nearly the same, from 0.2
  Livox 4 clearly worse. Real runs, off -> 0.1: Livox 3 7.2 -> 6.8 mm (p90 16.7 -> 14.9), path moved by at most 11.2 cm,
  7 loops gone and 2 others in their place; Livox 4 11.1 -> 11.0 mm, one loop gone. Agreement between passes, not
  accuracy. **Not validated on a recording the value was not chosen on** (it was chosen on Livox 3 and 4).
- **2026-12-29, the fits on all cores** (`loop-closure-parallel-fits`; 8 cores, 16 logical), loop closure stage before ->
  after: garage walk 171 -> 35 s, Livox 3 345 -> 75-78 s, 44 about 407 -> 79 s; peak memory unchanged; results identical.
  The rough search is about 95 % of the fits' computing time, the fine fit about 4 %.
- **2026-12-24, the fit far from the origin** (`loop-fit-far-from-origin`): `ndt_refine` damped its step over the
  translation about the origin, so a room 0.4 deg off kept 0.27 deg at 30 m and 0.40 deg at 100 and 300 m. Damped in the
  segment's own terms. Before and after on the same odometry: Livox 3 at most 6 mm; forest, loops used 12 -> 24, up to
  2.38 m; recording 9, 11 -> 11 loops, up to 0.37 m, almost all along the passage.
- **2026-12-20 .. 12-22, weak means held by nothing** (`weak-means-unmeasured`, merged b5fad63a; since 2026-12-22 on the
  surface pattern and the found-again place). A weak run's sigma (`weak_runs` -> `set_run_sigma`) takes S1 and S2 over each
  unbroken gap of windows nothing measured (`WindowReadings::travel_measured()`: `pattern_measured` or
  `place_found_again`), gaps added as squares, plus 5 % (`pattern_drift_share`) of the distance placed in measured windows;
  only the axis's horizontal part is counted on; no measured window gives the old sigma bit for bit. `held_by_pattern` (at
  least 80 % of the weak windows measured, axis at most 30 deg steep) is the one test, used by the fine-time step, the places
  list and `--probe report`. Measured with the floor's pattern, one recording: a weak run of 46 m from 57.1 to about 2.6 m,
  the path under 1 mm. 5 %, 80 % and 30 deg are not validated on a second one; registrations inside such a run are judged as
  before.
- **2026-12-20, height-drift edges** (`loop-height-drift`, archived 2026-12-21): refused cross-floor registrations that at
  least five later segments agree on become edges holding the height (`loop_closure_height_drift_max_m`, 0 = off, 3.0 in the
  Livox settings). Set on one recording (the forest).
- **2026-12-10, time-support limit of a loop edge** (`loop_closure_time_support_limit`, needs the readings rule; merged
  80f011b1): seven noise-floor members of Livox 3, edge 91 => 100 out in three, the other four byte-identical; largest
  difference from base 0.745 -> 0.101 m (limit 0.50). **Limits:** one recording, one edge; passage settings keep it off;
  loop-chain sets not run again; prototype counter-readings Livox 4 and recording 9 (passage settings): none out.
  **Left:** 0.08-0.12 m at the stairs' wall in the thinning members; span +5 % keeps 0.310 m, where a registration at
  the overlap threshold (0.30) decides 0.3 m. The fine-time step moved no node on the stairs' run: recorded, not
  investigated. `experiments\passages\p2c\confirm`, `openspec/changes/archive/2026-12-10-loop-edge-time-support-limit/`.
- **2026-12-08, loop edges in a blind stretch not used** (`loop-edges-blind-stretch`; `loop_closure_skip_blind_edges`, off by
  default, on in the passage settings; narrowed the same day to portions to be fitted, `blind-edges-in-fitted-portions`):
  recording 9 by replay 13 of 89 accepted edges kept, largest segment correction 1.445 m, off bit for bit; one edge (6 -> 79,
  an island of not-weak windows inside the stretch) brought 5.86 m and 0.43 m height: the reason for the stretch test.
  `experiments/regions/back-end/2026-12-08-loop-edges/`, `.../2026-12-08-blind-edges-fitted-portions/`; numbers for the
  stage in [passage-fit](passage-fit.md).
- **2026-11-25, settings hash pinned** (`check-register` 5.1, 5.2): the hashes of the defaults, `l2-vertical` and
  `livox-vertical` are literals in `tests/odometry_snapshot_test.cpp` (0x1ad4c1d5688ff94a, 0xf86ccbfcd39e2f17,
  0x6342caaee7fafd53 on cd2ce5d); a mismatch means older snapshots and captures are refused. A literal moves only with the
  change that explains it; a new off-by-default setting is marked added later in its row, a removed one that was always
  hashed goes into the `removed` list of `setting_rules.cpp`
  (`turn_rate_threshold_deg_s` retired, accepts only 30).
- **2026-11-25, fine-time placement** (`loop_closure_fine_time_placement`, off): equals the Python prototype within 1e-9
  m; Livox 4 stall held-out 0.386 -> 0.275 m, edge 71 -> 81 -0.90 -> -1.99 m (unconfirmed). One stall, one recording,
  rule designed knowing it. `experiments/consistency/livox4_lever/fine_time/`,
  `experiments/regions/back-end/2026-11-25-fine-time-step/`.
- **2026-11-25, registrations keep the time of their information** (capture format 3): the edge 75 -> 82 is met within
  0.03 m at the first pose and missed by 1.31 m where its information is.
  `experiments/regions/back-end/2026-11-25-edge-time-support/`.
- **2026-11-24, stop-window and partial readings** (reviewer findings): windows with non-finite or missing readings are
  unreadable for the rule (never weak, bridged or a pace reference), counted in a warning and the JSON, refused only with
  none; full readings unchanged (Livox 4 replay byte-identical, 24 → 63 at T 35.99, 81 kept).
- **2026-11-24, match check** (off): the prototype's 10 edges pruned, then 24 -> 63 (T 35.99, limit 22.46), trajectory
  within 1 um; on uniform steps it rejects 12 edges the rule graph accepts.
  `experiments/consistency/livox4_lever/match_check/RULE.md`.
- **2026-11-24, odometry steps from the windows' readings** (`loop_closure_odometry_from_readings`, off by default): 25 runs
  as the prototype (stall windows 482-506: T 8.95 s, S1 2.00, S2 4.63, sigma 5.04 m), pruning keeps 82, solve equals
  `loop_graph.py` within 0.002 mm; one recording, not validated. `experiments/consistency/livox4_lever/odo_cov/RULE.md`,
  `experiments/regions/back-end/2026-11-24-odometry-step-covariance/`.
- **2026-11-16, Livox 3:** with the AHRS gain switch effective, loop closure corrected up to 1.48 m (0.33 m without), route
  355 vs 313 m; switch removed (tracker C3).
- **2026-11-13, Livox 2 from a pinned snapshot:** loop closure moved up to 10.47 m (5.36 in z), 54 edges after 19 drops; dense
  route 333.2 -> 408.6 (pass 1) -> 674.2 (5) -> 892.2 m (10), stride-50 route 331-338 m.
  `openspec/changes/archive/2026-11-25-ndt-information-probe/full-livox2-postprocess-attribution.md`.
- **2026-10-18, consistency gyro term on 44 s0/s1/s2:** jitter p50 0.91 → 0.49°, p99 4.44 → 1.40°, held-out thickness +1.31 →
  −1.40 mm, railing spread 3.0 → 4.1 cm, time +10-20 %. `openspec/changes/archive/2026-11-25-consistency-gyro-term/results.md`.
- **2026-10-18, post-processing ablation (one 44 snapshot):** visit-pair p50/p90 odometry 4.5/12.9 cm, loop only 2.9/6.4,
  consistency only 4.7/13.2, both 3.0/6.1; consistency helps only pairs < 10 s apart (2.2 → 1.3 cm); hold-out 44_short +1.85 mm
  never-fitted, −2.5 mm fitted. `openspec/changes/archive/2026-11-25-map-precision-leaks/findings.md`.
- **2026-10-15, G4 diagnosis:** 411 kept same-floor edges weighted residual p50 0.02, p95 0.07 (limit 0.15); start↔end edges
  into segments 112-114 disagree 5-9° in yaw under the limit. `openspec/changes/archive/2026-10-15-loop-closure-fixes/design.md`.
- **2026-10-15, ablation at 2.4 s segments:** C* (path rule, leave-one-out drop, two slots, information edges): façade spread
  0.88°, gallery out−back ≤ 0.11°, railing median 4.4 cm, stair 9.5 cm (C10 8.5); loop closure 517-572 s; shipped (user).
  Same design.md.
- **2026-10-14, path rule (G1, C22):** gallery out/back ≤ 0.24°, single walls 6 of 6. Same design.md.
- **2026-10-11, information-weighted cross-floor edges:** stairwell floor −2/−1 on 44 s0/s1/s2 5.8/6.7/24.3 → 1.2/1.3/7.2 cm;
  6-DoF edges at a round shaft swing the gallery. `openspec/changes/archive/2026-11-25-floor-alignment-diagnosis/findings.md`.
- **2026-10-10, odometry snapshot:** bit-identical with full runs; 44_short 18 vs 179 s, 44 178 vs 1338 s. `openspec/changes/archive/2026-11-25-floor-alignment-diagnosis/tasks.md` 2.1-2.3.
- **2026-10-09, loop-closure gating:** removed the false edge 6 → 49 (3.05/3.21 m). `openspec/changes/archive/2026-10-09-loop-closure-gating/`.
- **2026-10-08, consistency speed-up:** 10 passes on 44 363.6 → 44.7 s within 1e-10. `docs/PERFORMANCE.md` fix 11.
- **2026-10-04, synthetic tests:** loop closure end error 575 → 112 mm, consistency seams 27.9 → 19.5 mm.
  `openspec/changes/archive/2026-10-04-loop-closure-consistency-tests/`.

## Ideas rejected

- **Tried as a prototype, not built: a "second look" at refused matches between floors** (2027-01-02, with the level
  by gravity): a refused match is let in when it lies within 5 cm of the solved map, only where no height is held yet,
  and holds only the height. Livox 4 11.89 -> 11.14 mm in the prototype, other recordings unchanged, wall C not cured.
  Not built: it trusts the solved map, so a map with two floors at one height would be locked in place. Wants a scan of
  a stairwell with look-alike floors and one measured floor height; after the release.
- **Tried in Python, not built: a loop whose passes already agree says "no move"** (2026-12-31, P16 fix 2: under 8 mm
  apart as the odometry left them, zero correction, same weight). Livox 3 6.83 -> 5.90 mm (it applies to 57 of the 59
  measured loops, so this is the level without loops), garage 1 5.66 -> 5.62, Livox 4 14.34 -> 14.78, forest unchanged
  (no loop qualifies). With 6 mm: Livox 3 6.28, Livox 4 14.32. Dropping those loops instead is much worse (Livox 3
  30.9 mm): the loops that agree with the odometry hold the graph against those that want a wrong move. The limit was
  chosen and scored on the same measure: a first screen, no proof. Not built: under 1 mm, on one recording, on agreement
  between passes; it needs new C++ that compares surfaces at each loop's place; the limit trades Livox 3 against Livox 4.
- A rule for loops between floors on little overlap and a turn over 3 degrees (2026-12-31, Python screen): it does not
  carry over, Livox 3 1.2 mm better but Livox 4 1.3 mm worse (it also takes out the good loop 47-74); the information ratio
  limit took its place.
- `loop_closure_min_time_gap_s` (30 s) for same-floor pairs: replaced by the path rule and removed (2026-10-15; admits
  standing still, rejects fast out-and-back). Design G1.
- G3a, odometry edges weighted by path walked and turned: no gain at 2.4 s, code removed (2026-10-15). Design ablation.
- Segments of 12 windows (4.8 s): a turn inside one rigid segment twisted the s2 gallery by 2.4° (tracker C25).
- Cross-floor point edges (X6), keep-height (X5) and `loop_closure_cross_floor_rotation_sigma_deg`: removed when the
  information-weighted edges shipped (2026-10-11, memory note `cross-floor-information-edges.md`).
- I1b, 2° rotation noise added to each cross-floor edge: s2's lowest floor fell back to 19.2 cm; removed. Findings 1.5.
- I2, same-floor edges weighted by information in the setup of 2026-10-11: rejected then (turned floor 0 about 3°,
  gallery −52 cm, memory note); same-floor information edges shipped later as G3b, with 2.4 s segments and two slots.
- The gyro rotation term in consistency (`consistency_gyro_rotation_term`, `_sigma_scale`, `_gate_deg`; change
  `consistency-gyro-term`, off in every settings file): removed from the code 2026-11-25 on the user's decision ("remove
  it completely and if needed implement from scratch"); the three keys are retired settings (on is refused). The
  measured results stay in `openspec/changes/archive/2026-11-25-consistency-gyro-term/results.md`. The hold-out mode of the same change
  (`holdout_block_s`) stays.
- The robust (Cauchy) kernel on the loop edges (`loop_closure_kernel_scale`, change `robust-loop-closure` task 2.1, off in
  every settings file, never run on real data): removed from the code 2026-11-25 on the user's decision (task 2.4: "otherwise
  the setting and its code are removed"); the key is a retired setting (above 0 is refused), and a loop closure capture
  that lists it above 0 is refused by the replay. No result changed. `tools/loop_graph.py` still has a Python-only
  `--kernel-scale` (default: the capture's key, 0 when absent).

## Open questions

- A few weak loops between floors are a second reading that fits (47-63x), not followed up. No information-ratio limit
  separates harmful from helpful ones: 47-63x (0.175) harms; 51-62x (0.113), 53-92x (0.256) and 41-79x (0.576) help.
- The pose graph's odometry steps do not know that a later pass was fitted against a map holding the earlier one
  (inferred from the weight sweep, not measured).
- The measure between passes favours the odometry in one way: its map matching pulls a later pass onto the earlier one,
  which is what is scored.
- Is a cheaper rough search worth proposing (about 95 % of the fits' computing time)? A question to the user
  (`loop-closure-parallel-fits` 5.3), nothing decided.
- Time-support limit: the pruning and the match check are not run again after the rule takes an edge out
  (`close_loops`); an edge they dropped because of the edge now gone stays dropped, and one the new solution would
  fail is not tested again. Not met on the seven Livox 3 members (one edge each, the plausibility check after it).

- G4a (yaw vote) waits for the cave data (the robust kernel it was to precede was removed 2026-11-25).
- `crop_to_shared_footprint` has no unit test (`robust-loop-closure` task 3.5).
- Why C* is 0.2–3.3 cm worse than C10 on the stairwell in 6 of 6 inputs (tracker C22).
- Cross-floor edges correct roll/pitch by up to 6.9° with no gate; a tilt gate or 4-DoF edges deferred (design G4).
- The dense-route growth through the consistency passes on Livox 2 (x smoothness weight 100× below y and z): a
  single-pass weight diagnostic was deferred.
- Loop closure cannot see where the odometry drifted (yaw disagreement, per-window bias): not in `Window` or the snapshot.
  (Since 2026-11-24 the information ratio, weak axis, rest test, placed move and duration are: `Window::readings`.)
- Blind-stretch rule: a run's time in the last segment has no odometry step and is not represented (logged "after the
  last step"); should the last segment get an end node? A window without any LiDAR information is loosened along one
  arbitrary axis only, and a window weak in two axes along one (code review 2026-11-24); the rule is frozen until the
  next recording has tested it.
- Match check: its time on a long recording is not measured (two graph solves per edge and round; the covariance form
  of design D3 if it matters); each test solve starts from the odometry poses, the prototype's from the full solution
  (equal to 0.01 in T on Livox 4); the test is conservative while the steps keep 0.1 m (median T 0.3 where the model
  expects 5.3).
- Fine-time placement (2026-11-25), limits and follow-ups:
  - Where no scan speaks, the pose graph's placement inside a blind stretch stays, shifted with its supported neighbours:
    the non-monotonic corrections (the "zigzag": on the stall case the corrected position rises to +3.25 m and falls back
    to +1.0 m in windows 482-492) are not repaired. They come from edges read at their source segment's first pose;
    reading every edge at its time support inside the pose graph, or discounting an edge's information along the axis
    when its source scans are blind, is a change of its own, to be decided on the time-support table of several recordings.
  - A window with few patches can point metres away on its own and windows without any follow their neighbours; window
    481 of the stall case gives -1.0 m with all points and -0.5 m with every third.
  - Two eligible runs whose supports overlap are both left (a bend in a blind passage); a profile across two axes is not
    built. The target side of an edge has no per-window information: a later visit registered onto a moved part of a run
    stops the run. The per-window information shares `segment_points`' first-in-voxel bias (an edge's time support can lie
    later than the shares say).
  - The reference shares the map's errors and the held-out patches are not independent of the fit; repeating structure
    can give a wrong but smooth profile. A run's axis is the mean of weak axes up to 30 degrees apart.
  - Not built: a truth case on the synthetic route R2 (the prototype's corridor stands in). A Debug test run of the loop
    closure and fine-time cases, advised by the agent, was declined by the user (2026-11-25).
  - The edge table in the log and the JSON is the last round's of the apply rule (`stopped_run` marks an edge that stopped
    a run).
  - Master-reviewer on the push a7cb653..89e8047 (2026-11-25), no defect, four design points to test:
    the move (up to min(1.5 sigma, 8 m)) has no limit of its own and is accepted on any held-out gain
    (`loop_fine_time_step.cpp`), while held-out patches neighbour the training ones (1 m hash), so a periodic passage could be
    shifted by one period (test: corridor with jambs every 2 m and a 2 m bump; log the held-out margin);
    the eligibility cut (`loop_fine_time_step.cpp`) and the overlap rule (`loop_fine_time.cpp`,
    `loop_fine_time_step.cpp`) switch the step on or off whole (test: replays
    with min sigma 0.95 / 1.0 / 1.05); the offset grid's `floor(bound * 10)` (`loop_fine_time.cpp:239`) can lose its last 0.1 m step (the
    prototype does the same); the held-out split and the thinning keys depend on the world origin (`fine_time_held_out`,
    `voxel_of` in `loop_fine_time.cpp`).
- (Settled 2026-11-18: `run_consistency` is this region's, by a function entry in `owners.toml`, although it then lay in
  the front-end's file (in `consistency.cpp` since 2026-12-25); `--from-snapshot` runs are the orchestrator's until this region's first job.)

## See also

- [Regions](README.md)
- [Passage-fit region](passage-fit.md) (the stage after the loop closure)
- [Loop-closure research](../loop-closure-research.html)
- [Back-end corrections](../back-end-corrections.html)
- [Performance](../PERFORMANCE.md) (fix 11: faster consistency)
- [Code-review tracker](../code-review-tracker.md)
- [Code-split plan](../code-split-and-region-agents-plan.md) (stage 6 table)
- [All documents](../README.md)
