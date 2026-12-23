# Region: back-end

<!-- docs-nav -->
> [dMapper docs](../README.md) › Region knowledge files · [All documents](../README.md) · [Regions](README.md)

The corrections made after the odometry has finished every window: loop closure (cut the trajectory into segments, find
revisits, register them, solve a pose graph over the segments, drop false edges, spread the correction onto every node)
and the consistency pass (a whole-trajectory least-squares pass over all nodes with NDT point terms and a smoothness
term). It also owns the odometry snapshot, which lets both run again from a saved odometry in minutes instead of a full
run.

## Contract

**Takes** (from the orchestrator's `OdometryPipeline::post_process`, `src/application/odometry_pipeline.cpp:112`, which
runs loop closure only with `use_loop_closure` and consistency only with `use_consistency`; that gating is the
orchestrator's):
- `std::vector<Window> &windows` as the odometry left them: `poses` (world `Eigen::Affine3d`, one per node),
  `timestamps` (`first` = seconds), `imu_angles`, `gyro_bias.mean` (rad/s); the window count and node count do not change.
- `PointStore` with `PointSet::WindowIntermediate` per window: points in the node's frame, `index_pose` = node index in
  its window (loop closure places them with `windows[w].poses[p.index_pose]`, `loop_closure.cpp:878`); consistency
  recomputes each point's node from its timestamp against the whole trajectory (`consistency.cpp:169-177`).
- `const OdometryConfig &` (`[loop_closure]`, `[consistency]`, `holdout_block_s`, `in_out_params_indoor`,
  `min/max_distance_lidar`, `use_exact_ndt_bucket_statistics`), and a `Logger`.

**Gives:**
- `run_loop_closure` (`loop_closure.cpp:837`) returns the number of kept loop edges and, if any, rewrites every node's pose
  in place (`tr[n] = C * tr[n]`) and sets `motion_model_poses = poses` per window (`:1147-1168`). Returns 0 and leaves the
  windows untouched with fewer than 2 segments, no accepted loop, all edges dropped, or an implausible result
  (`loop_pose_graph_plausible`, `:697`).
- `Consistency` (`consistency.cpp:124`) writes the solved poses back into `windows[].poses` (`:431-432`); a failed
  Cholesky leaves them as they were (`:409`, `:414`). Its driver `run_consistency` (passes, timing lines) sits in the
  front-end's file `src/application/lidar_odometry.cpp:425`: it sets `motion_model_poses = poses` before each of the
  `num_constistency_iter` passes and shares one `ConsistencyData` between them.
- Snapshot: `OdometrySnapshot` (`src/domain/odometry_snapshot.h`: windows, `m_g`, `total_length_of_calculated_trajectory`,
  `consecutive_distance`); `write_odometry_snapshot` / `read_odometry_snapshot` (`src/infrastructure/odometry_snapshot_file.cpp`),
  called from `src/presentation/cli/cli.cpp:68,83`. The restore itself (`OdometryPipeline::restore_odometry`, window count
  and every window's timestamps must match) is the orchestrator's.

**What the others rely on:**
- Order: loop closure, then consistency; each stage is announced (`stage_started`) before it writes a pose, so the GUI
  stops reading windows (orchestrator side).
- Frames and units: world-frame poses; solvers work on Tait-Bryan parameters (`pose_tait_bryan_from_affine_matrix`);
  settings in metres and degrees, radians inside. Loop closure fixes the first segment's pose (diagonal 1e12,
  `:556`); consistency holds node 0 (diagonal 1e6, `consistency.cpp:269-270`), nothing else.
- Determinism: the same input gives the same bits. Consistency merges its parallel chunks in chunk order (`:383`) and
  adds smoothness terms in node order (`:256`); ties in `loop_edge_to_drop` keep the earlier edge (`:680`). Tests check
  repeatability bit for bit.
- Hold-out: both stages drop held-out points with `remove_held_out(..., holdout_block_s)` (`loop_closure.cpp:872`,
  `consistency.cpp:163`).
- Snapshot format `DMSNAP01`, version 1, machine byte order, FNV-1a settings hash over every `TomlIO::POINTERS` key except
  the categories `loop_closure`, `consistency`, `lidar_odometry_debug_info`, `paths`, `misc`, `version_info`
  (`odometry_snapshot_file.cpp:62`); keys in `added_later` (`:74-75`) are hashed only when not at their default. A new
  setting therefore counts as an odometry setting unless its category is on that list. `tools/snapshot_trajectory.py`
  (verification) reads this format: a format change breaks it. Window serialization is `binary_io::write_window`
  (orchestrator's `binary_io.h`, shared with the window capture): the snapshot holds exactly the `Window` members it
  writes. A new `Window` member (inertial, solver) is missing from a snapshot until the orchestrator extends
  `write_window`, and a `--from-snapshot` run would then work on stale data. `holdout_block_s` (category `evaluation`)
  is in `added_later`: it is hashed only when it is not at its default.

## Owns

- `src/application/loop_closure.h` / `.cpp`: `run_loop_closure` and its public steps (`path_at_windows`,
  `same_floor_revisits`, `revisit_tries`, `revisit_slots`, `loop_edge_information`, `loop_edge_region_sigmas`,
  `optimize_loop_pose_graph`, `loop_edge_residuals`, `loop_pose_graph_cost`, `loop_edge_to_drop`, `loop_edge_drop_ratio`,
  `loop_pose_graph_plausible`); file-local: voxel helpers, `crop_to_shared_footprint`, `information_ratio`,
  `coarse_search` (0.5 m then 0.2 m voxel overlap search), `ndt_refine` (0.5 / 0.25 m NDT, 15 iterations each).
- `src/application/loop_fine_time.h` / `.cpp`: the fine-time placement (rule constants, patches, score curves, profile,
  edge classes, `loop_fine_time_step`, the scores port with its point and capture sources); tests
  `tests/loop_fine_time_test.cpp` (`-tc="loop fine time*"`).
- `src/application/consistency.h` / `.cpp`: `ConsistencyData` (points with nodes, chunks of 1e6 points, kept Cholesky
  analysis), `Consistency`.
- `src/domain/odometry_snapshot.h`, `src/infrastructure/odometry_snapshot_file.h` / `.cpp`.
- Tests: `tests/loop_closure_test.cpp`, `tests/consistency_test.cpp`, `tests/odometry_snapshot_test.cpp`.
- `tools/revisit_fit.py` and `tests/test_revisit_fit.py`: the revisit fit prototype (the user's decision 2026-12-02;
  named exactly in `owners.toml`, so it is not the verification's `tools/**`). Not owned: its start
  (`tools/passage_stations.py`, orchestrator) and its yardstick (`tools/along_check.py`, verification).
- In the front-end's file `src/application/lidar_odometry.cpp`: `run_consistency` (the passes' driver), by a function
  entry in `owners.toml`.
- Not owned, though close: the `[loop_closure]` / `[consistency]` members of `OdometryConfig` and the settings files
  (orchestrator), `restore_odometry` and `--from-snapshot` (orchestrator).

## How to check your work

- **Unit tests** (Release `lidar_odometry_tests`, from `out/build/x64-Release/bin`):
  - `-tc="loop closure*"`: path walked, revisit rule, tries and slots, leave-one-out drop order, pose graph (drift removed,
    implausible result refused, false edge stands out), information edges (residual reproduces the
    registration error, cross-floor edge carries no height, shaft vs box region), plausibility independent of the
    distance from the origin. Three end-to-end cases on the synthetic two-lap recording are `doctest::skip()` (about
    20 s each): add `--no-skip -s`. "a trajectory that is already right stays" is `should_fail` (moves 32 mm / 0.09°).
  - `-tc="consistency*"`: several chunks repeatable and reduce seams, offsets between windows reduced, and the `should_fail` truth case (moves the true trajectory up to 6.3 mm).
  - `-tc="odometry snapshot*"`: round trip bit for bit, refused for other odometry settings, damaged file, restore checks,
    post-processing after a restore equal to after the odometry.
- **Loop closure replay** (the way to test a loop rule): a CLI run (also `--from-snapshot`) with `capture_loop_closure = true` writes `loop_closure_capture.bin`; `dMapper-cmd --replay-loop-closure <capture> <params.toml> <output_folder>` runs `close_loops` on the recorded registrations (edge choice, pose graph, pruning, node correction) and writes the trajectory and its loop log, in seconds. With the capture's own settings every node must equal the run's bit for bit (exit 1 otherwise). The capture holds no points, so it only chooses among recorded tries: settings that ask for another try are named as missing and write nothing; odometry settings, `loop_closure_segment_windows`, `loop_closure_max_correction_m` and `loop_closure_cross_floor_search_m` are refused. Measure the replayed trajectory with `wall_pairs.py measure` and `trajectory_seams.py`; a rule that looks better is confirmed by a full run. `capture_loop_closure_max_tries` bounds the tries kept. Files: `loop_closure_capture.h`, `loop_closure_replay.{h,cpp}`, `loop_closure_capture_file.{h,cpp}`, `loop_closure_replay_cli.cpp`.
- **The fine-time step in a replay**: a capture of a run with `loop_closure_fine_time_placement` (format 4) holds the step's score curves; a replay with the capture's settings must give every node bit for bit and writes `loop_fine_time.csv` and the JSON's `fine_time` (runs, edge table). A replay whose pose graph result or eligible runs differ is refused (exit 1): the curves need the points, so rule variants are screened with `tools/loop_fine_time.py` (it reads the recording's `cache`) and confirmed by a `--from-snapshot` run. The JSON's `edge_time_support` (every kept edge with a source window in a weak run, read at the times of its information) is written with the step on or off, from a format 3 capture on.
- **Replays do not reach this region**: `dMapper-cmd --replay` runs only the window loop. `python tools/step_checks.py` still
  covers it through the unit tests and 44_short against its manifest, but 44_short (30 s) hardly exercises loop
  closure; only the full 44 does (`tools/README.md`).
- **From a snapshot**: `dMapper-cmd <input> <params.toml> <output> --from-snapshot <odometry_snapshot.bin>` reruns loop
  closure, consistency and saving (44: 178 s against 1338 s for the full run, measured 2026-10-10). It loads the
  recording and uses its cache folder, so for the gate it is a full run: the orchestrator starts it, one at a time,
  and hands you the result folder and log. A gated command for it comes with this region's first job.
- **Its own log lines**: `loop candidate segments i -> j (...): overlap a -> b, correction .. m .. deg ... ACCEPTED|rejected`
  (with path and ratio, or the information ratio for `cross-floor`), `loop edge i -> j kept`, `loop segments i -> j dropped:
  residual ...`, `loop closure: loop edge residuals [m/deg]`, `loop closure: N loop(s) accepted, largest segment
  correction X m`, the implausible-result warning, `N of M cross-floor registrations accepted`, the cross-floor edge
  sigmas; with `log_stage_timing` the `timing consistency`
  lines and the `loop_closure` / `consistency` step times.
- **Not its readings**: the per-term table, the `window noise` line and the window verdict are odometry readings.
  `run_health.py`'s row "consistency" is the start-velocity chi², not this pass; its row "loop closure" (loops, largest
  correction) is this region's, descriptive only (no 1 m fail rule, agreed contract 2026-11-12).
- **Tools**: `trajectory_seams.py` (world positions; sees what loop closure moves), `map_quality.py --floors` (revisit
  heading/offset, jitter, railing, stairwell on 44 s0/s1/s2), `stairwell_check.py`, `spot_check.py`,
  `evaluate_floors.py`, `wall_precision.py` (`pair_diff_m`: two visits of one wall), `holdout_sharpness.py` (whether
  consistency only fits its own points), `snapshot_trajectory.py`, `wall_pairs.py` (two visits of a wall measured from poses, no cloud: the replay's yardstick), `loop_graph.py` (the pose graph in Python for the kept edges: prototype a weighting rule and read the leave-one-out table before any C++; `check` against a replay; no registration, no pruning). Skills: `verify-run`, then `verify-map`.

## Known flaws

- **The revisit fit's placement along a blind stretch scatters by about 0.36 m between runs of the same walk** (recorded
  as a weakness, the user, 2026-12-10; looked into by roadmap P3b, closed 2026-12-11 without a fix). Recording 9, three runs of the stage whose odometry snapshot,
  loop closure capture and stations are byte-identical and whose input differs in one gyro sample by 1e-6 rad/s: run 2
  ends 0.362 m from runs 1 and 3 at 173.6 s, runs 1 and 3 0.113 m apart; above 5 cm only between 56 and 177 s. Two runs
  of 2026-12-07, before P3, ended 0.346 m apart, so it is not new. The gate's limit there (0.35 m from the accepted
  result, outside 50-76 s) is no larger than this scatter: one run that misses it is neither a regression nor proof of
  none. Between about 165 and 185 s almost no moment of the along yardstick is judged, so nothing says which run is
  right. `experiments\passages\p3_refs\gate_rows.out`, `moments.out`; read by the conclusion reviewer.
  P3b (`experiments\passages\p3b`, the fit states of runs 1 and 2 replayed with the Python's probes): the two differ
  only at 167-177 s, by at most 36.1 cm, and their total costs at the probe by 0.1 % (48,214 and 48,254), while after
  about update 10 a run's cost wanders over 48,050-48,480 without a trend. Run 1 ended unsettled at the limit of 30
  updates (at about 172 s it still wanted 12-14 cm in updates 24, 26 and 27), run 2 settled by the damping after 21
  still wanting 1.3 cm. At the end states no source pushes by more than 1.5 cm per 2 s on average. Reading: nothing
  reliable holds the position along there. Not shown: that no term pulls wrongly; whether more updates settle it
  (not tried); why 150-158 s and 184-188 s, which look alike, agree between the runs. **The sigma along that the fit
  publishes there (1.0-1.4 cm) is not to be trusted:** the scatter is 25 times larger.
- **The stage's gyro input is rounded to single precision** (found by the port check of `passage-fit-three-flaws` 5.1,
  2026-12-10). With the C++'s own inputs the gyro item of one update misses its limit of 1e-9 relative (gradient 7.82e-7
  at update 1.1, 1.29e-6 at 1.2; the applied step within 1e-8 m); with the Python's inputs it holds. The inputs differ
  by 2.19e-7 rad/s. Two float roundings in `remove_gyro_bias_from_rests` (`passage_rests.cpp`) give 2.187e-7 in a
  simulation; not measured in the C++.
- **Loop edges in a blind stretch claim a position along the passage that they do not have** (found 2026-12-06,
  recording 9, `passage-fit-stage` task 1.3; `experiments\passages\chain\portions\loop_closed_start.md`; read by the conclusion reviewer). Against the accepted
  passage fit, the kept edges with a segment in a weak run of 5 s or more (52 of 72) are wrong along the passage by
  7.9 m (one segment) to 10.7 m (both) in the median, up to 19.2 m: no better than the odometry's own relative pose.
  The graph holds each to 0.05-0.25 m along, because `loop_edge_information` scales the registration's information
  so that its best translation direction has `loop_closure_edge_sigma_m`; sideways they are right within
  centimetres, in height 0.3-0.5 m off. With the readings rule on the odometry steps there are loosened (17 m per
  step), the graph follows the edges fully (all residuals under 0.3 m, so neither the pruning nor the match check
  has anything to drop) and moves the far part of the walk 15.45 m, up to 27.9 m from the accepted fit (the
  odometry: 17.0 m). Only `loop_pose_graph_plausible` stopped it (limit 12.72 m). With the rule off the same edges
  give 9.30 m in the Python solve, under that limit. The 15 edges between the open start and end areas are right
  within 1 cm. Not measured: a shorter passage, another recording, whether the scans can fix the position along.
  To be fixed in its own change before `passage-fit-stage` group 7 (its task 7.0; the user, 2026-12-06).
  **Narrowed 2026-12-08:** with `loop_closure_skip_blind_edges` such edges are not used (change
  `loop-edges-blind-stretch`); the setting is off by default, and the edges' information scaling is unchanged.
- **A blind stretch the passage stage does not fit gets no placement along its passage** (Livox 3's stairs;
  narrowed 2026-12-08 by `blind-edges-in-fitted-portions`). Before that change the passage settings also dropped
  loop edges at every weak run and wrote the stations' placement of a one-pass portion (wall pairs 20 mm in the
  median, one wall piece 0.35-0.42 m off). Now the edges are left out only inside a portion to be fitted and a
  one-pass portion keeps the loop closure's trajectory: the map is back at the normal settings' level (8 mm, no
  pair at 0.30 m), but the wall piece seen from the stairs at 216-218 s still lies 0.23 m from its other visits
  (the normal settings: 0.01-0.04 m). **The cause is not the fine-time step** (measured 2026-12-09,
  `stage_runs\rec3_finetime`: the passage settings' odometry with the stage off and the fine-time step on leaves the
  same 0.23 m; the step finds the stairs' run eligible, sigma 4.49 m, and does not apply it, edge 55 -> 99
  contradicted; with the normal settings it is not applied there either, edge 55 -> 98 contradicted, end run of
  2026-12-08). The difference is in the odometry: the loop closure's largest segment correction is 0.30 m with the
  normal settings and 1.81 m with the passage settings (the gyro bias from the one rest with the running estimate
  off; the acceleration offset held). **Neither alone** (measured 2026-12-09, full runs `stage_runs\rec3_runA`,
  `rec3_runB`, `rec3_ab.out`): the offset's walk back at 0.01 gives a largest correction of 0.32 m and the stairs
  0.08-0.13 m off to the other side (wall pairs 10 mm median, 115 at or above 80 mm against 101); the running gyro
  bias estimate with the rests off (stage off) gives 0.67 m and the stairs 0.07-0.10 m; both trajectories differ
  most from the baseline at 214-216 s (0.21 m). Recorded as a weakness (the user, 2026-12-09). **This wall cannot
  rank the settings: one loop registration decides it** (the noise floor of the normal settings, 2026-12-09,
  `stage_runs\rec3_noise`, `p2b_next.out`; base and six perturbations, no window at the time limit). The odometry
  moves by at most 0.042 m, the final result by 0.689 m (thinning -1 mm) and 0.745 m (+1 mm) at 216.0 s, against a
  limit of 0.50 m, and by 0.324 m with the averaging span +5 %. The visit at 216 s is the end of a weak run
  (windows 585-601, 210.6-216.7 s, sigma 2.12 m; 587-601 and 1.67 m with thinning -1 mm). The same-floor
  registration 54 -> 100 is accepted in base, span -5 % and edge sigma +-10 % (correction 0.01 m) and rejected with
  the thinning changed (overlap 0.52 -> 0.50 and 0.52 -> 0.45; the log does not name the threshold). The
  cross-floor registration 91 => 100 is accepted in every member: with 54 -> 100 present it is dropped (residual
  0.63 m), without it it stays and the stairs' wall lies 0.44-0.51 m from its other visits (4 pairs at or above
  0.30 m; with 54 -> 100: 0.01-0.06 m, none); span +5 % keeps both (83 edges) and lies between (0.14-0.24 m). The
  match check passes 91 => 100 (T 2.6-3.3, limit 20.5); the fine-time reading puts it at -0.50 m against a limit
  of 0.35-0.37 m (it stops the run's profile) and drops no edge, by design. Four members with the edge against
  two without; the passage settings' own noise floor is not measured. Recording 9 with the offset's walk at 0.01
  (`stage_runs\rec9_offset`, one run): report card 17 of 17 as with 0.0001, but 10 windows above 2.5 m/s (up to
  5.17 m/s, at 63-66 s and 74 s, in the blind stretch; none with 0.0001), a largest loop correction of 1.62 m
  against 1.48 m, and 0.66 m from the accepted chain at 169.6 s against 0.17 m: the passage settings keep 0.0001.
  Remedy for the normal settings: the time-support limit (2026-12-10, Experiments; on in
  `settings/livox-vertical.toml`), which takes 91 => 100 out; the passage settings run without it. Not exercised on data: a walk with a fitted and a one-pass portion; the stage overruling a
  portion whose loop edges were used.
- **R74** (open, recorded): a weak window the surface pattern measured counts as measured even when its solve stalled
  after the match (the mark is the match at the guess, not agreement of the result with it); it then adds only 5 % of its
  small placed distance and none of its pace error.
- **R75** (open, minor): the weak rule's measured part takes 5 % of the full 3D placed move, not the move along the
  run's axis, so it comes out slightly large (the safe side).
- A section found again after a section without hold counts like a pattern-measured one and is named "held by the
  surface pattern" by the places list and `--probe report` (R79, open). The stricter fine-time rule is roadmap P16.
- Revisit fit prototype: a moment that starts more than a metre off along a passage is not repaired by the coarse
  levels and is placed, or not, by a slow creep at the finest level; the outcome turns on a few decimetres of the
  start (recording 9, 147-149 s; design D34, D35). Codex's open findings: the pair rows' projection, the pair search
  against the gate, a same-level resume, the accelerometer's even-second rows.
- **C1** (verified): consistency adds pose jitter. One 6-DOF unknown per node, smoothness weights constant and not scaled
  by dt (`consistency.cpp:124`: x 1e6, y and z 1e8, rotation 1/(0.1°)²), no prior to the input poses, only node 0 held
  (`:179`), 10 passes (`num_constistency_iter`). Measured on 44: rotation per IMU sample p50 0.041° (odometry) → 0.167°
  (consistency), gyro 0.024°. No fix in the code (the gyro rotation term was removed 2026-11-25, see Ideas rejected).
- **C24** (partly fixed): no robust kernel (the Cauchy kernel `loop_closure_kernel_scale` was removed 2026-11-25, see
  Ideas rejected); up to two edges per segment since G2b; coarse-search ties still go to the first candidate in loop
  order (strict `>` in `coarse_search`, `loop_closure.cpp:165`, `:189`). G4 (yaw consistency vote, then kernel 3.55)
  designed, not implemented, deferred to the cave retune.
- **C25** (partly fixed): each loop edge is pinned at its segment's first node (`Segment::pose`, `:855`) and the
  correction is interpolated by time between the segments' first nodes (`:1151-1163`); the last segment takes its own
  correction unchanged. Segments of 6 windows (2.4 s) since 2026-10-15. Since 2026-11-25 the pinning is measured (the
  time-support residual of every kept edge in a weak run, in the replay's JSON), and the optional fine-time step moves the
  nodes of a blind stretch where scans of another visit support it; the pinning itself is unchanged.
- **C35** (reported): each consistency chunk of `ConsistencyData::chunk_points` = 1e6 points gets its own NDT map
  (`compute_chunk`, `consistency.cpp:286-370`), so visits in different chunks never share a term; a chunk of ≤ 10,000
  points (the trailing one) gets no NDT term (`:290`).
- Accepted as they are: C9 (shift and plausibility now measured as anchor and source-centre movement, `:697-715`,
  `:984-988`; the cross-floor 1.0 m limit is still a constant, `:994`), C22 (path rule instead of the 30 s gap), C23
  (same-floor edges weighted by registration information, fixed sigmas only as fallback; odometry edges by length
  rejected).
- Also hard-coded (not in the tracker): the same-floor acceptance limits `shift ≤ loop_closure_max_correction_m + 1.0`
  and `angle ≤ 15°` (`:998-999`).

## To split in the first job

From `python tools/function_sizes.py src --min 80` (2026-11-18):
- `run_loop_closure` (`src/application/loop_closure.cpp:837`): 336 lines.
- `Consistency` (`src/application/consistency.cpp:124`): 311 lines.
- `optimize_loop_pose_graph` (`src/application/loop_closure.cpp:476`): 134 lines.

## Experiments

- **2026-12-20 .. 12-22, weak means held by nothing** (change `weak-means-unmeasured`, merged b5fad63a; since
  2026-12-22 on the surface pattern and the found-again place). A weak run's sigma (`weak_runs` -> `set_run_sigma`,
  `loop_closure.cpp`) takes S1 and S2 over each unbroken gap of windows nothing measured
  (`WindowReadings::travel_measured()`: `pattern_measured`, or `place_found_again`), the gaps added as squares, plus
  `LoopOdometryRule::pattern_drift_share` (5 %) of the distance placed in the measured windows; only the axis's
  horizontal part is counted on. A run without a measured window gives the old sigma bit for bit. `held_by_pattern`
  (at least `pattern_held_share` = 80 % of the weak windows measured, axis at most 30 deg steep) is the one test, used
  by the fine-time step (a held run is left as placed), the places to check and `--probe report` ("held by the surface
  pattern"). Tests `-tc="loop closure odometry steps*"`, `loop fine time corridor: a stretch the surface pattern
  measured*`. Measured with the floor's pattern, on one recording: a weak run of 46 m from 57.1 to about 2.6 m, the path
  under 1 mm. The 5 %, 80 % and 30 deg are not validated on a second one. Registrations inside such a run are judged as
  before (`loop_closure_skip_blind_edges`, the time-support limit and the passage stage read the shape, not the
  pattern; design D3).

- **2026-12-10, time-support limit of a loop edge, built, on in `settings/livox-vertical.toml`**
  (`loop_closure_time_support_limit`, off by default, needs the readings rule; change `loop-edge-time-support-limit`,
  merged 80f011b1; prototype `tools/loop_time_support.py`). After the pruning and the match check every kept edge with
  a source window in a weak run is read along the run's axis at the times of its information; the edge furthest beyond
  its limit (`sigma_a * loop_closure_max_residual_m / loop_closure_edge_sigma_m`) is taken out and the graph solved
  again, until none is beyond. Evidence: the seven noise-floor members of Livox 3 reprocessed from their snapshots with
  the rule on (`experiments\passages\p2c\confirm`; fine-time step on, as shipped). One edge taken out, the same
  cross-floor edge 91 => 100, in three members (residual -0.495 / -0.502 / -0.625 m against limits 0.368 / 0.351 /
  0.361 m), none in the other four, whose trajectories and merged cloud are byte-identical with the rule off. Largest
  position difference from base, rule off -> on: thinning -1 mm 0.689 -> 0.083 m, thinning +1 mm 0.745 -> 0.101 m,
  span +5 % 0.324 -> 0.310 m (limit 0.50 m). The stairs' wall (piece 51, the visit at 216 s against its other
  visits): 0.44-0.48 -> 0.08-0.11 m, 0.48-0.51 -> 0.09-0.12 m, 0.14-0.24 -> 0.00-0.04 m; base 0.01-0.04 m. Pairs at or
  above 0.30 m: 4 -> 0, 4 -> 0, 0 -> 0; at or above 0.08 m (of 1947): 111 -> 104, 113 -> 105, 122 -> 105, base 101.
  The C++ equals the prototype (0.000 m on the four members compared). The rule-on base run equals the Livox 3
  manifest in every file but the params TOML, so the baseline's positions stand; no new end run (the user,
  2026-12-10). Counter-readings, prototype only: Livox 4 17 readings, none taken out, largest |rho| / limit 0.27;
  recording 9 with the passage settings no reading. **Limits:** one recording, one edge, one stretch; the seven
  members are a noise floor, not independent recordings; the passage settings keep the rule off
  (`settings/livox-vertical-passages.toml`, `tools/passage_chain.py`), not run with it; the measured loop-chain sets
  that load the shipped Livox settings were not run again. **What it leaves:** (1) the two thinning members keep
  0.08-0.12 m at the stairs' wall, since the stretch is held less tightly without the edge. (2) Span +5 % keeps
  0.310 m at 194.4 s (182-196 s above 5 cm; 0.283 m there with the rule off): the cross-floor registration 54 => 90
  is accepted at overlap 0.30, the minimum, in that member only (0.29 and rejected in base and thinning +1 mm);
  without it the member lies within 0.039 m of base (`p2c\wi_sp_no5490`, one what-if). Recorded as a weakness: a
  registration at the acceptance threshold decides 0.3 m. (3) The fine-time step on the stairs' run wants a profile
  of 2.5-2.7 m in every member, rule on or off, and moved no node in any of the seven runs: in six the edge 55 -> 98
  stops it (the held-out check passes there), in thinning +1 mm with the rule on only the held-out check does, by
  4 mm (0.2405 -> 0.2445 m). The rule takes away one of the two edges that stopped it in the three affected members.
  Recorded as a weakness of the fine-time step on this stretch, not investigated.
- **2026-12-10, the fit's three flaws closed (`passage-fit-three-flaws`, merged ec3f8a19).** The gyro term's columns for
  the bias and for the knots' rotations are the residual's exact Jacobian with the weight held fixed (relative 1e-10 in
  the Python, finite differences at 0, 0.06 and 0.3 rad/s in both; the production sigma's dependence on the turned angle
  is left out, as before); the Python fit applies the settings' gyro scale; the stations and the witness are handed on
  with full digits. Port check on the new method: updates 1.1 and 1.2 hold in every item with the Python's inputs
  (levels 2-5 and later updates not checked), `experiments/regions/back-end/2026-12-10-port-check/`.
  - **References** (the user, 2026-12-10), all in `experiments\passages\p3_refs\`, not to be deleted: the Python
    `py_chain` (states of the old method are refused), with 17 moments of the along yardstick off against the gate's 6;
    the C++ `rec9_d1` (the unchanged recording; the port check ran on its capture), with `rec9_d2` and `rec9_d3` as its
    spread. The gate still compares with the accepted `chain\gate_rec9`.
  - **The gate on recording 9:** the recess, the stairs, the walls between the passes (median 0.3 cm, p90 0.7-0.9 cm), the
    walk after the stretch (0.016-0.024 m) and the witness hold on all four results. Outside 50-76 s the C++ runs are
    0.456, 0.302 and 0.441 m from the accepted result (limit 0.35 m), the Python 0.155 m. Moments off: C++ 2, 1, 3,
    Python 17 (8 on 2026-12-05; one run, so not known whether this is the change or its scatter). Report card: 0, 1 (wall
    angle spread 1.05 deg, within the gate's 1.5) and 0 of 17 fail; the Python's not measured. "Where the fit ends" not
    measured. P3's effect on the placement at 160-190 s cannot be separated from the fit's scatter (Known flaws).
  - **The stations' cost:** C++ 53.4, 57.8, 55.8 (58.0 on 2026-12-08), Python 66.0: the lean to a higher cost in the C++
    (85.5 and 81.5 on the replays of 2026-12-07) is not seen on four full runs. Not measured: the Python's spread after
    P3; the Python chain started from another loop closure capture than the C++ runs.
  - **Livox 3 and Livox 4:** not changed by P3 (one pass, not fitted; contradicted, -2.3 to -6.8 cm in height, not
    published).
- **2026-12-08, loop edges left out only inside a portion to be fitted** (`blind-edges-in-fitted-portions`).
  `passage_protected_ranges` (the portions from the loop closure's start, the whole walk as bound);
  `loop_blind_touch` counts a touch only inside a protected range; the stage follows the ranges and places only
  the to-fit portions' stretches (exact subset composition, `passage_placed_positions`); pieces table last (R57),
  stopped portions' held knots out of the count (R59); capture format 5. Recording 9 bit for bit (65 unused, the
  whole fit byte-equal but its timing columns). Livox 3: no range, equal to the setting off, wall pairs 0.008 /
  0.248 m. Livox 4: range 425-562, 10 of 34 unused, contradicted, wall pairs 0.014 / 0.231 m. Evidence:
  `experiments/regions/back-end/2026-12-08-blind-edges-fitted-portions/`.
- **2026-12-08, the review's R54-R56 (passage stage).** Unreadable points of a portion or of its witness stop that portion (`stopped`, with the reason; the stations' base and earlier portions stay); node stamps off the IMU fail the stage by an exception, handled by the R52 path; a portion's tables reach the report only when its outcome is final, pieces first. R56: one reading conversion and one start/end rule. On recording 9's gate capture the stations and portions replays are byte for byte master's (timing text aside); the whole fit published and supported in 2005 s. Open: a drop method on `PassageReport` for a port that fails mid-portion. Evidence: `experiments/regions/back-end/2026-12-08-review-r54-r56/`.
- **2026-12-08, loop edges in a blind stretch not used (`loop-edges-blind-stretch` 2.1-2.3, 3.1; merged).**
  `loop_closure_skip_blind_edges` (off by default; on in `livox-vertical-passages.toml`, and the passage stage refuses
  to run without it): an accepted registration with a segment in a weak run of the readings rule, or in a blind
  stretch as the passage stage finds it, is no loop edge; filtered before the pruning. Recording 9's gate capture by
  replay: 13 of 89 accepted edges kept (those between the open start and end areas), largest segment correction
  1.445 m, height 0.028 m from the odometry, the walk's end 1.40 m; the setting off bit for bit. One edge (6 -> 79, an
  island of not-weak windows inside the stretch, a false match by the accepted fit) passes the weak-run test alone and
  brought 5.86 m and 0.43 m in height: the reason for the stretch test. Evidence:
  `experiments/regions/back-end/2026-12-08-loop-edges/`.
- **2026-12-08, the stage's loop after the review (`passage-fit-stage` 6.2b; R49-R51; merged).** The stations'
  trajectory is written as the stage's base; a later portion's stretches are turned with its start; a failed
  allocation stops only its portion with its write undone. On recording 9's gate capture the stations and portions are
  byte for byte unchanged. Evidence: `experiments/regions/back-end/2026-12-08-stage-review/`.
- **2026-12-07, the whole stage wired (`passage-fit-stage` 6.1, 6.2, R47; merged).** The loop over the portions, the
  outcomes of D5, the size limit of D6, the reports of D7, progress and a checkpoint per update. On made-up
  corridors: published, refused, stopped (by its rule and by memory), not fitted; one thread and many bit for bit; a
  paused fit equals an unpaused one. On the gate's capture the updates 1.1 and fit 5.2 and the carry are bit for bit
  the earlier job's. The whole fit on recording 9 is task 6.3. Evidence:
  `experiments/regions/back-end/2026-12-07-stage-loop/`.
- **2026-12-07, the fit's update, the carry and the witness in C++ (`passage-fit-stage` 5.4-5.7; merged).** The
  state exchange DMPSTATE (the Python exports a state while it runs; the stage reads it and writes its own, from
  which the Python resumes bit for bit). One update at 1.1, 2.1, 3.1, 4.1, 5.1, settle 5.1, fit 5.1 and 5.2: from the
  Python's inputs every source within 2.6e-13 relative and the step within 1.3e-11 m; from the stage's own inputs
  the same but the gyro (matrix 1.8e-9, gradient up to 8.6e-7, from the single-precision IMU), the step within
  4e-9 m. The stage follows the Python in three recorded flaws: the fit's gyro without `gyro_scale`, the stations
  rounded as printed, the witness's judgement on 4-decimal values. The carry and the witness on
  `floor_same/fit_p1` within 1e-12. C++ 17-28 s per update against the Python's 11-207 s; 6.0 GB at the finest
  level. Evidence: `experiments/regions/back-end/2026-12-07-fit-parts-2/`.
- **2026-12-07, the fit's parts in C++ (`passage-fit-stage` 5.1-5.3; merged).** `revisit_patches`, `revisit_pairs`,
  `revisit_terms`, `revisit_solve` in the domain. On recording 9's gate capture every level's patch, pair and class
  sets equal the Python's (level 1: 230444 pairs; levels 3-5: about 6.5 million); from the same start the values agree
  within 1e-11 relative; the C++ stations' start itself differs by 2.75e-9 m. C++ serial 2-11 s per level against the
  Python's 6-60 s. The gyro bias's derivative is the Python's approximation (about 2x off on z in a turn, in the
  Python's own rows). The stage takes its rests from `passage_rests` and refuses mismatched clocks (R41, R42).
  Evidence: `experiments/regions/back-end/2026-12-07-fit-parts-1/`.
- **2026-12-07, the stations and the portions in C++ (`passage-fit-stage` 4.1-4.3; merged 21d738f).** `passage_faces`,
  `passage_stations`, `passage_portions` in the domain, run by `run_passage_stage` and `--replay-passages
  --passage-parts stations|portions`; tables `passage_stretches`, `passage_faces_<n>`, `passage_ties_<n>`,
  `passage_placement_<n>`, `passage_joins_<n>`, `passage_stations_nodes`, `passage_portions` with the Python files'
  columns; `tools/passage_port_check.py stations|portions` compares. On recording 9's gate capture against
  `gate_m20`: directions within 2.8e-17, faces within 7e-15, node positions within 2.75e-9 m, ties, placement and the
  portion equal; two single-wall joins swap their order (an rms tie at exactly 0 in Python; accepted by the user).
  41 s and 0.68 GB against the Python's 2 min. The local planes are a domain copy of the fine-time step's patches;
  the stage's rests are a stand-in until it calls `passage_rests`. Evidence:
  `experiments/regions/back-end/2026-12-07-passage-stations/`.
- **2026-12-06, the per-update bias and offset saved (`per-term-probes` 2.3; merged 8840f9f).** `revisit_moves.npz`
  gained float64 `bias_before` (updates, B, 3) and `offset_before` (updates, 3): the values each update started
  from, copied into the rebuild's state without arithmetic. On the test walk, saved against live with the gyro on
  (updates 2.2, 5.1, 5.3): at most 3.8e-9 m, 3.7e-8 deg, 6.9e-12 rad/s, 4.9e-10 m/s2 (before: the bias and offset
  rows off by up to 1.5x their value). Every other file and array unchanged under the short rule, the chain rule
  and RULE. A moves file without the arrays falls back to the final values and says so.
- **2026-12-06, the revisit fit's probe point (`per-term-probes` group 2; merged 4ceefdc).** A snapshot per update,
  read-only (pair classes, gyro, accelerometer, stations and ties, priors, the stay; the step with cap and reversal
  factors apart; pairs as items); `--set probes=... probe_range=... probe_stretch_s=...` writes `probe_rows.csv`;
  `term_share` is the old term table. Every result file identical with probes off against master and with every
  probe on against off (test walk, three rules). `revisit_fit.py probes --saved F --update L.I` rebuilds an update
  from the saved states: without the gyro within 5e-9 m; with the gyro the bias and offset rows are not reproduced
  (the saved moves hold no per-update bias and offset; open question for the user). All probes on cost 113-119 s
  against a fit of about 50 s on the test walk; probes are refused above `dense_max_unknowns`.
- **2026-12-05, the fit on portions (change `passage-fit-portions`, stage D; groups 3 and 4 by this region, merged
  a28139d and b769d7c; the default decided by the user 2026-12-05).**
  - `revisit_fit.py fit --stretch N ...`: each knot takes the direction of the stations' stretch it lies in (or the
    nearest), from the stations' `stretches.csv`; `--set end_handle_s=10` fits one range and carries the walk before and
    after it rigidly with the mean motion of the first / last 10 s of fitted nodes, blended in over that time, so the
    pose across each end of the range is the start's own (largest difference on recording 9 about 1e-15).
    `revisit_pieces.csv` per side: shift, turn, the rotation's spread, its lever, the blend's largest rate, the pose
    across the end; warnings above 1.0 m and 0.10 m. The saved state names its start, range and stretches.
  - `check --between`: the witness (design D6), the later side's displacement against the earlier one per direction,
    from the pairs with one view on each side; voxels as the units of the sigma; `nan` = NOT MEASURED.
  - The sparse solve (SuperLU) above `dense_max_unknowns` 12,000 (the user's rule D8); the memory guard counts its
    reservation (750 B per matrix entry, 2000 entries per unknown before the matrix exists) and checks again before the
    factor. Recording 9 (6,309 unknowns forced sparse): fill 1.9-2.1, solve 5-6 s against 1.3 s dense, a fine update
    139 s, peak 7.5 GB (`experiments/passages/chain/portions/cost.md`).
  - The gate on recording 9 (`experiments/passages/chain/portions/gate.md`), stations identical to the accepted run's:
    margin 20 s (range 16.3-215.4 s) published, witness supported in all three directions, 107 min, 7.3 GB; every limit
    held but two, narrowly: the trajectory 0.353 m from the accepted one outside 50-76 s (limit 0.35) and the yardstick
    along 8 moments off (limit 6); report card 0 of 17 fail (wall angle spread 0.99 deg). Margin 5 s: 19 off, 0.407 m,
    not taken. Accepted by the user with the stairs near 3 m a bit noisier; recorded as a weakness, not investigated.
  - The passage chain now fits portions (margin 20 s) by default; `--whole-walk` gives the whole-walk fit.
  - Review fixes 2026-12-05 (code-review R31, R34; merged d865b0c): the witness sigma carries G/(G-1) over its voxels
    and is `nan` (not judged) below 5 voxels; `check --between` writes a `voxels` column; `fit` refuses its arguments
    before the first level. The fit is bit-identical.

- **2026-12-02, the bridge placed by the inertial rows (change `passage-bridge-placed-first`; `revisit-joint-fit`
  design D36; `tools/revisit_fit.py` b996067, c2aaa1d, 9d0f689, 5908e75, merged into `narrow-experiment`).**
  - The accelerometer windows every T/2 (was every T = 2 s, so odd seconds were never read), whitened with the
    kernels' full covariance (0.72 / 0.25 / 0.03 at T/2, T, 3T/2) plus an independent part of 0.004 m/s2 per window
    (`force_independent_mps2`): cond over 232 s 2.65e8 -> 73, whitened rows reach 37 windows, `force_rows` 11.9 -> 1.9 s,
    505 -> 158 MB; constant tilt sigma 0.0317 -> 0.0309 deg; a planted 1.2 m bump over 2 s between the even seconds
    reads 0.600 m/s2 instead of 0.000. The two D28-layout tests rewritten (the user, 2026-12-02); 85 tests pass.
  - `stay_from_stations` (the start's prior along from the stations' stated sigma): default off, set by the chain for
    every stage (the user, 2026-12-02); the featureless-tube guard holds with it on (0.29 cm along, limit 3).
  - `motion_reading` per level (largest speed over a knot interval, accelerometer mismatch at the centres and midway,
    with times; log and `revisit_levels.csv`); bit-identical fit with and without it.
  - Recording 9 from both starts (chain's inputs `experiments/passages/chain/full_rec9`, accepted inputs
    `experiments/passages/rec9/bias/accel_stay_full`): recess gap +4 / +3 / +4 cm after coarse / settle / fit on both
    (-122 at the start); speed at 146-152 s 1.16 m/s; recess edges 0.08 / 0.09 m apart between the passes (`fit_d29`
    0.13 / 0.11); stairs pass; report card 1 of 17 fail as `fit_d29` (wall angle spread 1.27 / 1.20 deg, `fit_d29` 1.12);
    50-76 s (about 11-15 m along) up to 0.9-1.0 m behind `fit_d29`. Accepted by the user's look ("it looks good").
    The last level still does not settle (last update 2.8-3.0 cm). Reads: `experiments/passages/chain/bench/coarse_read.py`
    (now also for resumed stages), `whole_walk.py`, `stretch_50_76.py`, `rec9/section_50_76s.py`.
  - Exact pair rows (each pair's derivative without per-end projectors; branch
    `region/back-end/2026-12-02-accel-phase-and-pair-jacobian`, db69e92): a common shift's predicted change 0.100 ->
    0.000 per m, but four Fit tests fail (featureless tube 5.21 cm along, two layers 11.61 cm, step edge 5.09 cm, last
    level seed 23 26.0 mm): the pairs' normal noise then pushes motions they do not hold. Not merged; open question below.
  - Evidence: `experiments/regions/back-end/2026-12-02-accel-phase-and-pair-jacobian/`.
- **2026-11-20 .. 12-02, the revisit fit prototype (now owned here; change `revisit-joint-fit`, design D1-D35,
  weaknesses D34; Python, no C++, no settings).** A batch correction after the odometry for a walk that passes a place
  twice: knots every 0.2 s (rotation and translation, linear between), moved jointly by pairs of planar patches seen on
  two visits, the gyro, the accelerometer, the stations along the passage and priors; coarse to fine over five levels
  (voxel / gate 0.6/1.5, 0.3/1.0, 0.15/1.0, 0.15/0.3, 0.15/0.1 m). `tools/revisit_fit.py`, tests
  `tests/test_revisit_fit.py` (85, about 30 min); the start comes from `tools/passage_stations.py`, the yardstick along
  from `tools/along_check.py` (verification's, kept apart on purpose, D1). The one-command chain for a new scan is
  `experiments/passages/chain/scan_chain.py` (odometry, capture, stations, fit in three stages, cloud, measures).
  - Recording 9 (a corridor walked out and back, 232 s): `rec9/bias/fit_d29` accepted by the user (2026-11-30). Walls
    of the two passes agree within 0.3 cm (median), 0.8 cm (p90); width 117-121 cm; the cost 2 h and 7.5 GB.
  - The chain reproduces `fit_d29` from its own inputs only at the fine level with a per-knot step cap
    (`local_cap_s = 1`, D35): `chain/full_rec9/local_cap_fine` (recess within 5 cm; 40-42 s 16-26 cm off).
  - The return past the recess (147-149 s) is the weak point: the start (odometry + stations, inside the stations'
    bridge 137.75-153.75 s) is already 1.1-1.3 m off along there with both inputs, and every coarse stage, the
    accepted one too, leaves it 1.3-1.6 m off; the finest level creeps it back 2-5 cm per update. A 0.17 m different
    coarse result ended 0.73 m off (`chain/full_rec9`, with the support-span fix; the fix itself changes the pull there
    by under 1 %: `chain/bench/pairs_near.py`, `pairs_148.out`, `where_148.py`, `start_148.py`). So one run against
    `fit_d29` at that place is noise, not evidence. Codex review of the coarse-to-fine approach asked
    (`experiments/passages/codex_creep_review_prompt.md`).
- **2026-11-25, the settings hash pinned; `turn_rate_threshold_deg_s` retired at 30, no result changes**
  (`check-register` 5.1, 5.2). `tests/odometry_snapshot_test.cpp` ("the settings hash of the defaults and of the
  shipped settings files is pinned") holds `odometry_settings_hash` of `OdometryConfig{}`, `settings/l2-vertical.toml`
  and `settings/livox-vertical.toml` as literals (0x1ad4c1d5688ff94a, 0xf86ccbfcd39e2f17, 0x6342caaee7fafd53, computed on
  cd2ce5d); on a mismatch it prints the new value and says that every snapshot, window capture and loop closure capture
  made with those settings is refused from then on. A literal moves only together with the change that explains it (a
  shipped setting's value, or a decision that older snapshots and captures are refused); a new setting off by default
  goes into `added_later` and a removed one into `removed_hashed`, and then all three hold. Tried: a dummy setting in
  `TomlIO::POINTERS` without `added_later` fails all three (reverted). `turn_rate_threshold_deg_s` in `RETIRED_KEYS`
  accepts only 30 (the value `removed_hashed` counts), so a file the loader takes never fails later against its own
  snapshot or capture; 45 is refused naming 30.
- **2026-11-25, fine-time placement of a blind stretch, built, off by default** (`loop_closure_fine_time_placement`,
  `loop_closure_fine_time_min_sigma_m` 1.0; needs the readings rule; change `loop-closure-fine-time-guard`; frozen rule
  `experiments/consistency/livox4_lever/fine_time/RULE.md`, prototype `tools/loop_fine_time.py`). A last step of
  `close_loops` (`src/application/loop_fine_time.{h,cpp}`): for each weak run with sigma >= 1 m, the scans of its windows and
  of 6 windows on either side are compared with surfaces across the run's axis that windows at least 12 s away saw, a
  profile of offsets along the axis is fitted (zero at both ends, dynamic programming over a 0.10 m grid), every kept edge
  touching the stretch is read at the times of its own information and classed (agrees / unconfirmed / contradicted), and
  the profile is applied if the held-out points improve and no edge is contradicted. Positions along the axis only.
  - Synthetic corridor (the prototype's): offsets of all 27 windows and the held-out means equal the Python bit for bit;
    error 1.2 -> 0.1 m; nothing outside the support moves; a replay is bit for bit; a stale graph or other eligible runs are
    refused (`fine_time_curves_unavailable`).
  - Livox 4 stall case (before `imu_edges_follow_state`; `fine_time/stall_guard`, `results_dmapper.md`): one eligible run
    (windows 482-506, sigma 5.04 m), applied; supported 11 of 25 run windows; largest offset 1.8 m; 14 unsupported windows
    move 1.0-1.7 m; held-out 0.386 -> 0.275 m; equal to the prototype in every window's offset, the 22 edge rows and every
    node within 1e-9 m; replay of the format 4 capture bit for bit. Ghost line bands -5..-4, -3..-2, -2..-1, 0..+1 m from
    2,437 / 7,644 / 7,251 / 2,149 returns to below 50 each; the 54 cm double, facade, Wohnen, reference contacts and far
    faces equal. Mouth edges 71 / 74 -> 84 at their time support 0.13 m (limits 0.22 / 0.21 m); 75 -> 82 +1.31 -> -0.34 m;
    71 -> 81 -0.90 -> -1.99 m (unconfirmed).
  - With the switch off every result file is identical (step checks; the parameters TOML gains the two keys).
  - One stall on one recording, the rule designed knowing it. Evidence `experiments/consistency/livox4_lever/fine_time/`,
    agent folders `experiments/regions/back-end/2026-11-25-fine-time-step/`, `.../2026-11-25-edge-time-support/`.
- **2026-11-25, registrations keep the time of their information, no result changes** (group 2 of the same change).
  `LoopClosureTry::window_information`: the translation block of the refinement's normal matrix per source window, from the
  iteration whose information is kept; capture format 3. `loop_edge_time_support`: an edge's residual along a weak run's
  axis weighted over its source windows by that information; in the replay's JSON (`edge_time_support`) for every kept
  edge with a source window in a weak run. Livox 4 stall case: the blocks sum to the try's block within 1.6e-14; the graph
  meets 75 -> 82 within 0.03 m at the first pose and misses it by 1.31 m where its information is, 71 -> 81 0.03 against
  0.90 m; the 14 edges in the smaller weak runs within 0.05 m of their first-pose residual. Today's Livox 4 (prototype):
  74 -> 83 0.18 m at the first pose, 0.36 m at its time support (limit 0.25 m).
- **2026-11-24, stop-window readings** (master-reviewer finding on 30524b4): the rule reads a window only if its ratio,
  duration, placed move and weak axis are all finite; the stop window of a run the odometry ended early can carry a NaN
  placed move from a discarded solve, and is now treated like a window without readings. Full, finite readings unchanged
  (step checks all hold; Livox 4 replay byte-identical).
- **2026-11-24, partial readings** (master-reviewer finding on 07c0ae4): with `loop_closure_odometry_from_readings`,
  windows without readings (a run the odometry stopped early) are unreadable for the rule (never weak, bridged or a pace
  reference; their steps keep the fixed sigmas) instead of the whole loop closure being refused; a warning gives their
  count and ranges, and the replay JSON counts them (`windows_without_readings`, also in the in-memory report). Refused only when no window
  has readings. Full-readings results unchanged: step checks all hold; Livox 4 replay byte-identical (24 → 63 at T 35.99,
  81 kept). The new path is checked in doctests only (the capture cannot hold partial readings).
- **2026-11-24, match check (held-out innovation), built, off by default** (`loop_closure_match_check`, needs the
  readings rule; refuses a quantile outside (0, 1); it also refused the robust kernel until that was removed 2026-11-25). On the format 2 Livox 4 capture with both
  switches on: the same 10 edges pruned as the Python prototype, then 24 → 63 dropped (T 35.99, limit 22.46, 2 held out,
  innovation 2.08 m), 81 kept; largest T left 13.71 / 7.77 / 5.88 / 5.23; trajectory equal to the prototype's within 1 µm;
  loop closure step 1.12 s without the check, 6.71 s with it. On uniform steps the check rejects 12 edges the rule graph
  accepts (the four corridor-mouth edges among them). Frozen rule
  `experiments/consistency/livox4_lever/match_check/RULE.md`; change `loop-closure-weak-runs-and-match-check`.
- **2026-11-24, odometry steps from the windows' readings (blind-stretch rule), built, off by default**
  (`loop_closure_odometry_from_readings`). `Window::readings`, snapshot and capture format 2. On Livox 4 the C++ rule
  gives the prototype's 25 runs (stall, windows 482–506: T 8.95 s, S1 2.00, S2 4.63, sigma 5.04 m, shares
  0.16/0.24/0.24/0.24/0.12); with the rule on the pruning keeps 82 (the 79 of uniform steps plus 51 ⇒ 79, 71 → 81,
  75 → 82), and the solve equals `tools/loop_graph.py` with the same steps within 0.002 mm. Frozen rule
  `experiments/consistency/livox4_lever/odo_cov/RULE.md`; agent folder
  `experiments/regions/back-end/2026-11-24-odometry-step-covariance/`. One recording; not validated.
- **2026-11-16, Livox 3:** with the AHRS gain switch made effective, the odometry was unchanged but loop closure
  corrected up to 1.48 m (0.33 m without), route 355 vs 313 m; the switch was removed (front-end). Tracker C3.
- **2026-11-13, full Livox 2, post-processing from a pinned snapshot:** loop closure moved the trajectory up to 10.47 m
  (5.36 m in z), 54 edges kept after 19 drops; the dense route grew 333.2 m → 408.6 (consistency pass 1) → 674.2 (pass 5)
  → 892.2 m (pass 10) while the stride-50 route stayed 331–338 m; largest position change over the 10 passes 0.331 m,
  median 0.030 m. `openspec/changes/archive/2026-11-25-ndt-information-probe/full-livox2-postprocess-attribution.md`.
- **2026-10-18, consistency gyro term on 44 s0/s1/s2:** gated windows 15/14/24 of 690 (gyro fault windows 629–639
  gated); jitter p50 0.91 → 0.49°, p99 4.44 → 1.40°; held-out wall thickness +1.31 → −1.40 mm against consistency off;
  façade and revisits within the spread; railing spread 3.0 → 4.1 cm; consistency time +10–20 %.
  `openspec/changes/archive/2026-11-25-consistency-gyro-term/results.md`. The term was removed from the code 2026-11-25 (Ideas rejected).
- **2026-10-18, post-processing ablation from one 44 snapshot:** visit-pair difference p50/p90 odometry 4.5/12.9 cm,
  loop closure only 2.9/6.4, consistency only 4.7/13.2, both 3.0/6.1; consistency helps only pairs < 10 s apart
  (2.2 → 1.3 cm). Hold-out on 44_short: consistency +1.85 mm on never-fitted points, −2.5 mm on fitted ones.
  `openspec/changes/archive/2026-11-25-map-precision-leaks/findings.md` F1, F2.
- **2026-10-15, G4 diagnosis:** of 411 kept same-floor edges (s0–s5) the weighted residual is p50 0.02, p95 0.07 (limit
  0.15); the start ↔ end edges into segments 112–114 (the fast spin at the end) disagree by 5–9° in yaw and stay under the
  limit; an offline yaw vote would remove one edge per input. `openspec/changes/archive/2026-10-15-loop-closure-fixes/design.md`.
- **2026-10-15, ablation at 2.4 s segments (s0–s5 from snapshots):** fixed sigmas (A) turned the start room (5 of 6
  outside ±0.3°); C* = path rule + leave-one-out drop + two slots + information edges: façade spread 0.88°, gallery
  out − back ≤ 0.11°, railing median 4.4 cm, stair median 9.5 cm (C10 8.5); loop closure 517–572 s per run (259 s at
  4.8 s); 2–4 gross false registrations per run, all dropped. Shipped (user). Same design.md.
- **2026-10-14, path rule (G1, C22):** gallery out/back ≤ 0.24°, single walls 6 of 6. Same design.md.
- **2026-10-11, information-weighted cross-floor edges:** stairwell floor −2/−1 on 44 s0/s1/s2 5.8/6.7/24.3 → 1.2/1.3/7.2 cm;
  per-edge sigmas: height free, horizontal 5–8 cm, turn and tilt 0.4–2.7°.
  `openspec/changes/archive/2026-11-25-floor-alignment-diagnosis/findings.md` 1.5.
- **2026-10-11, which cross-floor edges move the gallery:** 6-DoF edges at a round shaft impose its yaw (residuals 1–3°)
  and swing the gallery; keep-height fixed a 0.4–0.86 m vertical slip but not the gallery. Same findings.md 1.2–1.4.
- **2026-10-10, odometry snapshot:** reprocessing bit-identical with full runs; 44_short 18 s vs 179 s, 44 178 s vs
  1338 s. `openspec/changes/archive/2026-11-25-floor-alignment-diagnosis/tasks.md` 2.1–2.3.
- **2026-10-09, loop-closure gating:** retrying candidates and dropping the worst edge removed the false edge 6 → 49
  (3.05/3.21 m); loops 23/21/21, largest correction 1.72/1.86/1.92 m. `openspec/changes/archive/2026-10-09-loop-closure-gating/`.
- **2026-10-08, consistency speed-up:** 10 passes on 44 363.6 → 44.7 s, within 1e-10. `docs/PERFORMANCE.md` fix 11.
- **2026-10-04, synthetic tests:** loop closure end error 575 → 112 mm (20.6 s); consistency seams 27.9 → 19.5 mm.
  `openspec/changes/archive/2026-10-04-loop-closure-consistency-tests/`.

## Ideas rejected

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

- Time-support limit: the pruning and the match check are not run again after the rule takes an edge out
  (`close_loops`); an edge they dropped because of the edge now gone stays dropped, and one the new solution would
  fail is not tested again. Not met on the seven Livox 3 members (one edge each, the plausibility check after it).

- Revisit fit, the whitened accelerometer rows' `drop` (change `passage-bridge-placed-first`): 1e-9 -> 1e-6 changes
  the normal matrix by 3.9e-8 relative and keeps about 30 % fewer entries (reach 24 windows instead of 37); a speed
  question, not taken.
- Revisit fit, which length along is right: from 46 s on the fit with D36 lies about 0.15 m further along than
  `fit_d29` at the recess and the far stair, and the stretch without relief (50-76 s) up to 0.9-1.0 m behind it; to
  be checked against the ranges to both end walls (D34 "the length is short"), outside that change.
- Revisit fit, the exact pair derivative (parked; branch `region/back-end/2026-12-02-accel-phase-and-pair-jacobian`,
  db69e92): the pair rows project each end with its own knot's held motions, so a common shift changes a pair's
  predicted distance by 0.08-0.18 per m (lidar-matching, 2026-12-02); exact rows break four guard tests (featureless
  tube 5.2 cm along, two layers 11.6 cm). How can a pair stay exact and still not slide on its normals' noise in a
  motion it does not hold? Candidate: the normal's direction variance times the squared tangential separation added to
  the pair's variance.
- Revisit fit prototype: is the fit the place to repair a blind stretch's error along, or should its start be placed
  first by a search over offsets (as the stations' ties and this region's fine-time placement do)? The production form
  (a second odometry pass or a batch fit after it) is the user's decision.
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
    (`loop_fine_time.cpp:897`), while held-out patches neighbour the training ones (1 m hash), so a periodic passage could be
    shifted by one period (test: corridor with jambs every 2 m and a 2 m bump; log the held-out margin);
    the eligibility cut (`:790`) and the overlap rule (`:409-413`, `:846`) switch the step on or off whole (test: replays
    with min sigma 0.95 / 1.0 / 1.05); the offset grid's `floor(bound * 10)` (`:241`) can lose its last 0.1 m step (the
    prototype does the same); the held-out split and the thinning keys depend on the world origin (`:212`, `:63`).
- (Settled 2026-11-18: `run_consistency` is this region's, by a function entry in `owners.toml`, although it lies in
  the front-end's file; `--from-snapshot` runs are the orchestrator's until this region's first job.)

## See also

- [Regions](README.md)
- [Loop-closure research](../loop-closure-research.html)
- [Performance](../PERFORMANCE.md) (fix 11: faster consistency)
- [Code-review tracker](../code-review-tracker.md)
- [Code-split plan](../code-split-and-region-agents-plan.md) (stage 6 table)
- [All documents](../README.md)
