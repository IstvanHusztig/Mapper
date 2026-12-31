# Region: map

<!-- docs-nav -->
> [dMapper docs](../README.md) › Region knowledge files · [All documents](../README.md) · [Regions](README.md)

The map region owns the NDT reference maps the odometry registers against: how placed points become cell statistics
(mean, covariance, normal, stored inverse), and what enters the maps and when: the seed from the initial points, the
update after each window, and the sliding rebuild. It owns no term: how a point is scored against a cell is
lidar-matching's.

## Contract

**Takes**
- Placed points (`Point3Di`, world frame) and a viewport (a position the normals are turned towards), from four callers
  of `update_rgd`:
  - `reference_map_step.cpp::seed_map`: `state.initial_points` (front-end, raw sensor frame) placed with `state.m_g`; viewport
    `m_g.translation()`.
  - `reference_map_step.cpp::add_window_to_map`: the window's `WindowIntermediate` points (decimated in the sensor frame by
    the front-end) placed with the window's final poses; viewport `window.poses[0].translation()`.
  - `consistency.cpp` (back-end, per chunk, its own cells) and `cloud_registration.cpp` (back-end, target points).
- Held-out points (`holdout_block_s`, `holdout.h`) are removed before both odometry inserts.
- Settings: `in_out_params_indoor` / `in_out_params_outdoor` (`NdtGridParameters`, only `resolution_*` is read here;
  0.15 / 0.4 m in the sensor settings),
  `use_exact_ndt_bucket_statistics` (true in the three Livox files, false in `l2-vertical.toml`), `decimation` (0.03 m in `l2-vertical.toml` and `livox-vertical.toml`; 0.01
  built in),
  `sliding_window_trajectory_length_threshold` (200 m shipped; the built-in default in `odometry_config.h` is 5 m).

**Gives**
- `OdometryState::buckets_indoor` and `buckets_outdoor` (`NDTBucketMapType`, an `unordered_map<uint64_t, NdtBucket>`,
  `ndt_map.h`). Both grids are always filled: `ablation_study_use_hierarchical_rgd` is `true` and not a TOML key.
- Per cell (`NdtBucket`, `ndt_types.h`): `mean`, `cov`, `normal_vector` (zero = no normal), `number_of_points`, and the
  stored `cov_inverse` with `inverse_usable` / `inverse_computed`, refreshed by `refresh_cell_inverse` for every cell an
  `update_rgd` call added or changed, at its end. Readers go through `ndt_cell_inverse`: a cell with an inverse entry
  beyond ±100 000 is skipped.
- `match_ndt_cell` (`ndt_map.h`): the cell a placed point may be compared with, one rule for the odometry, the consistency
  and the registration of two clouds; what they ask differently is in `NdtCellRule` (the side seen, the number of points).
- `decimate(points, x, y, z)`: one point per cell of the given size, the first after an unstable `std::sort` by cell
  key; the output is in key order. Called by `compute_step_1` (front-end, sensor frame) and by the rebuild (world frame).

**Invariants others rely on**
- Cell key: `ndt_cell_index` = `floor(p / resolution)` per axis, cast to `int16_t` and packed into 48 bits
  (`ndt_cell_key`), so the index wraps beyond ±32 768 cells per axis (±4.9 km at 0.15 m). The same key is used by
  `tools/ndt_cell_history.py`.
- **Default statistics** (`update_rgd_legacy`, `ndt_map.cpp`, with its steps `new_legacy_cell`,
  `add_point_to_legacy_cell`, `add_to_legacy_cov`, `legacy_cell_normal`; `refresh_cell_inverses` is shared with the exact
  path): a new cell's mean is its first point and never moves;
  its covariance starts at 0.03² I; the 2nd and 3rd points update the covariance about that mean; at the 3rd the normal
  is fixed (eigenvectors col 1 × col 2, turned towards that call's viewport); later points update the covariance only if
  `normal · (viewport − mean) ≥ 0`, but `number_of_points` counts every point (C33). The result depends on insertion
  order.
- **Exact statistics** (`use_exact_ndt_bucket_statistics = true`): Welford mean and covariance with the 0.03² I prior
  worth one point; a point on the far side of an earlier normal is skipped; the normal is recomputed after the call for
  the changed cells with ≥ 3 points, none if λ1 < 3 λ0 (`ambiguous_normal_ratio`). Order-independent (unit test).
- **When** (`process_windows` → `finish_window`, orchestrator's skeleton): the maps are constant during a window's
  iterations. After a window: gyro-bias and accelerometer carry, the tail re-propagation (`repropagate_window_tail`),
  the distance check, the next window's placement, then `add_window_to_map`. So the points enter with the re-propagated
  tail poses (C32, inertial's).
- **Sliding rebuild** (`add_window_to_map`, `reference_map_step.cpp`): when `carry.acc_distance` (the sum over windows
  of the first-to-last-node distance) exceeds the threshold, both grids are cleared and the newer half by count of the
  points since the last reset (world frame, including the current window) is inserted again with the current window's
  first node as viewport. It is decimated in the world frame (only if `decimation` > 0; the decimation comes after the
  choice of the newer half, so the kept points are not those of the window loop's own decimated cloud). The initial
  points are not among them, so the first rebuild drops them. A warning line and the `map rebuilds` counter report it.
- **The points since the last rebuild** (`MapPoints`, `map_points.{h,cpp}`, in `RebuiltCarry::map_points`): in memory
  are only the points the last rebuild left and, per window added since, its number, its count of points and the poses
  it was placed at. At a rebuild the newer half is read again from the `PointStore` (the windows twice: first for the
  cells, then for the points that stay). If a window's points cannot be read again, or not as they went into the map,
  the map stays as it is, with the current window's points added: the odometry goes on, writes a warning per such window
  into the log and one on the result card, and tries again at the next window. A window capture still holds all map points; its file format
  is unchanged. Measured on 44 (2026-12-28, `--replay-from`, one run each): about 1.1 MB per window less in memory,
  peak 2101 -> 1498 MB before window 500, poses identical with the record; no long slow walk was run.
- **Held-out points** (`holdout_block_s`) are removed before the map sees them: in `seed_map` by the caller, and for the
  windows in `read_window_points` (`map_points.cpp`), which the window loop and the rebuild both use. `update_rgd` takes
  `points_global` by non-const reference (`ndt_map.h:60`) and may change it.

## Owns

- `src/domain/ndt_map.{h,cpp}`: `ndt_cell_key`, `ndt_cell_index`, `decimate`, `update_rgd` (with `update_rgd_legacy`),
  `refresh_cell_inverse`, `ndt_cell_inverse`, `ndt_inverse_usable`.
- `src/domain/ndt_types.h`: `NdtGridParameters`, `NdtBucket`.
- `src/application/reference_map_step.{h,cpp}`: `seed_map`, `add_window_to_map`; `map_points.{h,cpp}`: the points
  since the last rebuild (`carry.map_points`, `acc_distance` and `map_rebuilds` live in `WindowLoopCarry`,
  `window_carry.h`; `add_window_to_map` is called from `hand_on_window`, `window_hand_off.cpp`; both the
  orchestrator's).
- Tests: `tests/ndt_map_test.cpp`, `tests/map_points_test.cpp`; in `tests/window_record_test.cpp` (the orchestrator's)
  the case `window loop: a map that cannot be rebuilt*`: the run goes on with the map it has and rebuilds it later.

## How to check your work

- **Unit tests** (Release): `out/build/x64-Release/bin/lidar_odometry_tests.exe -sf="*ndt_map_test.cpp"`. Eight cases:
  equal cell width through 0; exact statistics on a plane (centroid, normal), independent of insertion order, no normal
  below 3 points or for points on one line, the far side of a thin wall kept out; the default statistics (first point as
  mean, normal from the first 3); the stored inverse equal to `cov.inverse()` after one and two calls.
  `tests/scan_to_map_test.cpp` builds its room and corridor maps with `update_rgd` and the exact statistics.
  `tests/map_points_test.cpp` (3 cases): the newer half made again from the point store equals the one of the points
  kept in memory, bit for bit; a window that cannot be read again is named; between two rebuilds no point stays in
  memory (`add_window_to_map`). Nothing tests `seed_map` directly.
- **Replays** (`python tools/run_replay.py <capture> <settings>`): the captures (44_short 20–40 s, Livox 3 100–130 s)
  hold the maps from before their range, so `add_window_to_map` and `update_rgd` run in them; `seed_map` does not. The
  rebuild fires on the full 44 once, at window 586 (≈ 237 s, tracker C4); neither capture nor 44_short reaches 200 m.
  A replay with a lowered threshold (a settings copy) makes it fire inside a range; with other settings the replay
  reports how far the windows move.
- `python tools/step_checks.py`: whether a change keeps every bit (the stage 7 try-out, splitting
  `update_rgd_legacy`, is checked this way).
- **Readings that are the region's:** the warning `window n: reference map rebuilt from the newer half of its points`;
  `silent events: map rebuilds n` at the end of the odometry; with `log_stage_timing` the window loop's `add_to_map`
  phase. The map has no row of its own in the per-term table, the `window noise` line or the window verdict: its cells
  act through the NDT rows (lidar-matching). `log_window_diagnostics`' yaw stiffness and NDT cost profile read the maps
  (noise-budget's lines).
- **Tools:** `tools/map_quality.py`, `tools/plan_fit.py` / `plan_section.py` through the skill `verify-map` (any map
  change); `verify-robustness` perturbs `decimation` by ±1 mm (`tools/perturbation_sweep.py`). `tools/ndt_cell_history.py`
  and `tools/analyse_ndt_cells.py` recover cell insertions and per-cell evidence from the ndt-information-probe's
  exported traces, snapshots and caches; they don't work on a plain run's output.

## Known flaws

- **R64** (open, measured 2026-12-31; [tracker](../code-review-tracker.md)). A cell's side is the side of the viewport at
  its last accepted update. A wrong side refuses every later point from the true side (`match_ndt_cell`, `seen_from`).
  Two causes: (a) a side decided at a flat view can be wrong, and the cell then takes no update from the true side;
  (b) the map rebuild (`add_window_to_map`) adds all kept points with the present window's first pose as viewport, which
  turns cells over. Numbers under Experiments.
- **F9** (verified, `consistency-harness` 2026-11-20). `ndt_map.h::ndt_inverse_usable` skips a cell when an ENTRY of its
  inverse covariance exceeds 1e5, which is not rotation-invariant: a plane thinner than 3.162 mm along its normal is
  dropped when axis-aligned, 2.238 mm when turned 45 deg. Pinned by `tests/unit_cases_ndt_test.cpp` "unit case K9 marker"
  (`doctest::should_fail`). The synthetic loops use 1 cm point jitter for this reason. Planned as step 7 of the
  harness's order (`openspec/changes/archive/2026-11-21-consistency-harness/tasks.md` 8.2). Details: `lidar-matching.md`, `verification.md`.
- **C4** (verified). `reference_map_step.cpp::add_window_to_map`: the rebuild above. On 44 it fires at window 586 (≈ 237 s),
  together with a −100° yaw correction and the gyro-bias estimate collapsing at 240–260 s; one rebuild on each of
  s0/s1/s2. Planned as F1.
- **C14** (reported; crosses to front-end). `ndt_map.cpp::decimate` keeps the first point of each cell after an unstable
  `std::sort` (`first_of_each_cell`). Stable sorts were tried and changed nothing (2026-10-16).
- **C20** (verified). `ndt_map.cpp::update_rgd_legacy`: the mean is the first point, the covariance is about it, the
  normal fixed from the first 3 points. The exact statistics exist behind `use_exact_ndt_bucket_statistics`, off in all
  shipped settings (see Experiments). Next step recorded in the tracker (F2): exact statistics on top of C10 under the
  shipped thresholds, mean and covariance tested separately.
- **C30** (reported; crosses to front-end). `compute_step_1` decimates in the sensor frame (`lidar_odometry.cpp:404`),
  `decimate` returns the points in sensor-frame key order (`first_of_each_cell`), and a new cell's mean is its first point
  (`ndt_map.cpp::new_legacy_cell`): each new cell's mean is its smallest-key point, a constant body-fixed pull. Test asked: reversed /
  shuffled insertion order, yaw probe.
- **C33** (reported; neutral for yaw). `update_rgd_legacy` increments `number_of_points` (`ndt_map.cpp`,
  `add_point_to_legacy_cell`) before the viewpoint gate skips the covariance update, so later updates are weighted by a count that includes skipped
  points.
- **C21** (verified; crosses to front-end). `seed_map` places the ≈ 0.94 s of initial points with the one pose `m_g`.
- **C32** (inertial's, crosses to map): the window's points enter the map with the tail re-propagated from the gyro
  (`run_odometry.cpp::finish_window`).
- **Not in the tracker:** M6 (`docs/agents/roadmap.md`, 2026-11-15; deleted 2026-12-24, in the git history): every window enters the map unchecked; one wrong
  window corrupts the map and the next windows confirm it.
- Accepted as they are: C10 (`ndt_cell_index` floors instead of truncating towards zero; the fix accepted by the user,
  c22d79a, 2026-10-14).

- **C40** (fixed 2026-12-25): `state.reference_points`, never filled in a run, is removed with the test on it; a
  rebuild clears the maps as before.

## To split in the first job

None (2026-11-18): `update_rgd_legacy` was split in the stage 7 try-out (now 21 lines). The longest function of
`ndt_map.cpp` is `update_rgd` (74 lines, the exact statistics). `seed_map` and `add_window_to_map` are under 80.

## Experiments

- **2026-12-31, wrong-sided cells counted and a fix tried** (R64, roadmap P10; closed, not merged). Local branch
  `change/2026-12-31-wrong-sided-cells`; data and scripts in `experiments/p10`. Livox settings (exact statistics, cells
  0.15 and 0.4 m, rebuild every 200 m).
  - **Count** (a counter behind an environment variable, whole recorded walks with `--replay-from`, no result changed).
    Points refused by the side rule, fine / coarse cells: garage 1 1.9 / 2.2 %, Livox 3 3.1 / 8.2 %, forest 2.1-2.9 /
    4.4-5.4 %, Livox 4 before its rebuild 3.4 / 8.2 %, after it 9.4 / 15.5 %.
  - **Cause (a).** Of the points falling into fine cells whose side was last set at a view under 5 degrees from the
    surface, the cell refuses 48-71 % (four recordings); at 5-10 degrees 7-32 %, 10-15: 1.4-10 %, 15-20: 0.6-3.8 %, from
    20 at most 1.5 %. This is not the error rate of a flat decision: wrong cells stay in the flat classes because they
    stop updating. It is about 1.7-2.5 % of all points in fine cells, locally more (Livox 3, 70.6-73 s: 13-28 % of each
    window's points).
  - **Cause (b).** The rebuild turns over 22-41 % of the cells that have a normal before and after. Livox 4 after its
    rebuild at window 695: 5.9 % of all points refused in such cells (the whole rise 3.4 -> 9.4 %); at 288-296 s 25-52 %
    of each window's points, about 70 % of them within 2 cm of the cell's surface. The forest (two rebuilds): practically
    none.
  - Not counted as a fault: about 3.7 % refused in coarse cells with a side set at a steep view, in the two building
    recordings; consistent with the far faces of walls thinner than a cell (not checked one by one).
  - **Trial** (commit 51786dfd; both parts behind environment variables, off = bit for bit: `livox8`, 44_short and a
    replay identical). A: the rebuild adds the kept points in the groups they came in, each with its own viewpoint
    (`KeptGroup` in `map_points`). B: a side counts only from a view at least 20 (or 15) degrees off the surface; until
    then the cell takes both sides (`NdtBucket::side_open`); a decided side is not turned over at a flat view.
  - **Refused points** in fine cells fall: Livox 4 after the rebuild 9.4 -> 4.0 % (A) -> 1.9 % (A + B 20) / 2.4 % (15);
    Livox 3 3.1 -> 1.6 %; garage 1.9 -> 0.5 %; forest 2.6 -> 0.8 %.
  - **Mean distance between passes** (agreement, not accuracy; one full run each): garage 5.68 -> 5.69 mm; Livox 3
    6.80 -> 6.91 mm (both angles); Livox 4 11.03 -> 11.69 (A) / 12.35 (15 degrees) / 47 mm (20 degrees: the path lost in
    the corridor, 51 loops instead of 91); forest 10.10 -> 9.82 mm but on a path 16-23 m away, so not comparable. Run time
    on Livox 4 at most about 8 % more; the rebuild about 5 s.
  - **The two large differences** happen where the LiDAR's hold along the path is at or under the limit that switches it
    off (`ndt_degeneracy_projection`, 0.02 / 0.04). Livox 4 with 20 degrees parts from today's odometry from window 453
    (163 s) in the blind corridor (information ratio 0.001-0.02 in both runs): 0.37 m after the first blind section,
    0.5-0.75 m after the second, then speed up to 2.9 m/s and the path lost (A alone is identical there). The forest: see
    [lidar-matching, Known flaws](lidar-matching.md#known-flaws). No rise of points in wrong-sided cells comes before
    either break. One run each does not tell a chance difference at a fragile place from an effect of the change.
- **2026-11-18** Stage 7 try-out (the first region job): `update_rgd_legacy` split into `new_legacy_cell`,
  `add_point_to_legacy_cell`, `add_to_legacy_cov` (the covariance update written out three times before),
  `legacy_cell_normal` and `refresh_cell_inverses` (shared with the exact path), bit-identical: `step_checks.py` ALL
  HOLD on the committed branch (both replays 0.000000 m, the per-term table and 44_short identical), the map's 8 unit
  tests pass, the conclusion reviewer found every expression unchanged. Merged f285eda. Evidence:
  `experiments/regions/map/2026-11-18-split-update-rgd-legacy/`.
- **2026-11-13** Livox 2 window 754 (271.08 s): three high-occupancy outdoor-grid cells carry the far-range terms;
  omitting only those three: tilt 15.19 → 2.33°, end speed 0.89 → 0.36 m/s. Their insertion histories (windows
  623–633): no rejected viewpoint updates, thin geometry. Not a filter to ship (hard-coded cells).
  `openspec/changes/archive/2026-11-25-ndt-information-probe/full-livox2-cell-attribution.md`, `full-livox2-w754-ablation.md`.
- **2026-11-10/12** `decimation` ±1 mm moves Livox 1 by 18.67 m before loop closure (18.46 m final); on the Livox 1
  sweep 0.029 m broke the run at both rotation-sigma scales tried (18.5 m, 24.3 m). `docs/agents/roadmap.md` (phase 0a; deleted 2026-12-24, in the git history);
  memory `fast-turn-fragility-state.md`.
- **2026-10-17** Map insertion order reversed (cut s0–s2): gallery unchanged, start +0.4°. Memory `fix-plan-state.md`
  (change corridor-heading, deleted). Whether this is the order C30 asks for is not recorded.
- **2026-10-16** Finer cells 0.10 / 0.27 m (V5), odometry only on the 95 s cuts: gallery − start A −3.16° against
  master's −4.31° (+1.26° paired); dose-response F1 0.12/0.32 +0.32, F3 0.08/0.21 +0.89, F4 indoor only +0.57, F5
  outdoor only +0.74. Full 44 s0–s5 with loop closure and consistency: façade −0.11 / 0.00° (fails the 2a rule), jitter
  p99 −1.03°, largest loop correction 0.76–1.21 m (master 1.06–3.00 m). Odometry-only full maps: façade −3.01 / −3.22°
  against −4.18 / −4.45°. Parked without a verdict. `openspec/changes/archive/2026-11-25-odometry-map-model/design.md`.
- **2026-10-16** Screening on the cuts: exact statistics (V3, C20 on top of C10) ran away on s0 and s2 from ≈ 45 s, no
  move on the gallery; 10 000 / 120 000 initial points (V4, C21) do not count. Same design.md.
- **2026-10-16** Grazing points dropped (α > 70°): no move on 0.10 m cells (+0.08 ± 0.11°), +0.46 ± 0.12° on 0.15 m
  cells: cell size and grazing points act on the same part of the drift. Planar cells are 5.5 mm thick (median), flat in
  incidence and range. Same design.md, 2b (crosses to lidar-matching).
- **2026-10-16** Stable sorts in `decimate` and of the points by time (C14): no effect.
  `openspec/changes/archive/2026-10-16-deterministic-point-order/`.
- **2026-10-14** C10 (floor in `ndt_cell_index`) on 44 s0–s5: gallery coherent in 6/6 runs (3/6 before), revisit worst
  spread 6.3 → 1.1°, offset spread 7.2 → 0.2 m. Tracker C10.
- **2026-10-13** Exact statistics with halved projection thresholds on s0–s2: façade out −3.64/−3.05/−3.64° (0.5–1.3°
  less drift) but revisits broken on s0/s1, 240–2220 big-jump rejections; the control (default statistics, halved
  thresholds) did not change the drift. Tracker C20.
- **2026-10-12/13** Map horizon (`ndt_map_horizon_m`, branch `odometry-map-horizon-wip`, never on master): fixes the
  corridor snap, but loop closure then no longer removes the heading drift. Cause search for the −4.0 ± 0.4° drift: cell
  size 0.10/0.27 m → −3.1°; insertion order, grid orientation, range > 12 m ruled out; ignoring sparse frontier cells
  −5.9°. Memory `odometry-map-horizon.md`.
- **2026-10-11** Point-to-plane NDT (a plane information stored with the cell inverse): 44 s0 route 455 → 743 m, 6669
  big jumps, loops 39 → 2. Removed. `openspec/changes/archive/2026-10-11-point-to-plane-ndt/tasks.md`.
- **2026-10-08** Stored cell inverses (`refresh_cell_inverse`): bit-identical, odometry 517 → 490 s on 44.
  `docs/PERFORMANCE.md` fix 12.
- **2026-10-04** Exact statistics and the ambiguous-normal rule: synthetic corridor information along / across 925 / 155
  → 1.7 / 987, room position error 1.5 → 0.37 mm; on 44 the degeneracy gate then fired far more often. Rejected for
  now, kept behind the switch. `openspec/changes/archive/2026-10-04-ndt-bucket-statistics/`,
  `docs/degeneracy-information.html` section 5.

## Ideas rejected

- **The fix for wrong-sided cells (R64: rebuild in the kept groups; no side from a flat view):** not merged, the user's
  decision 2026-12-31. It refuses fewer points but no gain was measured (Experiments).
- **Exact cell statistics as the default:** rejected 2026-10-04; runaways again 2026-10-13 and 2026-10-16 (above). The
  code stays behind `use_exact_ndt_bucket_statistics` with its tests.
- **Exact statistics with the degeneracy threshold lowered to 0.10–0.15:** loop-closure corrections of metres
  (`docs/degeneracy-information.html` 5b).
- **Planar cells regularized to 0.3 m in the plane** (less stable; 5b) and **point-to-plane NDT** with
  `ndt_plane_in_plane_sigma_m` (removed 2026-10-11).
- **Stable sorts in `decimate`** (C14), rejected 2026-10-16.
- **Ignoring sparse frontier cells:** the drift grew (−5.9° against −4.0°; memory `odometry-map-horizon.md`).
- **A flat lookup table for the cells:** measured as not worth it (`docs/PERFORMANCE.md`, planned order item 3).

## Open questions

- Whether the two parts of the R64 fix come back once blind sections are handled better (not decided).
- No unit test covers the default statistics' view-point gate on the 4th and later points, nor the count C33 that
  the gate leaves behind; the exact statistics' shared tail (`refresh_cell_inverses`) is checked by the unit tests only
  (no replay runs `use_exact_ndt_bucket_statistics = true`).
- The map horizon: reject, or keep for an "old cells constrain rotation only" design (pending since 2026-10-13).
- Finer cells (V5): judge again on top of the IMU front-end fixes, with consistency kept at 0.15 m as a control and a
  map-level sharpness measure (`odometry-map-model/tasks.md` 3.4).
- C20 (F2) and C30's order test; C4's fix (F1): whether a rebuild is needed at all, and if so by distance rather than
  by point count, keeping the initial points.
- A check before a window enters the map (M6).
- An incidence-dependent cell covariance (G2) was never run; left for the cave retune (change I).
- From `livox4-double-walls-cause` (closed 2026-11-25, its fixes shipped elsewhere): whether the odometry's map
  horizon, the consistency pass (off for the Livox) or the gaps between visits still leave double walls on another
  recording; its sections 4-6 and the physical check 3a.2b are the record
  (`openspec/changes/archive/2026-11-25-livox4-double-walls-cause/`).

## See also

- [Regions](README.md)
- [Degeneracy information](../degeneracy-information.html) (section 5: the cell normals)
- [Performance](../PERFORMANCE.md) (fix 12, stored cell inverses)
- [Code-review tracker](../code-review-tracker.md)
- [Pipeline](../PIPELINE.md)
- [All documents](../README.md)
