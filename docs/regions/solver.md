# Region: solver

<!-- docs-nav -->
> [dMapper docs](../README.md) › Region knowledge files · [All documents](../README.md) · [Regions](README.md)

The part that turns the terms' equations into a window's result: the banded normal matrix the terms add to, the
Levenberg-Marquardt iterations with their damping and stop rules, the step with its checks, and after the iterations the
window verdict. It knows no term's maths; it owns the order in which a window's equations are built and solved.

## Contract

**Takes**
- From the window loop (`process_windows`, orchestrator): `solve_window(LoopContext&, WindowWork&)` with the window, its
  points, the maps, `OdometryRunSetup`, the accelerometer term (`AccTerm`), the window's rotation options and its noise
  model (`WindowNoiseModel`, noise-budget), and the run's `ScanToMapWorkspace`.
- From the term regions, each through `WindowEquations` (`window_equations.h`), called by `WindowProblem::linearize` in
  this fixed order: the NDT point terms (`sum_ndt_point_terms`, then `add_projected_ndt_blocks`; lidar-matching), the
  motion edges, gyro-bias prior and velocity continuity (`motion_model_terms`; inertial), the acceleration terms, velocity
  priors and acceleration-offset prior (`accelerometer_term`; inertial), then `fix_origin` (`window_solver.cpp`).
- Settings: `nr_iter` (100), `lm_factor_initial` (5), `convergence_delta_threshold` (1e-12),
  `window_settled_step_m` (0: off; 1e-5 in the Livox settings since 2026-12-20; change `window-stop-rule`, `settled_steps.h`), `lm_step_check` (off in both
  shipped settings), `real_time_threshold_seconds` (10 s per window).

**Gives**
- The window's poses, velocities (`Window::velocity`), gyro bias (`Window::gyro_bias`) and acceleration offset, changed in
  place, and the covariances of the extra unknowns (`take_covariance`: the bias and end-velocity covariances into
  `Window`, the offset covariance into `WindowProblem::acc_offset_cov_`) that the inertial region carries to the next
  window.
- `WindowOptimization` (an `LmResult`: last iteration, delta, damping, rejected steps, `LmStop`), the counts of failed
  solves and big-jump nodes (warnings in `solve_window`; `silent events` at the end of the run).
- `WindowVerdict` (`judge_window`), pushed to `WindowLoopCarry::verdicts`; `summarize_run` and `log_run_verdict` at the
  end of a run, replay or cancelled run.

**What the others rely on**
- Layout of the unknowns (`layout_window_unknowns`): `[pose_0 .. pose_n-1 | gyro bias (3) | acceleration offset (3) |
  v_start (3) | v_end (3)]`, 6 Tait-Bryan parameters per node; the extras exist only with bias estimation / the
  accelerometer term. The pose band is 17 parameters, wider with the accelerometer anchors; a write outside the band is
  dropped and counted (`ScanToMapWorkspace::dropped_writes`), and the window loop warns of it.
- `BandedNormalMatrix` keeps every element in the order it is given, so its sums are the bits of a dense matrix; its
  sparse pattern is the set of elements written, not the nonzero ones, so `PatternCachedCholesky` reuses the symbolic
  analysis from one iteration to the next. Changing what a term writes changes the pattern, never the result.
- One iteration: linearize; with the step check (`lm_iteration`) the covariance of the extras from the undamped matrix
  and a snapshot; damping `lm_factor * I` on the pose parameters only (`damped_step`); sparse Cholesky solve
  (`SimplicialCholesky`); `apply`. Without the step check the covariance is solved once, after the loop, from the last
  iteration's undamped matrix (2026-12-19; no iteration reads it); a failed solve is warned of.
- A step (`apply_window_step`): rejected whole when the solve failed or any node would end 1 m or more from its guess
  (`stepped_poses` against `Window::motion_model_poses`, "big jump"); otherwise poses, offset, velocities and bias
  (clamped at `gyro_bias_max_deg_s`) are updated. `delta` is the sum of `|h_x|` over all unknowns (1e6 when not applied).
- Damping (`next_lm_factor`): x10 after iterations 10, 20, ...; x10 at once after a step not applied. With
  `lm_step_check` a step that raised the cost is taken back (`restore_accepted`) and the damping raised x10; that
  iteration skips the convergence test, the scheduled update and the time check; a final cost-only call keeps the
  lowest-cost state.
- Stop (`lm_solve`): converged (`delta` below the threshold on an accepted iteration), iteration limit, time limit
  (`out_of_time`, asked after each counted iteration), or forced (a replay's captured iteration count; no time limit).
  The clock is in the application (`run_lm_iterations`), not in the domain.
- The time limit's clock is `std::chrono::system_clock` (`run_odometry.cpp::run_lm_iterations`), which is not
  monotonic: a clock adjustment during a window can end it early or late.
- A new unknown of a term (inertial) means a change here too: `WindowUnknowns` / `layout_window_unknowns`,
  `take_covariance`, and the state `WindowProblem` saves and restores for the step check.
- The verdict reads the window after the iterations and before the tail is re-propagated (`report_window`, before
  `finish_window`). It only observes: no window is processed differently because of it. A reading a window doesn't have
  is `NOT MEASURED`. Limits (`VerdictLimits`, kept by the user 2026-11-17): bent > 3°, bent severely > 10°, fast >
  2.5 m/s, bias high > 0.5 °/s per axis; run triggers: more than 1 % of measured windows bent, any other flag, velocity
  chi² of the windows with information ratio < 0.45 median > 5 or p95 > 20.

## Owns

- `src/domain/lm_solver.{h,cpp}`: `LmProblem`, `lm_iteration`, `lm_solve`, `next_lm_factor`, `LmStop`.
- `src/domain/window_problem.{h,cpp}`: `WindowProblem`, the window as an `LmProblem` (the term order, snapshots).
- `src/domain/window_solver.{h,cpp}`: `fix_origin`, `apply_window_step`.
- `src/domain/window_equations.{h,cpp}`: `WindowUnknowns`, `layout_window_unknowns`, `WindowEquations`.
- `src/domain/normal_equations.{h,cpp}`: `BandedNormalMatrix`, `PatternCachedCholesky`, `solution_by_row`, `SumBlocks`.
- `src/domain/scan_to_map.{h,cpp}`: `optimize_lidar_odometry` (one iteration, used by the tests and the guard),
  `stepped_poses`, `ndt_window_cost` (diagnostics; repeats the NDT point rules of lidar-matching), `ScanToMapWorkspace`,
  `ScanToMapCost`.
- `src/domain/settled_steps.{h,cpp}`: when a window's iterations have settled (the stop rule) and the record of every
  iteration; `src/infrastructure/iteration_table_csv.{h,cpp}`: `window_iterations.csv`.
- `src/domain/window_verdict.{h,cpp}`: `judge_window`, `summarize_run`, `log_run_verdict`, `log_window_verdict`.
- In `src/application/run_odometry.cpp`: `run_lm_iterations` (builds the problem and the options, the clock),
  `solve_window`, `warn_about_solver_faults`. Also `window_diagnostics.cpp::window_evidence`,
  `iteration_convergence_log.{h,cpp}` (`keep_convergence`, `log_iteration_convergence`, `log_convergence_summary`) and
  `odometry_timing_log.cpp::log_solver_analyses`.
- Tests: `tests/lm_solver_test.cpp`, `tests/normal_equations_test.cpp`, `tests/window_verdict_test.cpp`, `tests/settled_steps_test.cpp`; its cases in the
  shared `tests/scan_to_map_test.cpp` and `tests/window_terms_test.cpp`.

## How to check your work

- **Unit tests** (`out/build/x64-Release/bin/lidar_odometry_tests.exe`):
  - `lm_solver_test.cpp` (a two-unknown problem, no map): one iteration and the covariance from the undamped matrix;
    the damping schedule; the four stops; the step check taking a step back.
  - `normal_equations_test.cpp`: banded vs dense sums bit for bit, explicit zeros in the pattern, dropped writes, the
    Cholesky analysis kept and redone, `solution_by_row`, `SumBlocks`.
  - `window_verdict_test.cpp`: flags only above their limits, none at them, `NOT MEASURED`, the run summary, chi² percentiles.
  - shared: "scan-to-map: a node 1 m or more from its guess is a big jump", "the damping grows every 10 iterations",
    "iterations needed", "reusing the Cholesky analyses changes nothing"; "window terms: the layout of the unknowns",
    "the origin fix", "each term counts the scalar residuals".
  - Run only these: `lidar_odometry_tests -tc="lm solver*,BandedNormalMatrix*,PatternCachedCholesky*,solution_by_row*,pose_band_to_sparse*,SumBlocks*,window verdict*,scan-to-map: a node*,scan-to-map: the damping*,scan-to-map: iterations*,scan-to-map: reusing*,window terms: the layout*,window terms: the origin*,window terms: each term*"`.
  - The loop guard ("window loop guard", `tests/window_capture_test.cpp`, skipped: the loop with the step check off and
    on, early ends, rejected steps) and the characterization guard run inside `python tools/step_checks.py`.
- **Replays:** `python tools/run_replay.py <capture> <settings>`; it prints how many windows stopped at the time limit
  (above 0: the result depended on the machine's load, run it again). `python tools/step_checks.py` for "changes no number".
- **Readings that are this region's:**
  - the verdict: since 2026-11-25 (`check-register` 4.1) a `window verdict limits: bend 3 deg, severe bend 10 deg,
    speed 2.5 m/s, gyro bias 0.5 deg/s, bent share 0.01, chi2 median 5, chi2 p95 20, weak ratio 0.45` line first (every
    run, replay and cancelled run; the `VerdictLimits` it was judged with, shortest round-trip form, so a tool reads them
    back exactly; another prefix than the summary's), then the `window verdict summary` lines, `window verdict <n>:` per flagged window
    (`log_window_verdict`), the verdict columns of `window_features.csv` (`log_window_terms`): stop cause, iterations,
    damping, rejected steps, steps not applied, big-jump nodes, remaining step.
  - per-term table: the `total` row (remaining step: near 0 when the terms balance, large when the damping froze the
    window) and the `damping` row.
  - log lines: `finished at iteration N/100 ... delta` per window; the warnings "solver step(s) not applied" and "big
    jump"; `silent events` at the end; `convergence window N` with `log_iteration_convergence`; the solver phases
    (covariance solve, solve, update, Cholesky analyses) with `log_stage_timing`.
- **Tools:** `tools/convergence_summary.py` (iterations needed, from a `log_iteration_convergence` log),
  `tools/run_health.py` (the same flags from the log), `dMapper-cmd --probe` (the per-term tool). Verify skills: `verify-run` on every log,
  `verify-robustness` when a stop rule or damping change is said to beat another.

## Known flaws

- **C13** (verified): LM never checks the cost unless `lm_step_check` is on (off in both shipped settings); the damping
  grows x10 every 10 iterations whatever happens; the threshold 1e-12 is never reached, so every window runs all 100
  iterations; the result depends on wall-clock time (`real_time_threshold_seconds`). Today: `lm_solver.cpp::lm_solve`,
  `next_lm_factor`, `damped_step` (absolute damping on the poses; its comment calls a factor grown to ~1e10 negligible), `window_solver.cpp::apply_window_step`
  (`delta` sums units of m, rad, rad/s, m/s and m/s²), `run_odometry.cpp::run_lm_iterations` (`out_of_time`).
  Low priority in the tracker; the 2026-10-18 twin test traced the λ0 dependence to chain amplification.
- **F1** (design flaw, measured; not pinned: paired sensitivities, no oracle): the first pose of every window is held
  exact (`window_solver.cpp::fix_origin`, 1 µm / 1e12 on node 0) and nothing about its uncertainty is carried, so a
  position disagreement with the map can only become velocity, and the handed-on covariance is conditional on an exact
  first pose. Audit (research.md, one traced Livox 3 event, three runs): a 0.10-0.24 m correction at a blind exit taken as
  velocity in one window. Fixtures 2026-11-20 (`tests/loop_chains_test.cpp`): K1, map displaced 1-10 mm along travel in
  a seen room: end velocity 0.7 d/T (switches off), 1.2-1.7 d/T (on), start velocity 0.6 / 0.7-1.0 d/T, against the
  audits' 1-4 d/T (the mechanism yes, the size at the lower end; all solves at the 100-iteration cap). K2, exit of a
  9-window blind stretch with a 0.10 m boundary error retained, switches off: -11 to -64 mm/s building over the 5
  windows after it (0.04-0.23 e/T, -0.7 to -1.7 claimed sigmas), no jump of e/T = 279 mm/s; the control itself ends
  45 mm/s (5 claimed sigmas) off with nothing injected, and every switches-on run was excluded (under 20 end-wall
  matches). Order: step 6 of `openspec/changes/archive/2026-11-21-consistency-harness/tasks.md` 8.2 (design first; the time-offset run and
  the window-length sensitivity with it).
- **F6** (verified on the exact control; not a `should_fail` marker, by decision): the velocity chi-square divides the
  posterior-minus-prior move by P_prior where P_prior - P_post is its covariance; on the linear-Gaussian control it
  averages 0.501 where 1 is honest (K5, `tests/truth_statistics_test.cpp`). Today: `window_diagnostics.cpp::window_evidence`
  (`velocity_chi2`, read by the verdict, whose limits 5 / 20 rest on it) and the `window diagnostics` line in
  `log_weak_axis_diagnostics` (noise-budget). The statistic is kept unchanged (design D10); the normalised move is the
  honest reading beside it. Alongside the order of 8.2: the normalised start-velocity move reported beside the velocity
  chi-square.
- **C26** (reported, crosses from inertial): the gyro bias, estimated in the same solve, can absorb a constant LiDAR yaw
  drift (observability, expected by theory). The bias prior is the inertial region's; the joint solve is this region's.
- Fixed, for reference: **C7** (a step skipped when an entry of the sparse solution was exactly zero; now
  `normal_equations.cpp::solution_by_row` keeps zeros in place, and `steps_skipped` counts only failed solves) and **C8**
  (a big-jump node was left out of a step that was otherwise applied; now `apply_window_step` rejects the whole step and
  `next_lm_factor` raises the damping at once).

- **C41** (reported): `SumBlocks` / `Blocks` (`normal_equations.*`) are used only by tests; the comments in
  `phase_timing.h` (`pose_band_to_sparse`) and on `ScanToMapWorkspace` (`scan_to_map.h:23-24`: `steps_skipped` from before the C7
  fix, and big-jump nodes "not moved" from before C8: the whole step is rejected now) are stale. No result affected.

## To split in the first job

None (`python tools/function_sizes.py src --min 80`, 2026-11-18: no function of the solver's files, nor
`run_lm_iterations`, `solve_window` or `window_evidence`, is above 80 lines).

## Experiments

- **2026-11-28 .. 12-02, the revisit fit prototype's iterations (`tools/revisit_fit.py`, now passage-fit's, design D24,
  D29-D31, D33, D35).** A Gauss-Newton fit over coarse-to-fine levels with patches and pairs formed again at every
  update; no update is accepted on the cost it reaches. Findings:
  - The fit never meets its 2 mm settle rule; two schedules differ by up to 0.7 m along in a stretch without relief
    (D31). It runs a fixed budget: 4 updates per level and 12 at level 5 whole, then 30 with reversal damping (D29: a
    step that reverses the last one is shortened; Rprop-like).
  - One step cap for the whole update (the worst knot's divisor) braked a slow moment elsewhere: at the recess on the
    return 79 cm of the asked move lost over 42 updates, more on a longer walk. A per-knot cap tapered over 1 s within
    a chain (`local_cap_s`) fixed it at the fine level and made it worse at the coarse levels, where the one divisor
    held back wrong-way pulls (D35).
  - A moment that starts 1.1-1.3 m off is not repaired by the coarse levels (1.3-1.6 m after them in every run) and is
    placed, or not, by a creep of 2-5 cm per update at the 0.1 m gate (D34).
  - Open (Codex): resuming a saved state at the same level is not the same as a continued run.
- **2026-11-21, consistency harness: the verdict's readings in the loop and on the recordings** (`consistency-harness`
  6.2-7.3; `experiments/consistency/loop.md`, `replays.md`, `summary.md`; reviewed, no verdict). *Synthetic loop* (20
  seeds, `ahrs_gain` 0.05, the settings' own world): no window bent in 11,800; while the body moves the velocity
  chi-square's median is 2.0-2.7 in the shipped-file runs (tens of metres off), 4.1 and 5.3 in the switches-off runs
  (13 of 20 over 1 m) and 4.0-5.9 in the switches-on runs (within 0.35 m); the normalised move 1.5-1.9 (shipped) against
  2.4-3.4 (on): neither reading is higher in the runs that are off (shipped and on are different worlds). The fast flag
  fires in 20 of 20 shipped R1 runs and 8 of the 13 bad off runs. The joint move is NOT MEASURED with the switches off;
  the bias move in 60 of 1,580 R1 windows. Every window ran all 100 iterations (last step under 0.22 mm on R1 and R3,
  up to 12.1 mm on R2; C13). *Recordings* (`tools/honesty_report.py`): start-velocity normalised move median 13 (Livox 3
  30 s), 407 / 409 (Livox 4 passage / flyaway, older settings), 41 (44_short), 15 (Livox 4 reference run, gain 0);
  velocity chi-square median 26 / 721 / 705 / 79 / 30. Reference run by class: at rest 0.73, blind 8.7, first window
  after a blind one 32, weak 19, seen 19; largest single move 30,003 (133.6-134.3 s); the joint move absent (switches
  off), the gyro-bias move measured in 7 of 1,016 windows (trace reduction below 0.5); every window 100 iterations,
  largest remaining step 0.07 mm. Not concluded: what a reading says about a map; no alert was calibrated on it.
- **2026-11-20, consistency harness: the instruments and the boundary** (`consistency-harness` 2.1, 5.5; tests
  `tests/truth_statistics_test.cpp`, `tests/loop_chains_test.cpp`; `experiments/consistency/fixtures.md`). On the exact
  linear-Gaussian control the normalised move averages 1.002 (scalar) and 1.001 (3 unknowns), the old velocity
  chi-square form 0.501 (F6, Known flaws); the honest sum lies inside its 1 % interval (2 of 200 seeds rejected), a claim
  wrong by 1.5 is detected in 88.5 % / 93 % of runs at 96 runs. (The 3.2 entry below gives K5 as 1.007 / 0.503; the
  two figures were not reconciled here.) F1 through the loop (K1, K2): Known flaws. F11 (new observation, this region's code): the anchor rule in
  `layout_window_unknowns` (`window_equations.cpp:27`, `>= span_s` on rounded timestamps) puts the accelerometer anchors
  12 ms apart in 89 % of steps for a 10 ms span at 500 Hz; the weights follow the actual span (noise-budget). Not
  concluded: anything on a recording.
- 2026-11-20 Honesty readings (consistency-harness 3.2, D10; 7abe5b3 + bcb649a, merged 8feb766). The window problem
  keeps the start velocity's covariance, its cross block with the offset, whether a covariance was taken and the steps
  since it (restored with a step taken back; the cross block and the offset's step, read only by the joint move, went
  with honest-inertial-carry layer 2 on 2026-11-25); `normalised_move` and the readings live in the verdict; the snapshot is
  taken in `run_lm_iterations`. K5: q mean 1.007, old form 0.503. Step checks ALL HOLD on bcb649a. Start velocity q,
  median / p95 (forced replays): 44_short 20-40 s 40.8 / 436 (21/21); Livox 3 100-130 s 13.1 / 61.3 (84/84); full
  44_short 46.4 / 379 (69/70). Gyro bias: trace reduction below 0.5 in every replay window, 4/70 measured on the full
  44_short. Open: is a bias reading that almost never qualifies worth its line, or does it need its own threshold?

- **2026-11-19** Joint covariance of end velocity and offset (change `honest-inertial-carry`, job J3, design D2):
  `take_covariance` also keeps cov(end velocity, offset) in `VelocityState::end_offset_covariance` (rows `ie`, columns
  `io`); the saved State restores it with `window_.velocity`. It matches a dense inverse within 1e-6 of the block's largest
  entry on the synthetic room, a step taken back restores it bit for bit, step checks identical (nobody reads it yet).
  Not in the window records of `binary_io.h`; the carry's copy is in the capture format 2. Merged 820ee9e. Removed
  2026-11-25 (the user), with layer 2; the capture's slot is written as zeros.
- **2026-11-17** Verdict readings on full runs of 44, Livox 3 and Livox 4; all limits kept by the user. Bent and fast
  mark Livox 4's flyaway (76 of 85 bent, all 124 fast windows in 200-280 s), not its passage; bias high in 634 of 689
  windows of 44 (L2 gyro); velocity chi² triggers on all three (Livox 3 weak windows median 35).
  `docs/code-split-and-region-agents-plan.md` (Progress).
- **2026-11-17** Solver unit and window verdict (stage 4): every commit identical on the guards, replays and 44_short.
  `openspec/changes/archive/2026-11-17-solver-and-window-verdict/`.
- **2026-12-20** `window_settled_step_m` = 1e-5: about 9 iterations a window instead of 100, odometry 437 -> 50 s (recording 9) and
  705 -> 61 s (Livox 3). Livox 3's map at most 1.7 cm from 100 iterations; recording 9's median 2.0, largest 40 cm, 4 of 231 places
  off (repeat runs 1-3). Recording 9's raw odometry slides by metres in the blind passage with any tiny change (starting damping
  5.5: 1.89 m, the rule: 1.80 m, both from window 176); a lighter fine grid makes it steadier, not right (10.1-14.2 m travelled
  of the finished map's 16.3). The passage fit makes it good. `openspec/changes/window-stop-rule/tasks.md`.
- **2026-11-17** Livox 3 100-130 s, per-term table: all 84 windows ran 100 iterations, damping ends at 5e9; remaining step
  0.0000 m in all twelve motions (largest 0.009 mm). `docs/window-terms.html`.
- **2026-10-18** C13 twin test on 44_short: each window solved twice from the same state with λ0 5 and 0.5 differs p50
  0.0006 mm, max 0.026 mm; chained runs differ at the windows' first node p50 0.65 -> 4.2 mm. A stop rule of 1e-5 m /
  1e-6 rad cuts the iterations about 45 % and does not remove the difference. Tracker C13.
- **2026-10-15** Under memory pressure one window of the full 44 took 10.02 s (limit 10 s); the run diverged from window
  142 on. Tracker C13.
- **2026-10-14** Damping raised at once after a step not applied (`next_lm_factor`): 0 rejections on 44, bit-identical.
  Tracker C8.
- **2026-10-13** C13 probe, 50 more iterations at the starting damping: 44_short yaw sum 0.002°; full s1 windows 630-636
  moved up to 2.2° yaw, map not better (façade -4.55 / -4.81°). Counters: 0 skipped steps, 0 big jumps on 44 s0/s1/s2.
  Tracker C7, C8, C13.
- **2026-10-13** Exact cell statistics: 240-2220 big-jump rejections per run on 44 (before the C8 follow-up). Tracker C20.
- **2026-10-08** Fixed sparse pattern: 6 analyses in 6,900 covariance solves; covariance solve 2.30 -> 0.67 ms and damped
  solve 2.78 -> 1.18 ms per iteration; 44_short odometry 68.8 -> 52.8 s. `/fp:precise` everywhere: the full 44 differs
  from the `/fp:fast` build by up to 1.03 m (ghost wall).
  `openspec/changes/archive/2026-10-08-fixed-pattern-precise-fp/`, `2026-10-08-odometry-stall-fix/`.
- **2026-10-08** Banded normal matrix: the symbolic analysis was 30 % of the odometry on 44_short; a pattern cache on
  the nonzero pattern never hit (6,900 analyses in 6,900 solves). `openspec/changes/archive/2026-10-08-banded-normal-matrix/`.
- **2026-10-04** Iterations needed on 44 (`log_iteration_convergence`): poses settled after median 51, p90 79, max 91 of
  100; delta < 1e-2 after median 27, with a pose error then of median 0.016 mm, max 1.48 mm.
  `openspec/changes/archive/2026-10-04-iteration-convergence-log/`.
- **Before 2026-10-04** `convergence_delta_threshold = 1e-2`: 3-4x faster on recordings 42 / 43, map 0.5-1.5 % less
  sharp. Same change's proposal.

## Ideas rejected

- **A stop rule in physical units** (1e-5 m / 1e-6 rad, 2026-10-18): cuts iterations about 45 % but leaves the chained
  λ0 dependence. Not adopted. Tracker C13.
- **A faster convergence threshold as default** (1e-2): left opt-in; neither `nr_iter` nor the threshold changed
  (2026-10-04). `openspec/changes/archive/2026-10-04-iteration-convergence-log/`, `docs/PERFORMANCE.md`.
- **`/fp:fast`** as the release mode: replaced by `/fp:precise` (2026-10-08); going back would hide fragile windows, not
  fix them. `openspec/changes/archive/2026-10-08-odometry-stall-fix/proposal.md`.
- **Robust mode** (`optimize_sf2`, `optimize_rigid_sf`, the `[robust_lidar_odometry]` section): off in both sensor
  settings, removed 2026-11-16 (stage 0). `openspec/changes/archive/2026-11-16-code-split-preparation/`.

## Open questions

- Should the iterations end on a cost-checked or physically scaled rule by default? `lm_step_check` exists but is off,
  and its effect on full runs is not in the tracker (the roadmap says it stopped the `/fp:fast` runaway on 44 in October).
- What would a convergence threshold mean while `delta` adds metres, radians and m/s together?
- Does the damping (absolute, up to 5e9 on the poses) leave directions outside the table's twelve motions unconverged?
- The only step guard is 1 m from the guess; there is no speed plausibility check (roadmap M4), and a flagged window
  still enters the map (M6). Acting on the verdict was left out of stage 4.
- The velocity chi² triggers even on the good Livox 3: a noise-model question (noise-budget), read here.
- The bias-high flag says almost nothing on the L2; a run trigger on the bias trend is an alternative for later.
- `SumBlocks` / `Blocks` are used only by their test.

## See also

- [Regions](README.md)
- [Code-split plan](../code-split-and-region-agents-plan.md) (stage 4: the solver unit and the window verdict)
- [The per-term table](../window-terms.html)
- [Performance](../PERFORMANCE.md)
- [Code-review tracker](../code-review-tracker.md)
- [All documents](../README.md)
