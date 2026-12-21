# Proposal

## Why

Every window runs all 100 iterations, because the stop threshold on the summed update is never met (tracker C13, roadmap
P11). On recording 9 (2026-12-19) half of the 642 windows were within 0.1 mm / 0.001 deg of their final result after 4
iterations and 8 % needed more than 20, the most 66; a fixed 20 moved the final map 19 cm along the blind passage, where
two repeat runs with 100 moved it 1 cm. A window should therefore stop when it has settled itself.

## What Changes

- A setting `window_settled_step_m` (`[lidar_odometry_control]`, 0 = off, the default): a window stops once two steps in a
  row were below it in position, in turn and in the velocity handed on; `nr_iter` stays the most.
- `log_iteration_convergence` also writes a table of every iteration: its step, and how far the window still is from its
  final result. It changes no result.
- A tool that tries any limit on that table in seconds: iterations saved against error left.
- The limit is chosen from measuring runs of recording 9 and Livox 3, then confirmed by one full run of each.
- Switching it on in a settings file is **not** part of this change's code: it is the user's decision on the numbers.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `processing-pipeline`: a window can stop iterating once it has settled; the iteration table.

## Impact

- Code: `src/domain/` (`lm_solver`, `window_problem`, `settled_steps` (new)), `src/application/run_odometry.cpp` with an
  output port for the table, its CSV file in `src/infrastructure/`, the settings' tables; `tools/`.
- Files: the golden settings files gain one key; older snapshots, captures and records still load while the setting is off.
- Time: recording 9's odometry is expected to fall from about 7 to 1-1.5 minutes; with the passage fit (32 minutes) the
  whole run from 43 to about 37.
- A draft of the rule is on the branch `solver/2026-12-19-window-stop-rule`, not built or committed; tasks 1.x change it.
