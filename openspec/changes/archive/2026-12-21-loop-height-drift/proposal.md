## Why

In the forest recording the second pass of one place ends 1.9 m above the first after 387 m of walking. The loop closure
takes passes more than 1.5 m apart in height for two floors, refuses corrections above 1 m there and leaves the height out
of the edges it accepts, so it refused 33 matches that asked for the same move and the floor stays doubled. And its
fine-time step moved a section the floor pattern had already measured by up to 2.4 m, away from the steps.

## What Changes

- Refused cross-floor registrations that agree on one move, from at least five later segments, become loop edges that hold
  the height (`loop_closure_height_drift_max_m`, 0 = off by default, 3 m in the Livox settings).
- The fine-time step leaves a weak section as the odometry placed it when the floor pattern measured at least 80 % of its
  weak windows.
- Every window's readings say whether the floor pattern measured it (snapshot, capture, record schema 4).

## Capabilities

### Modified Capabilities
- `loop-closure`: revisits lifted apart by drift; the fine-time step and the floor pattern.

## Impact

`src/application/loop_height_drift.{h,cpp}`, `loop_closure.cpp`, `loop_fine_time.cpp`; the files' readings; the Livox
settings and their baselines. Recordings without a floor pattern and without the setting: unchanged, bit for bit.
