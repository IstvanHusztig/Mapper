## Why

When the loop closure lays a segment on an earlier one, the fine fit hardly corrects the heading once the place is some
tens of metres from the recording's origin. A room seen twice, 0.4° off, fitted by dMapper (2026-12-24):

| Distance from the origin | Heading error left |
|---|---|
| 0-10 m | 0.01° |
| 30 m | 0.27° |
| 100 m, 300 m | 0.40° (nothing corrected) |

The edge is weighted all the same as if the fit had determined the heading. Found by the review of the fitting code before
the merge of two scans, which would use the same code; the user asked for the fix on 2026-12-24.

## What Changes

- The fit's step is damped as a move of the segment's middle and a turn about it, no longer over the pose's own parameters,
  whose translation is the move of the origin.
- The fitting code moves unchanged from `loop_closure.cpp` to a file of its own, `src/domain/cloud_registration.{h,cpp}`,
  with a test of its own.

## Capabilities

### Modified Capabilities
- `loop-closure`: a registration's result does not depend on the distance from the origin.

## Impact

The loop closure's edges on every recording with loops away from the origin, so its maps and baselines. The odometry and
the settings stay. New baselines only after the user's look at the maps before and after.
