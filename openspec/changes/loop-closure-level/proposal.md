## Why

The heights of a long walk are wrong by metres. In the forest the walk's lowest point lies 11.4 m below its start in the
map; the user, who walked it, says roughly 4 m. Nothing showed it before, because both passes of a place lean together and
still agree with each other.

The odometry matches every window to its own map, so a small tilt is handed on and the whole frame slowly leans (forest about
3 degrees, Livox 4 about 1.3, Livox 3 about 0.6). The accelerometer knows the vertical, but the loop closure does not use it,
and where it joins the ends of a leaning walk it bends the middle further down (the odometry alone: 8.0 m).

## What Changes

- The pose graph gets a level term: every segment's vertical, from the accelerometer over 15 s, lies along one common
  direction (`loop_closure_hold_level`, on; `loop_closure_level_sigma_deg`, 4).
- The corrected walk is turned as one piece so that this direction is the map's vertical.
- A walk without a usable loop is levelled too.
- The check for a loop correction that ran away measures what the loops moved, not what the level moved.

## Capabilities

### Modified Capabilities
- `loop-closure`: the walk is held level by gravity.

## Impact

`src/application/loop_level.{h,cpp}` (new), `loop_closure.{h,cpp}`, `close_loops.cpp`, the settings. Every result of the
Livox settings files changes; with the setting off, and in `l2-vertical.toml`, results are bit for bit as before. The odometry
is not touched, so saved snapshots and captures stay usable.
