# Proposal

## Why

The user's street sign in the forest stands in the map two or three times. The user stopped there and turned on the spot.
For 2 s (113.8-115.8 s) nothing the scanner saw above the ground had been seen just before; the accelerometer carried
the path alone and it slipped by 0.5 m. After the turn the scans see the old surroundings again and fit them clearly
better 0.5 m away, but nothing in the odometry asks: it goes on from the slipped place and everything is drawn twice.
The version with the floor pattern slips there too (0.55 m), so this is no fault of the surface pattern.

Less trust in the carried speed everywhere was tried and fails: the forest's 30-82 s shrink from 51.7 to 43.6 m.

## What Changes

- After a short section in which the scans held nothing, the first windows that see enough again are compared with the
  surroundings from just before the section. If they fit clearly better at one other place, the path is moved there.
- The move is spread over the section without hold, so that no step appears in the path.
- Everywhere else nothing is computed and nothing changes, bit for bit.
- One setting group `[place_after_lost_hold]`, **on** in the Livox settings (the user, 2026-12-22), inside the odometry
  settings hash; the key is there to change it for a recording.

Not in this change: why the accelerometer slips in the turn; long sections without anything to compare (the forest's
30-82 s: the surface pattern's task); the fine-time step's rule (its own change).

## Capabilities

### New Capabilities

- `place-after-lost-hold`: finding the place again after a short section without hold.

## Impact

`src/domain` (the comparison), `src/application` (a step in `prepare_window`, the kept points in the window loop's carry),
settings, window capture and record (the carry grows), a test file, a Python reference in `tools/`.
