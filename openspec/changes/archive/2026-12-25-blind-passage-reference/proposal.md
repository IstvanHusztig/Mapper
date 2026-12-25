# Proposal

## Why

A blind stretch walked once is the one case dMapper cannot repair afterwards: no surface faces along the passage,
the odometry slides along it, and without a second pass or surfaces seen across the passage from both ends there is
nothing to place it by. A warning while the surveyor is still there costs far less than any fix: place an object
across the passage, stop at both ends, walk it back. dLidar's agent has agreed to build that warning into the
recorder (a recording format 5 events file and a live `blind_start` / `blind_end` event to the phone app, which owns
the wording) and asks dMapper for the exact definition and a Python reference with its expected output on known
recordings, to port to C++ and test against (the user's go, 2026-12-09).

## What Changes

- A new pure-Python tool `tools/blind_passage.py`: reads a recording folder's `lidar*.laz` (the mounted frame, the
  recording's own times), and per window of about 1 s thins the points, estimates surface normals, builds the 3x3
  normal scatter, and writes per window its ratio (smallest / largest eigenvalue), weak axis and counts; hysteresis
  and a persistence time turn the windows into `blind_start` / `blind_end` events. No map, no odometry, no IMU: only
  what the recorder has live.
- An evaluation mode that reads dMapper's own view of the same recording (the blind stretches of the passage stage,
  `passage_stretches.csv`, and the windows' readings in a loop closure capture) and reports how the tool's events
  agree with them in time and in axis.
- The calibration on recording 9, Livox 3 and Livox 4: the parameters swept, the agreement per setting; the
  thresholds chosen by the user; then the reference outputs (per-window table and events) for those three
  recordings, frozen as the hand-over to dLidar's agent with a short definition document.
- Tests on synthetic clouds (a straight tube must be blind with its axis as weak axis; a tube with a wall across it,
  a room, must not; hysteresis and persistence on a planted series).
- Nothing in `src/`, no settings change, no dMapper number changes.

## Capabilities

### New Capabilities
- `blind-passage-reference`: the map-free blind-passage detector as a reference tool: its definition, its outputs,
  its evaluation against dMapper's own blind stretches, and the frozen reference outputs handed to the recorder.

### Modified Capabilities
(none)

## Impact

- New: `tools/blind_passage.py`, `tools/test_blind_passage.py` (or `tests/test_blind_passage.py` as the other tool
  tests), a section in `tools/README.md`, an instrument entry in `checks/instruments.toml`.
- Reads (no changes): `tools/loop_graph.py`'s `read_capture` for the windows' readings; `laspy`/`lazrs`, numpy, scipy
  (already used by the tools).
- Data: the three recordings' folders and their existing stage runs (`experiments\passages\stage_runs\rec9`, `rec3`,
  `rec4`); outputs in `experiments\passages\blind_passage\`.
- Outside the repo: the hand-over to dLidar's agent (definition + reference outputs). dLidar's format 5 and the phone
  protocol are dLidar's own changes.
- Later, not here: the same check in dMapper's recording check (roadmap M6), and dMapper reading the events file.
