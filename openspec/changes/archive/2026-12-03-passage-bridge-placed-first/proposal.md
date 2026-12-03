# Proposal

## Why

On recording 9 the revisit fit starts a blind stretch of the walk (the stations' bridge, 137.75-153.75 s) up to 1.3 m off
along the passage, and its coarse levels do not repair it: every coarse stage, the accepted one included, leaves the
recess of the return 0.95-1.4 m apart from the way out, and the finest level then creeps it back, or not. The accepted
map got that place right partly by luck (design D34, D35 of `revisit-joint-fit`; Codex's review of 2026-12-02). Reading
the accelerometer at both phases closed the recess from one start (+4 cm after the coarse stage) and not from the other
(-95 cm), so one more piece is missing: the fit defends a start inside the bridge that the stations themselves call
uncertain by 1.3 m.

## What Changes

- The accelerometer is read every half window, with an independent part of each window's error (built on the back-end
  branch `region/back-end/2026-12-02-accel-phase`, not merged): no displacement between two readings stays unseen.
- Where the stations did not place a moment, the start along the passage is believed only as far as the stations state
  it (the existing, unused setting `stay_from_stations`), so the inertial measurements shape a blind stretch before the
  surfaces act on a wrong start.
- A reading after each coarse level of how plausible the motion is (speed, accelerometer mismatch at both phases), so a
  bump is reported where it arises.
- The result is judged from two starts (the accepted inputs and the chain's own), with measures that do not depend on
  `fit_d29`: one run against the accepted map at a fragile place is noise.
- Only if the above does not close the recess from both starts: a placement of the blind stretch by a search over
  offsets along the passage (Codex's first idea), with a held-out check against false matches; competing placements are
  reported, never chosen silently.
- Not in this change: the exact pair derivative (parked: it lets the fit slide in four guard tests), C++, a production
  stage, any recording other than 9.

## Capabilities

### New Capabilities

- `blind-stretch-placement`: how the revisit fit places a stretch of the walk that the stations did not place: what the
  inertial measurements must see, how far the start is believed there, what is reported about the motion's
  plausibility, how the result is judged, and when a search over offsets may move it.

### Modified Capabilities

None. The fit's own capability (`revisit-fit`) is still a delta of the unarchived change `revisit-joint-fit`; this
change does not edit another change's delta. Where it tightens that delta (the accelerometer's windows, the start's
prior), design.md names the requirement, to be reconciled when `revisit-joint-fit` is archived.

## Impact

- `tools/revisit_fit.py`, `tests/test_revisit_fit.py` (the back-end region's): the accelerometer rows, the default of
  `stay_from_stations` or its use by the chain, the per-level reading; two existing tests that describe the old layout
  of the accelerometer windows are rewritten or removed (the user's decision).
- `experiments/passages/chain/scan_chain.py` (outside the repo): the fit's settings for every stage.
- Runs on recording 9: coarse stages of about 40 min each, full chain runs of about 2 h, 7.5 GB.
- Documents: design D36 and the weakness table D34 of `revisit-joint-fit`; the knowledge files of back-end, inertial,
  lidar-matching and noise-budget.
- No change to dMapper's C++ or settings; no number of the golden baselines moves.
