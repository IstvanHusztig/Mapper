# Proposal

## Why

After the passage stations put recording 6's travel right along the corridor, its cloud still fails at the three
stairs (the user's cross-section, 2026-11-26): height, across position and the place of the step edges differ between
the way out and the way back. My offline correction (`experiments/passages/stations/height6/`) made the long stretches
"a lot better" (the user) but the review (`experiments/passages/codex_height_review_answer.md`) showed it is wrong in
kind: it holds the whole way out as the reference (withheld views of the middle stair then miss the fitted floor by
26.8 cm), reduces the ground to one median per place (two layers turn into a fictitious 30 cm correction), reads a
displaced step edge as a 4-8 degree tilt, and places step edges by one marginal match. None of that carries to a cave
floor with rocks and debris. There is also no instrument that measures how well two visits of a place agree for a given
trajectory without a reference pass, so a false "4 cm" claim went through.

dMapper has no stage that fits two visits of a place to one another densely: the loop closure joins segments by single
rigid registrations, and the consistency pass works on chunks of consecutive points, each with its own map. Before a
second odometry pass with the stations as a prior is designed in C++, a prototype has to show what a joint fit of both
visits can and cannot recover from the recorded rays and the IMU.

## What Changes

- New tool `tools/revisit_fit.py` (Python, numpy; no dMapper run) with two commands, on a run's loop closure capture,
  the recording's cache (points per node) and the recording's IMU file:
  - `check`: the yardstick. For any trajectory of the recording (the run's, the stations', a fitted one): how far
    surfaces seen at different times lie apart, by direction (vertical, sideways, along the travel) and by separation
    (same pass, another visit), with coverage, and for withheld time blocks against everything else.
  - `fit`: the joint fit. Every visit moves (no reference pass): a 6-DoF correction of the trajectory on knots, fitted
    to pairs of small oriented surface patches seen at different times (layers kept apart, evidence capped per patch
    and visit), to the gyro between knots, to gravity at still moments, and to the stations as uncertain measurements
    along the passage; directions the surfaces do not hold keep their prior and report a large sigma.
- Tests `tests/test_revisit_fit.py` on made-up passages with known pose errors (stepped and rough ground, two layers, a
  featureless tube, a long dwell), an entry in `tools/README.md` and a section in `checks/instruments.toml`.
- The experiment on recording 6, criteria fixed before any fit (design D8): first the middle stair with stop 2
  (the strongest withheld failure), then the whole stretch, each with the user's look; a stop rule if the piece fails.
- Added 2026-11-28 (design D21 to D25): recording 9, the same corridor walked as a person walks it, is the reference
  (the user's decision), and recording 6 a second check. The tool gains a measure of free-space contradictions per
  place for any trajectory (where the map puts surfaces into space another view saw through: the case the agreement
  measures cannot see), and the fit can be limited to a place with everything that saw it, joined to the trajectory
  around it, because the fit is costly and most of a trajectory will not need it.
- Added 2026-11-28 after task 2.23's stop (design D26): on recording 9's way back one view lies 3.4 m off along the
  corridor, unseen by the measures of agreement; the stations had refused its join because a side opening's wall
  counted as hiding the far faces. The stations' "hidden" rule is corrected (in `passage-stations-and-standing-hold`),
  the stations and the fit report what they did not place or capture, and a measure of the position along per view
  with explicit statuses joins the tool.
- Not in this change: any C++ or settings change, the second odometry pass, the freeze of the stations' rule
  (`passage-stations-and-standing-hold` task 2.7). `height6.py` stays in the experiment folder as the record and is
  not developed further.

## Capabilities

### New Capabilities

- `revisit-fit`: measuring the agreement between visits of a place for a trajectory, and fitting all visits jointly to
  shared surfaces with inertial and station constraints, as an offline prototype tool.

### Modified Capabilities

None.

## Impact

- New files: `tools/revisit_fit.py`, `tests/test_revisit_fit.py`; edits: `tools/README.md`,
  `checks/instruments.toml`; the check register recorded afterwards (additions only).
- Branch `narrow-experiment`; nothing to master before the user says so. Experiment outputs in
  `C:\Users\User\Downloads\dLidar\experiments\passages\revisit_fit\`.
- Reads only: the captures of existing runs (`livox6_r100`, `livox9_r100`), recording caches, IMU files, the stations'
  output of `tools/passage_stations.py`. No dMapper run by the tool, no agent, no Debug build. (Recording 9's run and
  stations were made once, on the user's go, on 2026-11-28; outputs in `experiments\passages\rec9\` and
  `stations\rec9\`.)
