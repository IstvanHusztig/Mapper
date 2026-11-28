# Proposal

(Rewritten 2026-11-28: recording 9 is the change's only recording, the user's decision; earlier evidence is withdrawn.)

## Why

After the passage stations put a hand-carried walk right along a narrow passage, its cloud can still fail where the
passage is seen twice: height, across position and the place of step edges differ between the way out and the way
back. The reference recording is `raw data/livox/9`, a narrow underground corridor walked out and back by hand, the
sensor turned and tilted as a person does. Its stations' cloud draws the passes apart in height (18 cm and more) and
its way back's middle stair twice.

dMapper has no stage that fits the visits of a place to one another densely: the loop closure joins segments by single
rigid registrations, and the consistency pass works on chunks of consecutive points. Before such a stage is designed
in C++, a prototype has to show what a joint fit of all visits can and cannot recover from the recorded rays and the
IMU, judged by instruments that do not depend on it.

## What Changes

- New tool `tools/revisit_fit.py` (Python, numpy; no dMapper run), on a run's loop closure capture, the recording's
  cache (points per node) and its IMU file:
  - `check`: for any trajectory, how far surfaces seen at different times lie apart, by direction and by separation,
    with coverage, and for withheld time blocks;
  - `motion`: the trajectory's motion against the accelerometer per window;
  - `fit`: the joint fit. Every visit moves (no reference pass): a 6-DoF correction on knots, fitted to pairs of
    surface patches seen at different times, to the gyro with a drifting bias, to the accelerometer between knots, and
    to the stations as uncertain measurements along the passage; directions the surfaces do not hold keep their prior
    and report a large sigma.
- New tool `tools/along_check.py`: where each 2 s view lies along the weak direction against all other views, with an
  explicit status.
- A free-space measure per place (D22), and the fit limited to a place with everything that saw it (D23), because the
  fit is costly and most of a trajectory will not need it.
- Tests on made-up passages with known errors; entries in `tools/README.md` and `checks/instruments.toml`.
- Not in this change: any C++ or settings change, the production form of the fit, the freeze of the stations' rule
  (`passage-stations-and-standing-hold` task 2.7).

## Capabilities

### New Capabilities

- `revisit-fit`: measuring the agreement between visits of a place for a trajectory, and fitting all visits jointly to
  shared surfaces with inertial and station constraints, as an offline prototype tool.

### Modified Capabilities

None.

## Impact

- New files: `tools/revisit_fit.py`, `tools/along_check.py`, their tests; edits: `tools/README.md`,
  `checks/instruments.toml`; the check register recorded afterwards.
- Branch `narrow-experiment`; nothing to master before the user says so. Experiment outputs in
  `C:\Users\User\Downloads\dLidar\experiments\passages\rec9\` (results in `rec9\results_fit.md`).
- Reads only: recording 9's run (`fine_time\livox9_r100`), its cache and IMU file, the stations' output. No dMapper
  run by the tools, no agent, no Debug build.
