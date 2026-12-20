# Proposal

## Why

Where a hand-held walk passes a section in which no surface faces along the path, nothing in a window measures the pace.
On the forest recording's start section (tracker R73; flat ground only until the first trees at about 75 s) the per-term
table of the replays of 2026-12-20 shows it: with the shipped thresholds of the degeneracy projection the velocity prior,
which is the previous window's speed and not a measurement, holds 60-83 % of the stretch along travel, the accelerometer
0, the LiDAR's remainder the rest. The speed rises to 1.75 m/s by 29-31 s, loses about 1 m/s between 32 and 42 s and
stays at 0.2-0.3 m/s until the trees; the section comes out 42 m long where the steps give 51 m (48-53). Tiny changes
decide which way it goes (the run of 2026-12-15: 62 m; damping 5.0 against 5.5: ends 9.9 m apart). No threshold tried is
right everywhere: at 0.005 / 0.01 and switched off the speed swings between 0.25 and 4.5 m/s and the section is 77-120 m
long. One such minute spoilt the whole map: the loop closure's result was discarded as implausible, and the floor is
doubled.

The same recording holds a measurement of the pace that is not used: the steps. The step rate is read from the
accelerometer alone (`tools/gait.py`), and the length of a step can be calibrated on the parts of the same walk where the
scans do hold the travel (0.654 m here; blocks of 10 s: 0.61-0.69). It is the only reading of the distance in such a
section when it is walked once; the passage fit needs a second pass.

## What Changes

- A **step model per recording**: the walk's step rate per window from the IMU, and the step length as a function of the
  rate, calibrated on the windows of the same run whose readings say the scans hold the travel. A recording without
  enough such walking has no model, and nothing below is done.
- A **pace term** in the windows of a weak section that are walked: the window's travelled distance against step rate ×
  step length × duration, with a sigma taken from the calibration's own scatter. Windows the detector calls standing or
  unknown get no term.
- **A second round of the odometry from the first such window on**: the model can only be calibrated after the scans
  have held the travel somewhere, and a weak section may come first (the forest's does). The first round runs as today;
  the windows from the first weak walked section to the end are then solved again, with the term, from the state the
  first round's record rebuilds. A walk without a weak walked section is not solved again and gives today's result bit
  for bit.
- One setting group `[pace_from_steps]`, **off by default**, inside the odometry settings hash. Refused before the run
  without `imu_always_on`.
- Reported: the step model with its scatter, the sections and windows the term was used in, per window the term's row in
  the per-term table (a new source `pace`), and in the results JSON the distance of each such section against the steps.
- First a **Python measurement** that decides whether to build it at all: how well step rate × step length gives the
  distance on walked sections that the scans hold, on every Livox recording at hand, calibrated on the other parts of
  the same recording.

Not in this change: the first seconds after the sensor is picked up (the detector says unknown there; recorded in R73
as its own question), the degeneracy projection and its thresholds, the in-plane part of the NDT term, the loop
closure's uncertainty for such a section, any use of the steps for the direction of travel, a sensor not carried by a
walking person.

## Capabilities

### New Capabilities

- `pace-from-steps`: the step model of a recording, the pace term in the walked windows of a weak section, the second
  round, the setting and its refusals, and what is reported.

### Modified Capabilities

- `processing-pipeline`: the odometry stage may solve the windows from a named window to the end a second time.

## Impact

- Code: `src/domain` (the step reading and the step model, ported from `tools/gait.py`; the pace term beside the
  accelerometer's terms; its weight in `WindowNoiseModel`; the per-term table's new source), `src/application` (the
  window loop's second round through `rebuild_window_loop`; `settings_refusals`; `setting_reach`), `src/infrastructure`
  (TOML keys, the results JSON, the window record's and the per-term CSV's new columns). Regions: inertial (the term),
  noise-budget (its sigma), front-end (the loop), verification (the checks).
- Results: none with the setting off. With it on, a recording with a weak walked section changes from that section on;
  the odometry of such a recording takes up to twice as long.
- Formats: the window record gets the term's columns (a new schema that still reads the old one); the odometry snapshot
  and the window capture hold the second round's result, as they hold the first's today.
- Baselines: none while it is off. Switching it on in a settings file is the user's decision on the measured numbers
  and brings new baselines for the recordings it changes.
- Tools: `tools/gait.py` gets the measurement of the step model against the scans (`check`), with tests.
