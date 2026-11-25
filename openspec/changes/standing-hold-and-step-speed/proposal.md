# Proposal

## Why

Two recordings of one corridor (`raw data/livox/5` and `6`, 2026-11-25, held by hand, out and back, about 41 m from the
start to the far wall by the scans' farthest returns) come out of dMapper unusable. The scans see nothing along the
corridor except during a stop with a turn, so the travel rests on the inertial terms. Scan 6, where the user stopped and
turned twice on the way out, shows what those terms do, in the odometry before any loop closure:

- **While the user stands and turns the sensor, the odometry travels.** With the weights moved toward the IMU
  (`livox6_imu`), the position along the corridor goes from 13.8 m at 40 s to 1.1 m at 55 s; the user stood from about
  40 to 48 s. With the shipped settings (`livox6_r100`) it goes 6.8, 4.6, 1.2 m over the same time. The rest test
  refuses such a window (it wants a rotation rate under 3 deg/s; the turn is 15 to 30 deg/s), so nothing says "no travel".
- **Afterwards the carried speed is not a walker's.** `livox6_imu`: 2.4 to 4.7 m/s for 25 s (72 windows above 2.5 m/s),
  74 m at the turning point for a corridor of about 41 m, and the end 31 m from the start. `livox6_r100`: forward and
  back by metres the whole way, ending 6.8 m behind the start.
- **It is not the heading**: no window bends against the gyro (largest 0.1 deg). **It is not only the loop closure**:
  with it off the map is almost the same (the user's look, `livox6_imu_nolc`).

The sensor is always carried by a person. A person who stands does not travel, and a person who walks does so at step
rate times step length. Neither fact is in the odometry today. The research of `narrow-passage-settings`
(`research.md` sections 2 and 7) found that every published system that holds the travel in such a passage adds a
second source of speed, and that a speed from the steps is the cheapest one (2.5 to 6 % of the distance when
calibrated for the person, about 20 % uncalibrated; hand-held, flat ground).

## What Changes

- **A gait reading per window, from the IMU alone**: walking (with its step rate), standing (the body does not travel;
  the sensor may turn and move on the arm), or unknown (neither is established: crawling, climbing, a carry the test
  does not know). Only an established state switches a term on.
- **Standing hold** (`[imu_translation] use_standing_hold`, off by default): in a standing window that the rest test
  refused, the velocity is measured as zero with the arm's motion as its sigma, and the nodes stay within reach of the
  place where the standing began. The rest test and its tight zero velocity are unchanged.
- **Step speed** (`[imu_translation] use_step_speed`, off by default): in a walking window the horizontal travel is
  measured as step rate times step length times the window's duration, with a sigma from the measured error of the
  step model. It measures how far, not which way. The step length comes from the settings, calibrated for the walker
  by a tool from results where the scans hold the travel; no network, no training set.
- **A prototype before any C++**: the detector and both readings in Python on the raw IMU files of the recordings
  that exist, with the thresholds, the step model and its error measured there and frozen in a rule file. The criteria
  for the corridor runs are fixed in the design before a run is made.
- **Every window's gait reading and both terms' residuals are columns of `window_features.csv`**, for the planned
  learned tuner.
- All code on the branch `narrow-experiment` (the user, 2026-11-25); master and the shipped settings files do not
  change in this change. Whether the terms are switched on in `settings/livox-vertical.toml` is the user's decision
  on the numbers and the clouds, in a later commit.

**Not in this change:** the loop closure's false matches in a corridor that looks the same everywhere (a change of its
own: loop edges without information along a passage the scans did not see along); a step length carried and corrected
during the run; a learned speed; how the recording is made.

## Capabilities

### New Capabilities

### Modified Capabilities
- `lidar-odometry-motion-model`: a window has a gait reading; a standing window is held in place; a walking window's
  travel is measured from the steps. Both terms off by default, results unchanged with them off.

## Impact

- New: `tools/gait.py` with tests (prototype, calibration, readings); `src/domain/gait.{h,cpp}`; two terms next to the
  accelerometer term (`src/domain/accelerometer_term.cpp`), their weights in `WindowNoiseModel`, the gait reading on
  `Window` and in the window capture file (a new format; older captures load without it), settings in `toml_io` and
  the golden TOMLs, columns in `window_features.csv`; tests in `tests/` (gait detection on the model walker, each term
  on its own, the off case).
- Regions: inertial (the terms, the detector), noise-budget (the weights), verification (tests, the tool), the
  orchestrator (settings, capture file, docs, register).
- Runs, all on the user's go at each stage: none for the prototype (raw IMU files and existing results only); then
  about 8 minutes per corridor run (three to five of them) and, as the check that rooms are not harmed, one run each
  of the two earlier Livox recordings (20 and 35 minutes).
- The settings hash: two new settings with `added_later` defaults, so existing snapshots and captures stay valid with
  the terms off.
