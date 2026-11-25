# Design

## Context

The evidence is in proposal.md; the runs are under
`C:\Users\User\Downloads\dLidar\experiments\consistency\livox4_lever\fine_time\` (`livox6_r100`, `livox6_imu`,
`livox6_imu_nolc`, each with its log and odometry snapshot). What shapes the approach:

- **The recordings.** `raw data/livox/6`: 125.5 s, 500 Hz IMU, rest 0 to 12 s and from about 118 s; the user's account:
  the same corridor as scan 5, out and back, two stops with a turn on the way out, none on the way back. The scans'
  farthest returns: 40.9 m at 12 to 24 s, 25 m at 40 to 52 s, 33 to 39 m at 68 to 76 s, 41 m at 112 to 116 s. In 4 s
  bins the spread of the accelerometer's magnitude is 0.010 g at rest, 0.027 to 0.033 g where the user stood and
  turned, and 0.046 to 0.076 g while walking; the turn rate is 1 deg/s at rest and 12 to 30 deg/s otherwise. So
  standing and walking are told apart in the raw IMU, and the rotation rate tells nothing.
- **What exists in the code.** The rest test `window_rests` (`src/domain/window_steps.cpp`): world-frame acceleration
  under `zero_velocity_acc_threshold_mps2` (0.3) and rotation under `zero_velocity_gyro_threshold_deg_s` (3) through
  the window. A window at rest gets a zero velocity with `imu_zero_velocity_sigma_mps` (0.01), added by
  `add_zero_velocity` in `accelerometer_term.cpp`, its weight from the `WindowNoiseModel`. Every window carries start
  and end velocity unknowns and the acceleration offset. The window problem takes every weight from the noise model;
  terms compute none. The model walker of the tests (`tests/synthetic_inertial.h`, `Gait`: 2 Hz steps, the measured
  dynamics of an earlier Livox recording) gives IMU samples with a known step rate and a known speed.
- **What the research says** (`openspec/changes/narrow-passage-settings/research.md`, section 2): step rate from the
  hand's accelerometer (the strongest spectral peak; a peak under 1.4 Hz is the stride and is doubled), step length
  linear in the rate with constants per person; calibrated 2.5 to 6 % of the distance, an average gain about 10 %,
  uncalibrated about 20 %. It gives a speed, not a direction, nothing while standing, and nothing without a gait.
  One system applies a speed only along the direction the scans do not hold (ALIVE-LIO), with mixed results hand-held.
  No published number for one calibrated person with a step-rate model in a LiDAR-inertial odometry.
- **Rules that apply.** Handheld only; the target is caves, where a person also crawls and climbs. Precision before
  speed. A weight is a claim about an error and comes from the noise model. Off by default, results bit-identical with
  the terms off. Runs and agents only on the user's go. Code on `narrow-experiment`.

## Goals / Non-Goals

**Goals:**
- A standing person does not travel in the odometry, however the sensor is turned.
- A walking person's speed in the odometry is a walker's, also where the scans do not see along the travel.
- Both as terms with stated sigmas, measured on recordings before they are built, and judged by criteria fixed here.
- No effect where neither state is established, and none with the settings off.

**Non-Goals:**
- A right map of this corridor from these two terms alone: the loop closure's false matches are a separate change.
- A direction of travel from the steps.
- Any use of the terms where no gait is found (crawling, climbing): there the state is unknown and nothing is added.

## Decisions

### D1 The gait reading: three states, a state only on positive evidence

One reading per window, computed once per run from the IMU samples and the orientation of `calculate_trajectory`,
before the window loop: `walking` with a step rate, `standing`, or `unknown`.

- **Walking**: the vertical acceleration (specific force along gravity, gravity removed) over a span of a few seconds
  round the window has one clear peak between 1.2 and 2.6 Hz (under 1.4 Hz doubled), and that peak holds through the
  span. The step rate is the peak's frequency.
- **Standing**: no such peak, and the world-frame acceleration, low-passed below the step band, stays under a limit for
  at least a second on both sides of the window. No limit on the rotation rate.
- **Unknown**: everything else, and every window whose span reaches into a change of state.

The limits (peak clearness, the acceleration limit, the span lengths) are not chosen here: the prototype (D5) measures
them on the recordings and freezes them. What is fixed here is the logic: two separate tests, each needing its own
evidence, and unknown as the answer when neither holds.

- *Alternative: standing = no steps found.* Rejected: a person crawling through a squeeze makes no steps and travels.
- *Alternative: widen the rest test's rotation limit.* Rejected: the rest test's zero velocity (0.01 m/s) is a claim
  about a sensor that does not move; a sensor turned on an arm moves at 0.1 to 0.3 m/s. The claim would be false.
- *Alternative: per-window test on the window's own samples.* A window is 0.36 s, shorter than a step; the test needs
  seconds. So it runs on the IMU stream, and the window gets the result.

The reading is stored on the `Window` (state, step rate, the two test values), written to `window_features.csv`, and
kept in the window capture file so that a replay has it (a new capture format; an older capture loads without
readings, and a replay with a term on and no readings exits 1, as the readings rule of the loop closure does).

### D2 Standing hold

In a window whose state is `standing` and which the rest test did not accept:

- **Velocity**: the start and the end velocity are measured as zero with `standing_velocity_sigma_mps`. The sigma is
  the speed of a sensor moved on the arm, measured in the prototype from the standing stretches (expected 0.1 to
  0.3 m/s from an arm of 0.4 m at 15 to 30 deg/s).
- **Place**: the window loop keeps the position of the first node of the first standing window of a stretch (the
  anchor, in `WindowLoopCarry`); every node of every standing window of that stretch is measured at the anchor with
  `standing_reach_sigma_m` (expected 0.3 m: the hand stays within reach). The anchor ends with the stretch.

Both are needed: the velocity alone lets a constant 0.2 m/s pass, 2 m in a 10 s stop; the place alone leaves the
velocity handed to the next window unbounded. The anchor is the position as the odometry had it when the standing
began: the term says "no travel from here on", not where "here" is.

A window at rest keeps the existing zero velocity; if it lies inside a standing stretch it also gets the place term
(a rest is a standing).

- *Alternative: only a looser zero velocity.* See above; kept as the first half.
- *Alternative: remove the travel after the fact (snap the stretch to a point).* Rejected: the map is built window by
  window; the error would be in the map before it is removed.

### D3 Step speed

In a window whose state is `walking`:

- The step model: `speed = rate * (step_length_m + step_length_slope_m_per_hz * (rate - 1.8))`, the two constants
  from the settings (`walker_step_length_m`, `walker_step_length_slope_m_per_hz`). Defaults from the prototype's fit
  on the recordings that exist (one walker); the tool refits them for another walker from any result where the scans
  hold the travel.
- The term: one residual per window, `|horizontal travel of the window| - speed * duration`, with sigma
  `sqrt((step_speed_relative_sigma * speed)^2 + standing_velocity_sigma_mps^2) * duration`. The relative sigma is the
  measured error of the step model (D5), the second part the arm's motion, as in D2.
- The direction is not measured: the residual is on the length of the travel, linearised along the travel of the
  current iterate (along the previous window's travel while the iterate's is under a millimetre; no term in that
  iteration if neither exists).
- No term in a standing, resting or unknown window.

The term is in every walking window, not only in blind ones, with its honest sigma: where the scans hold the travel to
centimetres, a term of some centimetres per window adds almost nothing; where they hold nothing, it is what holds.
That is how every other weight of the window is treated, and it needs no switch that could flip.

- *Alternative: only along the weak axis, only when degeneracy is detected (ALIVE-LIO).* Kept as the fallback if the
  rooms of the earlier recordings move by more than their own run-to-run spread with the term on (criterion E5).
- *Alternative: a speed limit only (no window above 2.5 m/s).* It would stop the 4 m/s, not the swinging at walking
  speed of the shipped run, and not a corridor that comes out too short.
- *Alternative: the step length as a carried state, corrected where the scans see.* The better end state; left out
  now because a stretch with a wrong odometry would teach it a wrong length, and that guard needs its own design.
- *Alternative: a learned speed.* Hours of data from this device and carry, a runtime, and failure outside its
  training set that is not announced (research 2.2).

What the term cannot know: which way (a wrong sign at a restart after a stop stays possible; the accelerometer's first
second and the scans across the passage must give it), stairs and slopes (shorter steps; the prototype reports its
error per stretch so that this is seen), a walk with the sensor swung through the step band.

### D4 The weights and the settings

All in `[imu_translation]`, all outside the results when off:

| Setting | Default | Meaning |
|---|---|---|
| `use_standing_hold` | false | D2 |
| `use_step_speed` | false | D3 |
| `standing_velocity_sigma_mps` | from D5 | the arm's motion |
| `standing_reach_sigma_m` | from D5 | the hand stays within reach |
| `walker_step_length_m`, `walker_step_length_slope_m_per_hz` | from D5 | the step model |
| `step_speed_relative_sigma` | from D5 | the step model's error |

The detector's limits are constants of `src/domain/gait.h` with the rule file as their source, not settings: they
describe how a person's steps look, not a sensor. The weights are built in `build_window_noise_model` and logged in the
`noise budget` and `window noise` lines; the per-term table gets the two terms as rows. The new settings enter the
settings hash with `added_later` defaults.

### D5 Prototype first (no dMapper run)

`tools/gait.py` on the raw IMU file of a recording (pure Python with numpy, like the other tools):

1. **Detection** on scans 5 and 6 and on the two earlier Livox recordings: the state per 0.36 s, the step rate, the
   two test values. Checked against what is known without dMapper: the rests at both ends; in scan 6 the three
   stretches where the scans reach far (the two stops and the turn at the far end) and the user's account of them;
   the walk back of scan 6 as one unbroken walking stretch; the number of steps out against back in scan 5.
2. **The step model** on the two earlier Livox recordings, from their existing results: the windows where the scans
   hold the travel (information ratio above the weak limit) give speed against step rate; the fit gives the two
   constants, the residuals give `step_speed_relative_sigma`, per recording and per stretch (stairs apart).
3. **A known answer**: the step model summed over scan 6's walk back against the corridor's length as the scans give
   it (the far wall seen from the start, the start-end wall seen from the turning point); the same for the way out,
   the stops left out. Reported as metres and per cent, with what the scans' numbers leave open.
4. **The arm's motion**: in the standing stretches, the sensor's speed bound from the rotation rate and an arm of
   0.4 m, and the low-passed acceleration's size, for the two sigmas of D2.

The results go to the user with the proposed limits; on the user's go they are frozen in
`experiments/passages/gait/RULE.md` before any C++ is written. If the detector cannot tell the stops of scan 6 from
its walking, or the step model's error on the earlier recordings is above 15 %, the change stops here with that
finding.

### D6 Criteria for the corridor runs (fixed here)

On scan 6, the odometry alone (loop closure off), position along the corridor's direction as in the readings above:

- **E1 standing**: through each standing stretch of the gait reading the position along the corridor changes by less
  than 0.5 m. Today: 12.7 m (`livox6_imu`), 5.6 m (`livox6_r100`) over the second stop.
- **E2 speed**: no window above 2.5 m/s. Today: 72 (`livox6_imu`).
- **E3 one way out, one way back**: the position along the corridor rises to one turning point and falls from it, with
  no reversal of more than 1 m elsewhere. Today: several of 5 to 13 m.
- **E4 closure and length**: the end within 3 m of the start (today 31.3 m and 6.8 m), and the turning point's
  distance within the step model's stated error of the corridor's length from D5.3.
- **E5 rooms are not harmed**: the two earlier Livox recordings with both terms on against their shipped results:
  the largest position difference and where, by `tools/trajectory_seams.py`, and the run check of each. A reading,
  with the user's look at the clouds; no pass limit is claimed, because their run-to-run spread is not measured.
- Each term alone and both together are run, so that what each does is seen. Scan 5 once with both, as a second case
  without stops.

None of this is accuracy of the map; E4's length rests on the scans' farthest returns. The user's look at the clouds
is the verdict. The final map (loop closure on) is reported beside it and is not expected to be right before the
loop closure change.

## Risks / Trade-offs

- [The detector calls a crawl or a climb standing] → standing needs low acceleration for seconds, not the absence of
  steps; tests with a model motion that travels without steps; unknown is the default.
- [A wrong step length for another walker or on stairs] → the sigma is the measured error; the tool refits the
  constants; the error per stretch is reported; a carried step length is the named follow-up.
- [The step term pulls a well-held window] → E5; the fallback of D3 (weak axis only).
- [The anchor fixes a wrong place] → it fixes no place, only the travel during the stop.
- [The sign of the travel after a stop] → named in D3; E3 shows it if it happens.
- [One walker, one corridor, one day] → said in the rule file and the settings' comments; off by default.
- [A new capture format] → older captures load; a term switched on without readings is refused, not skipped.

## Open Questions

- Answered (the user, 2026-11-25): the turn in scans 5 and 6 was about 2 m before the far wall. With the far wall
  40.9 m from the start by the scans, the turning point is about 39 m from the start; E4's length is that, with the
  2 m as the user's estimate.
- Whether the step rate survives a sweeping carry ("painting the walls"): a recording of that would show it; not
  needed for this change.
