# Design

## Context

What was measured on 2026-12-20 on the forest recording's windows 60-230 (22-82 s), by replay from the run's record
(`experiments/odometry_check/stop_rule/forest/`; tables `forest_evidence.txt` to be copied there, task 1.1):

| | 30-40 s | 40-50 s | 50-60 s | 60-70 s | 70-82 s | 22.5-82 s |
|---|---|---|---|---|---|---|
| steps counted × 0.654 m | 10.1 | 6.0 | 10.6 | 10.3 | 12.3 | 50.8 (48-53) |
| shipped thresholds, stop rule on | 11.6 | 4.8 | 2.8 | 3.1 | 11.9 | 41.9 |
| the same, damping 5.5 | 13.8 | 5.2 | 2.4 | 1.9 | 10.8 | 41.7 |
| stop rule off | 19.6 | 13.3 | 9.5 | 9.1 | 11.9 | 71.2 |
| thresholds 0.005 / 0.01 | 8.0 | 13.2 | 22.1 | 11.7 | 27.1 | 88.5 |
| projection off | 8.2 | 17.1 | 23.4 | 29.5 | 24.0 | 108.9 |

- Shipped thresholds, 22-72 s: velocity prior 60-83 % of the weight on stretch along travel (median per 10 s),
  accelerometer 0, the two NDT grids 17-40 %. From 72 s (information ratio 0.048): NDT 82 %.
- Without the projection the NDT's weight on that motion is 83 % in-plane part and 16 % normal part (the rows
  `ndt_in_plane` / `ndt_normal`); the same split as on Livox 4's passage (`docs/regions/lidar-matching.md`, 2026-11-18),
  where removing the in-plane part let the inertial carry run away. That the swings come from the in-plane part is
  inferred here, measured there.
- The detector (`tools/gait.py detect`): standing to 24.3 s, unknown 24.7-31.2 s (the sensor is picked up and turned at
  about 40 deg/s; the user: walking or a few steps), walking from 31.5 s at 1.58 Hz.
- The raw recording: until about 75 s fewer than 60 of 90 000 points per second lie more than 0.3 m above the sensor's
  height within 25 m; at 90 s 4400, at 120 s 52 000.

Constraints: the sensor is always carried by a walking person; no cave or site is typical, so nothing may depend on a
section's length or shape; a weight is a claim about an error; off by default and bit-identical when off; precision
before speed; no fix for one sensor unit or one recording.

The earlier gait work (`passage-stations-and-standing-hold`, archived 2026-12-08) built the detector and a standing
hold; the hold was removed, the C++ reading with it (R37), and that change named "any use of the step rate in a term" a
non-goal of its own scope. Nothing in the regions' "Ideas rejected" tried it.

## Goals / Non-Goals

**Goals:**
- In a weak section walked once, the distance along the path comes from a measurement, with a stated uncertainty.
- The result there no longer depends on changes that mean nothing (damping, the stop rule).
- A recording without such a section is untouched, bit for bit.
- The decision to build it rests on a measurement of the step model against the scans, made first.

**Non-Goals:**
- The first seconds after the pick-up, the projection's thresholds, the in-plane part, the loop closure's sigma for the
  section, the direction of travel from the steps, a sensor on a vehicle or a pole.
- Replacing the passage fit: a section passed twice is still the fit's.

## Decisions

### D1 Measure the step model first, in Python, on sections the scans hold

Before any C++: `tools/gait.py check <recording>::<result>` takes every walked stretch of at least 10 s whose windows'
readings say the scans hold the travel (information ratio at least 0.45, the limit `calibrate` uses), calibrates the
model on all the *other* such stretches of the recording, and gives per stretch the distance from the steps against the
distance from the poses: relative error per stretch, per window, and its correlation from window to window. On the
forest, Livox 3, Livox 4 and recording 9 (existing results; no run).

Why first: the term is worth building only if this error is clearly smaller than what the section does today (the
forest: 42-71 m for 51, so about 20-40 %). **Gate G1 (frozen now): median relative error per stretch at most 5 %, 95th
percentile at most 10 %, on every recording with at least five stretches.** Missed: the change stops and the numbers go
to the user.

Alternative considered: a fixed step length as a setting. Rejected: it is a property of the person and the ground, not
of the sensor, and the walk itself gives it.

### D2 The step model

`speed = rate × (L0 + slope × (rate − 1.8 Hz))`, least squares on the calibration windows, as `tools/gait.py` has it;
the slope is dropped (constant step length) when the rates of the calibration span less than 0.2 Hz. No model, and no
term, with fewer than 60 s of calibration walking; the log says so. The model carries its scatter: the relative
standard deviation per window and per stretch from D1's own leave-one-out, measured on this recording.

### D3 The term

For a window that is walked (the detector's state at each of its node times is walking) and lies in a weak section
(D4): residual `|Δp_h| − speed × T`, with `Δp_h` the horizontal part of last node minus first node, `T` the window's
duration, `speed` from the model at the window's mean step rate. Its Jacobian acts on the first and last node's
positions along `Δp_h / |Δp_h|` at the current linearization; with `|Δp_h|` under 1 cm the direction is the carried
start velocity's horizontal part, and without one the term is left out of that iteration.

Why the distance of the window and not the velocity unknowns: the steps say how far, the window's poses are what the
map is built from, and the term then needs no accelerometer unknown. Why the magnitude and not a component along the
weak axis: the steps know no direction; where the scans hold the other directions the magnitude acts along the weak one
by itself.

Sigma: `scatter_window × speed × T`, the per-window scatter of D2, which contains the speed's swing inside a step (a
window of 0.36 s is shorter than a step) and the hand's motion. The errors of neighbouring windows are correlated (a
step length that is 3 % long is long in every window); D1 measures that correlation, and the sigma is inflated by
`sqrt(1 + 2 Σ ρ_k)` so that the section's summed claim equals the per-stretch scatter. The weight is computed in
`build_window_noise_model` like every other; the term computes none.

### D4 Where: the walked windows of the first round's weak runs

A weak section is a weak run of the readings rule (the definition the loop closure already uses for
`loop_closure_odometry_from_readings`: consecutive windows with an information ratio below
`loop_closure_odometry_weak_ratio`, not at rest, their weak axes agreeing), taken from the first round's readings, with
that rule's own function. No new threshold. On the forest that is 22-72 s (ratios 0.009-0.028).

Alternative considered: the term in every walked window, left to its weight. Its weight would be about 1e3 against the
NDT's 5e5 where the scans hold the travel, so it would change little, but it would change every result a little, the
calibration would feed on its own term, and "no weak section: bit-identical" would be lost. Rejected for now; D1's
numbers can reopen it.

### D5 Two rounds

Round one is today's odometry. Then: step model from its windows (D2); weak walked sections (D4); none or no model: the
result is round one's, nothing more happens. Otherwise the window loop's state before the first such window is rebuilt
from round one's poses (`rebuild_window_loop`, as `--replay-from` does, in memory) and the windows from there to the
end are solved again, with the term in the windows D4 names. The second round's windows replace the first's; the weak
sections and the model are not determined again.

Why not one round with a model that learns as it goes: the forest's weak section comes before any walking the scans
hold, and a model from the end of a walk is better than one from its first minute. Why from the first such window to
the end and not only the section: the map and every later window were built on the section's poses.

Cost: up to one more odometry (forest: about 7 of 43 min). The time limit per window applies in both rounds; a
recording's result with the setting on is as reproducible as today's.

### D6 Setting, refusals, formats

`[pace_from_steps] use_pace_from_steps = false`, inside the odometry settings hash. Refused before the run without
`imu_always_on` (the carried velocity gives D3's fallback direction, and the weak runs are those of the readings).
The detector's constants are not settings; they are frozen in the code with `tools/gait.py`'s, and a test compares the
two on a recorded IMU file.

Replays: `--replay` and `--replay-from` with the record's own settings reproduce a window of the second round bit for
bit; for that the window record stores per window whether it had the term, its speed and its sigma (a new record schema
that still reads the old), and the run manifest the step model. `--term-scale pace=<k>` scales it; `setting_reach`
lists the key as not replayable (it changes which windows exist in which round).

### D7 How it is judged (frozen before any run with the term)

The steps cannot be the judge of a term made from the steps. Independent evidence, in this order:

1. **Planted weak section (known answer):** a walked stretch the scans hold, replayed with the NDT's weight along
   travel removed (a `--term-scale` of both grids on the stretch motion is not available, so: the projection forced on
   for those windows, a replay-only option of this change) and the model calibrated without that stretch. The distance
   against the unforced replay's. Limit: within G1's 10 %, on three stretches of the forest and two of another
   recording.
2. **Noise floor:** the forest's windows 60-230 with damping 5.0 and 5.5, stop rule on and off: ends at most 2 m apart
   (today 9.9 m and 49 m).
3. **The whole forest recording:** start-to-end distance before the loop closure (the walk returns to its start), the
   loop closure's result accepted or discarded, and the two places the user marked (the margins at 0:29, the doubled
   floor at 9:55) for the user's look.
4. **The other recordings with a weak walked section** (Livox 4's passage, about 10 m true in 100-110 s, 6.04 m today;
   recording 9): numbers before and after; they must not get worse by `tools/wall_pairs.py` on their frozen sets.
5. **Untouched:** recording 44, 44_short and any recording without a weak walked section: IDENTICAL.

The numbers go to the user; switching the setting on in a settings file is their decision.

## Risks / Trade-offs

- [The step length differs on other ground: slope, mud, a crawl, steps over rocks] → the model is calibrated per
  recording and only used where the detector says walking; a section whose step rate lies outside the calibration's
  range gets no term and is named. Uphill against flat inside one recording is not covered: D1 reports the stretches'
  spread, and that spread is the sigma.
- [The detector calls something walking that is not: the sensor shaken in the hand, a vehicle] → handheld only; the
  detector asks for a clear peak in the step band and a minimum of vertical motion. D1 counts how often a "walking"
  window of a held stretch stands still by the scans.
- [The term fights a LiDAR that is only partly blind] → inside a weak run the projection has already removed the
  LiDAR along the weak axis; D7.1 measures what is left.
- [Twice the odometry time] → only for recordings with a weak walked section; reported in the stage durations.
- [The first round's weak runs depend on the machine's load through the time limit] → the same is true of every result
  today; the setting adds no new dependence, and the checks run sequentially.
- [The section still starts wrong: the speed at 25-31 s] → not cured here; the term starts at the first walked window
  (31.5 s on the forest). Whether the wrong speed it starts from is pulled back within a few windows is read in D7.2.

## Migration Plan

Off by default; nothing changes for any user until a settings file switches it on. The second round and the term are
removed again, not left switched off, if D7 fails (no dead code).

## Open Questions

- Should the loop closure's uncertainty for a weak run that had the term shrink to the model's claim? Left as it is
  (wide) here.
- Is a walk that never has 60 s of held walking (a cave passage from the first step) worth a fallback model from
  another recording of the same person? Not built; such a run reports "no step model".
- Can the same model serve as the run check of roadmap I13 item (2) (distance against steps as a reading of every
  run)? The Python `check` of D1 is most of it.
