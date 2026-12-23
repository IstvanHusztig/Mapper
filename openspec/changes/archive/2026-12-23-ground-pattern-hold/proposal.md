# Proposal

## Why

Where no surface faces along the path (flat ground, a smooth passage), nothing in a window measures how far the sensor
moved: on the forest recording's start section the velocity prior, a memory and not a measurement, holds 60-83 % of the
stretch along travel, and the section comes out 42 m, 62 m or 77-120 m long depending on changes that mean nothing
(tracker R73; the steps give 48-53 m). The loop closure's result was then discarded and the floor is doubled.

The same points carry a measurement that is not used: the reflectivity of the surface the sensor moves along. A quick
Python look on 2026-12-20 (`experiments/odometry_check/stop_rule/forest/reflectivity_pattern/`): the ground points of
0.4 s as a picture of 10 cm cells, each picture with its local mean removed, matched against the picture one second
later.

- Known answer (84-128 s, the trees hold the path): zero shift within 10 cm in 40 of 44 pairs; a planted 0.5 m found in
  28 of 35.
- The weak section, two results that disagree by up to 10 m per 10 s (the run of 2026-12-15 and today's), corrected by
  the pattern's shift: 11.3 / 11.0 m (30-40 s), 8.9 / 7.5, 11.1 / 10.1, 10.0 / 10.5, 10.4 / 10.4; the steps 10.1, 6.0
  (walking 57 % of the time), 10.6, 10.3. Neither the steps nor the other result went into it.

## What Changes

- A **pattern measurement per window**: the window's floor points as a reflectivity picture, matched against the picture
  of the windows just before it; the result is a horizontal shift of the window against the recent map, or "no clear
  answer".
- A **term** that holds the window's middle node at the place the measurement gives, weighted from the measurement's own
  scatter. One measurement per window, taken at the guess; no new unknown.
- The measurement is also a **reading of every window** (pattern shift at the result, peak, clear or not), written to the
  window record and the per-term table, whether or not the term is used: an independent check of the path that the
  report can turn into a place to check.
- One setting group `[ground_pattern]`, **off by default**, inside the odometry settings hash.
- First on the forest recording, then a measurement on a passage recording that decides how general it is.

Not in this change: surfaces other than the floor below the sensor (walls and ceiling of a passage carry the same kind
of pattern; a later step once this one is judged), the loop closure's use of the pattern between two visits, the steps
(`pace-from-steps`, on hold: it stays the independent check).

## Capabilities

### New Capabilities

- `ground-pattern-hold`: the pattern measurement, its term, its reading, the setting and what is reported.

### Modified Capabilities

(none)

## Impact

- Code: `src/domain` (the picture, the match, the term beside the origin fix, its target and weight in
  `WindowNoiseModel`, the per-term table's source `ground_pattern`), `src/application` (the window loop: the recent
  windows' floor points in `WindowLoopCarry`, the measurement in `prepare_window`, the reference filled in
  `finish_window` and in `rebuild_window_loop`), `src/infrastructure` (TOML keys, the record's and the feature table's
  columns). Regions: lidar-matching (the measurement), noise-budget (its sigma), front-end (the loop).
- Results: none with the setting off. With it on every window with a clear answer changes a little, a weak section a
  lot.
- Cost: one match per window, about 1e7 additions (some milliseconds against a window's solve of some hundred); the
  recent windows' floor points in memory (about 20 000 points per window, eight windows).
- Formats: the window record gets the reading's columns (a new schema that reads the old); a window capture made with
  the setting on does not hold the reference picture and is refused by `--replay` (the record's `--replay-from`
  rebuilds it).
