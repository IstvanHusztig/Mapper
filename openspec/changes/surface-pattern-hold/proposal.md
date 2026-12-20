# Proposal

## Why

The floor version (`ground-pattern-hold`) holds a window by the reflectivity pattern of the floor below the sensor. It
made the forest's weak section 50 m long where the steps give 49, and two variants that ended 49 m apart end 0.8 m
apart. It has three limits:

- **Only the floor, only horizontally.** Walls, a ceiling, trunks and rock carry the same kind of pattern. Up and down
  is not measured at all.
- **A yes/no answer.** A match is "clear" or it is nothing, and a clear one always has sigma 4 cm. Yes/no limits that
  flip are what moved the forest's end by 49 m (tracker R73).
- **It barely moves a window.** Read from the logs of its own replays (2026-12-20): after the solve the pattern still
  reads a median 96 % of the shift it read at the guess (101 windows with a shift above 3 cm). With sigma 4 cm the
  hold has about 2 % of the stiffness along the path. It works slowly, through the speed carried on, not as a hold in
  place. (That it works through the carry is a reading of these numbers, not measured on its own.)

A Python look at every surface (2026-12-20, `walls.py`, planted shifts with a known answer) says the wider picture
works: forest, everything together, clear in 30 of 38, error 0.6 / 1.0 / 0.9 cm along / sideways / up, none wrong;
shuffled values give 1 of 38. In two buildings and in a passage the answers with a high peak are good to 1-2 cm
(recording 9: 4.4 cm along the passage), while the "clear" test rejects most of them: the peak is broad there, so the
second-best value is high though the answer is right. The measurement is there. What is missing is a way for it to
say how sure it is, per direction, without a limit that flips.

## What Changes

- **The picture is made of cells in space** (10 cm), from every point of the window within range: floor, walls,
  ceiling, irregular surfaces. The search runs over shifts in all three directions.
- **The answer is a place and how sure it is per direction** (a 3 x 3 information matrix), read from the whole score
  surface: a sharp peak is sure, a broad or doubled one is unsure along its breadth, a peak no higher than chance
  counts for nothing. No "clear" test.
- **The term holds the window's middle node in all three directions** with that information. A window without pattern
  gets no term and is solved as today.
- **It replaces the floor version.** Master never holds both. `[ground_pattern]`, its code and its reading go when this
  one passes its gates; if it does not, this one is not merged.
- One setting group `[surface_pattern]`, off by default, inside the odometry settings hash.
- **Order:** a Python prototype on saved data with known answers and gates first (design D12), then C++, replays of
  sections, then full runs on the forest, Livox 4 and recording 9.

Not in this change: the NDT term's in-plane part (it may outweigh the hold in a passage; this change measures that and
proposes nothing for it), the loop closure's use of the pattern between two visits, the steps as a term.

## Capabilities

### New Capabilities

- `surface-pattern-hold`: the measurement, its information, the term, the reading, the setting, replay.

### Modified Capabilities

(none in `openspec/specs` yet: `ground-pattern-hold` is not archived. If it is by then, its requirements are removed
by a delta of this change.)

## Impact

- Code: `src/domain` (picture, search, information; the term beside the origin fix; target and information in
  `WindowNoiseModel`; the per-term table's source `surface_pattern`), `src/application` (the loop: reference points in
  `WindowLoopCarry`, measurement in `prepare_window`, fill in `finish_window` and `rebuild_window_loop`; the fine-time
  rule's reading), `src/infrastructure` (TOML keys, record and feature columns). `ground_pattern.*`,
  `ground_pattern_step.*` and their tests are removed. Regions: lidar-matching, noise-budget, front-end, back-end.
- Results: none with the setting off. On, every window with pattern changes; the Livox settings get new baselines (the
  user's decision, after the gates).
- Cost (estimate, not measured): the floor version costs about 56 ms per window (30.6 against 24.9 s on 101 windows).
  A search of 0.8 m in three directions has about 5 times its shifts and 0.4 to 1.7 times its cells: 2 to 9 times the
  work, 0.1-0.5 s per window on one core against a window's 0.25 s today, less when the shifts are spread over the
  cores. Measured in the prototype (count) and in C++ (time) before anything is decided. Memory: about 90 MB.
- Formats: window record schema 5 (the reading); a window capture made with the setting on is refused by `--replay`,
  as today; `--replay-from` rebuilds the reference.
