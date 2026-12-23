# Design

## Context

Measured facts are in the proposal and in tracker R73. What the code offers: each window's points arrive in the loop
with their recorded reflectivity (`Point3Di::intensity`, about 20 000 points per window after the decimation); the
loop pins a window's first node to the previous window (origin fix), so a window's freedom along the path is its
stretch; `WindowNoiseModel` holds every weight and the priors' means; a term adds to `WindowEquations`.

Constraints: off by default and bit-identical when off; a weight is a claim about an error; nothing may assume a
section's length or shape; no fix for one recording; handheld only.

## Goals / Non-Goals

**Goals:**
- In a section the shape does not hold, the path along the floor is held by a measurement, and no longer by the
  remembered speed.
- The same measurement, read at every window, tells where the path and the pattern disagree.
- Cheap: one match per window, no second round, no new unknown.

**Non-Goals:**
- The loop closure; the move up and down.

## Decisions

### D0 Two steps: the floor first, then every surface (the user, 2026-12-20)

Walls and a ceiling carry the same kind of pattern as the floor, and in a passage they run along the path as the floor
does; measuring only the floor was the shortcut of the first step, not the goal. Step 1 (D1-D3 as written) is the floor,
because a level floor becomes a picture without finding the surface first, and the forest's weak section has nothing
else. Step 2, before the setting is switched on in any settings file: the picture is made of cells in space (the same
cell size, each cell's value with the mean of the occupied cells around it taken off), so every surface within range
takes part, and the window is matched over horizontal shifts as before; a shift across a surface finds few common cells
and does not count. The match, the term, the loop and the setting stay. Up and down (a shaft) is not measured by either
step and is named as a limit.

### D1 The picture: floor points, 10 cm cells, local mean removed

A window's floor points are those below the node they belong to by at least `ground_pattern_min_drop_m` (0.7) and
within `ground_pattern_max_range_m` (10) of it, placed in the world with the window's poses. They are binned in the
horizontal plane into cells of `ground_pattern_cell_m` (0.10); a cell's value is the mean recorded reflectivity of its
points minus the mean of the occupied cells in the 7 × 7 around it. The local mean takes out what is not the surface's
own pattern: range, angle of incidence and the footprint that travels with the sensor.

Why the recorded and not the normalized reflectivity: the normalization needs normals of the finished cloud, and the
local mean removes the same slow trends. Why 10 cm: the quick look worked with it; finer cells have too few points per
window (about two per cell at 10 cm).

### D2 The match: every shift within 1.5 m, counted over the cells both have

Reference: the floor points of the last `ground_pattern_reference_windows` (8, about 3 s) finished windows at their
solved poses, as one picture. For every shift of the window's picture by -15..15 cells in both directions: the
normalized correlation over the cells occupied in both, where at least 600 are. Directly over the window's occupied
cells (about 5 000 × 961 shifts); no transform. The answer is the shift of the highest value, refined to a part of a
cell by a parabola through its neighbours.

**Clear or not:** the answer counts only if the highest value is at least 1.5 times the highest value more than three
cells away, and at least 0.15. Otherwise the window has no measurement (the quick look: one pair in five). A shift at
the edge of the search is not clear.

### D3 The term: the middle node held at its measured place

The measurement is taken once per window, at the guess, before the iterations: shift `d`. Target for the window's
middle node: its guessed horizontal position minus `d`; two residuals (x, y) on that node, sigma
`ground_pattern_sigma_m` (0.04: the known-answer pairs scatter by about one cell's 0.1 / sqrt(12) plus the reference's
own). The target is fixed in the world, so the iterations need no new match, and the term is linear.

Why the middle node: the window's points are spread over its duration and their picture sits at its middle. Why not the
end node with twice the shift: that would claim a straight stretch and double the noise. Why a term and not a corrected
guess alone: the guess is forgotten where the other terms pull; a weight stays.

What it claims: against a reference of mean age about 1.6 s, 4 cm is a speed known to about 2.5 cm/s, the same size as
the velocity prior's own claim in the weak section (weight 8 000 on the stretch, about 3 cm/s). Where the scans hold
the path the NDT's weight on the stretch is 5e5 against the term's about 150, so it changes little there.

### D4 Used everywhere it is clear, not only in weak sections

Alternative: only in the weak runs of the readings. Rejected for the first version: that needs the readings of a first
round (as `pace-from-steps` D5), and the term's weight already keeps it small where the scans hold. Decided again after
the measurements (task 3.3), with the numbers of what it changes on a recording without a weak section.

### D5 The reading

Whether or not the term is on: with `log_window_terms` the window's feature row gets the shift at the guess and at the
result (a second match after the solve), the peak, the second value and the count of common cells; the record gets the
shift at the result and clear / not. The report can then name a section whose solved path and pattern disagree. With
the setting off and the table off nothing is computed.

### D6 State, replay, refusals

The reference is the last eight windows' floor points, kept in `WindowLoopCarry`, filled in `finish_window` and
rebuilt by `rebuild_window_loop` from the recorded poses, so `--replay-from` reproduces a window bit for bit. A window
capture does not store it: `--replay` of a capture made with the setting on is refused with a line naming
`--replay-from`. The first windows of a run (no reference yet) and a window at rest have no measurement.

Settings (`[ground_pattern]`): `use_ground_pattern` (false), `ground_pattern_sigma_m`, `ground_pattern_cell_m`,
`ground_pattern_min_drop_m`, `ground_pattern_max_range_m`, `ground_pattern_reference_windows`; all inside the odometry
settings hash.

### D7 How it can be used efficiently (the order of what to build on it)

1. **This change:** the floor, one match per window: milliseconds per window, no second round.
2. **The reading as an instrument** (D5): the forest's stall would have been a place to check on the day; it also
   serves roadmap I13 items (1) and (2) without the steps.
3. **Later, each its own decision:** the same match on the surfaces that run along a passage (walls, ceiling); between two visits of a place as a loop edge along the path where the shape is ambiguous (the
   forest's doubled floor, 175-198 s against 579-660 s); as the passage fit's term for a passage walked once.

### D8 How it is judged (frozen before a run with the term)

1. Tests: a made-up floor with a random pattern, a known shift found to 2 cm; a uniform floor gives "not clear"; the
   term on its own equations; the table's sum against the solve.
2. The forest's windows 60-230 by replay from the record: distance per 10 s against the steps (48-53 m in all); with
   damping 5.0 and 5.5, stop rule on and off: ends at most 2 m apart (today 9.9 and 49 m).
3. The whole forest recording: start-to-end before the loop closure, the loop closure accepted or discarded, the two
   marked places for the user's look.
4. A recording without a weak section (Livox 3): how far it moves from its baseline (`tools/trajectory_seams.py`), and
   its wall pairs.
5. A second, different floor (recording 9, a passage, not a cave): how many windows have a clear
   answer. It shows whether the method holds beyond the forest's floor; it says nothing about a cave's floor, which
   stays not measured until a cave recording exists.
6. Setting off: every guard IDENTICAL.

## Risks / Trade-offs

- [A floor without pattern: wet rock, even mud, water] → "not clear", no term; counted in the summary. How often a
  cave's floor has a pattern is not known and not assumed.
- [A false clear peak pulls the path] → the clear test, the search limited to 1.5 m, a sigma that the other terms can
  outvote; the reading at the result shows a window the term fought.
- [The floor is not level: a slope, steps, a boulder field] → the horizontal picture blurs and the answer becomes "not
  clear"; surfaces as their own planes are D7.3.
- [The reference is built from poses that are wrong] → it is only eight windows old and each was corrected in turn; the
  measurement is a speed, not a place, and does not stop drift over a long section.
- [Moving things on the floor: the dog, feet] → a small share of the cells; the clear test.
- [A different reflectivity scale on another sensor] → the correlation is normalized; saturated values add nothing.

## Open Questions

- Should the guess itself be moved by the shift before the iterations (fewer iterations in a weak section)?
- Sigma from the peak's own sharpness per window in place of one setting?
- The same reading for the loop closure's plausibility check?
