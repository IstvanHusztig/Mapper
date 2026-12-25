# Design

## Context

- `save_result` already makes two passes over the placed chunks before it writes them: the normals
  (`NormalGrid`), then the cosine's scale factor; the third pass writes (`ReflectivityNormalizer`, change
  `reflectivity-normalization`). Every point then has its range, incidence and mark.
- The prototype is `experiments\reflectivity\forest_response\response.py` and `make_copy.py` (the copy the user looked at;
  its table is `table.out`). Its reading and limits: task 10.6j of `per-term-probes`. One walk, one sensor unit.
- The prototype's estimator alternates medians of the bins with means of the voxels. The review of 2026-12-18 notes that
  this is not a consistent estimator, and with fine range bins eight rounds are not enough for it to settle.

## Goals / Non-Goals

**Goals:**
- The same correction for any sensor without numbers of that sensor in the code.
- The Python reference first, proven on planted responses; then the C++, checked against it.
- The same output for any number of threads, and memory bounded for long recordings.

**Non-Goals:**
- Evening out the views per voxel (level C of the earlier change).
- The cause of the step at 1.5 m.
- A dMapper command for older results.
- Better normals.

## Decisions

### D1. The model
`log(raw) = level(piece of surface) + f(range bin) + g(angle bin)`. A piece is a 5 cm voxel within one output chunk (about
the prototype's; two chunks' passes are kept apart, so that a pose error between them does not mix surfaces). Used: points with
a stable normal, raw above 0 and below the saturation value; pieces with at least 6 of them.

- *Not a fixed table per sensor:* it would have to be measured for each sensor and firmware.
- *Not the trend of all points against range:* it takes material for range (the dark ground is always at the same
  distance).

### D2. The bins
- **Range:** 2.5 cm wide from 0.3 to 3 m, so that a jump is found wherever it lies; above, each bin 10 % wider in range than the
  last, to 60 m.
- **Angle:** 2.5° wide to 80° (5° at first; see "The angle bins' width" below); above, the factor at 80° (only the brightest returns come back from there).
- Between the bins' centres the logarithm of the factor is interpolated, so no ring shows at a bin's edge.
- **The range is fitted as a value per bin** (the interpolation is the lookup's only): a jump then costs one bin, and
  nothing rings beside it.
- **The angle is fitted as the line through the centres' values itself** (continued straight to 0° and to 80°, held
  beyond). Found with the reference tool (1.1): with a value per bin, the range bins took part of the angle's law
  wherever range and angle go together. On a made-up floor seen from a constant height the angle factor at 62° came out
  0.57 for 0.47; as a line 0.474 for 0.473. The angle's law is smooth and changes by a quarter within one bin near 75°.

### D3. The estimator
Weighted least squares over all bins at once. The pieces' levels are eliminated piece by piece, which leaves one small
system (about 150 unknowns) whatever the number of points. Robust by reweighting (Huber at 1.5 times the residuals'
median spread, 10 rounds). Solved relative to the reference: range 2-2.5 m, angle 0-5°.

- The system is solved by its eigenvectors (about 180 unknowns), which also says what the data do not determine. Each
  bin's standard error is taken against the block's **anchor**: the reference bin with the most points of the fit (range:
  within 2-2.5 m; angle: 0-5°), without one the nearest bin with 2000 points. A bin is **measured** with at least 2000
  points of the fit and a standard error of at most 5 %; a bin no piece connects to the anchor has none and is not
  measured. The others take the nearest measured bin's factor (the lower bin when two are as near). The range factor is
  then set to 1 on average over the measured bins within 2-2.5 m.
- Rounds: 10, the first with equal weights, nine with the Huber weights (measured on the forest result, task 1.2: the
  largest move of a bin was 4.5 % in round 5, 0.7 % in round 8, 0.5 % in round 10, only in the bins at the jump); the spread is 1.4826 times the median absolute
  residual. The log says how far the last round still moved the table. The errors take points as independent, which they are not: they sort bins, they are
  no claim of accuracy.
- A reference without data: the nearest measured range bin is the reference, and the log names it.
- *Why not the prototype's alternation:* see Context. The planted cases of the spec decide; the new table is then
  compared with `table.out`, since the user's look was at that one.

### D4. How many points
At most 20 million points enter the fit. With more, pieces are drawn by a hash of their place, evenly over the whole walk
(the same ones in every run), the share from the total number of points, known beforehand. Each chunk adds to the sums of
D3 on its own; the sums are joined in the chunks' order, so the result does not depend on the threads. Reweighting
needs the drawn points again: they are kept as raw value, range bin and angle, piece after piece, with the
last round's residual (12 bytes, and 4 more while the median is taken: at most 320 MB). The draw is a number in [0, 1) from the piece's chunk and voxel alone (splitmix64's mixing, the same in the
reference tool), below the share: the same pieces in any order of adding.

### D5. The written value
`floor(raw / exp(f(range) + g(angle)) + 0.5)`, clipped to 0-65535. No further scale: the reference is fixed, so two
recordings of the same sensor are comparable. Without a normal `g` is 0. Marks as today. A raw value at or above the
saturation value is kept, whatever the mark: a near point that is saturated is marked near (the marks' order), and would
otherwise be multiplied by five.

### D6. The fallback
Fewer than half of the points in measured range bins: the cosine, with its scale factor, and a warning. Half, so that a
table measured on a corner of the walk is not spread over all of it. The cosine's sums are collected in the same pass, so
the fallback costs no further pass.

### D7. Where it lives
- `src/domain/reflectivity_response.{h,cpp}`: bins, sums, solve, table, lookup. Pure maths, tested alone.
- `ReflectivityNormalizer` takes the mode: the second pass feeds the response beside the scale factor, `apply` uses the
  one chosen.
- What both use (the voxel key, the parallel loop, the median) moved to `reflectivity_detail.h`.
- `save_result` hands the table to the `ResultSink`; `FolderResultSink` writes `reflectivity_response.csv`.
- The block in `save_result` that sets the normalizer up moves into a function of its own (the function is long already).

### D8. The setting
`reflectivity_response`, a string in `[output]`, outside the odometry settings hash. Refusals in `settings_refusals`, so
the CLI and the GUI both show them. Bins, limits and the point cap are constants, as `min_neighbours` is: nothing yet shows
that anyone needs to change them.

### D9. The reference tool
`tools/reflectivity.py --response fitted` with two sources: a result whose clouds have the extra fields (range and angle
read from them: the converter of older results, minutes) or one without (computed as today). With the fields it writes a
whole result folder as `make_copy.py` did, so that dMapper opens it (the merged cloud too, unless `--no-merged`;
`--response-only` writes the table alone). The table's columns: `kind, from, to, points, fit_points, factor,
standard_error, measured | nearest, applied` (`fitted` or `cosine`).

## Risks / Trade-offs

- **[Measured on one walk, with one sensor unit]** → the cosine stays, and the cave recording decides. The method measures
  each recording anew; what is taken over is only the model.
- **[A cave may be walked at one distance from the wall]** → few pieces seen at two ranges: D3 marks the bins, D6 falls back,
  the log gives the share.
- **[Wet rock mirrors]** → it returns much near the normal and little aslant, and would bend `g`. The reweighting limits
  it; the table shows it.
- **[The angle's error flattens g]** → the normals come from a thinned cloud, so `g` corrects too little rather than too
  much.
- **[Contrast is not proven to rise]** → no number of the first reading shows it. The user's look decides.
- **[A near point's value is rounded]** → a raw 3 and 4 become 13 and 18: coarse steps in dark, near places. Recorded
  in the docs.

## The angle bins' width (decided 2026-12-19 on Fable, the user: "If its model bias let it for fable")

With bins of 5 deg the test "range and angle going together are told apart on a floor seen from two heights" failed in
C++ (worst range error 0.0316 against 0.03), and not by noise: over ten seeds the range factor was off by +0.017 at
6.89 m and -0.020 at 9.43 m on average, 3 to 5 standard errors. Cause: the angle is a straight line between the bin
centres; the cosine bends strongly near grazing, the line cuts that corner, and on a floor only the steepest angles reach
the far ranges, so the range bins take the rest. The standard errors do not show it.

Three tables were compared on that floor (60,000 pieces, 6 seeds, the range's law flat; the largest mean error of a range
bin, whose noise is about 0.005; in brackets the worst angle knot):

| planted angle law | 5 deg, straight | 5 deg, straight in log cos | 2.5 deg, straight |
|---|---|---|---|
| cosine | 0.021 (0.025) | 0.003 (0.013) | 0.005 (0.017) |
| cosine^0.6 | 0.013 (0.020) | 0.003 (0.013) | 0.003 (0.015) |
| the forest recording's measured table, as a smooth curve | 0.004 (0.016) | 0.006 (0.018) | 0.003 (0.013) |
| a bright spot near the normal on cosine^0.5 | 0.010 (0.023) | 0.009 (0.084) | 0.003 (0.017) |

- **Chosen: 2.5 deg, straight.** At the noise's level on all four laws.
- **Rejected: straight in the logarithm of the cosine.** Exact for every power of the cosine, but the forest's measured
  law is no such power (it is flat from 55 deg on), and a law that is steep near the normal comes out 8 % wrong at a knot.
- **Not tried: finer bins only near grazing.** The bright spot's row shows the near-normal bins gain too.
- **The cost:** 32 angle knots instead of 16, so each has half the points. On the forest result the 0-5 deg bin had 8614
  points of the fit: its halves are near the 2000 a measured bin needs, and on a smaller recording the first bins will
  be "not measured" and take the nearest measured bin's factor, the angle's reference then being that bin. A recording's
  table of 2026-12-18 (16 angle rows) is not comparable row by row with a new one.

## Migration Plan

Rollback is the setting: `reflectivity_response = 'cosine'`. The baseline of Livox 3 is renewed in its own commit, the old one
kept with a date suffix, as always.
