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
- **Angle:** 5° wide to 80°; above, the factor of 75-80° (only the brightest returns come back from there).
- Between the bins' centres the logarithm of the factor is interpolated, so no ring shows at a bin's edge.

### D3. The estimator
Weighted least squares over all bins at once. The pieces' levels are eliminated piece by piece, which leaves one small
system (about 150 unknowns) whatever the number of points. Robust by reweighting (Huber at 1.5 times the residuals'
median spread, 5 rounds). Solved relative to the reference: range 2-2.5 m, angle 0-5°.

- The system also gives each bin's standard error against the reference. A bin is **measured** with at least 2000 points
  and a standard error of at most 5 %; a bin no piece connects to the rest has none and is not measured. The others take
  the nearest measured bin's factor. The errors take points as independent, which they are not: they sort bins, they are
  no claim of accuracy.
- A reference without data: the nearest measured range bin is the reference, and the log names it.
- *Why not the prototype's alternation:* see Context. The planted cases of the spec decide; the new table is then
  compared with `table.out`, since the user's look was at that one.

### D4. How many points
At most 20 million points enter the fit. With more, pieces are drawn by a hash of their place, evenly over the whole walk
(the same ones in every run), the share from the total number of points, known beforehand. Each chunk adds to the sums of
D3 on its own; the sums are joined in the chunks' order, so the result does not depend on the threads. Reweighting
needs the drawn points again: they are kept as piece number, logarithm and two bin numbers (12 bytes, at most
240 MB).

### D5. The written value
`round(raw / exp(f(range) + g(angle)))`, clipped to 0-65535. No further scale: the reference is fixed, so two recordings
of the same sensor are comparable. Without a normal `g` is 0. Marks as today; only mark 4 keeps the raw value.

### D6. The fallback
Fewer than half of the points in measured range bins: the cosine, with its scale factor, and a warning. Half, so that a
table measured on a corner of the walk is not spread over all of it. The cosine's sums are collected in the same pass, so
the fallback costs no further pass.

### D7. Where it lives
- `src/domain/reflectivity_response.{h,cpp}`: bins, sums, solve, table, lookup. Pure maths, tested alone.
- `ReflectivityNormalizer` takes the mode: the second pass feeds the response beside the scale factor, `apply` uses the
  one chosen.
- `save_result` hands the table to the `ResultSink`; `FolderResultSink` writes `reflectivity_response.csv`.
- The block in `save_result` that sets the normalizer up moves into a function of its own (the function is long already).

### D8. The setting
`reflectivity_response`, a string in `[output]`, outside the odometry settings hash. Refusals in `settings_refusals`, so
the CLI and the GUI both show them. Bins, limits and the point cap are constants, as `min_neighbours` is: nothing yet shows
that anyone needs to change them.

### D9. The reference tool
`tools/reflectivity.py --response fitted` with two sources: a result whose clouds have the extra fields (range and angle
read from them: the converter of older results, minutes) or one without (computed as today). With the fields it writes a
whole result folder as `make_copy.py` did, so that dMapper opens it.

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

## Migration Plan

Rollback is the setting: `reflectivity_response = 'cosine'`. The baseline of Livox 3 is renewed in its own commit, the old one
kept with a date suffix, as always.
