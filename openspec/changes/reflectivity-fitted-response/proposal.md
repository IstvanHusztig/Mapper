# Proposal

## Why

Today's normalization divides the reflectivity by the cosine of the angle of incidence. Measured on a forest walk with
the Mid-360 (2026-12-18, `experiments\reflectivity\forest_response\`), that is not where most of the error lies: the same
5 cm of surface reads 4-5 times darker nearer than about 1.5 m than at 2-3 m, with a jump within 5 cm, and the cosine
makes the views of one surface agree no better (scatter x1.39 as recorded, x1.42 with it, x1.30 with a correction
measured from the data). The user looked at a copy of the forest result corrected that way, likes it and wants it inside
dMapper now; the first cave recording comes within a month.

## What Changes

- **A second way to normalize, a setting:** `[output] reflectivity_response = 'cosine' | 'fitted'`.
  - `'cosine'`, the built-in default: as today.
  - `'fitted'`: dMapper measures from the recording itself how the reflectivity depends on the range and on the angle,
    by comparing the same small pieces of surface seen from several places, and takes both out. No number of a sensor is
    built in.
- **Switched on in the Livox settings files** (the user, 2026-12-18): `livox-vertical.toml`, its copy
  `default_settings.toml`, and `livox-vertical-passages.toml`. The L2's file stays at `'cosine'`: most of its values are
  saturated.
- **Near and grazing points, and points without a normal, are corrected too** with `'fitted'` (for the range; for the
  angle where there is one). Their marks stay. Today they keep the recorded value, which would leave the dark band
  around the walk in place. Only saturated or retroreflecting points keep the recorded value.
- **The measured table is written** beside the result (`reflectivity_response.csv`) and summed up in the log.
- **Too little to measure it:** the run uses the cosine and says so with a warning.
- **Results already made:** `tools/reflectivity.py` gets the same method, as the reference the C++ is checked against, and
  as the converter of older results (a copy; the source is only read). No dMapper command for it (the user's decision).
- **BREAKING (output values):** with the Livox settings files the `intensity` of every output cloud changes. The
  baseline of Livox 3 is renewed in its own commit after the user's look. Positions, trajectories, the recorded value
  and the other extra fields do not change. 44 and 44_short keep the cosine.
- **To be decided on the first cave recording:** which of the two stays. The other one is then removed.

## Capabilities

### New Capabilities

None.

### Modified Capabilities
- `reflectivity-normalization`: the response measured from the recording as a second way, which points it corrects, its
  table and its fallback; the old way unchanged.

## Impact

- **Code:** `src/domain/reflectivity.{h,cpp}` and a new file for the fit beside it; `save_result`
  (`src/application/lidar_odometry.cpp`); `ResultSink` and `FolderResultSink` (one more file); `OdometryConfig`, the TOML
  tables and `settings_refusals`; the words of the result view's colour menu.
- **Tools and tests:** `tools/reflectivity.py`, `tests/test_reflectivity.py`, `tests/reflectivity_test.cpp`.
- **Settings:** the three Livox files, the golden TOML files.
- **Time:** saving takes longer; measured and reported. The odometry, snapshots and captures are not touched (`[output]` is
  outside the odometry settings hash).
- **Depends on** the branch `gui/2026-12-18-review-fixes` being merged first: its colour entry "Reflectivity, normalized"
  is how the result is looked at.
