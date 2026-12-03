# Proposal

## Why

The final point cloud carries each return's raw reflectivity: dMapper takes it from the recording and writes it to the
output LAZ (`intensity`) unchanged. On a Livox Mid-360S it is a value of 0-150 for diffuse targets (above 150 for
retroreflectors; Livox 3's output runs 0 to 156, median about 50). The sensor's documentation says the value depends on
the conditions and the target. In a cave the same rock therefore shows different brightness depending on two things:
- **how far away** the sensor was (the sensor's own range compensation is least exact at the short ranges of a cave);
- **at what angle** the beam hit the wall. A passage's walls are mostly seen at a slant, so this is the larger effect.

The user wants the reflectivity normalized, so that what is left is the surface itself (rock layers, wet against dry,
deposits). It is a dMapper setting in the TOML file, on by default (user, 2026-12-03). It helps the cave map's orienting
objects and layers show.

The Unitree L2 reports its intensity differently: on recording 44 the median is 247 and the values run up to 255, so it
is mostly saturated. On the L2 the normalization can only mark those values, not correct them.

## What Changes

- **A setting in dMapper, on by default:** `[output] normalize_reflectivity = true`. When saving, dMapper writes the
  normalized reflectivity into `intensity` of every output cloud (the chunks and the merged cloud). Per point:
  - the sensor's position at the point's time, from the final trajectory and the LiDAR lever arm;
  - the range, and the angle of incidence against the surface normal estimated from the final cloud around the point;
  - the reflectivity divided by cos(incidence), and by a range factor. The range factor is off by default, because the
    sensor already compensates for range; it is set only if the reading of task 2.2 shows a trend left over.
- **Its parameters are settings in the same table:**
  - the minimum range (1 m);
  - the maximum incidence angle (75°);
  - the neighbour radius and the thinning of the normals (10 cm, 2 cm);
  - the flatness limit;
  - the value from which the sensor reports retroreflectors or saturation (151 for the Livox, which reports 0-150 for diffuse targets; 255 for the L2, set in
    each sensor's settings file);
  - the optional range factor.
- **Unreliable points are marked, not hidden:** near returns, grazing angles, points without a stable normal, and
  retroreflected or saturated values.
- **The raw value is kept.** The raw value, the range, the incidence angle and the mark go in extra fields of the same
  output files, which CloudCompare shows as scalar fields. With the setting off, the output is as today.
- **The table `[output]` is outside the odometry settings hash.** It changes nothing the odometry reads, so snapshots
  and captures stay valid.
- **The Python prototype first:** `tools/reflectivity.py` on a finished result. It is the reference the C++ output is
  checked against, and the tool for the reading on a real recording, so the parameters are settled before they are built.
- **Levels B and C come later**, each on the user's decision after A has been looked at:
  - B: the range and angle response fitted from the recording itself;
  - C: each surface's several returns from different views evened out, the median per small voxel.
- **BREAKING (output files):** the default changes the `intensity` values and adds fields to every output LAZ. The
  baselines of 44, 44_short and Livox 3 are renewed in their own commit after the user's look. Trajectories and point
  positions are unchanged.

## Capabilities

### New Capabilities
- `reflectivity-normalization`: the normalized reflectivity in dMapper's output clouds, its settings, the marks, the raw
  value kept beside it, and the reference tool.

### Modified Capabilities
(none: the output files gain fields and the value of one, which the new capability states; `processing-pipeline`'s
requirements on saving are unchanged)

## Impact

- **C++:**
  - a domain function (new `src/domain/reflectivity.{h,cpp}`: normals over a thinned grid, incidence, marks), called
    from the saving (`lidar_odometry.cpp::save_result`, the orchestrator's);
  - the LAZ writer (`src/infrastructure/laz_export.{h,cpp}`) with extra fields through LASzip's `laszip_add_attribute`;
  - the settings: `OdometryConfig`, `TomlIO::POINTERS` and a new `CATEGORIES` table `[output]`, kept out of
    `odometry_settings_hash`;
  - the golden TOML files regenerated in their own commit;
  - tests: doctest cases with the same known answers as the prototype's.
- **Python:** `tools/reflectivity.py` and `tests/test_reflectivity.py` (verification region).
- **Settings:** `settings/l2-vertical.toml` and `settings/livox-vertical.toml` state the sensor's retroreflector /
  saturation value; `default_settings.toml` lists the table.
- **Baselines:** 44, 44_short and Livox 3, in their own commit after the user's look.
- **Docs:**
  - `CLAUDE.md` (the output files);
  - the guide's parameter tables and output files;
  - `tools/README.md`;
  - `checks/instruments.toml`.
- **Cost:** the normals take one neighbour search over the thinned final cloud. The saving gets longer by an amount
  measured in task 3.4 and reported, not avoided (precision before speed).
