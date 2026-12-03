# Proposal

## Why

The final point cloud carries each return's raw reflectivity: dMapper takes it from the recording and writes it to the
output LAZ (`intensity`) unchanged. On a Livox Mid-360S it is a value of 0-150 for diffuse targets (above 150 for
retroreflectors; Livox 3's output runs 0 to 156, median about 50). The sensor's documentation says the value depends on
the conditions and the target. In a cave the same rock therefore shows different brightness depending on two things:
- **how far away** the sensor was (the sensor's own range compensation is least exact at the short ranges of a cave);
- **at what angle** the beam hit the wall. A passage's walls are mostly seen at a slant, so this is the larger effect.

The user wants the reflectivity normalized, so that what is left is the surface itself (rock layers, wet against dry,
deposits). This is a nice-to-have that helps the cave map's orienting objects and layers show (user, 2026-12-03).

## What Changes

- **A post-processing tool on a finished result** (level A). It writes a copy of the result's merged cloud with a
  normalized reflectivity. Per point:
  - the sensor's position at the point's time, from the result's trajectory and the LiDAR lever arm;
  - the range, and the angle of incidence against the surface normal estimated from the cloud around the point;
  - the reflectivity divided by cos(incidence), and by a range factor. The range factor is none by default, because
    the sensor already compensates for range; it is set only if the reading of task 2.1 shows a trend left over.
- **Unreliable points are marked, not hidden:** very near returns (under 1 m by default), grazing angles (over 75° by
  default), points without a stable normal, and retroreflector values (above 150 on the Livox).
- **The raw value is kept.** The normalized value goes in `intensity` of the new file. The raw value, the range and
  the incidence angle go in extra fields, so CloudCompare can show any of them. The result folder is not changed.
- **Levels B and C come later**, each on the user's decision after A has been looked at:
  - B: the range and angle response fitted from the recording itself, from the same surface seen from several ranges
    and angles;
  - C: each surface's several returns from different views evened out, the median per small voxel.

Nothing in dMapper's processing or results changes.

## Capabilities

### New Capabilities
- `reflectivity-normalization`: a normalized reflectivity for a finished result's cloud, the marking of unreliable
  points, and the raw value kept beside it.

### Modified Capabilities
(none)

## Impact

- **New:**
  - `tools/reflectivity.py` and `tests/test_reflectivity.py` (verification region: `tools/**`);
  - a `tools/README.md` section;
  - an entry in `checks/instruments.toml` and a row in the guide's analysis tools (`docs/index.html#ins-analysis-tools`).
- **Reuses:** the result's trajectory (`map_quality_lib.trajectory`, as `cloud_from_trajectory.py` does) and the lever
  arm from the result's settings file.
- **Dependencies:** numpy, scipy (the neighbour search) and laspy, all installed.
- **Cost:** about 1-2 days of building. Running it is minutes per recording: one neighbour search over the merged
  cloud, about 42 to 60 million points on the Livox recordings, thinned for the normals.
