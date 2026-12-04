# Design

## Context

- **The output:** every result has `scan_lio_*.laz` (the chunks) and `scan_lio_merged.laz` (world frame, point format
  1). Each has `intensity`, the raw reflectivity as recorded, and `gps_time`, the point's time in ns on the trajectory
  files' clock.
  - Livox 3 runs 0-156, median about 50. Livox reports 0-150 for diffuse targets and above 150 for retroreflectors.
  - 44 (the L2) runs 7-255, median 247: mostly saturated.
- **The writer:** `save_result` (`lidar_odometry.cpp`, the orchestrator's) builds the chunks and hands them to the
  `ResultSink`. The LAZ files are written by `exportLaz` (`src/infrastructure/laz_export.cpp`) through LASzip, which
  supports extra fields (`laszip_add_attribute`).
- **The lever arm:** `lidar_imu_lever_arm_*` in the settings. The points are already shifted by it at loading, so the
  sensor's origin in the world is a node's pose applied to the lever arm.
- **The settings hash:** `odometry_settings_hash` (`odometry_snapshot_file.cpp`) leaves out whole tables, listed in
  `not_odometry`. A new table `[output]` is added there.
- **The reference:** `tools/map_quality_lib.trajectory` loads a result's world trajectory, as
  `cloud_from_trajectory.py` does.

## Goals / Non-Goals

**Goals:**
- Level A, built twice: first as the Python reference on a finished result, then as a dMapper setting, on by default,
  checked against the reference.
- A reading on a real recording and the user's look before the C++ build.

**Non-Goals:**
- Levels B and C (decided after A has been looked at).
- Any change to trajectories or point positions.
- A classification of materials or layers.

## Decisions

### D1. The sensor's position per point

Each point is placed with the node at or before its time, as in `cloud_from_trajectory.py`. The sensor's origin is
that node's pose applied to the lever arm. The beam direction is the point minus the origin, and the range is its
length.

**Rejected:** interpolating between nodes. At the node spacing (a few ms) the origin moves by millimetres, far less
than the normal's own uncertainty.

### D2. The normal from the final cloud, thinned

1. The final cloud is thinned to a 2 cm voxel grid, for the normals only.
2. Per voxel, a PCA over its neighbours within 10 cm gives the normal and the flatness: the smallest eigenvalue over
   the sum. A voxel with fewer than 10 neighbours, or a flatness above 0.05, has no stable normal.
3. Each point takes its voxel's normal, oriented towards the sensor.

**The search:** in Python, `scipy.spatial.cKDTree`. In C++, a hash of 10 cm cells with the voxels; the loop over
voxels runs through the existing `ParallelExecutor`, and every voxel's result depends only on its neighbours, so the
order doesn't change the output.

**Why thinned:** the clouds have 42-60 million points, and a search over all of them would be slow and memory-hungry.
2 cm is below the relief that matters.

**Rejected:** normals from each scan alone (noisier, and the map's surface is what is shown).

### D3. The normalization

- `normalized = raw / max(cos(incidence), cos(max_incidence)) / range_factor(r)`. The range factor is 1 by default,
  or `(r / r_ref)^k` when set.
- The result is scaled back to the raw values' level: the median of the normalized values is matched to the median of
  the raw ones over the reliable near-normal points, so a viewer's colour scale looks familiar. The scale factor is
  logged.
- It is written as an integer in `intensity`, clipped to 0-65535.

### D4. Marks

The mark is a field with these values:
- 0: reliable;
- 1: near, under `reflectivity_min_range_m`;
- 2: grazing, over `reflectivity_max_incidence_deg`;
- 3: no stable normal;
- 4: retroreflected or saturated, at or above `reflectivity_saturation_value`.

A marked point keeps its raw value as the normalized one.

**The sensor's value:** `reflectivity_saturation_value` defaults to 151. `settings/livox-vertical.toml` sets 151 and
`settings/l2-vertical.toml` sets 255, each with a comment on what the sensor reports.

### D5. The settings

Table `[output]`, all in `OdometryConfig`, `TomlIO::POINTERS` and `CATEGORIES`:

| Setting | Default |
|---|---|
| `normalize_reflectivity` | `true` |
| `reflectivity_min_range_m` | 1.0 |
| `reflectivity_max_incidence_deg` | 75.0 |
| `reflectivity_normal_radius_m` | 0.10 |
| `reflectivity_normal_voxel_m` | 0.02 |
| `reflectivity_flatness_max` | 0.05 |
| `reflectivity_saturation_value` | 151 |
| `reflectivity_range_k` | 0.0 (off) |
| `reflectivity_range_ref_m` | 10.0 |

- `[output]` joins `not_odometry` in `odometry_settings_hash`, so snapshots and captures stay valid.
- The golden TOML files are regenerated in their own commit.

### D6. The written files

- With the setting on, every output LAZ gets the extra fields `raw_intensity` (uint16), `range_m` (float32),
  `incidence_deg` (float32) and `mark` (uint8), through `laszip_add_attribute`.
- The chunk clouds take their points' values from the merged computation: the same points, mapped by index.
- With the setting off, the writer is called exactly as today, so the files are byte-identical.

### D7. The order: prototype, reading, then C++

1. `tools/reflectivity.py` (the reference): the same D1-D4 on a finished result's merged cloud, writing a copy with
   the same fields.
2. The reading on Livox 3 (task 2.1) and the user's look. This settles the parameters and whether a range factor is
   needed, before anything is built into dMapper.
3. The C++ build, checked against the reference on the same result (task 3.3).

This is the project's practice: prototype in Python, then build and confirm.

### D8. The check on a real recording (task 2.1)

Livox 3, the baseline result. Two readings:
1. **Range:** the median raw reflectivity per 1 m range bin over the reliable points with incidence under 30°. A flat
   line means no range factor is needed.
2. **Views:** for 5 cm voxels seen from two passes more than 20 s apart, the difference of the two passes' medians,
   raw and normalized.

Plus top views coloured by raw and by normalized reflectivity, and the LAZ for CloudCompare.

## Risks / Trade-offs

- **[Wet surfaces look like a material]** → normalization keeps that difference, as it should: it is the surface. The
  docs say so.
- **[Normals at edges and in rough rock are poor]** → the flatness limit marks them, and their share is logged. Level C
  would smooth what is left.
- **[The L2's saturation]** → its values are marked, not corrected. Most L2 points will carry mark 4, and the log says
  so.
- **[Saving gets slower]** → measured on 44 and Livox 3 in task 3.4 and reported, not avoided. The search runs over
  the thinned grid, in parallel.
- **[Readers without extra-field support]** → the standard fields stay valid. Only the extra fields are skipped.
- **[Every baseline changes]** → measured first (positions identical, only `intensity` and the new fields differ),
  then renewed in their own commit after the user's look.
