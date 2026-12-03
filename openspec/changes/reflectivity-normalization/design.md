# Design

## Context

- **The output:** a finished result has `scan_lio_merged.laz` (world frame, point format 1) with `intensity` (the raw
  reflectivity as recorded: Livox 3 is 0-156, median about 50) and `gps_time` (the point's time in ns, on the same
  clock as the trajectory files' `timestamp_nanoseconds`).
- **The trajectory:** `trajectory_lio_*.csv` holds the trajectory (IMU poses) per chunk. `tools/map_quality_lib.trajectory`
  already loads it in world coordinates, as `cloud_from_trajectory.py` does to place points by their node.
- **The lever arm:** the LiDAR's position against the IMU is `lidar_imu_lever_arm_*` in the result's written settings
  file (`dMapper_params_*.toml`). Points are already shifted by it at loading, so the sensor's origin in the world is
  the node's pose applied to the lever arm.
- **The raw recording** has a `range` field, but the output cloud does not, so the range is computed from the sensor's
  position.

## Goals / Non-Goals

**Goals:** level A as a tool; its check on made-up clouds with a known answer; a reading on a real recording for the
user's look.

**Non-Goals:**
- Levels B and C (decided after A has been looked at).
- Any change to dMapper's processing or its output files.
- A classification of materials or layers.

## Decisions

### D1. The sensor's position per point

Each point is placed with the node at or before its time, as in `cloud_from_trajectory.py`. The sensor's origin is
that node's pose applied to the lever arm. The beam direction is the point minus the origin, and the range is its
length.

**Rejected:** interpolating between nodes. At the node spacing (a few ms) the origin moves by millimetres, which
changes the angle by far less than the normal's own uncertainty.

### D2. The normal from the cloud, thinned

1. The cloud is thinned to a 2 cm voxel grid, for the normals only.
2. Per voxel, a PCA over its neighbours within 10 cm (`scipy.spatial.cKDTree`) gives the normal and the flatness:
   the smallest eigenvalue over the sum. A voxel with fewer than 10 neighbours, or a flatness above 0.05, has no
   stable normal.
3. Each point takes its voxel's normal, oriented towards the sensor.

Radius, voxel size and limits are command-line options with these defaults.

**Why thinned:** the cloud has 42-60 million points, and a neighbour search on all of them would take an hour and much
memory. 2 cm is below the passage's relief that matters.

**Rejected:** normals from each view's own scan. They would be noisier, and the map's surface is what is shown.

### D3. The normalization

- `normalized = raw / max(cos(incidence), cos(75°)) / range_factor(r)`, with the range factor 1 by default.
- The optional range factor is `(r / r_ref)^k`, with `k` and `r_ref` on the command line. It is set only after the
  reading of task 2.1.
- The result is scaled back to the sensor's range (the median of the normalized values matched to the median of the
  raw ones over the near-normal points), so the colour scale in a viewer looks familiar. The scale factor is printed.

### D4. Marks

The mark is a field with these values:
- 0: reliable;
- 1: near, under the minimum range;
- 2: grazing, over the maximum incidence angle;
- 3: no stable normal;
- 4: retroreflector, a raw value above 150 on the Livox.

A marked point keeps its raw value as the normalized one, and the shares are printed.

### D5. The written file

- **Name:** `scan_lio_merged_reflectivity.laz`, in a chosen output folder (default: next to the result, not inside it).
- **Contents:** the source header and points, with `intensity` replaced by the normalized value.
- **Extra fields** (laspy extra bytes): `raw_intensity` (uint16), `range_m` (float32), `incidence_deg` (float32) and
  `mark` (uint8).
- CloudCompare shows each extra field as a scalar field.

### D6. The check on a real recording (task 2.1)

Livox 3 (the new baseline result). Two readings:
1. **Range:** the median raw reflectivity per 1 m range bin over the points with incidence under 30°. A flat line
   means no range factor is needed.
2. **Views:** for 5 cm voxels seen from two passes more than 20 s apart, the difference of the two passes' medians,
   raw and normalized. The spread of the differences shows how much the angle accounted for.

Both readings and a top view coloured by raw and by normalized reflectivity go to the user before any verdict.

## Risks / Trade-offs

- **[Wet surfaces look like a material]** → normalization keeps that difference, as it should: it is the surface. The
  docs say so.
- **[Normals at edges and in rough rock are poor]** → the flatness limit marks them, and their share is printed. Level
  C would smooth what is left.
- **[The sensor's own compensation differs between sensors]** → the range factor is off by default and set only from a
  reading. The L2's intensity scale is not the Livox's, so the retroreflector mark is a per-sensor option.
- **[Memory]** → only the thinned grid is searched. The points are read and written in chunks where laspy allows.
