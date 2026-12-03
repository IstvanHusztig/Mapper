# Spec Delta

## Purpose

A normalized reflectivity for the point cloud of a finished dMapper result. The tool removes the effect of the angle of
incidence (and of the range, where a reading shows one), so that differences of the surface itself show. It keeps the
raw value and marks the points whose value cannot be trusted.

## ADDED Requirements

### Requirement: The angle of incidence is taken out

For every point, the tool SHALL find the sensor's position at the point's time from the result's trajectory and the
LiDAR lever arm, estimate the surface normal from the cloud around the point, and divide the reflectivity by the cosine
of the angle between the beam and the normal.

#### Scenario: One surface seen at several angles
- **WHEN** a made-up cloud of one plane is given reflectivities proportional to the cosine of each point's incidence angle (a Lambertian surface), seen from several sensor positions
- **THEN** the normalized values of the plane are equal within 1 % (the reported spread), where the raw values differ by the cosines

#### Scenario: Two materials
- **WHEN** the made-up plane has two halves whose true reflectivities differ by a factor of 2, seen at mixed angles
- **THEN** the normalized values of the two halves differ by a factor of 2 within 2 %

### Requirement: A range factor only where it is shown

The range factor SHALL be off by default. It SHALL be a stated function of the range with its parameters given on the
command line, and the tool SHALL print the range factor it used.

#### Scenario: Default
- **WHEN** the tool runs without a range factor
- **THEN** the normalized value depends on the angle of incidence only, and the tool prints that no range factor was used

### Requirement: Unreliable points are marked, not removed

The tool SHALL mark, in a field of its own, the points whose normalized value cannot be trusted:
- nearer than the minimum range (default 1 m);
- seen at more than the maximum incidence angle (default 75°);
- without a stable normal (too few neighbours, or no plane among them);
- with a raw value in the sensor's retroreflector range (above 150 on the Livox).

The marked points SHALL stay in the cloud with their raw value as the normalized value. The tool SHALL print the share
of each mark.

#### Scenario: A grazing point
- **WHEN** a point of the made-up plane is seen at 80°
- **THEN** it is marked "grazing", keeps its raw value, and is counted in the printed share

### Requirement: The raw value and the result stay unchanged

The tool SHALL write a new file. The normalized value SHALL go in `intensity`, and the raw value, the range, the
incidence angle and the mark SHALL go in extra fields of the same file. Every point's position SHALL be the same as in
the source cloud. The result folder SHALL NOT be changed.

#### Scenario: The written cloud
- **WHEN** the tool runs on a result
- **THEN** the new file has the same number of points at the same positions as the result's merged cloud, the raw value in an extra field, and the result folder's files are unchanged

#### Scenario: A result without what the tool needs
- **WHEN** the result has no trajectory, no merged cloud, or no point times
- **THEN** the tool stops before writing and names what is missing

### Requirement: The tool is checked on a real recording before its output is used

Before the normalized cloud is shown as a result, the tool SHALL be read on a real recording:
- the spread of the values of one surface seen from different views, raw against normalized;
- the median reflectivity against range for near-normal incidence, which shows whether a range factor is needed.

#### Scenario: Views of one wall
- **WHEN** the tool runs on a Livox recording whose walls are seen from two passes at different angles
- **THEN** the report gives, per small voxel seen from both passes, the difference of the two passes' medians, raw and normalized
