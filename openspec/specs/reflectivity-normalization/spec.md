# reflectivity-normalization Specification

## Purpose

A normalized reflectivity in dMapper's output point clouds, on by default and set in the TOML file. It removes the
effect of the angle of incidence (and of the range, where a reading shows one), so that differences of the surface itself
show. It keeps the raw value beside it and marks the points whose value cannot be trusted.

## Requirements

### Requirement: The output clouds carry a normalized reflectivity by default

With `[output] normalize_reflectivity = true`, the built-in default, every output cloud of a run (the chunk clouds and
the merged cloud) SHALL carry the normalized reflectivity in `intensity`. With the setting false, every output file
SHALL be byte for byte as it is without this change. Point positions and trajectories SHALL be the same with the
setting on and off.

#### Scenario: The default
- **WHEN** a recording is processed with a settings file that does not mention `[output]`
- **THEN** the output clouds carry the normalized reflectivity and the extra fields

#### Scenario: Off
- **WHEN** a recording is processed with `normalize_reflectivity = false`
- **THEN** every output file is identical to the output without this change

#### Scenario: Positions unchanged
- **WHEN** the same recording is processed with the setting on and off
- **THEN** the trajectories and every point's position are identical

### Requirement: The angle of incidence is taken out

For every point, dMapper SHALL find the sensor's position at the point's time from the final trajectory and the LiDAR
lever arm, estimate the surface normal from the final cloud around the point, and divide the reflectivity by the cosine
of the angle between the beam and the normal.

#### Scenario: One surface seen at several angles
- **WHEN** a made-up cloud of one plane is given reflectivities proportional to the cosine of each point's incidence angle (a Lambertian surface), seen from several sensor positions
- **THEN** the normalized values of the plane are equal within 1 %, where the raw values differ by the cosines

#### Scenario: Two materials
- **WHEN** the made-up plane has two halves whose true reflectivities differ by a factor of 2, seen at mixed angles
- **THEN** the normalized values of the two halves differ by a factor of 2 within 2 %

#### Scenario: The C++ output against the reference tool
- **WHEN** a result is processed with the setting on, and the reference tool runs on the same result with the same parameters
- **THEN** the normalized values agree within the tolerance stated in the test for every point the two mark alike, and the marks agree for at least 99.9 % of the points

### Requirement: The parameters are settings, and the range factor is used only where it is shown

The minimum range, the maximum incidence angle, the normals' radius and thinning, the flatness limit, the sensor's
retroreflector or saturation value and the range factor SHALL be settings of `[output]`. The range factor SHALL be off by
default. A run SHALL log the parameters it used. The table SHALL NOT enter the odometry settings hash.

#### Scenario: The log
- **WHEN** a run saves with the setting on
- **THEN** its log has one line with every parameter used, and the share of each mark

#### Scenario: A snapshot stays valid
- **WHEN** an odometry snapshot made with one `[output]` setting is reprocessed with another
- **THEN** the snapshot is accepted

### Requirement: Unreliable points are marked, not removed

dMapper SHALL mark, in a field of its own, the points whose normalized value cannot be trusted:
- nearer than the minimum range;
- seen at more than the maximum incidence angle;
- without a stable normal;
- with a raw value at or above the sensor's retroreflector or saturation value.

The marked points SHALL stay in the cloud. With `'cosine'` they keep their raw value as the normalized value. With
`'fitted'` only the retroreflected or saturated ones do; the others are corrected for the range, and for the angle where
they have one.

#### Scenario: A grazing point
- **WHEN** a point of the made-up plane is seen at 80° with `'cosine'`
- **THEN** it is marked "grazing" and keeps its raw value

#### Scenario: A saturated sensor
- **WHEN** a point of an L2 recording has the raw value 255 and the L2's settings file states 255 as its saturation value
- **THEN** it is marked "retroreflected or saturated" and keeps its raw value

#### Scenario: A near point with the measured response
- **WHEN** a point at 0.8 m is written with `'fitted'`
- **THEN** it is marked "near", and its normalized value is the raw one divided by the range factor measured there

### Requirement: The raw value is kept beside the normalized one

With the setting on, every output cloud SHALL carry extra fields with the raw value, the range, the incidence angle and
the mark. A LAS reader without support for extra fields SHALL still read the standard fields.

#### Scenario: The fields
- **WHEN** an output cloud of a run with the setting on is read with laspy
- **THEN** it has the extra fields `raw_intensity`, `range_m`, `incidence_deg` and `mark`, and `raw_intensity` equals the recording's value for every point

### Requirement: The setting is checked on a real recording before it ships on

Before the setting's default is relied on, the reference tool SHALL be read on a real recording:
- the spread of the values of one surface seen from different views, raw against normalized;
- the median reflectivity against range for near-normal incidence.

The user SHALL look at the normalized cloud.

#### Scenario: Views of one wall
- **WHEN** the reference tool runs on a Livox recording whose walls are seen from two passes at different angles
- **THEN** the report gives, per small voxel seen from both passes, the difference of the two passes' medians, raw and normalized

### Requirement: The response can be measured from the recording itself

With `[output] reflectivity_response = 'fitted'`, dMapper SHALL measure from the run's own final cloud how the recorded
reflectivity depends on the range and on the angle of incidence, by comparing points of the same small piece of surface
seen at different ranges and angles, and SHALL divide both dependencies out of the values it writes. The written values
SHALL be those the surface would read at 2-2.5 m and near-normal incidence. The built-in default SHALL be `'cosine'`, with which every cloud, trajectory
and session file is byte for byte as without this change. Positions and trajectories SHALL NOT depend on the setting.

#### Scenario: A planted step in range
- **WHEN** a made-up cloud's values are multiplied by 0.22 nearer than 1.5 m, and its surfaces are seen from nearer and farther
- **THEN** the measured range factor is within 5 % of the planted one on both sides of the step, and one surface's normalized values from both sides agree within 5 %

#### Scenario: Material is not taken for range
- **WHEN** the made-up cloud's dark material is mostly seen from near and its bright material mostly from far
- **THEN** the measured factors are still within 5 % of the planted ones, and the two materials keep their ratio within 5 %

#### Scenario: Nothing to correct
- **WHEN** the made-up cloud's values depend on neither range nor angle
- **THEN** every measured factor is within 3 % of 1

#### Scenario: The cosine as before
- **WHEN** a recording is processed with `reflectivity_response = 'cosine'`
- **THEN** every output file but the written parameters (one more key) is identical to the output without this change

#### Scenario: The C++ against the reference tool
- **WHEN** the reference tool runs on the same result with the same parameters
- **THEN** the factors agree within 1 % in every bin both call measured, and the written values differ by at most 1 for at least 99.9 % of the points

### Requirement: What was measured is reported, and what was not is said

With `'fitted'`, a run SHALL write the measured response as a table beside the result: per bin of range and of angle the
factor, its uncertainty, the number of points, and whether it was measured or taken from the nearest measured bin. The log
SHALL carry a summary: the share of the points in measured bins, and the scatter of one surface's values as recorded and
corrected. When the recording does not hold enough to measure the range response, the run SHALL use the cosine, and
SHALL say so in a warning and in the table.

#### Scenario: A bin without data
- **WHEN** the recording has no surface seen both at 12 m and nearer
- **THEN** the table marks that bin as not measured, with the factor of the nearest measured bin

#### Scenario: Too little overlap
- **WHEN** no surface of the recording was seen from two ranges
- **THEN** the output equals that of `'cosine'`, and a warning names the reason

### Requirement: A setting that cannot work is refused before the run

dMapper SHALL refuse before processing a `reflectivity_response` that is neither `'cosine'` nor `'fitted'`, and `'fitted'`
together with a range factor of the cosine's (`reflectivity_range_k` other than 0).

#### Scenario: A misspelt value
- **WHEN** a run is started with `reflectivity_response = 'fited'`
- **THEN** it does not start, and the message names the setting and its two values
