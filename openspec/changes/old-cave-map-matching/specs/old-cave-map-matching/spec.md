# Spec Delta

## Purpose
Places the walls of an old drawn cave map on the walls of a measured map by one scale, one rotation and one shift, and
reports how well and how surely they match, so that the two maps can be compared.

## ADDED Requirements

### Requirement: One scale, one rotation, one shift
The matching SHALL place the old map by a single uniform scale, a rotation and a shift. It SHALL NOT stretch, shear or
bend the map, and SHALL NOT mirror it unless mirroring was asked for.

#### Scenario: A known placement is found again
- **WHEN** the measured walls are the old map's own walls, scaled, turned and shifted by known values
- **THEN** the scale is found within 0.5 %, the rotation within 0.3 degrees and the walls within 5 cm

#### Scenario: A wrong part of the old map stays wrong
- **WHEN** one passage of the old map, a quarter of its wall length, is drawn 10 degrees off
- **THEN** the other walls are placed as without the error, and the passage is listed as not matching

### Requirement: Only walls are matched
The matching SHALL use the wall drawings of the SVG and by default only the largest one. Lettering, scale bars, symbols
and insets SHALL NOT take part unless a drawing is named by the caller.

#### Scenario: A sheet with several drawings
- **WHEN** a sheet holds a plan, three cross-sections and an inset with its own scale
- **THEN** only the plan's walls are matched, and the output names the drawing used

### Requirement: Partial overlap is allowed
The two maps may each show passages the other does not. The matching SHALL report the share of old wall length that lies
within the matching distance of a measured wall, and the same share the other way round.

#### Scenario: The scan covers half of the cave
- **WHEN** the measured walls cover only half of the old map
- **THEN** the covered half is placed as with the full map, and the rest is reported as having no measured wall near it

### Requirement: The answer says how sure it is
Every result SHALL state one of `matched`, `ambiguous` or `not matched`, with the matching distance, both shares, the
median and 90th percentile distance of the matched walls, and the best clearly different placement with its share.

#### Scenario: Two places fit alike
- **WHEN** a straight passage fits at two places along a longer one about equally well
- **THEN** the result is `ambiguous` and both placements are given

#### Scenario: Another cave
- **WHEN** the old map belongs to another cave
- **THEN** the result is `not matched` and no placed SVG is written

### Requirement: The fitted scale is checked against the drawn one
When the caller gives the length in metres of a straight line of the SVG, the result SHALL state the scale it gives, the
fitted scale and their difference in percent. The drawn scale SHALL be a start and a check, not a limit.

#### Scenario: A paper copy that changed size
- **WHEN** the bar gives 7.0 cm per unit and the walls fit at 7.3 cm per unit
- **THEN** both are reported with the difference of 4 %, and the fitted one is used

### Requirement: An agent can work in steps
Scoring a given placement, improving one from a start, searching without a start and drawing the overlay SHALL each be
available on their own, with a readable summary and the same values as JSON. The same input SHALL give the same output.

#### Scenario: Trying a start by hand
- **WHEN** an agent gives a scale, a rotation and a shift to be scored
- **THEN** it gets the shares and distances of exactly that placement, and nothing is changed or written

### Requirement: The placement is stored in a copy
A placed map SHALL be written as a new SVG with the transform on the `map` group and the metres per unit, the placement,
the measured input's name and the verdict in its metadata. The source SVG SHALL stay as it was.

#### Scenario: Reading the placed map later
- **WHEN** another program reads the placed SVG
- **THEN** it can turn every coordinate into metres of the measured map from that file alone
