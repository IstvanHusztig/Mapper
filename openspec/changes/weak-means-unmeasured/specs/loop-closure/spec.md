## ADDED Requirements

### Requirement: A measured window is not counted as unheld
The uncertainty of a weak run's odometry steps SHALL come from its windows whose travel nothing measured (not the surface
pattern, not a place found again after a section without hold), plus a share of the distance walked in the measured ones.
The measurement SHALL be counted on for the horizontal part of the run's axis only.

#### Scenario: No window measured
- **WHEN** no window of a weak run was measured
- **THEN** the run's uncertainty is the same as without this rule, bit for bit

#### Scenario: Every window measured
- **WHEN** every window of a weak run was measured and its axis is level
- **THEN** the run's uncertainty is the share of the distance walked alone

### Requirement: The places tell unheld from held by the pattern
The places to check SHALL name a weak run of which at least 80 % of the weak windows were measured, and whose axis is no
steeper than 30 degrees, as held by the surface pattern, not as weak.

#### Scenario: A section the pattern measured
- **WHEN** a weak run's windows were measured by the surface pattern
- **THEN** the list shows it as held by the surface pattern, not as weak
