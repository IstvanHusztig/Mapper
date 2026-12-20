## ADDED Requirements

### Requirement: A measured window is not counted as unheld
The uncertainty of a weak run's odometry steps SHALL come from its windows that the floor pattern did not measure, plus a
share of the distance walked in the measured ones.

#### Scenario: No window measured
- **WHEN** the floor pattern measured no window of a weak run
- **THEN** the run's uncertainty is the same as without this rule, bit for bit

#### Scenario: Every window measured
- **WHEN** the floor pattern measured every window of a weak run
- **THEN** the run's uncertainty is the share of the distance walked alone

### Requirement: The places tell unheld from held by the floor
The places to check SHALL name a section held by the floor pattern differently from one held by nothing.

#### Scenario: A section the pattern measured
- **WHEN** a weak run's windows were measured by the floor pattern
- **THEN** the list shows it as held by the floor pattern, not as weak
