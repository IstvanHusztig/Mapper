## ADDED Requirements

### Requirement: The walk is held level by gravity
With `loop_closure_hold_level` on, the loop closure SHALL keep every segment's vertical, as the accelerometer gives it, along
one common direction, and SHALL turn the corrected walk as one piece so that this direction is the map's vertical. With it off,
results SHALL be bit for bit those without the rule.

#### Scenario: The odometry lost the level
- **WHEN** a walk's odometry leans more and more, and the walk is long
- **THEN** the heights after the loop closure are those of the true walk to within a few tenths of a metre

#### Scenario: A walk without a loop
- **WHEN** no loop is accepted, or all are dropped or the correction is discarded
- **THEN** the walk is levelled by gravity alone, and the outcome still names why no loop was used

#### Scenario: No accelerometer samples
- **WHEN** the windows hold no accelerometer samples
- **THEN** a message says that the walk is not levelled, and the loop closure runs as without the rule
