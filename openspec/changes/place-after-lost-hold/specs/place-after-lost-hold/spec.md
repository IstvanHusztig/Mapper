## ADDED Requirements

### Requirement: The place is found again after a short section without hold
With `use_place_after_lost_hold` on, after a section of at least two windows in which the scans held nothing, the system
SHALL compare the first windows that see enough with the surroundings kept from just before the section, and SHALL move the
path to the place that fits, when that place is clearly better than where the path stands and than every other place.

#### Scenario: The walker stops and turns on the spot
- **WHEN** a made-up scene with irregular objects is left, the path slips by 0.5 m without hold, and the scene is seen again
- **THEN** the windows after the section stand within 5 cm of their true place and the path has no step

#### Scenario: Equal pillars
- **WHEN** the scene is a row of equal pillars and the shift by one pillar fits as well
- **THEN** the path is not moved

#### Scenario: Best at the edge of the search
- **WHEN** the best fit lies at the edge of the search
- **THEN** the path is not moved

### Requirement: Nothing changes elsewhere
The system SHALL compute the comparison only after such a section. A run without one SHALL give the same result bit for bit
as with the setting off.

#### Scenario: A walk that is held throughout
- **WHEN** a recording without a section without hold is processed with the setting on and off
- **THEN** both results are identical bit for bit

### Requirement: Every answer is logged
The system SHALL log for every such section the fit before and after, the next best place, the shift, and whether it was
used or why not.

#### Scenario: An answer that does not count
- **WHEN** a comparison is not clear
- **THEN** its log line names the condition it missed
