# place-after-lost-hold Specification

## Purpose
Finding the place again after a short section in which the scans held nothing, by laying what is seen on what was seen just before and moving the path if one place fits clearly best. It matters where the walker turns on the spot and the path slips, so that everything afterwards would be drawn a second time beside itself.

## Requirements

### Requirement: The place is found again after a short section without hold
With `use_place_after_lost_hold` on, in a section of at least two and at most 10 s of windows in which the scans held
nothing (information ratio below 0.02), the system SHALL compare the windows from the section's second one on with what
was seen in the 4 s before it, and SHALL move the path, level only, to the place that fits, when that place is clearly
better than where the path stands and than every other place and two windows in a row agree within 10 cm.

#### Scenario: The walker stops and turns on the spot
- **WHEN** a made-up scene with irregular objects is left, the path slips by 0.5 m without hold, and the scene is seen again
- **THEN** the windows after the section stand within 5 cm of their true place and the path has no step

#### Scenario: The scans pull the path back by themselves
- **WHEN** the window that sees the surroundings again starts off its place and ends at it
- **THEN** the path is not moved

#### Scenario: Equal pillars
- **WHEN** the scene is a row of equal pillars and the shift by one pillar fits as well
- **THEN** the path is not moved

#### Scenario: Best at the edge of the search
- **WHEN** the best fit lies at the edge of the search
- **THEN** the path is not moved

### Requirement: The window's later half agrees before the path moves
When two windows agree, the system SHALL compare the second window's later half alone, and SHALL move the path only if that
answer counts and agrees with the whole window's within 10 cm; the path moves by what the later half says.

#### Scenario: The scans pull the path back within the window
- **WHEN** a window is off at its start and in its place at its end
- **THEN** the path is not moved again

### Requirement: A moved section counts as measured
A moved section SHALL carry the mark `place_found_again` in its windows' readings (window record since schema 5, odometry
snapshot, loop closure capture), and the loop closure SHALL count its windows' travel as measured.

#### Scenario: A section found again
- **WHEN** the path was moved after a section
- **THEN** the section's windows carry the mark and count as measured in the weak runs

### Requirement: Nothing changes elsewhere
The system SHALL compute the comparison only after such a section. A run without one SHALL give the same result bit for bit
as with the setting off.

#### Scenario: A walk that is held throughout
- **WHEN** a recording without a section without hold is processed with the setting on and off
- **THEN** both results are identical bit for bit

### Requirement: A replay does not mix moved and unmoved windows
A replay from a record SHALL refuse to start, naming the window to start at, when the path was moved before its first
window in the recorded run and not in the replay, or in the replay and not in the recorded run. A replay of a window
capture SHALL be refused with the setting on.

#### Scenario: The setting is switched on for the replay
- **WHEN** a record made with the setting off is replayed with it on from a window after a slip
- **THEN** the replay is refused with the window before the slip as the start to use

### Requirement: Every answer is logged
The system SHALL log for every such section the fit before and after, the next best place, the shift, and whether it was
used or why not.

#### Scenario: An answer that does not count
- **WHEN** a comparison is not clear
- **THEN** its log line names the condition it missed
