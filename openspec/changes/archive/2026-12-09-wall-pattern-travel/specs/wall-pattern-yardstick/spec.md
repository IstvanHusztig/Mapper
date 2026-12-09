# Spec Delta

## Purpose

The along yardstick as a measuring instrument: how far along a passage a moment of the walk draws the walls' fine
pattern off, read from the returns' relief (and, optionally, their reflectivity) against other returns of the same
recording. It measures agreement between views of the same walls, not accuracy against a survey.

## ADDED Requirements

### Requirement: What the yardstick reads, and its default
The yardstick SHALL read, for every return near the walked line, its relief against the wall level of its own moment
of the walk (so a moment placed wrongly along carries its relief with it), collect the relief in cells on each
surface (two walls, ceiling, floor), and match a moment's picture against a reference picture over shifts along the
passage. With no option given it SHALL behave as before this change: cells of 2 x 3 cm, a relief of 2 cm and more,
moments of 2 s, the reference being every return of the recording at least 8 s away, a reach of 1.5 m, and the
verdicts agrees, off and unjudged with its cause. Its output for recording 9's gate SHALL NOT change.

#### Scenario: The gate's measure is unchanged
- **WHEN** the yardstick is run on recording 9's accepted cloud with no option
- **THEN** every row of its table equals the one written before this change

#### Scenario: A wall without a pattern
- **WHEN** a moment sees only smooth walls
- **THEN** it is unjudged with the cause "too little relief", also when a slide is planted there

### Requirement: Earlier returns only
The yardstick SHALL offer a mode in which a moment's reference is made only of returns recorded before the moment,
at least a stated time earlier, and optionally no longer ago than a stated time. Nothing recorded at or after the
moment SHALL enter that reference. The table SHALL say which mode made it.

#### Scenario: A slide planted on the way out
- **WHEN** 3 s of a made-up corridor walked once are slid 0.4 m along, and the walls carry a pattern that the
  moments before saw too
- **THEN** in the earlier-only mode those moments read off by 0.4 m within the yardstick's resolution, and the
  moments before the slide agree

#### Scenario: Nothing seen before
- **WHEN** a moment sees a wall that no earlier return reached
- **THEN** it is unjudged with a cause that says the reference does not see this place

### Requirement: The pattern's scale is an option
The relief threshold, the cell size and the moment's length SHALL be options, each reported with the table. For a
pattern too sparse for correlation the yardstick SHALL offer a second matching: distinctive spots of each picture
vote for the shift that brings a spot of the moment onto a like spot of the reference, and the shift with the most
votes is the reading, with the same rule against a rival shift as the correlation has. A table SHALL say which
matching made each row.

#### Scenario: A sparse pattern
- **WHEN** a made-up wall carries a dozen small spots at irregular places and nothing else, and a moment is slid
  0.3 m
- **THEN** the voting reads 0.3 m within its resolution, and the correlation's row is unjudged or reads the same

#### Scenario: A repeating pattern
- **WHEN** a made-up wall carries the same feature every 0.5 m
- **THEN** both matchings report the moment as ambiguous, not as a shift

### Requirement: Reflectivity as a second picture
The yardstick SHALL be able to make the same pictures from the returns' reflectivity (the cell's mean of the reliable
returns, each surface's slow variation removed) and match them by the same code, so that relief and reflectivity are
read on the same moments, cells and reference. Each SHALL be reported on its own; they SHALL NOT be mixed into one
reading.

#### Scenario: A flat wall with a painted pattern
- **WHEN** a made-up wall has no relief and a pattern in its reflectivity, and a moment is slid 0.3 m
- **THEN** the relief's row is unjudged and the reflectivity's row reads 0.3 m within its resolution

### Requirement: The controls say what the pattern is not
For any reading the yardstick SHALL be able to produce, with the same moments, cells, reference and matching:
a picture made of the number of returns per cell alone; pictures whose values are shuffled among returns of like
range, angle of incidence and height while their places stay; and planted slides of stated sizes and both signs,
applied to the returns of chosen moments. It SHALL report, per control, how many moments it judges and where their
readings lie, beside the real reading.

#### Scenario: The scanner's own pattern
- **WHEN** a made-up recording has smooth walls and a point density that repeats along the passage
- **THEN** the relief's reading is unjudged, and the density control shows the pattern as the density's

#### Scenario: A planted slide is followed
- **WHEN** slides of 0.05, 0.2 and 0.4 m, each in both directions, are planted on moments the yardstick judges
- **THEN** each reading changes by the planted amount within the yardstick's resolution, with the planted sign

### Requirement: Numbers, coverage and no verdict on the map
Every run SHALL report, for the stretch asked for: the number of moments, how many are judged, how many agree and how
many are off with the largest offset, the causes of the unjudged ones, and the share of the stretch's time the judged
moments cover. A moment that cannot be judged SHALL be reported as unjudged with its cause, never as agreeing. The
yardstick SHALL refuse a walk that is not straight within its limit, as before, unless forced, and SHALL say in its
output that its readings are agreement between views of the same walls.

#### Scenario: A walk that bends
- **WHEN** the yardstick is asked to read a walk whose line departs from straight beyond its limit
- **THEN** it refuses before reading any cloud and names the departure
