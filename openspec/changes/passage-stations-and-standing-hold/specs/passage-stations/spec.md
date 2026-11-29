## ADDED Requirements

### Requirement: Faces across a blind stretch
With `use_passage_stations = true` the stage after the odometry SHALL find, for every blind stretch (a sequence of
windows weak by their readings along a common weak direction, at least 5 s long), the faces across that direction in
the windows' points, using the nodes' rotations and not their positions. A face SHALL be a planar surface whose normal
lies within 30 degrees of the direction and which extends at least 0.3 m along both of its in-plane directions; it
SHALL be kept with its time, its signed distance along the direction, its extent and its side. A surface along the
direction SHALL NOT be a face, at any range.

#### Scenario: An end wall seen while standing
- **WHEN** the sensor stands 25 m before a wall across the passage and looks along it
- **THEN** a face is found ahead at 25 m within 0.05 m in every slice of that time

#### Scenario: A side wall at the range limit
- **WHEN** the passage's side walls are the only surfaces and the points are cut at a range limit
- **THEN** no face is found, also not at the limit

#### Scenario: A bend
- **WHEN** a passage turns by 60 degrees between two straight parts
- **THEN** each part is its own blind stretch with its own direction

### Requirement: Stations from matched sets of faces
Two times of a stretch SHALL be tied only by a shift along the direction that brings at least two faces into
agreement within 0.10 m, or one wall closing the passage where it is the one possible pairing, and beside which no
other shift within a walker's reach brings two faces into agreement without a contradiction. Every shift within reach
SHALL be considered, also where faces agree only between the distances of single pairs. A tie SHALL NOT be made
where the placement with the ties made so far puts its shift more than the rule's limit in sigma away. A pair of
times that is ambiguous, or refused by its place, SHALL be reported as a candidate with its competing shifts (their
faces, contradictions, and place in metres and sigma) and SHALL NOT move a node; every tie SHALL report that it had
no competing shift and its place.
A shift SHALL be refused as hiding a face another view saw only where that view's sightlines to the face pass through
the places the hiding face's own returns fill; where rays were seen passing it, and by its size alone, a face SHALL
hide nothing. Every refused join SHALL be reported with its reason, and every stretch placed without a station between
two others with its sigma.
Tied times SHALL become stations with a sigma from their faces' agreement and the sensor's motion in view, not from
the scatter of the rays.

#### Scenario: Identical doors at even spacing
- **WHEN** the only faces of a passage are identical door frames 3 m apart
- **THEN** the ties between times are reported ambiguous and no node is moved because of them

#### Scenario: A competing shift
- **WHEN** two shifts between the same two times each bring two faces into agreement within 2 cm
- **THEN** neither is used and both are reported

#### Scenario: More chance faces than true ones
- **WHEN** a passage repeats itself so that a wrong shift brings three faces into agreement and the true shift two,
  one of them a wall closing the passage seen from the same side
- **THEN** the wrong shift is not taken, and the true shift is taken or reported as a candidate with its competing
  shifts

#### Scenario: A chance match far from its place
- **WHEN** two small views bring two faces into agreement by one shift, nothing competes with it, and the placement
  puts their shift far from it
- **THEN** the tie is not made, and the pair is reported as a candidate with the shift and its place

#### Scenario: Doors with one distinct end wall
- **WHEN** identical door frames stand at even spacing and one wall closing the passage is seen in both views
- **THEN** the views are tied on that wall

#### Scenario: The wall of a side opening
- **WHEN** a view stands at a side opening whose wall faces along the passage, beside the passage's section, and its
  far faces match the map
- **THEN** the join is made, and the wall does not count as hiding the far faces

#### Scenario: A wall with a doorway
- **WHEN** a wall across the passage has a doorway, and a shift would put a face seen by another view behind it
- **THEN** the shift is refused where that view's sightline meets the wall's solid part, and not where it passes the
  doorway

#### Scenario: Several faces seen from both ends of a walk
- **WHEN** four faces are seen at the start of a walk and again at its end
- **THEN** the two times are tied and the tie's shift is the travel between them within the stations' sigmas

### Requirement: A blind stretch is placed through its stations
The nodes of a stretch with at least two stations (its well-held ends count) SHALL be moved along its direction only:
held at the stations, kept within reach while the gait reading says standing, carried at a constant speed between.
Their position across the direction, their height and their rotation SHALL NOT change. The remaining uncertainty along
the direction SHALL be written into the windows' readings for the loop closure. A stretch end without a station SHALL
be carried and reported as not pinned with its sigma. A stretch with fewer than two stations SHALL be left as the
odometry had it and reported.

#### Scenario: A passage walked out and back with looks along it
- **WHEN** a walker stops twice on the way out and looks along the passage, turns at the far end and walks back
- **THEN** the stretch's nodes lie at the stations within their sigmas, and the travel between two stations is one
  walk without a reversal of more than 1 m

#### Scenario: No faces
- **WHEN** a blind stretch has no face across its direction
- **THEN** no node is moved, and the stretch is reported as having no stations

#### Scenario: Off keeps the results
- **WHEN** a parameters TOML without `use_passage_stations` is loaded
- **THEN** the setting is false, the odometry settings hash is unchanged, and the results are bit-identical to the
  results before the stage existed

#### Scenario: Repeatable
- **WHEN** the stage runs twice from the same odometry snapshot with the same settings
- **THEN** every node comes out bit for bit the same
