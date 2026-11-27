# Spec Delta

## Purpose

An offline prototype tool that measures how well different visits of a place agree for a given trajectory of a
recording, and that fits all visits jointly to the surfaces they share, with inertial and station constraints. It
informs the design of a second odometry pass; it is not a processing stage.

## ADDED Requirements

### Requirement: Agreement between views is measured for any trajectory

The tool SHALL report, for a trajectory of a recording and a time range, the signed distance between surface patches
of the same place seen at different times, separately for views of the same pass and of another visit, and separately
for the vertical direction, the direction of travel and sideways, each with its median, its 90th percentile and its
coverage. It SHALL never compare a view with itself or with views closer in time than the stated gap, and it SHALL
state that the numbers are agreement between views, not accuracy.

#### Scenario: A planted offset between two visits
- **WHEN** the second visit of a made-up passage is displaced by 0.20 m upward and the check runs on that trajectory
- **THEN** the vertical class of "another visit" reports about +0.20 m with the planted sign, and the same-pass classes report about zero

#### Scenario: No surface holds a direction
- **WHEN** no patch facing the direction of travel is seen in both visits
- **THEN** the along class is reported as NOT MEASURED with its count, not as zero

### Requirement: Withheld views are measured against the rest

The tool SHALL accept time blocks to withhold. Withheld views SHALL give no evidence to a fit, and SHALL afterwards be
measured against all other views with the same report as the check.

#### Scenario: A failure hidden by the fit's own residuals
- **WHEN** a withheld block is displaced by 0.30 m in a made-up scene and the fit runs without it
- **THEN** the withheld block's report shows about 0.30 m while the fitted views' residuals stay small

### Requirement: Every visit moves in the joint fit

The fit SHALL correct all visits together and hold none as the reference. Its result SHALL not depend on the order in
which the visits are given nor on which knot carries the gauge, beyond the stated tolerance, and the output SHALL name
the gauge.

#### Scenario: Errors on both visits
- **WHEN** pose errors are planted on the first and on the second visit of a made-up stepped passage
- **THEN** both are corrected and the relative geometry is recovered within the test's tolerance

#### Scenario: Visits swapped
- **WHEN** the same data are fitted with the visits in reverse order and the gauge at the other end
- **THEN** the relative positions and rotations agree with the first fit within the stated tolerance

### Requirement: Surfaces are matched as oriented patches, layers kept apart

Evidence SHALL be pairs of small planar patches with a normal, seen at different times, matched by place, normal and
distance. A voxel that holds more than one surface SHALL give no patch, and a patch SHALL not be matched to a surface
of another layer at the final level. No rule SHALL name a floor, a wall, a level or a passage direction for the
surfaces.

#### Scenario: Two layers whose point counts flip
- **WHEN** a stationary sensor sees a grate and the surface below it, and the share of points on each flips between two visits
- **THEN** the fitted correction stays below 1 cm

#### Scenario: Rough ground
- **WHEN** the ground of a made-up passage has random bumps and a step, and the second visit has planted height, across, along and tilt errors
- **THEN** the errors are recovered within the test's tolerance without any setting that describes the ground

### Requirement: Evidence is capped per patch and visit

A surface seen for a long time SHALL not outweigh one seen briefly: the weight of a patch over all its pairs SHALL be
bounded.

#### Scenario: A long dwell
- **WHEN** one visit dwells ten times longer in front of a wall than the other
- **THEN** the fitted result changes by less than 1 cm against the same scene without the dwell

### Requirement: Inertial constraints

The rotation between knots SHALL be tied to the integrated gyro within its stated uncertainty, with a gyro bias
that may drift slowly within stated limits; a quiet stretch SHALL count as a reading of that bias only where the
trajectory itself does not turn. Roll and pitch SHALL be tied to the accelerometer at all times, moving or at rest,
through the trajectory's own change of position over a stated window, with an accelerometer offset estimated; windows
that overlap SHALL weigh only what they hold independently, and the weight SHALL not depend on the number of knots.
The tool SHALL report, for any trajectory and without fitting, how far its motion departs from the accelerometer, raw
and with a declared offset, from samples inside the stated ranges only; an offset the report fits for itself SHALL be
labelled and SHALL not be used to judge a trajectory. It SHALL also report how far the start trajectory's rotations
depart from the integrated gyro. The accelerometer term SHALL be testable on stretches where it was withheld. Where the
IMU's time stamps fail their guard, or their shift lies beyond what the guard searched, the accelerometer SHALL not be
used, and the result SHALL say so.

#### Scenario: A tilt error with no still moment
- **WHEN** a made-up walk that turns round at its far end, with no still interval, has a constant pitch error of 2 degrees planted on all poses
- **THEN** the fit removes it within 0.3 degrees

#### Scenario: A walk that never turns
- **WHEN** the made-up walk comes back at the heading it went out with
- **THEN** the result reports its constant tilt as held only by the offset's prior, with that sigma, not as measured

#### Scenario: The check and a constant tilt
- **WHEN** a tilt of 1 degree is planted on a walk at a fixed heading and the check is given the true offset
- **THEN** it reads 1 degree within 0.1, and the reading with the offset the check fits for itself is labelled as no judgement

#### Scenario: Overlapping windows
- **WHEN** made-up walks with white accelerometer noise at the stated sigma are fitted many times, at two knot intervals
- **THEN** the scatter of the recovered tilt about the truth agrees with the reported sigma within a factor of 0.7 to 1.4

#### Scenario: A stretch the term did not use
- **WHEN** the term is withheld in blocks of time
- **THEN** no window that touches a block gives a row, and the check is reported for those blocks from windows that share no sample with the term's

#### Scenario: A steady turn is not a rest
- **WHEN** the sensor turns steadily at 2 degrees per second about the vertical for 8 s
- **THEN** no reading of the gyro bias is taken there, and the stretch is listed as dropped

#### Scenario: A shift beyond the guard's search
- **WHEN** the IMU's time stamps are shifted by 32 ms
- **THEN** the accelerometer is not used and the result says the shift lies beyond the search

#### Scenario: A slow bend shared by both visits
- **WHEN** both visits of a made-up passage carry the same pitch error growing to 1 degree over 20 s, with no still moment between
- **THEN** the check reports it within 0.1 degrees, and the fit removes it within 0.2 degrees

#### Scenario: A sensor turning in the hand
- **WHEN** the sensor turns at 30 degrees per second about a pivot 0.3 m away while the walker stands
- **THEN** no tilt is read from it beyond 0.1 degrees

#### Scenario: A true incline
- **WHEN** the made-up passage rises by 2 degrees over its length
- **THEN** the fitted passage keeps that rise within 0.2 degrees

### Requirement: Stations are uncertain measurements along the passage

The stations of `tools/passage_stations.py` SHALL enter as measurements of the position along the stretch's direction
with their sigma at the station views; elsewhere the position along SHALL be free to follow surfaces that hold it,
under a smoothness prior.

#### Scenario: A step edge between two stations
- **WHEN** the start trajectory carries the second visit 0.8 m too far along at a step seen in both visits, between two stations
- **THEN** the fit moves it back within the test's tolerance while the station views move by less than their sigma

### Requirement: Shape ties the visits along the travel over metres

Before the fine fit, the tool SHALL look for the slide along the travel, within a stated reach of several metres,
that makes a stretch of a later view agree with earlier views of the same ground, SHALL accept it only where
neighbouring stretches agree on it and at least one is clear, and SHALL hold it in the fit as a measurement between
the two visits it relates (their relative place along a stated direction, with a stated sigma), neither visit being
the reference. Measurements of place (stations, ties) SHALL keep their targets against the original start through
every stage. Flat ground SHALL give no tie.

#### Scenario: A tie moves two visits against one another
- **WHEN** a tie of 0.40 m between two visits of a made-up passage is given to the fit
- **THEN** their relative place changes by 0.40 m within 3 cm, and the stations' places stay within their sigma

#### Scenario: A step seen on both passes, the second pass two metres off
- **WHEN** the second visit of a made-up stepped passage starts 2 m off along the travel and half a metre low
- **THEN** a tie within 0.15 m of the planted offset is found and applied to the second visit only

#### Scenario: Flat ground
- **WHEN** the same offsets are planted in a passage without a step
- **THEN** no tie is reported

### Requirement: A surface does not lie where another view saw through

A slide along the travel that puts surfaces of one view into space that rays of another view crossed on their way to
a further end SHALL count as a contradiction at the place where it occurs. Contradictions SHALL be judged per place,
with the number of surfaces that could have contradicted, not per stretch of time: a fault elsewhere SHALL not outvote
a place. Where the slides that remove a place's contradictions form one narrow interval, its middle SHALL be a tie
between the views that saw the place, with half its width as the sigma. A real overhang SHALL not count as a
contradiction, and space no view saw through SHALL be neither free nor occupied.

#### Scenario: A fault elsewhere
- **WHEN** a stretch has many contradictions several metres from a ledge and a few at the ledge that vanish at one slide
- **THEN** the ledge gives its tie, and the far contradictions are reported as their own place

#### Scenario: A ledge seen from below on one pass and from on top on the other
- **WHEN** the pass that sees the ledge from on top is placed 0.5 m too far, so that its floor hangs over the steps the other pass saw
- **THEN** the slides that keep the overhang are impossible, and a tie within 0.15 m of the planted offset is found

#### Scenario: A shelf seen from below
- **WHEN** one pass sees a real overhang from below and the other its top
- **THEN** no contradiction is counted and no tie is made from it

### Requirement: Weak directions keep their prior and say so

A direction that the patches do not hold at a knot SHALL keep its prior, SHALL be reported with its sigma, and SHALL
be flagged as held by the prior.

#### Scenario: A featureless tube
- **WHEN** a made-up passage has no surface facing the direction of travel
- **THEN** the position along stays at the start's within the prior, its reported sigma is large, the knots are flagged, and the other directions are still recovered

#### Scenario: A prior does not decide what measurements hold
- **WHEN** the fit of a recording is repeated with the start's prior made negligible
- **THEN** places the measurements hold move by no more than the stated limits, or the difference is reported

### Requirement: The fit states how settled and how certain it is

Each level SHALL be repeated until its largest update is under stated limits or a stated count is reached, and a level
that ends at the count SHALL be reported as not settled; updates that reverse one another SHALL be damped and reported.
The tool SHALL report how far followed returns still move over the last updates, as the largest single move and the
largest excursion. The tool SHALL report the uncertainty of the height and tilt of far places against the gauge and
against the stop before, from all knots together at the final poses, with each source of measurement removed in turn
and stated as conditional on the matches chosen with all sources; a quantity that no measurement determines SHALL be
reported as free, never as a number. It SHALL list abrupt changes of the correction between neighbouring knots.

#### Scenario: A height nothing measures
- **WHEN** the only measurement of a height is removed
- **THEN** that height is reported as free

#### Scenario: Updates that reverse
- **WHEN** the followed returns move by 0, +4, 0, +4, 0 cm over the last updates
- **THEN** the reported move is 4 cm, and the level says that its updates reversed

#### Scenario: A level cut short
- **WHEN** a level ends at its count while its updates are above the limits
- **THEN** the result says not settled and gives the largest update left

#### Scenario: A bend nothing holds
- **WHEN** a made-up passage is fitted without the accelerometer and with rests only at its ends
- **THEN** the reported uncertainty of the far part's height is large, and small with the accelerometer on

### Requirement: Too little evidence stops the fit

If at a level a direction class has fewer pairs than the stated minimum where the previous level had enough, the fit
SHALL stop with a message naming the level and the class, and SHALL write no trajectory.

#### Scenario: The start is too far off
- **WHEN** the second visit starts 3 m off in height, beyond the coarsest gate
- **THEN** the fit stops with that message and writes nothing

### Requirement: Outputs

A fit SHALL write a trajectory folder in the format of the other trajectory tools, a table of the knots (corrections,
sigmas, flags), a table of the pairs per level, and a log with the rule's constants and the gauge. The tool SHALL
change no input and run without dMapper.

#### Scenario: A fitted piece
- **WHEN** a fit of a piece ends
- **THEN** the output folder holds the trajectory, the knot table and the pair table, and the trajectory outside the fitted time range equals the start trajectory
