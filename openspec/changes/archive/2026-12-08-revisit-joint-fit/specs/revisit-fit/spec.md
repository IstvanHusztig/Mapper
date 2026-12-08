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
trajectory itself does not turn, and a rest held in a hand SHALL be read as one. Roll and pitch SHALL be tied to the accelerometer at all times, moving or at rest,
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

#### Scenario: A rest held in the hand
- **WHEN** the sensor is held still in a hand for 8 s, with a hand's tremor and no net rotation
- **THEN** the stretch is read as a rest for the gyro bias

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

### Requirement: Free-space contradictions are measured for any trajectory

The tool SHALL report, for a trajectory of a recording and without fitting, where surfaces of one block of views lie
in space that rays of another block crossed, in both directions and per place, each count with the number of
surfaces that could have been contradicted, the free path tested, the distinct view blocks on each side and the
evidence each filter rejected. Each ray SHALL start at the sensor's optical centre at the time of its own return.
Space behind a return, space no ray sampled and space behind a masked return SHALL be unknown, neither free nor
occupied; returns of the walker's own body SHALL be masked; a place without opportunity SHALL be reported as not
judged. No rule SHALL name a floor, a step or a direction. The report SHALL state that it finds disagreement between
views, not which view is misplaced, and that it cannot see a fault both visits share.

#### Scenario: A visit displaced into what the other saw through
- **WHEN** one visit of a made-up scene with a ledge is displaced by a known amount, so that its surfaces enter space the other visit's rays crossed
- **THEN** the contradictions rise at the ledge and not at an unchanged place elsewhere, and return to the unchanged place's level when the displacement is undone

#### Scenario: A displacement into shadow
- **WHEN** the displacement moves the surfaces only into space hidden from the other visit
- **THEN** no contradiction is counted, and the place is reported with no opportunity

#### Scenario: Nothing wrong
- **WHEN** the scene is measured at its true poses, with an occluder in front, a view at a shallow angle and a walker-sized blocker moving with the sensor
- **THEN** no contradiction is counted beyond the stated tolerance, and the rays the blocker stopped give no free space

#### Scenario: A sensor that turns while it scans
- **WHEN** the sensor turns during a sweep and every ray of the sweep is started from one pose
- **THEN** the known-answer test fails, and it passes with each ray started at its own time

#### Scenario: Choices that carry no information
- **WHEN** the visits are swapped, the voxel grid is shifted by half a cell, or one sweep is given twice
- **THEN** the report is the same within the stated tolerance

### Requirement: A fit may be limited to a place

The fit SHALL be able to correct only the part of a trajectory that sees a given place. It SHALL name every stretch
of time whose returns end in the place or whose rays cross it, on every visit, and a fit that leaves one of them out
SHALL say which. Views outside the part SHALL keep their poses and MAY give their surfaces as fixed observations. The
ends of the part SHALL be tied to the trajectory around them as measurements with stated uncertainty, not held fixed;
the result SHALL report each join (position, rotation against the gyro, surfaces seen on both sides) and SHALL leave
every pose outside the part unchanged. Where the two ends cannot both be met, the part SHALL be extended or the
direction reported as unresolved.

#### Scenario: A viewing interval left out
- **WHEN** a made-up stair seen at three stretches of time is fitted with one of them left out
- **THEN** the stair stays doubled in the cloud of all times, and the result names the stretch that was left out

#### Scenario: Every view of the place
- **WHEN** the same stair is fitted with all three stretches
- **THEN** the stair is single, the joins agree with the gyro as the inside does, and no pose outside moved

#### Scenario: A misplaced end
- **WHEN** the trajectory at one end of the part is itself 0.3 m off along the travel
- **THEN** the inside is not bent to meet it beyond the end's stated uncertainty, and the disagreement at that join is reported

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
that ends at the count SHALL be reported as not settled; updates that reverse one another SHALL be reported, and a
shortened step SHALL not by itself make a level settled. The tool SHALL be able to report, from a saved state with
the matches frozen, the actual cost per source of trial steps of stated sizes against the predicted decrease.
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

#### Scenario: Trial steps from a saved state
- **WHEN** a saved state is given with its matches frozen and the solved step is tried in full, halved and quartered
- **THEN** each trial's actual cost per source is reported beside the predicted decrease, and the state itself is unchanged

#### Scenario: A bend nothing holds
- **WHEN** a made-up passage is fitted without the accelerometer and with rests only at its ends
- **THEN** the reported uncertainty of the far part's height is large, and small with the accelerometer on

### Requirement: Too little evidence stops the fit

If at a level a direction class has fewer pairs than the stated minimum where the previous level had enough, the fit
SHALL stop with a message naming the level and the class, and SHALL write no trajectory.

#### Scenario: The start is too far off
- **WHEN** the second visit starts 3 m off in height, beyond the coarsest gate
- **THEN** the fit stops with that message and writes nothing

#### Scenario: A start whose sigma along exceeds the fit's reach
- **WHEN** the start's stated sigma along a stretch is larger than the coarsest gate
- **THEN** the fit reports that stretch with its times and sigma as not captured, and does not count its agreement in
  height as placement along

### Requirement: The position along is measured per view

A command of its own SHALL measure, for any trajectory and each view block asked for, the correction along the
directions the geometry holds weakly, against reference views independent of it. The query's returns SHALL be fixed by
identity before any shift is tried; references SHALL be taken over the whole stated uncertainty and SHALL agree with
one another on distinct features; the query and its own scan support SHALL be excluded. Every view block asked for
SHALL get a row with exactly one status: resolved (with an interval), no overlap, no feature, several candidates,
search edge reached, or motion changes within the block. An unresolved row SHALL carry its candidates and support and
no correction, and SHALL NOT be counted as right. No rule SHALL name a floor, a wall, a level or a passage direction.
A resolved correction SHALL be read as a disagreement between the block and its reference, not as the block's own
error, and only on a trajectory whose visits agree across the axis within the measure's profile; an answer that
changes when the grid is moved by half a cell SHALL NOT be resolved.

#### Scenario: A planted shift
- **WHEN** a view of a made-up asymmetric scene is displaced by 0.5, 1.6 or 3.4 m along its weak direction
- **THEN** the row is resolved and its interval contains the planted shift; with no shift planted it contains zero

#### Scenario: A misplaced edge outside the place
- **WHEN** a displaced view draws a feature 3.4 m outside the place asked for
- **THEN** the feature's returns stay in the query and the shift is found, not dropped

#### Scenario: Repeats and blanks
- **WHEN** the scene repeats every 1.6 m, or has no feature across the weak direction, or the query is empty
- **THEN** the rows say several candidates, no feature and no overlap, with no correction

#### Scenario: Beyond the search
- **WHEN** the planted shift exceeds the search range
- **THEN** the row says search edge reached; with the range widened it is resolved

#### Scenario: An answer that depends on the grid
- **WHEN** the same block measured with the grid moved by half a cell gives a correction more than 0.3 m away, or none
- **THEN** the row says several candidates and lists both

#### Scenario: A shared error in the reference
- **WHEN** part of the reference carries the same shift as the query
- **THEN** the row is not resolved at zero by that part alone

### Requirement: Outputs

A fit SHALL write a trajectory folder in the format of the other trajectory tools, a table of the knots (corrections,
sigmas, flags), a table of the pairs per level, a log with the rule's constants and the gauge, and the state its last
system can be rebuilt from (poses, gyro bias, the accelerometer offset at full precision, the gauge, and the final
matches on request). The written trajectory SHALL have no step at the ends of the fitted time range beyond what the
gyro allows: a fit of a whole time range carries the poses outside it rigidly with the nearest fitted pose and says
so; a fit of a place leaves them unchanged and reports its joins. The tool SHALL change no input and run without
dMapper.

#### Scenario: A fitted piece
- **WHEN** a fit of a time range ends
- **THEN** the output folder holds the trajectory, the knot table, the pair table and the saved state, and the largest step of the trajectory across each end of the range is reported

#### Scenario: A state built again
- **WHEN** the saved state of a fit is loaded
- **THEN** its last system is rebuilt to rounding
