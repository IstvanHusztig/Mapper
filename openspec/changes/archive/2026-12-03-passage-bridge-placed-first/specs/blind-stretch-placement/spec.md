# Spec Delta

## Purpose

How the revisit fit places a stretch of a walk that the stations did not place (a blind stretch, such as the bridge
between two placed ends): what the inertial measurements must see there, how far the start is believed, what is
reported about the motion, how a result is judged, and when a search over offsets may move the stretch.

## ADDED Requirements

### Requirement: No displacement goes unread by the accelerometer

The accelerometer term SHALL read the positions densely enough that a displacement of the path lasting as long as one
of its windows cannot cost nothing, whatever its phase against the windows. Windows that share samples SHALL be weighted
with their shared noise, so that denser windows claim no more of a constant tilt than windows that do not overlap by
more than half, and the weighting SHALL stay well conditioned for a walk of any length.

#### Scenario: A bump between the readings
- **WHEN** a made-up walk gets a displacement of 1.2 m over 2 s centred midway between two window centres of the earlier layout
- **THEN** the term's residual shows it (more than 0.3 m/s2), where the earlier layout showed none

#### Scenario: Denser windows do not claim more tilt
- **WHEN** the sigma of a constant tilt is read from the term with windows at every half window and at every window
- **THEN** the two agree within 5 %

#### Scenario: A long walk stays well conditioned
- **WHEN** the covariance of the windows of a walk of about 230 s is formed
- **THEN** its condition number is below 150

### Requirement: The start is believed only as far as the stations state it

Where the stations placed a moment with a stated sigma larger than the start's prior, the fit SHALL hold the start
along the stations' direction no tighter than that sigma. In the other directions, and wherever the stations state no
larger sigma, the start's prior SHALL be unchanged.

#### Scenario: A moment the stations call uncertain
- **WHEN** the stations state a sigma of 1.3 m along the passage at a moment and the start's prior is 0.3 m
- **THEN** the start's prior along the stations' direction at that moment is 1.3 m, and across it and in height 0.3 m

#### Scenario: A moment the stations placed well
- **WHEN** the stations state a sigma below the start's prior, or none
- **THEN** the start's prior there is the same as without the stations' sigmas

#### Scenario: A featureless stretch is still not moved by noise
- **WHEN** a made-up passage has no surface facing the travel, the stations state a large sigma along it, and the inertial measurements agree with the start
- **THEN** the position along stays at the start within the stated limit of the existing guard tests

### Requirement: The motion's plausibility is reported per level

After each level the fit SHALL report the largest speed over a knot interval and the largest accelerometer mismatch at
the windows' centres and midway between them, each with its time. The reading SHALL change no result.

#### Scenario: A bump made by a level
- **WHEN** a level moves a 2-3 s stretch by more than a metre against its neighbours
- **THEN** that level's reading names the stretch's time with a speed or a mismatch larger than any reading of the levels before

#### Scenario: The reading changes nothing
- **WHEN** a fit is run with and without the reading
- **THEN** every number of the result is identical

### Requirement: A change of the fit is judged from more than one start

A change that is meant to place a blind stretch SHALL be judged on at least two starts of the same recording that
differ in their inputs, with measures that do not take an earlier fit as the truth: the distance between the two
visits' drawings of a marked surface, and the motion's plausibility. A result from one start SHALL be reported as one
result, not as the change's effect.

#### Scenario: Two starts agree
- **WHEN** the coarse stage is run from both starts with the change
- **THEN** the report gives, per start and per update, the distance between the two visits' drawings of the marked surface, and the largest speed over a knot interval in the blind stretch

#### Scenario: Two starts disagree
- **WHEN** the marked surface closes from one start and not from the other
- **THEN** the change is reported as not shown, and it is not made the default

### Requirement: A search may place a blind stretch only where the evidence singles out one placement

If a search over offsets along the passage is used to place a blind stretch before the local fit, it SHALL score the
stretch's views against surfaces that other visits saw, keep the stretch's placed ends, and move the stretch only where
one placement is better than every other by a stated margin and a surface withheld from the scoring confirms it.
Otherwise it SHALL leave the stretch as it was and report the competing placements with their scores.

#### Scenario: One placement stands out
- **WHEN** a made-up passage has relief seen on both visits and the stretch starts 1.2 m off
- **THEN** the search places it within 0.1 m, and the withheld surface agrees within the stated limit

#### Scenario: Repeating relief
- **WHEN** a made-up passage has relief that repeats at a spacing inside the search's range
- **THEN** the stretch is not moved, and the report lists the competing placements with their scores

#### Scenario: A stretch without relief
- **WHEN** no surface across the passage is seen on both visits in the stretch
- **THEN** the stretch is not moved and is reported as not placed

#### Scenario: A small change of the start
- **WHEN** the stretch's start is shifted by 0.17 m
- **THEN** the search gives the same placement within 0.05 m, or reports that it does not
