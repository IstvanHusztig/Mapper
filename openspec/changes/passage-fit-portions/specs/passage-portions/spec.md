# Spec Delta

## Purpose

The passage chain's fit on portions of a walk instead of the whole walk: which stretches become portions, what a
portion's fit may move, how the places where a portion meets the rest of the walk are judged, and what the chain reports
and refuses. It keeps the fit's cost bounded by the blind stretches, not by the length of the recording.

## ADDED Requirements

### Requirement: The chain finds the portions and names them before any fit

With portions asked for, the chain SHALL take the blind stretches the stations report, widen each by a stated margin
into the walk on either side (never beyond the walk between the rests), and group stretches that pass the same place
into one portion. It SHALL write every portion with its time ranges, its sound parts, its observing views and its
estimated memory to the work folder and the log before the first fit starts. A recording without a blind stretch SHALL
get no fit, an unchanged trajectory and a line that says so.

#### Scenario: One blind stretch
- **WHEN** the stations report one blind stretch on a made-up walk
- **THEN** the chain lists one portion whose range is the stretch widened by the margin on both sides, cut at the walk between the rests

#### Scenario: A passage walked out and back with a sound room between
- **WHEN** the stations report two blind stretches whose walked lines lie together and a sound stretch longer than the stated minimum between them
- **THEN** the chain lists one portion with two ranges and the room as a sound part between them

#### Scenario: No blind stretch
- **WHEN** the stations report no blind stretch
- **THEN** no fit runs, the trajectory written is the start's, and the summary says that nothing was fitted

### Requirement: Only the blind walk bends, the sound walk keeps its shape

In a portion's fit the trajectory inside the portion's ranges SHALL be corrected as the whole-walk fit corrects it. Each
stretch of the walk outside the ranges SHALL move, if at all, as one rigid piece: the relative poses of its nodes SHALL
be unchanged. The place and the heading of the first sound part SHALL be the reference and SHALL not change. Every sound
part's motion SHALL be reported.

#### Scenario: The shape of a sound part
- **WHEN** a portion of a made-up walk is fitted
- **THEN** for every sound part the relative pose of any two of its nodes equals the start's within the stated tolerance

#### Scenario: The walk after a stretch placed wrongly along the passage
- **WHEN** the start of a made-up out-and-back walk has everything after the blind stretch shifted along the passage by a planted amount
- **THEN** the fit moves that part back as a whole, within the stated tolerance of the planted amount, and reports the motion

#### Scenario: The reference
- **WHEN** a portion is fitted that has a sound part before its first range
- **THEN** the position and the heading of that part's node at the join are the start's

### Requirement: A join is continuous, judged and limited

Where a range meets a sound part, the written trajectory SHALL have no step in position or rotation beyond the stated
limit. The fit SHALL report for every join the step, the rotation across it against the gyro compared with the inside,
and the agreement of the surfaces seen from both sides. A portion with a join beyond the limit SHALL not be written: its
start stands, and the chain names the join and the step.

#### Scenario: A join that holds
- **WHEN** a portion of a made-up walk with relief is fitted
- **THEN** every join's step is within the limit and the report lists the step, the gyro reading and the surfaces' agreement for each join

#### Scenario: Two sides that cannot be brought together
- **WHEN** the sound part between two ranges of a made-up portion has a planted error in its own shape, so that the two passes of the passage cannot agree while the part stays rigid
- **THEN** the portion's result is not written, the trajectory keeps the start there, and the log names the join and its step

### Requirement: Sound views that see the portion's place observe

Views of the sound walk near a portion's joins, and views of other times that pass close to the portion's walked line,
SHALL give pairs with the portion's views and with observing views of another sound part. Two views of the same sound
part SHALL give no pair. An observing view SHALL move only with its sound part.

#### Scenario: A feature at the passage's mouth
- **WHEN** a made-up step edge is seen from the sound walk before a blind stretch and again from inside the stretch, and the start puts the two apart
- **THEN** after the fit the two agree within the stated tolerance, and the sound walk's own shape is unchanged

#### Scenario: Views of one part
- **WHEN** two observing views belong to the same sound part
- **THEN** no pair between them enters the fit

### Requirement: Several portions are fitted in a stated order, and one that stops does not stop the rest

Portions SHALL be fitted one after another, the one whose times span the least first, each from the trajectory the one
before left. A portion whose fit stops or is refused SHALL keep its start; the chain SHALL go on with the next portion
and SHALL name the stopped portion and the reason in its summary.

#### Scenario: Two portions
- **WHEN** a made-up walk has two portions
- **THEN** both are fitted in the stated order, and the second fit leaves the shape inside the first's ranges as the first fit left it

#### Scenario: A portion that stops
- **WHEN** the first of two portions has a start too far off for the fit
- **THEN** that portion keeps its start, the second is fitted, and the summary names the first with the reason

### Requirement: A portion too large is refused, and the cost is reported

Before a portion's fit the chain SHALL estimate the memory it needs and SHALL refuse the portion, keeping its start and
saying why, when the machine's free memory is less. For every fitted portion the chain SHALL report the time and the
peak memory.

#### Scenario: Too little memory
- **WHEN** a portion's estimated memory exceeds the free memory and the override is not given
- **THEN** the portion is not fitted, its start stands, and the summary states the estimate and the free memory

### Requirement: Without the option the chain is unchanged

Without portions asked for, the chain SHALL run the whole-walk fit and give the same result as before this capability,
bit for bit.

#### Scenario: The whole-walk chain
- **WHEN** the chain's tests of the whole-walk fit run before and after this capability
- **THEN** every fitted position is identical

### Requirement: On recording 9 the portion's result holds the stated limits

The chain with portions on recording 9 SHALL hold the limits fixed in the design before the run, against the accepted
whole-walk result: the recess on both passes, the stairs, the walls between the passes, the report card, the yardstick
along, the joins, the sound parts' shape and the motion of the part after the stretch.

#### Scenario: Recording 9
- **WHEN** the chain with portions runs on recording 9 from the accepted run's odometry, capture and stations
- **THEN** every measure of the design's gate table is within its limit, or the measure that is not is reported to the user as a number without a verdict
