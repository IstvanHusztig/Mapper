# Spec Delta

## Purpose

The passage chain's fit on portions of a walk instead of the whole walk: which stretches become portions, how far a
portion's fit reaches into the sound walk, what happens to the walk beyond it, and what the chain reports and refuses.
It keeps the fit's cost bounded by the blind stretches, not by the length of the recording.

## ADDED Requirements

### Requirement: The chain finds the portions and names them before any fit

With portions asked for, the chain SHALL take the blind stretches the stations report, widen each by a stated margin
into the walk on either side (never beyond the walk between the rests), join ranges that touch or leave less than a
stated time of sound walk between them, and group stretches that pass the same place into one portion. It SHALL write
every portion with its time ranges, the sound pieces beside and between them and its estimated memory to the work
folder and the log before the first fit starts. A recording without a blind stretch SHALL get no fit, an unchanged
trajectory and a line that says so.

#### Scenario: One blind stretch
- **WHEN** the stations report one blind stretch on a made-up walk
- **THEN** the chain lists one portion whose range is the stretch widened by the margin on both sides, cut at the walk between the rests

#### Scenario: Two stretches close in time
- **WHEN** the stations report two blind stretches whose widened ranges leave less than the stated time of sound walk between them
- **THEN** the chain lists one portion with one range

#### Scenario: A passage walked out and back with a sound room between
- **WHEN** the stations report two blind stretches whose walked lines lie together and enough sound walk between their widened ranges
- **THEN** the chain lists one portion with two ranges and the room as a sound piece between them

#### Scenario: No blind stretch
- **WHEN** the stations report no blind stretch
- **THEN** no fit runs, the trajectory written is the start's, and the summary says that nothing was fitted

### Requirement: A portion's fit is the whole-walk fit on its ranges

Inside a portion's ranges the trajectory SHALL be corrected by the same terms, priors, schedule and constants as the
whole-walk fit. A portion whose range covers the whole walk SHALL give the whole-walk fit's result, bit for bit. The
stations' measurements and direction SHALL be those of the portion's own stretches.

#### Scenario: A range that covers the walk
- **WHEN** a made-up walk is fitted as one portion whose range is the whole walk
- **THEN** every fitted position equals the whole-walk fit's

#### Scenario: Two passages in different directions
- **WHEN** a made-up walk has two portions whose passages run in different directions
- **THEN** each portion's fit uses its own passage's direction for the stations' measurements

### Requirement: The walk beyond a portion keeps its shape and moves as a whole

The walk before a portion's first range and after its last SHALL be carried rigidly with the fitted walk it meets: the
relative poses of its nodes SHALL be unchanged, and the written trajectory SHALL have no step where the fit ends beyond
the start's own. The motion of every carried piece SHALL be reported, with the largest move of any of its nodes, and a
motion beyond the stated sizes SHALL be warned about.

#### Scenario: The shape of the walk beyond
- **WHEN** a portion of a made-up walk is fitted
- **THEN** for the walk before and after the ranges the relative pose of any two nodes equals the start's within rounding, and the step across each end of a range equals the start's own

#### Scenario: The walk after a stretch placed wrongly along the passage
- **WHEN** the start of a made-up out-and-back walk has everything after the blind stretch shifted along the passage by a planted amount
- **THEN** the fit moves that walk back as a whole, within the stated tolerance of the planted amount, and reports the motion

#### Scenario: A large motion
- **WHEN** a carried piece moves by more than the stated size
- **THEN** the result is written and the log and the summary carry a warning that names the piece and its motion

### Requirement: A sound piece between two ranges is tied with its own uncertainty and limited

A sound piece between two ranges of a portion SHALL enter the fit as a measurement of its shape between the two ranges'
ends, with a stated uncertainty that grows with the piece's duration. The written trajectory SHALL have no step at
either end of the piece. The fit SHALL report what the measurement left unexplained. Beyond the stated limit the
portion SHALL not be written: its start stands, and the chain names the piece and the amount.

#### Scenario: A room that fits
- **WHEN** a made-up passage is walked out and back with a sound room between, and the room's shape in the start is right within its stated uncertainty
- **THEN** the portion is written, the trajectory has no step at either end of the room, and the report gives the amount left unexplained in sigmas

#### Scenario: A room whose shape is wrong
- **WHEN** the room's own shape in the start has a planted error many times its stated uncertainty, so that the two passes of the passage cannot agree while the room keeps its shape
- **THEN** the portion's result is not written, the trajectory keeps the start there, and the log names the room and the amount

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
along, the trajectory, the walk after the stretch and the places where the fit ends.

#### Scenario: Recording 9
- **WHEN** the chain with portions runs on recording 9 from the accepted run's odometry, capture and stations
- **THEN** every measure of the design's gate table is within its limit, or the measure that is not is reported to the user as a number without a verdict
