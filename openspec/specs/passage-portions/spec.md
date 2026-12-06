# passage-portions Specification

## Purpose
The passage chain's fit on portions of a walk instead of the whole walk: which stretches become portions, what a
portion's fit is, how the walk beyond it is moved, which check decides whether a result is published, and what the
chain reports and refuses. It keeps the fit's cost bounded by the blind stretches, not by the length of the recording.
What the chain cannot fit soundly it leaves at its start, and says so.

## Requirements

### Requirement: The chain finds the portions and names them before any fit

With portions asked for, the chain SHALL take the blind stretches the stations report, put stretches that pass the same
place into one portion, and give each portion one time range: from its first stretch to its last, widened by a stated
margin on either side and never beyond the walk between the rests. Ranges whose stretches share a time SHALL become one
portion. Where only the margins of two neighbouring ranges overlap, the sound walk between them SHALL be cut in its
middle when each half is at least a stated time, and the two SHALL become one portion otherwise, so that the portions
of a walk are disjoint in time.
A portion whose range passes no place twice SHALL not be fitted and SHALL be listed as such. The chain SHALL write
every portion with its range, its stretches, whether it is fitted and its estimated memory to the work folder and the
log before the first fit starts. A recording without a blind stretch SHALL get no fit, an unchanged trajectory and a
line that says so; a missing or failed stations result SHALL stop the chain.

#### Scenario: One blind stretch walked out and back
- **WHEN** the stations report one blind stretch on a made-up walk that goes out and comes back through it
- **THEN** the chain lists one portion whose range is the stretch widened by the margin on both sides, cut at the walk between the rests, to be fitted

#### Scenario: A passage walked in and out with a sound room between
- **WHEN** the stations report two blind stretches whose walked lines lie together, with sound walk between them
- **THEN** the chain lists one portion with one range that runs from the first stretch to the second and holds the room

#### Scenario: Visits of two places that alternate
- **WHEN** a made-up walk visits place A, place B, place A and place B, each visit a blind stretch
- **THEN** the chain lists one portion with one range that holds all four stretches

#### Scenario: Two places apart
- **WHEN** the stations report blind stretches of two places with more sound walk between them than two margins
- **THEN** the chain lists two portions with disjoint ranges, each with its full margin, in the order of the walk

#### Scenario: Two places close in time
- **WHEN** the stations report blind stretches of two places with less sound walk between them than two margins, and at least twice the stated time
- **THEN** the chain lists two portions whose ranges meet in the middle of that sound walk

#### Scenario: Two places with almost no sound walk between
- **WHEN** the stations report blind stretches of two places with less than twice the stated time of sound walk between them
- **THEN** the chain lists one portion with one range

#### Scenario: A stretch walked once
- **WHEN** the stations report one blind stretch on a made-up walk that passes it once
- **THEN** the chain lists the portion as not fitted, no fit runs for it, and the trajectory there is the start's

#### Scenario: No blind stretch
- **WHEN** the stations report no blind stretch
- **THEN** no fit runs, the trajectory written is the start's, and the summary says that nothing was fitted

### Requirement: A portion's fit is the whole-walk fit on its range, with each stretch's own direction

Inside a portion's range the trajectory SHALL be corrected by the same terms, priors, schedule and constants as the
whole-walk fit. The direction along the passage SHALL be taken per knot from the stretch the knot lies in, or the
stretch nearest in time, and the stations' measurements SHALL be those of the portion's own stretches, each along its
stretch's direction. Where the start has been turned against the stations' trajectory, the directions SHALL be turned
with it. A range that covers the whole walk with its one stretch named SHALL give the whole-walk fit's result within a
stated small tolerance.

#### Scenario: A range that covers the walk
- **WHEN** a made-up walk is fitted as one portion whose range is the whole walk
- **THEN** every fitted position equals the whole-walk fit's within the stated tolerance

#### Scenario: Two passages at right angles in one range
- **WHEN** a made-up walk has one range that holds two blind stretches at right angles
- **THEN** the knots of each stretch use that stretch's direction, and the fit recovers a planted error along each passage

#### Scenario: A start moved as a whole
- **WHEN** the same portion is fitted from a start and from that start shifted as a whole by a whole number of voxels
- **THEN** the two results differ by that shift within rounding

#### Scenario: A start turned as a whole
- **WHEN** the same portion is fitted from a start and from that start turned as a whole about the vertical
- **THEN** the stretches' directions used are turned by the same angle, and the two results differ by that turn within the stated tolerance

### Requirement: The walk beyond a portion keeps its shape and moves rigidly with the fitted walk it joins

The walk before a portion's range and after it SHALL be moved by one rigid motion per side: the mean of the fit's
correction over a stated time at that end of the range (its rotation, and the shift that goes with it), not the
correction of a single node. Over that time the written correction SHALL go evenly from the fit's own to that motion,
so that the pose of the first node beyond the range relative to the last fitted node is the start's own. The fit SHALL
write the whole trajectory once, and the chain SHALL use that trajectory for the cloud, the measures and the next
portion. For every moved piece the shift, the turn, how steady the turn is and what that would move the piece's
farthest node by SHALL be reported, and a shift or a lever beyond the stated sizes SHALL be warned about.

#### Scenario: The shape of the walk beyond
- **WHEN** a portion of a made-up walk is fitted
- **THEN** for the walk before and after the range the relative pose of any two nodes equals the start's within rounding, and the pose across each end of the range equals the start's own

#### Scenario: The walk after a stretch placed wrongly along the passage
- **WHEN** the start of a made-up out-and-back walk has everything after the blind stretch shifted along the passage by a planted amount
- **THEN** the fit moves that walk back as a whole, within the stated tolerance of the planted amount, and reports the motion

#### Scenario: Attitude noise at the end of a range
- **WHEN** the fit's correction at the last knots of a range carries a rotation that changes from knot to knot about a zero mean
- **THEN** a node a hundred metres beyond the range is moved by far less than one knot's rotation would move it, and the report gives the lever

#### Scenario: A turn common to the whole range
- **WHEN** the fit's correction is one steady rotation about the vertical over the whole range
- **THEN** the walk before and after the range is turned with it, and the written trajectory is the start turned as a whole

#### Scenario: An unsteady turn over a long piece
- **WHEN** the spread of the correction's rotation over the end of a range, times the distance to the piece's farthest node, exceeds the stated size
- **THEN** the result is written and the log and the summary carry a warning that names the piece and the lever

### Requirement: A portion's result is published only when the held-out views do not contradict it

For every fitted portion the chain SHALL compare the sound walk just outside the range on its two sides, which took no
part in the fit, on the start and on the result, using only pairs of surfaces seen from both sides. The comparison
SHALL be per direction (along the travel, sideways, vertical): a direction with too few pairs or no surface facing it
is not judged; a direction is worse when the two sides lie further apart after the fit than before, by more than a
stated amount and more than its own uncertainty. A portion with any judged direction worse SHALL not be published: its
start stands, and the summary gives the numbers. A portion SHALL be called supported only when the direction along the
travel is judged and no judged direction is worse; otherwise it SHALL be published and reported as not judged along,
and SHALL not be counted as support.

#### Scenario: A result the witness supports
- **WHEN** the two sides see common surfaces that face along the travel, and agree after the fit at least as well as before in every judged direction
- **THEN** the portion is published and the summary says "supported" with the numbers per direction

#### Scenario: A result the witness contradicts
- **WHEN** in a judged direction the two sides lie further apart after the fit than before, by more than the stated amount
- **THEN** the portion is not published, the trajectory keeps the start there, and the summary names the portion, the direction and the numbers

#### Scenario: Along is not judged
- **WHEN** the two sides agree across and in height but share no surface that faces along the travel
- **THEN** the portion is published and the summary says "not judged along"

#### Scenario: Pairs within one side do not count
- **WHEN** one side of the witness is long enough to hold two views more than the visit gap apart
- **THEN** only pairs with one view on each side enter the comparison

### Requirement: Several portions are fitted in the order of the walk, and one that fails does not stop the rest

Portions SHALL be fitted one after another in the order of the walk, each from the trajectory the one before left. A
later portion's fit SHALL move an earlier portion's range only as a whole: the relative poses inside it SHALL be
unchanged. A portion's stages SHALL be
published together or not at all. A portion whose fit stops, is refused or is contradicted SHALL keep its start; the
chain SHALL go on with the next portion and SHALL name the portion and the reason in its summary.

#### Scenario: Two portions
- **WHEN** a made-up walk has two portions
- **THEN** both are fitted in the order of the walk, the second from the first's trajectory, and the relative poses inside the first's range are as the first fit left them

#### Scenario: A portion that stops
- **WHEN** the first of two portions has a start too far off for the fit
- **THEN** that portion keeps its start, the second is fitted, and the summary names the first with the reason

#### Scenario: A portion stopped between its stages
- **WHEN** a portion's last stage stops after its first stages finished
- **THEN** nothing of that portion is published and its start stands

### Requirement: A portion too large is refused, and the cost is reported

Before a portion's fit the chain SHALL estimate the memory it needs and SHALL refuse the portion, keeping its start and
saying why, when the machine's free memory is less. Inside the fit, before its large tables are allocated, the fit
SHALL check their size against the free memory and SHALL stop with the numbers, nothing written, when it is less. For
every fitted portion the chain SHALL report the time and the peak memory.

#### Scenario: Too little memory before the fit
- **WHEN** a portion's estimated memory exceeds the free memory and the override is not given
- **THEN** the portion is not fitted, its start stands, and the summary states the estimate and the free memory

#### Scenario: Too little memory inside the fit
- **WHEN** the fit's tables for the pairs found would exceed the free memory
- **THEN** the fit stops before allocating them, writes nothing, and names the sizes

### Requirement: The chain fits portions by default, and the whole walk on request

The chain SHALL fit portions with a margin of 20 s unless the whole walk is asked for. With the whole walk asked for,
the chain SHALL run the whole-walk fit and give the same result as before this capability, bit for bit.

#### Scenario: The default
- **WHEN** the chain runs without naming a fit
- **THEN** it lists the portions and fits them, with the margin at 20 s

#### Scenario: The whole-walk chain
- **WHEN** the chain's tests of the whole-walk fit run, with the whole walk asked for, before and after this capability
- **THEN** every fitted position is identical

### Requirement: On recording 9 the portion's result holds the stated limits

The chain with portions on recording 9 SHALL hold the limits fixed in the design before the run, against the accepted
whole-walk result, with the margin at its stated value and at the shorter value the design names: the recess on both
passes, the stairs, the walls between the passes, the report card, the yardstick along, the trajectory, the walk after
the stretch, the pose where the fit ends, the witness and the speed of the written trajectory; the carried pieces'
motions SHALL be reported.

#### Scenario: Recording 9
- **WHEN** the chain with portions runs on recording 9 from the accepted run's odometry and capture, with stations identical to the accepted run's
- **THEN** every measure of the design's gate table is within its limit, or the measure that is not is reported to the user as a number without a verdict
