# Spec Delta

## Purpose

How every solving stage (the odometry's windows, the revisit fit's updates, the loop closure's pose graph, the
consistency stage, the stations) is opened to plug-in probes for debugging.
- Probes read a read-only snapshot of a solve, live or rebuilt from saved states, and write rows in one shared form.
- One reader with plug-in queries answers questions over any range: which source moves or holds a moment, where sources
  fight, what the step limits took, how two runs differ, how a moment develops through the updates.
- Over a whole walk, the reader lists suspect moments.
- Probes never change a result.

## ADDED Requirements

### Requirement: A probe never changes a result

A solve SHALL hand its probes a snapshot that they cannot change. Every number a run writes, other than the probes' own
rows, SHALL be bit for bit the same with any set of probes switched on or off, in every stage that has a probe point. A
probe that tries to write the snapshot SHALL fail; the solve's numbers SHALL NOT change because of it.

#### Scenario: All probes on against all off
- **WHEN** the same fit, odometry replay, loop closure replay or consistency stage runs once with every probe on and once with none
- **THEN** every result file other than the probe rows is identical byte for byte

#### Scenario: A probe that writes
- **WHEN** a test probe tries to change an array of the snapshot
- **THEN** it raises an error, and a run with that probe gives no result that differs from a run without it

### Requirement: Probes and queries are plug-ins found by name

A probe SHALL be addable by placing one file in the probes folder, without changing the solve or the tool. A reader
query SHALL be addable the same way, without changing the reader. Probes and queries SHALL be found by name. A probe
SHALL be able to read the rows of other probes of the same solve, and the order SHALL follow from what each probe
reads. An unknown name SHALL stop the run or the query before any work, with the known names listed.

#### Scenario: A new probe
- **WHEN** a file with a new probe is added to the probes folder
- **THEN** a run can switch it on by name, and no other file changed

#### Scenario: A probe built on another
- **WHEN** the fight probe is switched on without the share probe
- **THEN** the share probe's rows are computed for it, and the fight rows equal those computed from written share rows

#### Scenario: A misspelled name
- **WHEN** a run or a query names a probe or query that does not exist
- **THEN** it stops before any work and names the ones that exist

### Requirement: Probes run on saved states without a new run

For the revisit fit, the probes SHALL run on a saved run: any update's snapshot SHALL be rebuilt from the saved stage
states and per-update moves, without fitting. For the odometry and the loop closure, the probes SHALL run on their
captures through the replay. A snapshot rebuilt from saved states SHALL give the same rows as the live snapshot of that
update.

#### Scenario: Rebuilt against live
- **WHEN** a test fit runs with a probe on, and the same probe then runs on the fit's saved states for the same update
- **THEN** both give the same rows within the saved states' precision, and the tolerance is stated in the test

#### Scenario: A question about a finished run
- **WHEN** the user asks which source held 148 s in a finished run
- **THEN** the probe runs on that run's saved states, and no fit is started

### Requirement: Probes are switched on per range, at a chosen resolution

A run or a reading of saved states SHALL take the probes to call by name, a time range, and a stretch length. A probe
SHALL be called only for the solves whose times overlap the range. Its rows SHALL be grouped by the chosen length; with
no length given, the length SHALL be the one today's table uses (2 s).

#### Scenario: A range around one moment
- **WHEN** the pair probe is switched on for 147-150 s
- **THEN** its rows cover only 147-150 s

#### Scenario: A finer resolution
- **WHEN** the share probe runs on 146-152 s with a stretch length of 0.2 s
- **THEN** its rows come per 0.2 s stretch, and their sum over each 2 s stretch equals the 2 s rows

### Requirement: Every source of a solve is in its snapshot and its table

Every source a solve adds to its equations SHALL appear in the solve's snapshot and in its per-term table, under its
own name. The sources' normal matrices and right-hand sides SHALL add up to the solve's own, within rounding, in every
stage with a probe point, so that a source left out is found by a test and not by a reader.

#### Scenario: The standing hold in the odometry's table
- **WHEN** a window is solved with the standing hold on and the window standing
- **THEN** the per-term table has a standing hold row, and the rows' normal matrices and right-hand sides add up to the window problem's

#### Scenario: A source left out
- **WHEN** a test removes one source from the snapshot of a made-up solve
- **THEN** the completeness check fails and names the difference

### Requirement: Today's per-term tables are probes with unchanged output

The revisit fit's term table and the odometry's per-term window table SHALL each be produced by a probe. With the
default settings, the following SHALL be byte for byte the same as before the change:
- `revisit_terms.csv`, `window_terms.csv` and `window_features.csv`;
- the step checks' replay reference of the per-term table.

#### Scenario: The fit's table after the change
- **WHEN** a fit runs on the test walks with the default settings before and after the change
- **THEN** `revisit_terms.csv` is identical

#### Scenario: The odometry's table after the change
- **WHEN** the step checks replay the per-term table's capture
- **THEN** the table is bit for bit the same as its reference

### Requirement: The rows have one form for every producer, and every unknown is signed

Every probe of every stage SHALL write rows in one form:
- producer and run;
- the solve (level and update, window and state, or iteration);
- the time span, probe, source, unknown, quantity, value and unit.

The unknowns SHALL be named the same for every producer:
- along, sideways and up;
- signed roll, pitch and yaw;
- gyro bias per axis;
- accelerometer offset per axis.

A value a solve does not have SHALL be absent, not zero.

#### Scenario: Opposite turns
- **WHEN** two sources turn a stretch about the vertical axis in opposite directions
- **THEN** their yaw rows carry opposite signs, where the earlier table showed two positive turn sizes

#### Scenario: An unknown the solve lacks
- **WHEN** a solve has no accelerometer offset unknown
- **THEN** no offset rows are written, and the reader reports the offset as not measured

### Requirement: Every stage has a probe point

The odometry's window solve, the revisit fit's update, the loop closure's pose graph solve, the consistency stage's
solve and the stations' placement SHALL each hand a snapshot to the probes. The snapshot holds what the stage solves
with: its terms or edges, their gradients or residuals, the solved step, and the times. The share and fight probes SHALL
work on each stage's snapshot.

#### Scenario: Which edges move a stretch
- **WHEN** the share probe runs on a loop closure replay for the time range of a blind stretch
- **THEN** its rows give each kept edge's and each odometry step's share of the stretch's correction, signed per unknown

#### Scenario: The stations
- **WHEN** the share probe runs on the stations' placement of recording 9's bridge
- **THEN** its rows give each join's share of the placement along the passage

### Requirement: The probes answer the agreed questions

The change SHALL provide these probes:
- the share of each source in the solved move, per stretch and unknown, signed;
- where sources fight: per stretch and unknown, the two largest opposite shares and the net move;
- what the step limits took: the wanted move, the applied move, their difference and which limit took it, each limit
  by name (the cap, the per-knot cap, the reversal damping, the odometry's damping);
- the pairs that change partner between two updates;
- the single pairs of a range, each with its pull, its surfaces, its visits and its support check.

Each SHALL be checked on a made-up solve whose answer is known.

#### Scenario: A planted tug of war
- **WHEN** a made-up update has two sources that push a stretch 1 m each in opposite directions and a net move of 1 cm
- **THEN** the fight probe lists that stretch with both shares and the net, and lists no stretch where the sources agree

#### Scenario: A planted cap
- **WHEN** a made-up update wants 0.5 m at one stretch and the cap allows 0.1 m
- **THEN** the step-limit probe reports 0.4 m taken by the cap at that stretch and none elsewhere

#### Scenario: A planted partner switch
- **WHEN** one pair's counterpart surface is changed between two made-up updates
- **THEN** the switch probe names that pair, both counterparts and the update, and no other pair

### Requirement: Two runs are compared at the same moment

The reader SHALL compare two runs of the same recording over a range:
- per source, the difference of its shares;
- per pair, whether it was kept, dropped, new, or switched partner.

Runs whose times or recordings do not match SHALL be refused with the reason.

#### Scenario: Before and after a fix
- **WHEN** two made-up runs differ by one dropped pair and one source whose share doubled at one stretch
- **THEN** the comparison lists that pair as dropped and that source's share difference at that stretch, and nothing else

#### Scenario: Different recordings
- **WHEN** the two runs come from different recordings
- **THEN** the comparison is refused and names the cause

### Requirement: A moment is followed through the updates

For a chosen moment, the reader SHALL list, per update and level, in order:
- each source's share;
- the wanted and the applied move;
- the factor each limit cut the step by, the reversal damping's by name.

It SHALL mark the updates where the applied move changes direction.

#### Scenario: A moment that turns back
- **WHEN** a made-up run moves one stretch forward for three updates and back for two
- **THEN** the time course lists the five updates in order and marks the fourth as the turn

#### Scenario: The reversal damping through time
- **WHEN** a made-up run's reversal damping cuts one knot's step by 0.5 at the fourth update and by 0.25 at the fifth
- **THEN** the time course lists the reversal factor 1, 1, 1, 0.5, 0.25 for that knot, apart from the cap's factor

### Requirement: One reader reads every producer and the old files

A reader SHALL read the probe rows of every producer. It SHALL also read the existing `window_terms.csv` and
`revisit_terms.csv` files through converters into the same form.

#### Scenario: An old fit table
- **WHEN** the reader gets a `revisit_terms.csv` written before the change
- **THEN** it gives the same shares as the old prototype reader for the same range, and reports signed turns as not measured

#### Scenario: Two producers in one range
- **WHEN** the reader gets an odometry table and a fit table of the same recording
- **THEN** it lists both in one form, each marked with its producer

### Requirement: The whole-walk warnings list suspect moments and set no limit of their own

Over a whole walk, the warnings SHALL list moments with their times and readings, of three kinds: where sources fight,
where the step limits took most, and where a moment goes back and forth between updates. Until the user sets limits
from a reading on a recording, the list SHALL be descriptive: it SHALL rank the moments and state no pass or fail. The
warnings SHALL be checked against a known answer before their list is used.

#### Scenario: The known stuck moment
- **WHEN** the warnings run on the fit of 2026-12-02 whose recess at 148 s was 0.7 m off
- **THEN** a moment between 147 and 150 s is among the listed moments, and the report gives its rank

#### Scenario: No limits yet
- **WHEN** no limits have been decided
- **THEN** the report ranks the moments and contains no pass or fail

### Requirement: The rows are kept as learning data

Every probe's rows SHALL be written to one file per run in the shared form, with columns that do not change when a
probe is added. The file SHALL hold the run's settings hash and the code commit, so that rows from different runs can be
told apart.

#### Scenario: A probe added later
- **WHEN** a new probe is added and a run writes its rows
- **THEN** the file's columns are the same as before, and the new probe's rows are told apart by its name
