# Spec Delta

## Purpose

How every solving stage (the odometry's windows, the revisit fit's updates, the loop closure's pose graph, the
consistency stage, the stations) is opened to plug-in probes for debugging.
- Probes read a read-only snapshot of a solve, live or rebuilt from saved states, and write rows in one shared form.
- One reader with plug-in queries answers questions over any range: which source moves or holds a moment, where sources
  fight, what the step limits took, how two runs differ, how a moment develops through the updates.
- Over a whole walk, the reader lists suspect moments.
- Probes never change a result.
- Since the revision of 2026-12-12 it is one instrument: every run writes a window record; Locate names where two
  results part; an experiment tells a change from the state it inherited; a screen measures how much a stretch
  amplifies; each question is implemented once; the GUI shows the same answers.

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

On the Python bench a probe SHALL be addable by placing one file in the probes folder, without changing the solve or
the tool, and a reader query the same way. In the C++ application a question SHALL be registered under a name in one
registry that the command line and the GUI both use. Probes and queries SHALL be found by name on either side. A probe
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

#### Scenario: Every term of a window
- **WHEN** windows that take every branch of the window problem are linearized (origin fix, both grids with the projection, the priors, the weak end velocity tie, a window at rest, a disabled term)
- **THEN** every coefficient of the normal matrix and the right-hand side summed from the table's included sources equals the window problem's own, before damping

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

### Requirement: Every run writes a window record

Every run of the odometry (a command line run, a GUI run, a window replay) SHALL write, once the user has decided on
the measured cost (until then behind a test control), one record per window and a run manifest, into a diagnostics folder of its own that is reserved before the work starts. The result folder's file set, and every file
in it other than the parameters file (which records the setting), SHALL be the same with the record written or not. The manifest SHALL name the
recording, the executable, the settings hash, the record's schema version, the first and last window and their number
for this invocation, and how the run ended; it SHALL be completed last. A reading a window does not have SHALL be empty
and SHALL NOT be written as zero. A window's row SHALL be complete before the window is announced as done. A reader
SHALL label a record without a completed manifest, or with a number of rows that differs from the manifest's, as
partial and SHALL NOT judge it as a complete run.

#### Scenario: A run with default settings
- **WHEN** the record is the default (the user's decision) and a recording is processed with a settings file that sets no diagnostic option
- **THEN** the output folder holds the window record with one row per window and a manifest that says the run completed

#### Scenario: A cancelled run
- **WHEN** a run is cancelled after some windows
- **THEN** the manifest says so, and a reader of the record reports it as partial and does not judge the run as complete

#### Scenario: A row read at the moment a window is announced
- **WHEN** a reader takes a window's row at the moment the run announces the window as done, in a window whose solve was discarded or that rebuilt the map
- **THEN** the row already holds the hand-off and the rebuild, and it does not change afterwards

#### Scenario: Two replays of one parameter name
- **WHEN** the same capture is replayed twice with parameter files of the same name
- **THEN** each replay has its own diagnostics folder, and neither reads the other's files as its own

#### Scenario: The health check without a diagnostics switch
- **WHEN** the record is the default and the run health check is given a run made with default settings
- **THEN** it judges the run from the record, and names each reading it could not get as NOT MEASURED

### Requirement: One run gives a report of where it was weak and what it relied on

From one result the instrument SHALL give a report with: how the run went; every window's readings; the places to
check; for each place what was measured there in plain words, each sentence with its reading and value; where the
per-term rows exist, what held the windows of the place and what pushed them; how far the later stages moved the
place; and what it could not measure, by name. A place SHALL come only from evidence that has a limit already (a weak
run of the readings rule, computed as the loop closure computes it, or a flag of the window verdict); windows that
merely lead a ranking SHALL be listed apart as ranked observations. The order of the places SHALL be fixed in writing,
and the number displayed SHALL NOT change a place's windows, boundaries or id. A sentence SHALL say what a reading
shows and SHALL NOT use a word that needs a limit that does not exist. The report SHALL state that it describes where
the run was weak, that a section without a warning is not thereby right, and SHALL NOT state a cause or where the true
surface is. The command line and the GUI SHALL give the same report.

#### Scenario: Two competing places
- **WHEN** a made-up result has two weak runs of different strength
- **THEN** they are listed in the stated order, and with another display count their windows, boundaries and ids are the same

#### Scenario: A weak run with a gap
- **WHEN** a weak run has one readable window inside it
- **THEN** it is one place, as the loop closure's rule gives it

#### Scenario: A jump across the weak axis
- **WHEN** the jump of a made-up window is turned across its weak axis, with the geometry held
- **THEN** the line for a jump along the weak axis is not given for it

#### Scenario: A clean run
- **WHEN** no window of a made-up result is flagged or weak
- **THEN** the report lists no place, and lists the rankings' first windows as ranked observations

#### Scenario: A stop that was not the time limit
- **WHEN** every window stopped at the iteration limit
- **THEN** no sentence says that processing ran out of time

#### Scenario: A result without the per-term rows
- **WHEN** the run was made without the per-term table
- **THEN** the report gives the readings, the places, the sentences and how far the later stages moved them, and names what held the windows as not recorded

#### Scenario: The saved Livox 4 run, alone
- **WHEN** the report is made from the first Livox 4 result of 2026-12-12 alone
- **THEN** it shows the weak run of windows 482 to 498 and the lowest information ratios of the run at windows 484 to 490, and the largest distance between the hand-off and the final trajectory, 1.2726 m at window 495

### Requirement: The report is one file that can be sent

The report SHALL be written as one file that holds its schema version, the report's parts, the effective settings, the
build's facts, a content hash of the recording files the run read, a compact row for every window, the places and the
marks with stable ids, the person's marks and notes, and the rows of the places and of the marked stretches. Only
allow-listed fields SHALL be written: no points, no absolute path, no user name, no file name of the recording. The
person SHALL see the outgoing text before it is saved. The file SHALL NOT be one of the result's own files, and saving
it SHALL NOT change any of them. The command line SHALL print a report file, and the GUI SHALL open one. A file of
another schema version SHALL be refused with the reason.

#### Scenario: Written and read back
- **WHEN** a report is saved and read again after the program was started anew
- **THEN** the places, the sentences, the marks and the notes are the same, and the result's own files have the hashes they had

#### Scenario: Paths and names in the run's outputs
- **WHEN** the result's parameters file, session file and log hold a personal folder, and the recording's files a personal name
- **THEN** the report file contains neither

#### Scenario: A mark on another result
- **WHEN** a report is opened on another result of the same recording
- **THEN** its marks are shown as text and are not drawn on the map

### Requirement: A report and its recording reproduce the stretch

Given a report, its recording and a place or a mark named on the command line, the instrument SHALL check the
recording's content hash against the report's, take the report's effective settings, name every build fact that
differs, and run up to the chosen stretch only, writing that stretch's capture. It SHALL compare the reproduction's
windows with the report's rows from the first window on and SHALL report a difference with its first window and size.
It SHALL say "odometry reproduced" only for the windows and SHALL say "the reported map reproduced" only when the later
stages were run and agree as well. It SHALL NOT choose a place by itself where the report holds a mark.

#### Scenario: The same run again
- **WHEN** a report of a run on the test recording is reproduced with the same build
- **THEN** the capture of the place is written, no post-processing ran, and no difference is reported

#### Scenario: One changed value in the recording
- **WHEN** one value inside an IMU file differs, with every file name, size and timestamp range the same
- **THEN** the reproduction is refused before any run

#### Scenario: A difference before the place
- **WHEN** the reproduction's windows differ from the report's rows before the chosen stretch, or an intermediate pose differs while the hand-off is the same
- **THEN** the first differing window and the size are reported, and the reproduction is labelled not exact

#### Scenario: The same odometry, another map
- **WHEN** the windows agree and the loop closure placed the stretch differently
- **THEN** the result says odometry reproduced, and does not say that the reported map was reproduced

### Requirement: Locate names where two results part, per stage

Given two results of the same recording, Locate SHALL report, for the odometry's hand-offs and for the final map
separately, the first window that differs, the first crossings of the stated thresholds, the largest single increase,
the peak and the recovery. For each window it SHALL report the difference the window came in with apart from the
difference it produced. It SHALL refuse two results whose recordings or node timestamps differ, and a result whose
windows cannot each be matched to exactly one node. For a result made before the record existed it SHALL say which
stage it cannot give. An unknown action or name SHALL end the command before any input is opened.

#### Scenario: The start is not the peak
- **WHEN** two made-up runs part by a few millimetres at one window and differ most twenty windows later
- **THEN** Locate names the earlier window as where the difference starts and the later one as the peak

#### Scenario: The saved Livox 4 pair
- **WHEN** Locate is run on the two Livox 4 results of 2026-12-12
- **THEN** it names windows 462 and 496 as the first hand-offs more than 5 and 20 cm apart, window 501 as the largest single increase and 1.365 m at window 503 as the odometry's peak, reports the final maps' 0.435 m apart from them, and gives for window 498 the hand-offs coming in 0.2387 m apart and the prepared starts 0.2389 m apart as two values

#### Scenario: A result without a feature table
- **WHEN** one of the two results was made without the per-term table and before the record existed
- **THEN** Locate gives the final map's differences and says that the odometry stage is not available for that pair

#### Scenario: Different recordings
- **WHEN** the two results are of different recordings
- **THEN** Locate refuses and says why

### Requirement: A question has one implementation

A question that the command line or the GUI answers SHALL be implemented once, in the C++ application. The Python
probes folder SHALL hold only questions that the C++ side does not have. A name that exists on both sides SHALL fail a
test. A question SHALL be moved together with its fixtures and its consumers, and a check SHALL be withdrawn only after
the user has seen it listed. The report and the GUI SHALL take what held and what pushed a window from the same
queries as the command line.

#### Scenario: A question is ported
- **WHEN** a query of the Python bench is added to the C++ registry under the same name and its Python file is left in place
- **THEN** the test that compares the two registries fails and names it

### Requirement: A capture can name exact windows, and a run can stop after it

A window capture SHALL be requestable by window numbers. With the capture-only option a run SHALL end once the capture
is written, with an outcome of its own that is not the outcome of a completed run, and SHALL write no map. With the
capture-only option, a capture that is empty, incomplete or could not be written SHALL be an error; without it a
capture behaves as today.

#### Scenario: Capture only
- **WHEN** a run is started with a capture of windows 448 to 515 and the capture-only option
- **THEN** the capture holds windows 448 to 515 as 68 solved windows with their outcomes, no later window was solved, no post-processing ran, no map was saved, and the exit code and the manifest say capture only

#### Scenario: The capture cannot be written
- **WHEN** the capture's file cannot be written in a capture-only run
- **THEN** the run ends with an error and does not go on

### Requirement: An experiment separates a change from the state it inherited

An experiment replay SHALL run a capture with a given code and settings, without a time limit, and SHALL write each
window's result and a manifest of the member (executable, policy, effective settings, recording, capture, windows, how
it ended). The strict replay SHALL stay as it is. A paired experiment SHALL have four members, each code on each run's
capture, and SHALL first require each run's own code to reproduce its capture in the strict replay. Its comparison SHALL
report, as signed values in one frame, the code's effect on each history, the history's effect under each code and their
interaction, each with the first window where it exceeds the stated tolerance, and SHALL state that the reading holds
from the first captured window on for these two histories. A member that is missing, cancelled, incomplete, or whose
capture the code cannot read SHALL make the experiment incomplete, with no reading given. A member that reads its
capture without an input its code needs SHALL be reported as inexact, with the windows named. What ran SHALL be checked
against what was planned before any comparison.

#### Scenario: A code effect and a history effect
- **WHEN** the four members' responses are 0, 1, 2 and 3 in the order (code A, history A), (B, A), (A, B), (B, B)
- **THEN** the experiment reports a code effect of 1 on both histories, a history effect of 2 under both codes, and no interaction

#### Scenario: A code effect that reverses
- **WHEN** the responses are 0, 1, 2 and 1 in the same order
- **THEN** the experiment reports a code effect of +1 on history A and -1 on history B, and names it an interaction

#### Scenario: A planted history
- **WHEN** the two codes are the same and history B starts with an offset
- **THEN** the experiment reports no difference between the codes on either history and says the difference follows the history

#### Scenario: A member did not finish, or could not read its capture
- **WHEN** one of the four members was cancelled, or its code refuses the capture
- **THEN** the experiment is reported incomplete and no reading is given

#### Scenario: Two members ran the same code
- **WHEN** the runner is given the same executable and policy for two cells that were planned with different codes
- **THEN** the check of what ran against what was planned fails before the comparison

#### Scenario: A recorded window had stopped at the time limit
- **WHEN** a run's own code in experiment mode differs from its strict reproduction
- **THEN** the experiment is reported as a counterfactual without the time limit, and no cause is assigned to the recorded runs

### Requirement: Stress is a local screen with a stated scope

Stress SHALL replay one stretch with the base settings and with small, physically meaningless changes of settings, for
one code or for each of two, and SHALL report every member's value of a measure that was declared before the run. On
one code it SHALL report the spread and SHALL NOT state better or worse. With two codes it SHALL call one code
better only when its largest value is below the other's smallest, every member is complete and every member's change
reached the solve; overlapping ranges SHALL be reported as inconclusive. The reference, the measure, the windows and
the family SHALL be fixed before the run, and every member SHALL be reported. Every result SHALL state that it holds
for that stretch from that state and does not replace the sweep of full runs.

#### Scenario: Separate ranges
- **WHEN** code A's five members give 10 to 14 mm and code B's give 4 to 8 mm
- **THEN** the screen reports B better on that stretch, with all ten values

#### Scenario: Touching ranges
- **WHEN** the two ranges touch or overlap
- **THEN** the screen reports inconclusive

#### Scenario: A perturbation without effect
- **WHEN** a member's change does not reach the solve's anchors or weights
- **THEN** the screen names that member, reports every member's value, and names no winner because the family was not exercised

#### Scenario: Equal outputs with changed weights
- **WHEN** a member's change reaches the solve but the result is the same
- **THEN** the member counts as exercised

### Requirement: Contribution, coupled share and the motion taken are reported apart

The per-term answers SHALL keep three quantities apart, each under its own name: a source's projected contribution to
a motion, its coupled share of the solved step, and the motion the solver took. A ranking of sources SHALL use the
contribution and SHALL NOT use the raw pull alone. Each source's share of the stiffness SHALL be shown beside its
contribution, so that a restraint without a pull is seen. Where two runs' travel directions differ by more than 10 degrees
in a window, or a direction is a fallback, the comparison SHALL show both in their own axes, flag it, and give no
common ranking.

#### Scenario: Ranking by contribution
- **WHEN** two sources have weight and pull (1, 5 mm) and (10000, 0.001 mm)
- **THEN** the second is ranked first (10 against 5), although its pull is 5000 times smaller

#### Scenario: A large pull that still leads
- **WHEN** two sources have weight and pull (1, 20 mm) and (10000, 0.001 mm)
- **THEN** the first is ranked first (20 against 10)

#### Scenario: A strong restraint with no pull
- **WHEN** one source holds most of the stiffness along a direction and its pull is zero
- **THEN** it leads what held the window, and it is absent from what pushed it

#### Scenario: Directions that differ
- **WHEN** the two runs' travel directions in a window differ by more than 10 degrees
- **THEN** both are shown in their own axes with the flag, and no common ranking is given

### Requirement: One Analysis control replaces the separate switches

The diagnostic collection SHALL be chosen by a level for the per-term rows and a level for the deep readings, each off
or a range (the per-term rows also the whole run), and by the stage. A settings file with the old keys SHALL load on the
command line (in the GUI the Analysis menu decides, as before): each
old key SHALL be translated or, where its readings moved into the record, named in the log as such, and SHALL never
be written back; an old and a new key that disagree SHALL stop
the load with both named. The GUI's Analysis menu SHALL be in the result view, its odometry options asked of a marked
section; the options that remain before a run SHALL show their measured cost beside them.

#### Scenario: An old settings file
- **WHEN** a settings file with `log_window_terms = true` is loaded
- **THEN** the run collects the per-term rows for the whole run, the log names the translation, and the parameters file the run saves holds only the new key

#### Scenario: Old and new disagree
- **WHEN** a settings file holds `log_window_terms = false` and the new key set to the whole run
- **THEN** the load stops and names both keys

### Requirement: The GUI opens the end result and shows where to look

The GUI SHALL open a saved result, also after the program was started anew and without the recording's cache: its
final cloud, its final trajectory coloured by trouble, and the report's places to check in plain words. A click on a
place SHALL move the view there and open its card. The run that has just finished SHALL be shown the same way. In a
mark mode the person SHALL be able to mark a section, at any time and whether or not the readings flag it, in two
ways: a visible point of the cloud (the marked section being the passes whose returns lie in the marked region, read
from the saved cloud; path sections that merely passed nearby named as such) or a section of the trajectory from one
node to another; with a symptom and a note, to undo it, and to see that it was saved. The card of a marked section or
of a place SHALL hold what the run recorded about its windows, in the order the stages worked: the Analysis options of
that run with what each recorded (an option that was off named as not recorded), the odometry's solve and pose, what
the loop closure, consistency and every later stage that ran did there, and the final pose with the distance to it
stage by stage; a later stage whose evidence the run did not save SHALL be named as not recorded. Its "why" part (what
held the windows, what pushed them, what fought) SHALL come from the same queries as the command line: at once where the
run saved the per-term rows; otherwise from the window record, as a replay of the section's windows that starts
only on the person's click and gives the rows of the run whose map is shown, bit for bit; a result without a record
SHALL name the setting a later run needs. The GUI SHALL NOT offer levels, modes or a switch for the depth: the Analysis
menu SHALL be in the result view, and what it asks of a marked section's odometry SHALL come from the saved rows or
from such a replay. A result SHALL open as an overview of the whole map saved with the result; a result larger than
the loaded limit SHALL have full density loaded only for the marked sections (for a spot, every pass over it); while
the camera moves the view SHALL draw within a point budget, keeping the drawn points in their own order, and SHALL
draw everything loaded when it stops. The overview SHALL be thinned by the cloud's shape between a finest and a
coarsest grid (the inside of large flat surfaces toward the coarsest; lines, small objects, creases and rims at the
finest), and above the point budget made coarser over the whole walk, never by dropping a part of it. The point
budget, the loaded limit, the overview's finest and coarsest grid and the wait before full
detail SHALL be app settings with the design's defaults. Marks and what was found on them SHALL be saved with the
result and shown when it is opened again; a mark SHALL be drawn only on the result it was made on. The GUI SHALL NOT
show the comparison of two results, the experiment or Stress. None of this SHALL change a result, and the instrument's
work on the main thread per frame, and the frame time while the camera moves, SHALL stay within the budgets the design
states.

#### Scenario: A result opened after a restart
- **WHEN** the program is started anew, the recording's cache is gone, and a saved result is opened
- **THEN** its final map, its coloured trajectory and its places to check are shown

#### Scenario: A place is clicked
- **WHEN** the person clicks a place in the list
- **THEN** the view moves to that section, and its card is shown

#### Scenario: A wall seen in two passes is marked
- **WHEN** the person marks a spot of the cloud whose region holds returns of two passes
- **THEN** both passes are listed with their times

#### Scenario: A wall the path passed behind
- **WHEN** the path passes close to the marked spot without a return in its region
- **THEN** that section is not listed as a pass, and is named as having passed nearby

#### Scenario: A defect where nothing was flagged
- **WHEN** the person marks a spot whose passes hold no place to check
- **THEN** the mark is saved with its symptom and note, and with "no automatic warning here"

#### Scenario: A section of the trajectory is marked
- **WHEN** the person marks a section of the trajectory from one node to another where nothing is flagged
- **THEN** the mark holds that section's windows, its symptom and note, and "no automatic warning here"

#### Scenario: The card of a marked section, the per-term rows saved
- **WHEN** the run saved the per-term rows and a section is marked
- **THEN** its card shows, stage by stage, what was recorded there and the final pose, and what held and what pushed its windows, with the same values as the command line gives for them

#### Scenario: The card of a marked section, only the record saved
- **WHEN** the run saved the window record but no per-term rows, and the person clicks "see why" on a marked section
- **THEN** the section's windows are replayed from the record with the per-term table on, the rows are those of the run bit for bit, and the "why" part is filled; nothing is replayed before that click

#### Scenario: The card of a marked section, neither saved
- **WHEN** the run saved neither the per-term rows nor the record
- **THEN** the card shows what was recorded and names the setting a later run needs for "why"; the places, the marks and the report work as before

#### Scenario: The Analysis menu asked of a marked section
- **WHEN** the person opens the Analysis menu in the result view and asks for the window verdicts of a marked section of a run that saved only its record
- **THEN** the section's windows are replayed from the record on that request, each window's stop reason is taken from the record (a replay reports "forced" where the run stopped at the iteration or time limit), and the verdicts and their counts shown are those the run would have logged, bit for bit

#### Scenario: A large result is opened
- **WHEN** a result whose saved cloud is larger than the view loads whole within its budget is opened
- **THEN** the overview of the whole map is shown, and full density is read only for a marked section: for a spot, the chunks of every pass over it

#### Scenario: The camera moves over a large cloud
- **WHEN** the person moves the camera over a large result
- **THEN** each frame draws within the point budget and the frame time stays within the design's budget, and full detail is filled in after the camera stops

#### Scenario: Marks are there when the result is opened again
- **WHEN** a result with marks and a replay made from one is closed and opened again
- **THEN** the marks, their notes and what was found on them are shown without a rerun

#### Scenario: A click on empty space
- **WHEN** the person clicks in the mark mode where no point is drawn
- **THEN** nothing is marked

### Requirement: A run saves what its later stages did

A run SHALL save, apart from the result's own files, the loop edges that were applied with the ranges of their ends,
each stage's outcome and duration, also for a skipped and a failed stage, and the passage fit's outcome per portion,
and SHALL save in its manifest a content hash of the recording files it read.

#### Scenario: Kept is not applied
- **WHEN** the loop closure drops an edge after it was first kept
- **THEN** the saved list holds only the edges that were applied

#### Scenario: A copy of the recording
- **WHEN** the recording is copied to another folder and processed there with the same settings
- **THEN** the content hash is the same

### Requirement: What collection costs is measured before it becomes the default

For each collection level the change SHALL report, from alternating repeated trials of one build with the level on and
off, that every pose, stop reason and guard is identical, and the elapsed time, the margin to the time limit per
window, peak memory and bytes written. The limits for the overhead SHALL be agreed before the numbers are read.

#### Scenario: The record in every run
- **WHEN** the record is proposed as written by every run
- **THEN** the table of time, memory and bytes with and without it has been shown to the user first

### Requirement: A replay with one change traces what changed what

`dMapper --replay` SHALL take one change, a setting (`--set <key>=<value>`) or one term scaled (`--term-scale
<source>=<k>`, k = 0 switching it off), and run the changed replay and its base without the per-window time limit, so
that every difference between the two is caused by the change. A setting whose effect a window replay cannot show SHALL
be refused with its reach. `dMapper --probe diff` SHALL name the first window that differs, the move of each window
with the incoming part apart from the window's response, and the change of each source's stiffness and contribution.

#### Scenario: The time limit does not decide a changed replay
- **WHEN** the same changed replay is run with a time limit of a microsecond and of a million seconds
- **THEN** its files are the same, bit for bit

#### Scenario: A setting the replay cannot show is refused
- **WHEN** `--set` names a setting that is read before the window loop
- **THEN** the replay exits 1 and names the setting's reach (needs a full run), and nothing is written

#### Scenario: A scale of one changes nothing
- **WHEN** a term is scaled by 1
- **THEN** the replay's files equal its base's, and the diff reports no difference

#### Scenario: A window left undetermined is an outcome
- **WHEN** the change leaves a window's solve undetermined
- **THEN** the replay reports that window as undetermined instead of writing numbers for it

### Requirement: A replay can start from any window of a run with the record

With the record of a run, a replay SHALL start at any window: the map rebuilt from the recording's cache and the
windows' final poses, the loop's state from the record, and SHALL be able to run to the end of the odometry and the
later stages.

#### Scenario: The rebuilt start equals a capture
- **WHEN** the start state is rebuilt at the first window of an existing capture's range
- **THEN** its maps, points and carried state equal the capture's, bit for bit
