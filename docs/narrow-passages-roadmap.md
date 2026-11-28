# Narrow passages: roadmap

<!-- docs-nav -->
> [dMapper docs](README.md) › Plans and research · [All documents](README.md) · [User guide](index.html)

Terms used here: [trajectory](index.html#t-trajectory), [window](index.html#t-window),
[degeneracy](index.html#t-degeneracy), [bend](index.html#t-bend), [gyro bias](index.html#t-gyro-bias).

As of 2026-11-28, branch `narrow-experiment`. The work is planned in two OpenSpec changes:
`passage-stations-and-standing-hold` (the stations) and `revisit-joint-fit` (the fit). Every step below starts on the
user's go; numbers come before verdicts, and nothing reaches `master` without the user's look at the clouds.

## Where we stand

**The problem.** A sensor carried by hand along a narrow passage sees nothing along the passage: the windows are weak
along the travel (their [degeneracy](index.html#t-degeneracy) readings), and the odometry stalls or runs away. The
corridor recordings came out of dMapper collapsed, their two passes apart, with stairs drawn twice.

**Two pieces, both still Python prototypes** (`tools/`; nothing of them is in dMapper's C++ yet):

| Piece | What it does | State |
|---|---|---|
| Stations (`passage_stations.py`) | Faces across the passage, seen whenever the sensor looks along it, give the sensor's place along the passage; a blind stretch is placed through them. | Works on the reference recording (20 joins). A face now hides another only where it stands in the line of sight (a side opening's wall had refused a join and left a 3.4 m error). Not frozen. |
| Joint fit (`revisit_fit.py`) | Every visit moves; surfaces seen on different visits, the gyro and the accelerometer pull the trajectory together. | Brings the passes together in height; the doubled stair and the ghost strips are gone. Not settled; a bend remains at the far end. |
| Measure along (`along_check.py`) | Where each 2 s view lies along the weak direction against all other views, with an explicit status. | Built with 10 known-answer tests. Reads fitted trajectories only; a resolved shift away from zero needs a second witness. |

**The reference recording** is a natural walk out and back, turning and tilting the sensor as a person does: the
method must work from such a walk, with no prescribed route.

**Where the fit stands against the limits the user fixed** (design D27 of `revisit-joint-fit`):

| Criterion | Limit | Now |
|---|---|---|
| Floor, the passes' difference per stretch | median 1 cm, 90th percentile 3 cm | fails at one stretch (1.8 cm) |
| Stair edges, back against out | 0.15 m | 0.00 m at all three: passes |
| Position along, resolved views | within 0.15 m; each stair resolved on both passes | within 0.08 m; the raised part not resolved |
| Accelerometer check, per 5 s | 0.3 degrees | 11 of 42 beyond, largest 1.12 (the bend) |
| Settled | the followed returns move less than 1 cm | 5 cm |

## Phase 1: the stations into dMapper

Change `passage-stations-and-standing-hold`. It removes the largest error (a view placed metres off along the
passage); it does not correct heights or the bend, which need the fit. About 3 to 4 working days with the runs.

| Step | What | Model, effort | Cost | Ends with |
|---|---|---|---|---|
| 1.1 | Revise the change's plan: the reference recording, the line-of-sight rule, the report of refused joins and bridged stretches, the stations' trajectory as the fit's start, whether the corrected standing hold (its group 3) is still needed | Fable, high | about 1 hour | the user confirms the draft; then it is written |
| 1.2 | Its task 2.7: an independent reviewer checks the stations' results | one agent | about 30 minutes | **stop**: the user decides whether the rule is frozen (`stations/RULE.md`) |
| 1.3 | The stage in C++ (its group 4): faces, stations and placement in the domain and application layers, in `post_process` before the loop closure, off by default | Opus, high; a region agent in its worktree | about 2 to 3 days in steps | the step checks with the stage off: every guard identical |
| 1.4 | The recordings through dMapper with the stage on (its group 5), the two earlier recordings as controls | Opus, medium | about 1 hour of runs | **stop**: the user's look at the clouds; the decision on the settings file |
| 1.5 | Merge to `master` on the user's decision; its docs (the new terms in the guide's Fundamentals); the end runs | Opus | about half a day | the stations in a dMapper build |

## Phase 2: the fit prototype, continued

Change `revisit-joint-fit`, after phase 1 (the order the user agreed). About 4 to 5 working days.

| Step | Task | What | Model, effort | Cost | Ends with |
|---|---|---|---|---|---|
| 2.1 | 2.20 | One window rule for the accelerometer term and its check; the check with the declared offset; the term withheld in blocks as its test | Opus, high | about 3 hours | tests |
| 2.2 | 2.26 | The fit of a place: only the times that see it move; the ends tied to the trajectory around them. First portion: the far end with the raised part | Opus, high | about 1 day | the portion set up |
| 2.3 | 2.27 | The step rule chosen by a measurement, from a saved state with the matches frozen | Opus, high | about 2 hours | **stop** (Fable, high): the rule is chosen |
| 2.4 | 2.28 | The rule built; the portion fitted until settled; the second corridor recording once with the same constants | Opus, high | about 1 day | **stop**: the numbers; a regression holds 2.5 |
| 2.5 | 2.24 | Free space as a measure of its own (a surface where another view saw through) | Opus, high | about 1 day | **stop**: the numbers |
| 2.6 | 2.29 | The acceptance on the reference recording: the portions fitted, the whole cloud, the table of the limits | Opus, medium; the conclusion on Fable, high | about half a day | **stop**: the user's look |

Kept for later or decided at 2.6: 2.21 (the sigma of far places, only for a claim in centimetres), 2.22 (the rest of
D19 and D20), 2.11 to 2.13 (free space into the fit), groups 3 and 4 (written for the earlier recording).

## Phase 3: the fit in dMapper

After the acceptance: the user decides the production form (a second odometry pass, or a batch fit after the
odometry as in the prototype). Then a new OpenSpec change for the C++, built like phase 1 (region agents, the step
checks, the guards, the user's look). Not planned yet; a week or more.

## Phase 4: close

The guide's Fundamentals gain the new terms (blind stretch, face across a passage, station, line of sight); the
Hungarian pages follow at the end of the body of work; both changes are archived.

## Open questions

- **The cause of the bend.** Candidates: the fit is not settled; the rests were not read (now they are, task 2.25,
  not yet run on real data); the error along at the raised part. The first fit after 2.20 shows whether reading the
  rests changes it.
- **The corrected standing hold** (group 3 of the stations' change): built for set stops; the reference walk has
  none. Kept, changed or dropped: decided in step 1.1.
- **The production form of the fit**: phase 3.
- **A cave recording.** Everything here is designed for caves (no rule names a floor, a wall or a passage
  direction) but measured on one corridor. A cave recording is the test that counts; it is organised separately.

## See also

- `openspec/changes/passage-stations-and-standing-hold/` and `openspec/changes/revisit-joint-fit/` (proposal, design,
  tasks)
- The tools: `tools/passage_stations.py`, `tools/revisit_fit.py`, `tools/along_check.py`
- [Code split and region agents](code-split-and-region-agents-plan.md): how a region agent builds a change
- [All documents](README.md)
