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
reference recording came out of dMapper collapsed, its two passes apart, with stairs drawn twice.

**Two pieces, both still Python prototypes** (`tools/`; nothing of them is in dMapper's C++ yet):

| Piece | What it does | State |
|---|---|---|
| Stations (`passage_stations.py`) | Faces across the passage, seen whenever the sensor looks along it, give the sensor's place along the passage; a blind stretch is placed through them. | Works on the reference recording (20 joins). A face now hides another only where it stands in the line of sight (a side opening's wall had refused a join and left a 3.4 m error). The robustness check found two joins decided by single line-of-sight verdicts: a join is to be taken on a lead of evidence (steps 1.3 to 1.5). Not frozen. |
| Joint fit (`revisit_fit.py`) | Every visit moves; surfaces seen on different visits, the gyro and the accelerometer pull the trajectory together. | Brings the passes together in height; the doubled stair and the ghost strips are gone. Not settled; a bend remains at the far end. |
| Measure along (`along_check.py`) | Where each 2 s view lies along the weak direction against all other views, with an explicit status. | Built with 10 known-answer tests. Reads fitted trajectories only; a resolved shift away from zero needs a second witness. |

**The reference recording** (`raw data/livox/9`, the only recording of this work) is a natural walk out and back
along a narrow underground corridor, turning and tilting the sensor as a person does: the method must work from
such a walk, with no prescribed route.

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
passage); it does not correct heights or the bend, which need the fit. About 5 to 6 working days with the runs.

| Step | What | Model, effort | Cost | Ends with |
|---|---|---|---|---|
| 1.1 | The change's plan rewritten for recording 9 only (done 2026-11-28) | Fable, high | | |
| 1.2 | Its task 2.9: robustness on recording 9 (done 2026-11-29): every station withheld is predicted within 2.5 sigma, the reversed order keeps the 20 joins; two joins are lost when a line-of-sight constant moves | Opus | | |
| 1.3 | Its task 2.10: what makes a join unique, measured on every join and its competing shifts (distinct faces, the line of sight as a share, the place without the join, the likeness of matched faces, the view's own returns) | Opus, high | about 3 hours | **stop** (Fable, high): the evidence that goes into the rule, and the margin |
| 1.3b | Its task 2.13, after Codex's review of the first rule (withdrawn): the search for shifts made complete; the evidence as it stood at each decision, in two rounds (the joins with no other shift at all, then every other pair against that fixed map) | Opus, high | about half a day | **stop** (Fable, high): the rule |
| 1.4 | Its task 2.11: the rule with a lead (a join below the margin is reported as a candidate and moves nothing), with tests | Opus, high | about half a day | the tests |
| 1.5 | Its tasks 2.12 and 2.7: the recordings again, robustness on every constant of the rule; an independent reviewer | Opus; one agent | about 1 hour | **stop**: the user decides whether the rule is frozen (`stations/RULE.md`) |
| 1.5b | Its task 2.14: a single view pins nothing (Livox 3 moved by 5 m through one join of two views 2 s apart); the placement corrected, the recordings again | Opus, high | about 1 hour | S6 as restated |
| 1.5c | Its task 2.15: the heading, measured before the stage is built (the user's top view: the passes of recording 9 open into a V, the odometry turns about 3 degrees near the far end, the corridor is straight): the stations' trajectory in the odometry snapshot, dMapper's loop closure and consistency on it | Opus, high | about 2 to 3 hours | **stop** (Fable, high): the stage as planned, or the fit before it |
| 1.6 | The stage in C++ (its group 3): faces, stations and placement in the domain and application layers, in `post_process` before the loop closure, off by default | Opus, high; a region agent in its worktree | about 2 to 3 days in steps | the step checks with the stage off: every guard identical |
| 1.7 | Recording 9 through dMapper from its odometry snapshot with the stage on (its group 4); whether the loop closure then pulls the passes together in height; Livox 3 and 4 get no join | Opus, medium | about 1 hour | **stop**: the user's look at the cloud; the decisions on the settings file and the standing hold |
| 1.8 | Merge to `master` on the user's decision; its docs (the new terms in the guide's Fundamentals); the end runs | Opus | about half a day | the stations in a dMapper build |

## Phase 2: the fit prototype, continued

Change `revisit-joint-fit`, after phase 1 (the order the user agreed). About 4 to 5 working days.

| Step | Task | What | Model, effort | Cost | Ends with |
|---|---|---|---|---|---|
| 2.1 | 2.20 | One window rule for the accelerometer term and its check; the check with the declared offset; the term withheld in blocks as its test | Opus, high | about 3 hours | tests |
| 2.2 | 2.26 | The fit of a place: only the times that see it move; the ends tied to the trajectory around them. First portion: the far end with the raised part | Opus, high | about 1 day | the portion set up |
| 2.3 | 2.27 | The step rule chosen by a measurement, from a saved state with the matches frozen | Opus, high | about 2 hours | **stop** (Fable, high): the rule is chosen |
| 2.4 | 2.28 | The rule built; the portion fitted until settled; a second portion of recording 9 with the same constants | Opus, high | about 1 day | **stop**: the numbers; a regression holds 2.5 |
| 2.5 | 2.24 | Free space as a measure of its own (a surface where another view saw through) | Opus, high | about 1 day | **stop**: the numbers |
| 2.6 | 2.29 | The acceptance on the reference recording: the portions fitted, the whole cloud, the table of the limits | Opus, medium; the conclusion on Fable, high | about half a day | **stop**: the user's look |

Kept for later or decided at 2.6: 2.21 (the sigma of far places, only for a claim in centimetres), 2.11 and 2.12
(free space into the fit).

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
- **The standing hold** (the stations' change, design D6): built first with one pin per node; corrected, kept off or
  removed at the user's look in step 1.7.
- **The production form of the fit**: phase 3.
- **A cave recording.** Everything here is designed for caves (no rule names a floor, a wall or a passage
  direction) but measured on one corridor. A cave recording is the test that counts; it is organised separately.

## See also

- `openspec/changes/passage-stations-and-standing-hold/` and `openspec/changes/revisit-joint-fit/` (proposal, design,
  tasks)
- The tools: `tools/passage_stations.py`, `tools/revisit_fit.py`, `tools/along_check.py`
- [Code split and region agents](code-split-and-region-agents-plan.md): how a region agent builds a change
- [All documents](README.md)
