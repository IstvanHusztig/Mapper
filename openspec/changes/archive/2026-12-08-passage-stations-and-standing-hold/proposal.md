# Proposal

(Rewritten 2026-11-28: recording 9 is the change's only recording, the user's decision. The change was called
`standing-hold-and-step-speed`; the step speed is dropped, the stations are the change's core, the standing hold is
decided at the user's look.)

## Why

A sensor carried by hand along a narrow passage sees nothing along the passage: the windows are weak along the travel
and the odometry places views metres off. The reference recording is `raw data/livox/9`: a narrow underground
corridor walked out and back by hand, the sensor turned and tilted as a person does, with no set routine. The method
must work from such a walk.

What the prototype (`tools/passage_stations.py`) measured on recording 9 (files under
`C:\Users\User\Downloads\dLidar\experiments\passages\`, `rec9\results_stations.md`):

- **Faces across the passage give the sensor's place along it.** Views (2 s groups of the blind stretch) joined into
  one map of faces: 20 joins; the trajectory placed through them is the start the fit uses
  (`stations\sight\new_9\trajectory`).
- **A face may hide another only where it stands in the line of sight.** With hiding by size alone, the wall of a side
  opening (1.4 to 3.2 m sideways) refused the view of 153.75 to 155.25 s; the placement bridged 137.75 to 161.75 s and
  drew the way back's middle stair 3.49 m off at a stated sigma of 1.74 m. With the line-of-sight rule that view joins
  (placed at 26.76 m, sigma 0.30 m).
- **The stations say what they do not know.** Stretches without a station are placed by a steady walk between
  stations and listed with their sigma (the largest 1.99 m at 60 to 85 s, 1.55 m at 137.75 to 153.75 s).
- **A wrong join must not happen in other places.** Livox 3 and Livox 4 (other buildings, no narrow passage) get no
  join.

## What Changes

- **Passage stations** (new, off by default): after the odometry and before the loop closure, for every stretch where
  the scans do not hold the travel (a weak run of the windows' readings, along that run's own weak direction), the
  faces across that direction are found in the stretch's points with the nodes' rotations (never their positions).
  Views are joined into a map of faces by the rule of design D4; a join that another shift explains as well, or that a
  face in the line of sight contradicts, is refused and reported with its reason. A join is taken only on a lead
  over the next shift (design D9, after the robustness check of 2026-11-29); below it the shift is reported as a
  candidate.
- **Placement of a blind stretch through its stations**: the nodes move along the stretch's weak direction (positions
  only), held at the stations, kept while at rest, carried at a constant speed between; a stretch without a station is
  reported with its sigma. The remaining uncertainty along the direction goes to the loop closure.
- **Reports**: every refused join with its reason, every stretch placed without a station with its sigma
  (`passage_stations.csv` and the log).
- **The standing hold** (built first with one pin per node, off by default): corrected, kept or removed at the user's
  look at recording 9 through dMapper (design D6). It does not reach `master` uncorrected.
- **No step term.**

**Not in this change:** heights, tilt and the bend (the fit of `revisit-joint-fit`, which starts from the stations'
trajectory); stations inside the odometry itself; a recording of a cave.

## Capabilities

### New Capabilities
- `passage-stations`: faces across a blind stretch's weak direction, their joining into stations, the placement of the
  stretch through them, what is reported when nothing or more than one thing fits.

### Modified Capabilities
- `lidar-odometry-motion-model`: a window has a gait reading; a standing window is held within reach of where the
  standing began. Off by default, results unchanged with it off.

## Impact

- New: `src/domain/passage_faces.{h,cpp}` (faces from points and rotations), `src/application/passage_stations.{h,cpp}`
  (joins, placement, the stage in `post_process`), settings `[passage_stations]` outside the odometry settings hash,
  `passage_stations.csv` in the output folder; tests on made-up passages.
- Kept: `tools/passage_stations.py` with its tests, the prototype and the reference the C++ is compared with.
- Regions: back-end (the stage), inertial and noise-budget (the hold, if kept), verification, the orchestrator
  (settings, files, docs, register). All code on `narrow-experiment`.
- Runs, each on the user's go: recording 9 through dMapper from its saved odometry snapshot (about a minute); Livox 3
  and 4 from theirs.
