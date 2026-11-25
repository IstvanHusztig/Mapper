# Proposal

(Revised 2026-11-25 after the offline work and two reviews; the change was called `standing-hold-and-step-speed`. The
step speed is dropped, the wall stations are new, the standing hold is built and gets a corrected uncertainty.)

## Why

Two recordings of one corridor (`raw data/livox/5` and `6`, held by hand, out and back) come out of dMapper
collapsed or running away: with the sensor's axis along the walk the scans see nothing along the passage, and the
travel rests on the inertial terms. What was measured since (all under
`C:\Users\User\Downloads\dLidar\experiments\passages\`):

- **The accelerometer cannot carry a walk.** Over 20 to 40 s between two stops its velocity change along the corridor
  is off by 1 to 17 m/s in the existing runs, and a gravity taken at the stop before does not repair it
  (`gravity_audit/`, recomputed in `codex_review/gravity_review.log`). Double integration with zero velocity at both
  ends of every walk and the true positions at the stations on either side still misses the station in between by
  2.5 and 11 m (`combined/`).
- **The standing hold stops the slide at a stop and nothing else.** Built on `narrow-experiment`: travel through the
  second stop of recording 6 falls from 9.4 m to 0.45 m; the walk home still ends 74 m from the start.
- **Faces across the passage, seen whenever the sensor looks along it, measure the sensor's place.** In the raw
  points of recording 6, with rotations only: stop 1 to stop 2 15.66 m, to the far turn 35.33 m, back 35.43 m; faces
  seen from two or three places agree within centimetres, and the far wall seen directly at both far turns agrees with
  the indirect value (5.45 to 5.54 m against 5.49 m; 1.85 m against 1.86 m on recording 5). Placing the trajectory
  through these stations gave the first map of this corridor the user judged right in length
  (`combined/scan6_stations.laz`).
- **The steps add little between stations and are not established beyond them.** With the stations given, a constant
  speed between them is almost as good as the step rate (+0.13 / -0.29 m against +0.02 / -0.06 m at the left-out
  station; the two step errors are tied by the algebra and move by up to 1 m when a boundary moves by 1 s). One step
  length does not carry from rooms to the corridor or from the way out to the way back.
- **The reviews found what a finder must not do**: take the farthest return as the wall (another pairing of faces fits
  33.1 m instead of 35.3 m within 2 cm), count faces at its own range cut-off (all 23 detections between 6 and 7.5 m
  were artefacts), use one straight axis for a whole recording, or pin every node of a stop as an independent
  measurement (180 pins at 0.3 m claim 2 cm).

So the missing observation is the station, and it is the first thing to build.

## What Changes

- **Passage stations** (new, off by default): after the odometry and before the loop closure, for every stretch where
  the scans do not hold the travel (a weak run of the windows' readings, along that run's own weak direction), the
  faces across that direction are found in the stretch's points with the nodes' rotations (never their positions),
  kept with their time, normal, extent and side; faces seen again are matched as a set, against every competing
  shift; a matched set is a **station**: the sensor's place along the direction at that time, with its uncertainty. A
  match that another shift explains as well gives no station and is reported as ambiguous.
- **Placement of a blind stretch through its stations**: the nodes of the stretch are moved along its weak direction
  (positions only): held at the stations, kept in place while the gait reading says standing, and carried at a
  constant speed between; a stretch end without a station is carried at the pinned walks' speed and reported as not
  pinned. The stretch's remaining uncertainty along the direction goes to the loop closure in the place of the
  readings rule's guess for it.
- **The standing hold, corrected**: one measurement per window in the place of one per node: the window stays within
  reach of where the standing began (no pull inside the reach, a firm one beyond it), and the velocity's sigma is
  measured from the sensor's real motion at the stops (the wall sightings give it). Its row in the per-term table,
  the gait state and the anchor in the window capture (so a replay runs with it), and one window without
  accelerometer no longer makes the whole run unknown.
- **No step term.** The gait reading keeps reporting walking with its step rate (a column for the planned learned
  tuner); no term uses it. It returns only if it beats a constant speed on stretches it was not fitted to.
- **Prototype before C++, criteria before runs**: the finder, the matching with its alias controls and the placement
  are first written in Python on the raw files and existing results, with the offline numbers above and the reviews'
  named wrong matches as the cases to reproduce or reject; the rule is frozen before the C++ is written.

**Not in this change:** stations inside the odometry itself (the odometry's own map of such a stretch stays as it is;
a second odometry pass with the placed travel as a prior is the named follow-up); the loop closure's false matches in
stretches without stations; a step-length state; a recording made with the sensor held differently.

## Capabilities

### New Capabilities
- `passage-stations`: faces across a blind stretch's weak direction, their matching into stations, the placement of
  the stretch through them, what is reported when nothing or more than one thing fits.

### Modified Capabilities
- `lidar-odometry-motion-model`: a window has a gait reading; a standing window is held within reach of where the
  standing began. Off by default, results unchanged with it off.

## Impact

- New: `tools/passage_stations.py` with tests (the prototype and, later, the reader of the stage's output);
  `src/domain/passage_faces.{h,cpp}` (faces from points and rotations), `src/application/passage_stations.{h,cpp}`
  (matching, placement, the stage in `post_process`), settings `[passage_stations]` outside the odometry settings
  hash, `passage_stations.csv` in the output folder; tests on a synthetic passage (faces, evenly spaced doors, no
  faces, a bend).
- Changed: the standing hold's term and weights (`accelerometer_term.cpp`, `window_noise_model.cpp`), the per-term
  table, the window capture file (a new format; older captures load), `gait.cpp`; their tests.
- Regions: back-end (the stage), inertial and noise-budget (the hold), verification (tests, the tool), the orchestrator
  (settings, files, docs, register). All code on `narrow-experiment`.
- Runs, each stage on the user's go: none for the prototype; then per corridor recording one odometry run (8 min) and
  placements from its snapshot (about a minute each); the two earlier Livox recordings from their snapshots as the
  check that rooms are not moved.
