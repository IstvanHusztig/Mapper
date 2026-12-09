# Design

## Context

See `proposal.md`. Facts the design rests on:

1. **dMapper's own view of blindness.** Every solved window carries readings (`Window::readings`): the information
   ratio (smallest / largest eigenvalue of the window's translation information, world frame) and the weak axis. The
   passage stage groups weak runs into blind stretches (`passage_stretches.csv`: `t_first`, `t_last`, direction):
   recording 9 one stretch 36.27-195.75 s (388 weak windows), Livox 3 210.65-218.21 s (20), Livox 4 173.51-182.88 s
   (20), in `experiments\passages\stage_runs\rec9|rec3|rec4`. The loop closure captures there carry the readings per
   window (`tools/loop_graph.py` `read_capture`, `readings`: t, dur, ratio, weak, rest). The verdict uses 0.45 as the
   information ratio below which a window is "weak".
2. **What the recorder has** (dLidar's agent, 2026-12-09): a Raspberry Pi 5, Mid-360S at about 200k points/s, the
   points in the mounted frame after its point filter, times in seconds since the first point packet (the same zero
   as the LAZ and IMU CSV); no odometry. One spare core for a thread that may skip a window when busy.
3. **The LAZ files** are what dMapper reads: the mounted frame, `gps_time` the recording's time; the tools read them
   with `laspy`/`lazrs`.

## Goals / Non-Goals

**Goals:** a definition simple enough to port and to run once a second on one core; agreement with dMapper's
blind stretches measured, not assumed; outputs a port can be tested against row for row.

**Non-Goals:** dMapper reading the events file; the recorder's code, format and protocol (dLidar's); the warning's
wording (the phone app's); the board test's analysis (a later task when the user records it).

## Decisions

### D1. The window: 1 s of points in the sensor's frame, not de-rotated

Windows of 1 s, one every 1 s (no overlap: what a live thread produces). The points stay in the mounted frame. At a
walking pace the sensor turns a few degrees in 1 s; normals are estimated within small neighbourhoods, so this blurs
little, and de-rotating would need the IMU's orientation the recorder would then have to integrate. *Alternative:*
de-rotate with the gyro; kept as a sweep option only if the turn rate correlates with false alarms (measured, D5).
The weak axis is therefore in the sensor's frame of that second; for the agreement with dMapper it is rotated into
the world with dMapper's trajectory (evaluation only).

### D2. The pieces: voxel thinning, then PCA normals of voxel neighbourhoods

Points between `min_range` 0.5 m and `max_range` 20 m (the sensor's own near blanking; far points are sparse and
noisy); thinned to one point (the centroid) per voxel of `voxel` 0.10 m; for each voxel centroid the PCA of the
centroids within `radius` 0.30 m, kept as a piece when it has at least `min_neighbours` 8 and is flat
(smallest eigenvalue / sum at most `flatness_max` 0.05). Its normal is the smallest eigenvector. Each piece counts
once (equal weight): the scatter measures which directions surfaces face, not how many points land there, so a near
wall does not outweigh a far one by its density. *Alternatives:* weight by points (density dominates, the scanner's
pattern returns: P7's density lesson), or the full point-to-plane information (needs a pose and a map).

### D3. The ratio: smallest / largest eigenvalue of S = sum n n^T

The eigenvalues of S sum to the number of pieces; ratio = l_min / l_max in [0, 1] (0: one direction never faced).
Weak axis = eigenvector of l_min. In a tube the normals lie in the cross-section and l_min is along the axis, so no
walking direction is needed. A window is read only with at least `min_pieces` 50 pieces.

**Found while building (2026-12-09):** the ratio is relative to the largest eigenvalue, which grows with the tube's
wall area in range. A wall across a 1.5 m tube, 4.5 m away, gives a ratio of 0.29 with 10 m of tube in range, 0.14
with 20 m and 0.094 with 30 m, while the smallest eigenvalue (about the pieces facing along) stays near 1070 in all
three. So the event rule acts on either reading (`--reading ratio | l_min`, the thresholds in its unit), and the
calibration compares both. `l_min` depends on the thinning (pieces per square metre), so its thresholds belong to
one `voxel`.

### D4. Events: two thresholds and a persistence time

Start below `ratio_on`, end above `ratio_off` > `ratio_on`, each after `persist` seconds of consecutive windows
(proposal 3 s). Event time: the first window of the persisting run (a live recorder emits it `persist` seconds later;
both times are written). Values to be chosen by the user from the calibration (D5); placeholders until then:
`ratio_on` 0.05, `ratio_off` 0.10.

**The limit (the user, 2026-12-09).** The warning is feedback for the surveyor: stopping, or passing a place again
to gather more data, is welcome, but a warning the place cannot clear must go away by itself. So a warning is shown
for at most `limit` seconds from its decision time; it then ends (`blind_end`, note `limit`) and nothing starts
until the reading has stayed at or above the end threshold for `persist` seconds. Frozen at 30 s, a setting of the
recorder. The windows table still holds every second's reading, so dMapper's recording check does not lose the rest
of a long stretch. On the three recordings only recording 9's corridor is longer (139 s: shown from 42 s to 72 s).

### D5. Calibration against dMapper, with measures fixed before the sweep

Sweep `voxel` (0.05, 0.10, 0.20), `radius` (0.2, 0.3, 0.5), `flatness_max` (0.02, 0.05, 0.10), `max_range` (10, 20 m),
the reading (`ratio` or `l_min`) with its `on` / `off` thresholds over a grid, `persist` (2, 3, 5 s), on recording 9,
Livox 3 and Livox 4. Measures per
setting and recording: coverage of dMapper's blind stretch time; blind time outside it (false alarm, also per minute
of walking); start and end delay; the angle between the weak axes (median, p90); the windows without a reading. The
user fixes the bars before the sweep's numbers are shown (as in `wall-pattern-travel` D6).

**Fixed by the user, 2026-12-09** (on all three recordings, per setting):

| Question | Bar |
|---|---|
| Every dMapper blind stretch warned in time | start delay at most `persist` + 2 s (5 s with 3 s) |
| Coverage | at least 80 % of each stretch's time |
| False alarms | at most 1 per 10 minutes of walking outside dMapper's stretches |
| Axis | median angle to dMapper's weak axis at most 15 degrees |
| Which reading | the one meeting all four; if both, the one with fewer false alarms |

A stretch missed because dMapper is blind for a reason the detector cannot see (a fast turn, few points) is reported
as a limit of the method, not tuned away.

**Outcome (2026-12-09; `experiments\passages\blind_passage\sweep\`, 240 settings on the three recordings).**

- *The sweep's judge had a hole* (`sweep.py`, mine): a tool stretch counted as a false alarm only when it overlapped
  no dMapper stretch, so a warning that stays on for most of the walk scored none and full coverage. Its "29
  settings meet every bar" is void (on Livox 3 those warn 182-211 s before the stretch). Read again with the blind
  time outside dMapper's stretches (`rejudge.py`, `sweep\rejudge_010.csv`).
- *Start, coverage, axis: met.* The leading settings warn each of dMapper's three stretches 0.3-0.7 s after its
  start (event time; the decision `persist` later), cover 92-95 %, axis median 2-9 degrees.
- *False alarms: not met.* Of the 23 settings that warn every stretch in time and cover at least 80 %, none has at
  most 1 false event per 10 minutes on all three recordings, also when a warning counts as false only where
  dMapper's own windows read at or above 0.10 there. (One event on Livox 3 is already 2.7 per 10 minutes.) The 14
  settings without any blind time outside the stretches miss the stretches.
- *What the extra warnings are* (draft windows, along count on 50 / off 100, 5 s; `extra_warnings.py`; dMapper's
  median information ratio in brackets): Livox 3 192-197 s (0.042) and Livox 4 125-138 s (0.046) read weak for
  dMapper too; Livox 4 201-211 s (0.087) and 225-236 s (0.109) and Livox 3 149-161 s (0.168) are walks down by
  1.6-2.7 m (stairs, from the height alone); recording 9 186-222 s (0.178 over the whole warning, its first 10 s
  inside dMapper's stretch); Livox 4 65-80 s (0.368), a turn in a small space, the one dMapper reads clearly.
- *Second by second* (`agreement.py`) the reading follows dMapper's ratio loosely: rank correlation 0.09-0.60, area
  under the ROC curve 0.69-0.89 for dMapper weak (< 0.05) against clear (>= 0.10); at the value that catches 90 %
  of the weak seconds, 36-82 % of the clear ones lie below it. The detector keeps flat pieces of about 0.3 m of one
  second; dMapper matches every point against its map. Three stretches are too few to tune further.

**The user's decision (2026-12-09):** false alarms are acceptable; the warning is an advisory ("few features along
the passage here"), with the limit of D4. Frozen: the draft windows (D2 as written), the along count (`l_min`) on
50 / off 100, `persist` 5 s, `limit` 30 s. The false-alarm bar is recorded as not met: 1 to 3 extra warnings per
walk of 4 to 6 minutes in these buildings; caves not measured. The along count belongs to `voxel` 0.10 m (D3).

### D6. The hand-over

`tools/baseline/blind_passage/` in the repository (the user, 2026-12-09: dLidar's agent cannot read the PC's folders
and fetches it from the repository; made in `experiments\passages\blind_passage\reference\`): `definition.md` (every parameter, the formulas, the event rule, the
time and frame conventions, the tool's commit), per recording `windows_<rec>.csv` and `events_<rec>.csv`, and the
recordings' identity (file names, sizes, SHA256 of the LAZ files). The tool's `--check <reference folder>` reruns and
compares row for row (spec: a port's check). Also per recording the count of points and pieces per window, to let
dLidar's agent size the cost on the Pi.

**The port (dLidar's agent, 2026-12-09, its commit 4394784).** Its C++ detector reproduces the reference on the
three recordings: 853 windows (counts equal, readings and axis within 1e-6) and 20 events, with on 50 / off 100 /
persist 5 s / limit 30 s. It needed the LAZ coordinates as exact grid values (float32 moved points on a cube's
boundary into the neighbour cube). Cost on the Pi 5, unoptimised build: 25-64 ms per window in the median, 212 ms at
most. Two differences kept on its side, which a reader of its files must know: the notes are `recording_end` and
`detector_stopped` (the phone protocol ships them; the reference writes `recording end`), and a stretch open at the
recording's end is closed at the end of the last window, not of the last read window. The scanner's shipped
defaults (no thresholds, persist 3 s) change only on the user's decision.

## Risks / Trade-offs

- [dMapper's blindness is about the whole window problem (NDT, IMU), the tool's only about surfaces seen] → the
  agreement is measured (D5); a disagreement is a finding, not a defect to tune away. Where dMapper is weak with many
  surfaces (motion, few points), the tool cannot warn: reported.
- [Three recordings, two of them short stretches (20 windows)] → the thresholds are a first calibration; the board
  test and the first cave recordings revise them. Said in `definition.md`.
- [Overfitting the sweep] → bars fixed before the numbers; every setting tried reported.
- [A tube with a far end wall inside `max_range`] → the end wall clears the warning, correctly for dMapper only if
  dMapper also sees it; measured on recording 9's corridor ends.

## Open Questions

None that changes the tasks. The bars (D5) and the thresholds (D4) are the user's, at the stops in the tasks.
