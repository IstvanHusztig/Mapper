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

### D6. The hand-over

`experiments\passages\blind_passage\reference\`: `definition.md` (every parameter, the formulas, the event rule, the
time and frame conventions, the tool's commit), per recording `windows_<rec>.csv` and `events_<rec>.csv`, and the
recordings' identity (file names, sizes, SHA256 of the LAZ files). The tool's `--check <reference folder>` reruns and
compares row for row (spec: a port's check). Also per recording the count of points and pieces per window, to let
dLidar's agent size the cost on the Pi.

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
