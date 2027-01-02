## Context

Measured 2027-01-02 on master's odometry of five recordings (`experiments/loop_rule/research`, prototype
`gravity_graph.py`, `level.py`, `level2.py`, `level3.py`; the prototype reproduces dMapper's replays to 0.022 m or better).
The lean is real: the walls, an independent witness, show the same lean as the accelerometer to 0.12-0.30 degrees.

## Goals / Non-Goals

**Goals:** heights right on long walks; agreement between passes kept. **Non-goals:** the odometry itself still leans while it
runs (the live preview shows it); judging single loops by their tilt.

## Decisions

**D1, in the pose graph, not in the odometry.** The odometry's carried gravity vector follows the leaning frame, which is
right for its own windows. Holding it harder (a smaller random walk of the acceleration offset, 10 and 100 times) took only part
of the lean away and let the path run off by over 20 m in the forest's blind start.

**D2, one common direction as an unknown, then a turn of the whole walk.** Residual per segment: the level part of its up
less the common one, over the sigma. The common direction is the mean for given poses, so the cost needs only the poses; the
solve carries two more unknowns. Turning the whole walk afterwards bends nothing.

**D3, sigma 4 degrees.** With 2, 4 and 8 degrees the forest's lowest point is 3.6 m each time. 2 follows the accelerometer's
noise (garage 1: 5.70 to 6.61 mm between passes), 8 leaves most of the lean within a walk. Means over 30 and 60 s instead of
15 s change little.

**D4, rejected.** The path put upright before the loop closure: same heights, no gain. Tighter tilt steps of the odometry
(0.05-0.2 degrees instead of 0.5): worse in four of five. Refusing loops gravity contradicts, or ignoring their tilt: Livox 4
worse (11.6 to 13.1 mm).

**D5, without loops too.** A walk that never comes back leans as well. Its segments follow gravity alone.

## Risks / Trade-offs

- A walk that comes back to a place without any accepted loop: the two passes may move apart by centimetres.
- The known height is one place of one recording, from the user's memory.
- A constant error of the accelerometer's axes would tilt the map by it; the walls say it is under 0.1 degrees here.

## Measured with the program (2027-01-02, final code, saved odometry of five recordings)

Mean distance between the surfaces of two passes, master -> with the level (p90; share over 8 cm); lowest point of the walk.

| Recording | mean [mm] | p90 [mm] | over 8 cm [%] | lowest [m] |
|---|---|---|---|---|
| forest | 10.10 -> 10.08 | 21.2 -> 21.1 | 0.13 -> 0.13 | -11.39 -> -3.62 |
| garage 1 | 5.69 -> 6.00 | 10.9 -> 11.6 | 0.43 -> 0.45 | -0.03 -> -0.04 |
| garage 2 | 5.23 -> 5.27 | 10.2 -> 10.3 | 0.46 -> 0.45 | -0.08 -> -0.03 |
| Livox 3 | 7.20 -> 7.06 | 16.7 -> 15.3 | 0.28 -> 0.36 | -5.31 -> -5.25 |
| Livox 4 | 11.21 -> 11.96 | 26.8 -> 30.2 | 0.78 -> 0.82 | -8.19 -> -8.29 |

The largest move of a node against master is 7.9 m and 3.5 degrees (forest). No walk without a usable loop was among the five:
that case is covered by the unit tests only.
