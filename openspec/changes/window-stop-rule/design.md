# Design

## Context

See proposal.md - Why. `lm_solve` ends on the summed update, the iteration limit or the time limit. The damping starts at 5
and grows tenfold every 10 iterations, on the poses only; gyro bias, acceleration offset and the two velocities are not
damped. What a window hands on (end velocity, offset, gravity, last pose) starts the next one, so in a blind passage small
differences grow: at 76 s of recording 9 the odometry with 20 iterations was 2.2 m from the one with 100, although only 3 %
of the windows between 50 and 76 s needed more than 20.

## Goals / Non-Goals

**Goals:**
- The limit comes from a measurement in which every window starts from the same state as today.
- Off, every result stays bit-identical.

**Non-Goals:**
- A better minimum than 100 iterations give, another damping schedule, or independence from the starting damping (C13).
- The 10 s time limit (P12).

## Decisions

**D1. One setting, a length.** The turn counts as the arc it makes at 10 m, the end velocity's step as the distance it makes
over the window's duration. At 0.01 mm that is 0.00006 deg and about 0.03 mm/s. The 10 m is a scale, not a claim about the
surroundings. *Instead of* a limit per quantity (the draft): `--set` changes one setting at a time and a replay does not
refuse half a rule, so two settings would silently run switched off; and the velocity was missing, although 2 mm/s of start
velocity once moved the Livox 4 map by 0.44 m.

**D2. The largest step of any node, as applied.** *Instead of* the summed update, which mixes units and grows with the number
of nodes.

**D3. Two in a row.** Points change their cells between iterations, so a small step can be followed by a larger one. A step
not applied, or taken back by the step check, starts the count again (the draft missed the second).

**D4. The limit is measured, not assumed.** A window that creeps just below the limit is cut short, always in the same
direction; a step's size alone does not say how much is left. The table holds, per window and iteration: the step (position,
turn, end velocity), the damping, the distance still to go to the final result in the same three, and the signed part of it
along the travel direction. From one 100-iteration run any limit can be tried afterwards. *Instead of* full runs per limit:
43 minutes each, and their differences in a blind passage show only whether they are inside the scatter of repeat runs.

**D5. What the tool reports per limit:** the iterations (mean, p95), the windows that reach `nr_iter`, the error left (median,
p95, largest) in the three quantities, and its signed sum along the travel direction over each run of weak windows, which
shows an error that always points the same way. Limits tried: 0.1, 0.03, 0.01, 0.003 and 0.001 mm.

**D6. The measuring runs end after the odometry.** Loop closure, passage fit and consistency are off; these are outside the
odometry settings hash. Recording 9's poses must equal those of `odometry_check/r9_iter100` bit for bit, which also checks
that the table changes nothing.

**D7. Not in a replay with forced counts**, where the recorded count ends the window. A replay with `--set` uses the rule.

**D8. The hash counts the setting only when it is not 0**, as for the other settings added later.

**Earlier attempt.** A rule of 1e-5 m / 1e-6 rad was tried on 44_short on 2026-10-18 and not adopted (tracker C13): it saved about
45 % of the iterations but did not remove the dependence on the starting damping, which was its purpose. Here the purpose is time,
and group 3 and 4 measure what it costs on the recordings in use.

## Risks / Trade-offs

- [The limit is fitted to two recordings] -> both are reported apart; the limit must hold on each, and another recording is
  measured the same way with one odometry-only run.
- [The table is large: 642 windows x 100 rows] -> only with `log_iteration_convergence`.
- [The confirmation is inside the scatter by luck] -> the choice rests on the table; the full run only looks for surprises.
- [The time limit stops a window during a measuring run] -> the count must be 0, and no other heavy job runs beside it.

## Migration Plan

The setting is off, so a merge changes no result. Switching it on later needs the user's decision, new baselines and the
settings files in a commit of their own; setting it to 0 goes back.
