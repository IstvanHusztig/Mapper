# Design

## Context

`LoopEdgeSearch::run` goes through the later segments j in order and asks `LoopClosureRegistrations::registration(i, j,
cross_floor)` for each pair; `PointRegistrations` computes the fit there and then (`register_pair`), keeps it in `tries_`
and hands out a pointer. A replay gives the pairs from a capture instead.

Read on 2026-12-29 and checked by a second reader:

- `register_pair` is const, reads only the segments' points and the settings, writes nothing shared, logs nothing.
- The same-floor pairs are known from the segments' geometry alone, and every one is asked for (`revisit_tries`, at most 4
  per segment). The cross-floor candidates are known too, but how many are asked for depends on the fits before
  (`search_cross_floor` stops at the first accepted, usable one).
- `tries_` is read by the capture and by the counting of `register_for_capture`; the search keeps pointers into it.

| Walk | Fits | Time per fit | Search |
|---|---|---|---|
| Livox 3 | 454 (289 same floor, 165 cross-floor) | 0.74 / 0.54 s | 326 s |
| 44 | 502 (256, 246) | 1.02 / 0.57 s | 402 s |
| recording 9 | 293 (230, 63) | 0.55 / 0.07 s | 130 s |
| garage 2 | 93 (93, 0) | 1.91 s | 175 s |

## Goals / Non-Goals

**Goals:** the search's time divided by most of the cores; every result identical, bit for bit; the parts' times in the
log.

**Non-Goals:** fewer fits (on Livox 3, 2 of the 99 same-floor fits that start with an overlap under 0.05 are accepted;
skipping such pairs would change maps); a cheaper rough search; a setting to switch it off.

## Decisions

**D1. The search says what it will need, the source of the fits may compute it ahead.** `LoopClosureRegistrations` gets
`prepare(pairs)`, which does nothing by default; a replay keeps the default. `PointRegistrations::prepare` computes the
pairs with the `ParallelExecutor` into a store of its own, `ready_`. `registration()` stays the only place that adds to
`tries_`: it takes the fit from `ready_`, or computes it when it is not there. So `tries_` holds what was asked for, in the
order asked, as today, and the pointers stay valid (still a deque). *Not chosen:* starting all fits in `tries_` directly,
since fits nobody asked for would get into the capture and its counts.

**D2. All cross-floor candidates of a group are computed ahead, up to the cap of 4.** Those after an accepted one are
thrown away: at most 72 on Livox 3, beside 454 used. *Not chosen:* only the first candidate ahead. On Livox 3 about 110
cross-floor fits come after a refused one; one by one they alone would take about 60 s.

**D3. Groups of consecutive later segments.** A group is filled until it holds at least 32 fits, then computed; the search
then runs through its segments. The size is a constant in the code and not derived from the number of cores. 16, 32 and
64 are measured and the smallest that keeps the gain is taken, because the group is also how long Pause has to wait. The
result does not depend on it. `ready_` is emptied after each group, so memory does not grow with the walk.

Measured 2026-12-29 (PC with 8 cores, 16 logical), every result identical with one fit after the other, peak memory unchanged
(1.6 and 2.4 GB):

| Fits per group | Garage 2: stage, longest wait | Livox 3: stage, longest wait |
|---|---|---|
| one by one (before) | 171 s, 4 s | 345 s, 3 s |
| 16 | 38 s, 9 s | 84 s, 6 s |
| 32 | 35 s, 12 s | 78 s, 8 s |
| 64 | 34 s, 23 s | 73 s, 13 s |

32 is taken: 16 shortens the wait by 2-3 s and lengthens every run by 4-5 s. The rough search is about 95 % of the fits'
computing time (418 of 436 s and 800 of 847 s), the fine fit 4 %.

**D4. Pause and stop.** `checkpoint()` is called on the run's own thread before each group, and as today before a fit that
is computed when asked for. The workers never call it: it blocks on a pause and throws on a stop.

**D5. The executor.** `run_loop_closure` gets an optional `ParallelExecutor *`; without one everything runs on the calling
thread, so the existing tests stay as they are. The pipeline passes its own (`services_.parallel`), as the passage stage
does. Nothing inside a fit runs in parallel, so nothing is nested.

**D6. Timing.** `register_pair` measures its rough search, its fine fit and the rest with a steady clock and returns the
times beside the try, not in `LoopClosureTry` (which is written to the capture). `run_loop_closure` logs the sums. The
summed computing times are larger than the time that passes, and the line says so.

## Risks / Trade-offs

- **A shared write nobody saw** would make results change from run to run → a test runs the fits in reverse and mixed
  order and compares bit for bit; the captures of two walks before and after are compared byte for byte; step checks, full
  44 and Livox 3 before the merge.
- **The gain is smaller than hoped** because the fits share the memory's bandwidth → measured, and the real numbers are
  shown before the merge. The estimate is 5 to 7 times for the search.
- **Memory** → peak measured before and after on the garage walk with the largest clouds. If the peak of a run grows, the
  user sees the number before the merge.
- **Pause waits longer** → the longest group is measured and reported.
- **The fan and the rest of the PC:** for a shorter time all cores are busy, as in the odometry.
