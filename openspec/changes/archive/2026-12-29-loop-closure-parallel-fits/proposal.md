# Loop closure: the fits on all cores, with the same result

## Why

The loop closure takes longer than the odometry on most Livox walks: 336 s against 96 s on Livox 3, 180 s against 73 s on
a garage walk of a few minutes. On Livox 3 about 326 s of it is the search for loops: 454 fits of one scan section onto
another, one after the other on one core of 16. No fit needs the result of another one (read in the code and the logs,
2026-12-29), so they can be computed at the same time without changing a result.

## What Changes

- The fits the search will ask for are computed in groups, several at a time, before it asks for them. The search itself
  (which pairs, in which order, which are accepted, what is logged and stored) stays as it is.
- The log of a run gets one line with the time of the loop closure's parts: reading the points, the search with its fits
  split into the rough search, the fine fit and the rest, and what follows the search.
- Pause and closing a tab take effect between two groups of fits instead of between two fits: a wait of a few seconds.

No setting is added, no file format changes, and no map, trajectory or result file changes.

**Not in this change:** fewer fits, a cheaper rough search, the merge of two clouds, the extra fits of
`capture_loop_closure_max_tries` (a diagnostic). Whether the rough search is worth work of its own is decided on the new
log line, as a separate change.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `loop-closure`: two requirements added, the same result however many fits are computed at a time, and the time of the
  parts in the log.

## Impact

- Code: `loop_closure.{h,cpp}`, `loop_edge_search.{h,cpp}` (back-end region), the call in `odometry_pipeline.cpp`. The
  existing `ParallelExecutor` port is used; no new dependency.
- Memory: several fits hold their points and cell maps at once. Measured before the merge on the walk with the largest
  clouds.
- Branch: a side branch from master, merged on the user's go. `release/27.1a` is not touched: it only gets fixes for
  faults found in the release, and a slow loop closure is not a fault in the result.
