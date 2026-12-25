# Proposal

## Why

With the passage settings a stretch that the passage stage cannot fit comes out worse than with the normal settings.
Measured on 2026-12-08 on the Livox 3 recording (`experiments\passages\stage_runs\map_check\README.md`): the gap
between visits of the same wall is 8 mm in the median with the normal settings and with every loop edge, 16 mm with
`loop_closure_skip_blind_edges`, and 20 mm in the final result, where one wall piece seen from the stairs lies
0.35-0.42 m off. Two rules cause it, and both give something up without anything taking its place:

1. **The loop edges are dropped wherever a window is weak**, not only where the passage fit works. On Livox 3, 18 of
   the 26 edges not used lie in short weak runs outside every portion, and the other 8 in a portion that is walked
   once and never fitted. On Livox 4, 23 of 34 lie outside every portion. On recording 9 all 65 lie inside the one
   portion that is fitted.
2. **The stations' placement is written also where no fit follows** (code review R49). On Livox 3's one-pass portion
   it moves the trajectory by up to 0.94 m and makes the stairs worse than the loop closure left them.

## What Changes

- **The loop closure drops an accepted edge only inside a portion that will be fitted.** With
  `loop_closure_skip_blind_edges`, the loop closure lists the walk's portions from the trajectory it starts from, by
  the passage stage's own rule, and an edge is not used when the weak run or blind stretch it touches lies in the
  range of a portion that passes its place more than once. Everywhere else the edges are used as with the setting off.
  This changes the user's answer of 2026-12-07 ("any weak run").
- **The stage writes the stations' placement only for the stretches of portions that are to be fitted.** A portion
  walked once keeps the loop closure's trajectory. This narrows the decision of 2026-12-07 on R49.
- **The two decisions cannot contradict each other silently:** the loop closure hands the ranges it protected to the
  stage. A portion the stage would fit but whose loop edges were used is not fitted, and says why.
- **The loop closure capture records the protected ranges** (format 5). A capture made with the setting on before this
  change is replayed without the bit-for-bit claim, with a line saying why.
- **Three small review findings in the same files** are fixed with it: R57 (a published portion's pieces table is
  kept last, not first), R59 (a stopped portion's held knots leave the summary's count); R58 (the spec's wording on
  which stops keep their tables) is corrected here.

Not in this change: fine-time placement for a stretch walked once (refused with the stage on; `blind-stretch-zigzag`
stays parked and is decided after this change's numbers); a portion that is refused, stopped or contradicted after a
fit was tried (its edges stay dropped and the stations' placement stays, as today).

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `loop-closure`: "Loop edges that touch a blind stretch are not used" becomes "... are not used inside a portion that
  is to be fitted"; the capture's format 5.
- `passage-fit-stage`: "A portion's result is published or the trajectory does not change": the stations' placement
  only for the stretches of portions to be fitted; the portion whose loop edges were used; which stops keep tables.

## Impact

- **Code (back-end region):** `src/application/loop_closure.{h,cpp}` (the protected ranges, `loop_blind_touch`, the
  report and the replay's JSON), `src/domain/passage_portions.{h,cpp}` or `passage_stations.{h,cpp}` (one shared
  function for the ranges), `src/application/passage_stage.{h,cpp}` (the base, the mismatch, R57, R59),
  `src/application/loop_closure_capture.h`, `src/infrastructure/loop_closure_capture_file.{h,cpp}` (format 5),
  `src/application/loop_closure_replay.{h,cpp}`. Orchestrator: `src/application/odometry_pipeline.cpp` and
  `src/presentation/cli/loop_closure_replay_cli.cpp` (handing the ranges on), `src/domain/odometry_state.h` if the
  ranges travel through the state.
- **Results:** none with the shipped settings files other than `settings/livox-vertical-passages.toml` (the setting
  is off: bit for bit). With the passage settings: recording 9 must stay bit for bit (every unused edge lies in its
  fitted portion); Livox 3 and Livox 4 change, which is the purpose.
- **Settings:** no new key; `loop_closure_skip_blind_edges` keeps its name and narrows its meaning.
- **Captures:** the three captures of 2026-12-08 (`stage_runs\rec9`, `rec3`, `rec4`) are format 4 with the setting
  on; they stay usable for replays with the new rule (which is how this change is measured), without identity.
