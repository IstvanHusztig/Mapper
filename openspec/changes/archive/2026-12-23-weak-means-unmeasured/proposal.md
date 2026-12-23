## Why

A window counts as weak from the shape of its scans alone. Since `ground-pattern-hold` the floor's reflectivity pattern
measures most of those windows. On the forest (2026-12-20, `lio_result_2`) 196 windows are weak and the pattern measured 187
of them. The loop closure still takes the first weak run (46 m walked) as uncertain by 57 m, and the places list shows it as a
place to check. The user, 2026-12-20: "if ground pattern hold does it still count as weak?", "build the new weak rule right
after the push".

## What Changes

- A weak run's uncertainty in the loop closure comes from the windows nothing measured, plus a share of the distance walked
  on the pattern.
- The places list and the report tell a weak section (held by nothing) from one held by the floor pattern.
- Unchanged: what happens to loop registrations made inside a section with little shape, and the passage stage.

## Capabilities

### Modified Capabilities
- `loop-closure`: the odometry steps' uncertainty counts what the floor pattern measured.

## Impact

`loop_closure.{h,cpp}` (`weak_runs`), `report_places`, `result_places`, the places list, the replay's JSON. It changes the
result of a recording with weak windows the pattern measured; without the pattern nothing changes.
