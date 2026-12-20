## Context

`weak_runs` (`src/application/loop_closure.cpp`) gives a run sigma = sqrt(S1^2 + S2^2): S1 = 1/2 a T^2 over the whole run,
S2 the deviation of the placed pace from the pace around it. Both assume nothing measured the travel.
`WindowReadings::floor_measured` says per window whether the pattern gave a clear match.

## Decisions

**D1. The runs stay, their sigma changes.** Each unbroken gap of windows that were not measured gives S1 and S2 over the gap
alone; the gaps add as squares. The measured windows add `drift share x distance walked in them`. A run without a measured
window gives today's value bit for bit.

**D2. The drift share is 5 %.** On the forest the steps (49 m) and the result (52 m) differ by about that much. One recording,
not validated.

| Forest run | not measured | sigma today | with the rule (worked out from the record) |
|---|---|---|---|
| 0:22-1:09, 46 m | 7 windows, longest gap 1.4 s | 57.1 m | about 2.7 m |
| 1:38-1:47, 9 m | 0 | 2.2 m | about 0.5 m |
| 1:49-1:55, 4 m | 2 | 4.2 m | about 0.2 m |

**D3. Registrations inside such a section are judged as before.** The pattern holds the path from window to window; it says
nothing about a match between two passes. So `loop_closure_skip_blind_edges`, the time-support limit and the passage stage
keep reading the shape.

**D4. Two names in the places list:** weak (held by nothing), and held by the floor pattern (a mark, not a fault).

## Risks

- The pattern can be wrong together with the map it is matched against; 5 % may be too little on another floor.
- A smaller sigma lets a true correction move the section less. The gate: the forest must stay as good as `lio_result_2`.
