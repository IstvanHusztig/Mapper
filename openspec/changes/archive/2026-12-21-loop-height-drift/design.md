## Context

Trial of 2026-12-20 on the forest's loop closure capture: with the matches accepted but the height left out, the gap grew
from 2.1 to 3.3 m; with the height held, the passes coincide (best height shift 0, 65 % of the points within 15 cm).

## Decisions

- **D1 Agreement, not a larger limit.** One large cross-floor correction proves little; many scans asking for the same move
  (0.3 m) from five later segments do. One edge per later segment, the one with the highest overlap.
- **D2 The height is held** for these edges only; a cross-floor edge of the old rule stays without it.
- **D3 A limit of 1 % of the path between the passes** was added against pulling two floors together. The user does not
  expect two floors to match (2026-12-20). Recording 44 decides: its cross-floor tries are counted with and without the
  limit; if none passes without it, the limit goes.
- **D4 The fine-time step** reads the floor flag of the windows; a section without it is placed as before.

## Risks

Set on one recording. The constants (0.3 m, five segments, 0.2 overlap gain) are not validated on a second one.

Measured 2026-12-20 on recording 44 (stairwell): 45 refused matches between different floors fit after a move above 1 m, most
of them 2.85 m straight up, overlap up to 0.89, seven later segments agreeing. With the path limit one is left and no edge
is added; the result is identical to the setting off. **The path limit stays (D3).** Known limit: more than about 300 m
walked between two look-alike floors could still pass it. A drift edge can be read as contradicted by the fine-time step and
stop a section's profile, as any edge.
