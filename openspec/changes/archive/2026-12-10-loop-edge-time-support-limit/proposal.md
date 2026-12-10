# A loop edge beyond its time-support limit is not used (roadmap P2c)

## Why

On Livox 3 one loop registration decides where the stairs lie (roadmap P2b, closed as a weakness on 2026-12-09). In
the noise floor of the normal settings (base and six changes without physical meaning), the two members with the
thinning changed by 1 mm lose the same-floor registration 54 -> 100; the cross-floor edge 91 => 100 then stays, and
the final result moves by 0.689 m and 0.745 m at 216 s against a limit of 0.50 m, with the stairs' wall 0.44-0.51 m
from its other visits (0.01-0.06 m with 54 -> 100).

The loop closure already measures that this edge is wrong where its information lies: read at the times of its
information along the weak run's axis (the time-support residual, change `loop-closure-fine-time-guard`), it is
-0.495 m and -0.502 m against a limit of 0.368 m and 0.351 m. The pruning does not see it, because it tests the edge
at its segment's first node (-0.14 m and -0.11 m there), and the match check passes it (T 2.6-3.3 against 20.5).
Today that reading only stops the fine-time profile of the run; no edge is dropped, by design.

## What Changes

- **A rule, off by default:** a kept loop edge whose time-support residual lies beyond its limit is not used as a
  loop edge; the pose graph is solved again without it, and the remaining edges are read again, until none is beyond
  its limit. The reading and the limit are the ones the loop closure computes today (rule 7 of the fine-time rule);
  nothing new is measured.
- **Screened before any C++:** the rule is prototyped in `tools/loop_graph.py` on loop closure captures made from
  the seven noise-floor snapshots of Livox 3, and the numbers go to the user before the rule is built.
- **Then built and confirmed** by replay and one reprocessing per member, as `CLAUDE.md` asks of a loop rule.
- A new `[loop_closure]` setting (outside the odometry settings hash), the log and the replay's JSON name every edge
  not used by the rule.

Not in this change: a change to the registration's acceptance (why 54 -> 100 is rejected at overlap 0.50), the
fine-time step's own rules, the passage stage.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `loop-closure`: a new requirement, "A loop edge beyond its time-support limit is not used" (the setting, the
  iteration, what is logged, what a replay does, the refusals).

## Impact

- **Code (after the screening, on the user's go):** `src/application/loop_closure.{h,cpp}` (`close_loops`, the
  report), `src/domain/odometry_config.h`, `src/infrastructure/toml_io.h`, the replay's JSON; tests
  `tests/loop_closure_test.cpp` or a new file; the golden TOML test files (their own commit). Region: back-end.
- **Tools:** `tools/loop_graph.py` (the prototype of the rule), its tests.
- **Settings:** one new key, off by default; no settings file changes until the user decides on the numbers.
- **Results:** none with the setting off (44, 44_short and the replays stay bit-identical). With it on, Livox 3's
  stairs and whatever else the screening shows.
- **Runs:** seven runs from snapshots to make the captures (minutes each), later the confirming reprocessings; each
  on the user's go, one heavy job at a time.
