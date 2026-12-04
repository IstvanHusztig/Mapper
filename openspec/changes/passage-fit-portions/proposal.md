# Proposal

## Why

The revisit fit of the passage chain runs on the whole walk between the rests (`tools/passage_chain.py`, `fit_range`).
Its cost grows with the walk: about 2 h and 7.5 GB for 3.5 minutes of recording, and a 30-minute cave walk is not
possible as it is (`rec9\results_fit.md`, section 2). The user decided that the fit must run on portions only
(`revisit-joint-fit` D21, D23) and on the order C, D, A (2026-12-03). Stage C is closed. This change is stage D: the fit
on portions, in Python, so that the C++ stage (A) is built from the form that scales.

Readings taken for this design on the accepted recording 9 result (`chain\gate_rec9`, no new fit):
- The stations find one blind stretch, 36.3-195.4 s. The fit covers 14.0-221.5 s.
- The accepted fit moved the sound walk after the stretch (200.4-221.5 s) by 34.7 cm along the passage, as a piece
  (steady within about 1 cm over the 21 s). The loop closure's own registration of the walk's end against its start
  asks for that move (the disagreement drops from 32.7 cm to 1.7 cm).
- The fit's rotation at a single node there wanders by 0.15 to 0.24 deg from one possible end to the next; carried over
  100 m, as the chain carries its ends today with one node, that is 26 to 42 cm. Its mean over seconds is steadier, and
  the same at both ends of the walk (+0.21 and +0.22 deg about the vertical).
- So "the poses outside a portion do not change" (criterion R25 of `revisit-joint-fit`, read literally) would leave the
  return's end 0.35 m from where the accepted result puts it; and carrying the walk beyond with one node's rotation
  would not be safe on a long piece.

The design was reviewed three times (the conclusion reviewer, Codex, the conclusion reviewer again). The user's
direction for the last revisions: robust and precise. What the chain cannot fit soundly it leaves at its start, and
says so.

## What Changes

- **Portions found by the chain, not given by hand.** A portion is one place the scans do not hold along: the blind
  stretches the stations already find (`passage_stations.py`, `blind_stretches`) that pass the same place, everything
  between them, and 20 s of the sound walk on either side. A portion has one range, and the portions of a walk are
  disjoint in time; two places close in time share the sound walk between them, half each. The chain names every portion with its times before any fit. On recording 9 the portion is
  16.3-215.4 s.
- **Only a place passed twice is fitted.** A stretch walked once has nothing the revisit fit could use; the stations'
  placement stands there.
- **The fit of a portion** (`tools/revisit_fit.py`) is the whole-walk fit on the portion's range, with each stretch's
  own direction and measurements from the stations (the direction per knot, so a range can hold a bend).
- **The walk beyond a portion** keeps its shape and moves rigidly with the last 10 s of the fitted walk (their mean
  motion, not one node's). What the turn does to the far end of a long piece is reported and warned about. The
  trajectory is written once, by the fit.
- **A held-out check (the witness).** The sound walk just outside the range, which takes no part in the fit, is
  compared between its two sides before and after, per direction. A result that makes the two sides agree worse is not
  published; without a reading along the passage a result is never called supported.
- **Several portions in one walk** are fitted in the order of the walk, each from the result of the one before. A
  portion that stops, is refused or is contradicted keeps its start, and the chain goes on.
- **The chain's option `--portions`.** The whole-walk fit stays the default until the gate; the user decides the default
  at the gate.
- **The cost measured, a sparse solve tried, the memory guarded** (roadmap D.3): where the time and the memory of one
  update go; the dense solve against a sparse one; a portion too large is refused before and inside the fit.
- **The gate on recording 9** (roadmap D.4), with its limits fixed in the design before any run: two runs (the margin
  at 20 s and at 5 s), the frozen measures of the accepted result, the trajectory, the walk after the stretch, the
  witness, and the user's look.

Not in this change (each recorded in the design with what stage A has to add):
- a common solve over several portions, and the loop closure's accepted edges in it;
- a tie of a sound piece between two ranges (a room too long for one fit between two visits is refused);
- grouping by the surfaces the scans actually see;
- a later sound visit of a portion's place taking part in its fit;
- splitting one blind stretch that is too long for one fit;
- any change to the stations' placement;
- any C++.

## Capabilities

### New Capabilities
- `passage-portions`: how the chain finds portions, what a portion's fit is, how the walk beyond is moved, the
  held-out check that decides whether a result is published, the order of several portions, the refusal of a portion
  too large.

### Modified Capabilities

None. The whole-walk chain and its requirements (`passage-chain`) stay as they are. If the user makes portions the
default at the gate, the requirement "The chain from the repo reproduces the accepted result" is amended then.

## Impact

- `tools/passage_chain.py` (the portions step, `--portions`, the witness, the summary), `tools/revisit_fit.py` (the
  direction and the stations' rows per stretch, the walk beyond a range moved rigidly with the handle, the one written
  trajectory, the pieces' report, the check's pairs between two sides, the memory guard), `tools/passage_stations.py` (its stretches written to a file; no change to a
  placement), `tools/trajectory_seams.py` (time windows).
- Tests: `tests/test_revisit_fit.py`, `tests/test_passage_chain.py` (made-up scenes: a portion with relief, one
  without, a walk after the stretch planted off, attitude noise at a range's end, a range with two directions, two
  portions, a witness that contradicts).
- Docs: `tools/README.md`, the guide's analysis tools, `docs/regions/back-end.md`, `checks/instruments.toml`,
  `docs/roadmap.md`.
- Runs: two fits of recording 9's portion (about 2 h each; the odometry and capture kept from `chain\gate_rec9`, the
  stations run again and checked identical).
- No change to dMapper, its settings or its baselines.
