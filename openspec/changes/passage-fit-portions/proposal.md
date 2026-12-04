# Proposal

## Why

The revisit fit of the passage chain runs on the whole walk between the rests (`tools/passage_chain.py`, `fit_range`).
Its cost grows with the walk: about 2 h and 7.5 GB for 3.5 minutes of recording, and a 30-minute cave walk is not
possible as it is (`rec9\results_fit.md`, section 2). The user decided that the fit must run on portions only
(`revisit-joint-fit` D21, D23) and on the order C, D, A (2026-12-03). Stage C is closed. This change is stage D: the fit
on portions, in Python, so that the C++ stage (A) is built from the form that scales.

Readings taken for this design on the accepted recording 9 result (`chain\gate_rec9`, no new run):
- The stations find one blind stretch, 36.3-195.4 s. The fit covers 14.0-221.5 s.
- The accepted fit moved the sound walk before the stretch (14-31.3 s) by 2.7 cm and the sound walk after it
  (200.4-221.5 s) by 34.7 cm along the passage. In position both moved as rigid pieces (0.5 cm and 1.0 cm rms left,
  largest 1.2 and 4.7 cm); their attitudes changed node by node, by 0.2 and 0.3 degrees (median).
- So "the poses outside a portion do not change" (criterion R25 of `revisit-joint-fit`, read literally) would leave the
  return's end 0.32 m from where the accepted result puts it. Nothing but the blind stretch ties that walk to the start
  in the chain: on recording 9 the loop closure's pose graph is discarded as implausible.

## What Changes

- **Portions found by the chain, not given by hand.** A portion is one place the scans do not hold along: the blind
  stretches the stations already find from the loop closure's readings (`passage_stations.py`, `blind_stretches`), each
  with 20 s of the sound walk on either side, and grouped when several stretches see the same place (a passage walked
  out and back with a sound room between). The chain names every portion with its times before any fit. On recording 9
  the portion is 16.3-215.4 s, 199 s of the 207.5 s fitted today.
- **The fit of a portion** (`tools/revisit_fit.py`) is the whole-walk fit on the portion's ranges, with the portion's
  own stations and direction.
- **The walk beyond a portion** keeps its shape and is carried as a whole with the end of the fitted walk, as the chain
  carries the ends today. Its motion is reported and, when large, warned about.
- **A sound piece between two ranges** (the room between two passes of a passage) enters the fit as a measurement of its
  shape with a stated uncertainty. What the measurement leaves unexplained is reported; beyond a limit the portion is
  refused and its start stands.
- **Several portions in one walk** are fitted one after another, the one with the shorter span first, each from the
  result of the one before. A portion that stops keeps its start, and the chain goes on.
- **The chain's option `--portions`.** The whole-walk fit stays the default until the gate; the user decides the default
  at the gate.
- **The cost measured, and a sparse solve tried** (roadmap D.3): where the time and the memory of one update go; the
  dense solve against a sparse one on the same update.
- **The gate on recording 9** (roadmap D.4), with its limits fixed in the design before any run: the frozen measures of
  the accepted result, the trajectory, the walk after the stretch, and the user's look.

Not in this change:
- the stations across two stretches of one place (they place each stretch on its own today);
- starting from an accepted loop closure's trajectory (stage A's design; the chain starts from the odometry and the
  stations, as today);
- a later sound visit of a portion's place taking part in its fit;
- splitting one blind stretch that is too long for one fit (decided with D.3's numbers);
- any C++.

## Capabilities

### New Capabilities
- `passage-portions`: how the chain finds portions, how far a portion's fit reaches, what happens to the walk beyond
  and between its ranges, the order of several portions, the refusal instead of a crash when a portion is too large.

### Modified Capabilities

None. The whole-walk chain and its requirements (`passage-chain`) stay as they are. If the user makes portions the
default at the gate, the requirement "The chain from the repo reproduces the accepted result" is amended then.

## Impact

- `tools/passage_chain.py` (the portions step, `--portions`, the summary), `tools/revisit_fit.py` (the portion's
  own stations, the pieces beyond and between the ranges, their report), `tools/passage_stations.py` (its stretches written to a file the chain reads;
  no change to a placement), `tools/trajectory_seams.py` (time windows).
- Tests: `tests/test_revisit_fit.py`, `tests/test_passage_chain.py` (made-up scenes: a portion with relief, one
  without, a join with a planted offset, a room between two stretches of one passage, two portions).
- Docs: `tools/README.md`, the guide's analysis tools, `docs/regions/back-end.md`, `checks/instruments.toml`,
  `docs/roadmap.md`.
- Runs: one fit of recording 9's portion (about 2 h, the odometry, capture and stations kept from `chain\gate_rec9`);
  two more with the margin at 5 s and 10 s if the user wants R27's check.
- No change to dMapper, its settings or its baselines.
