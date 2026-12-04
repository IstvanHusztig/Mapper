# Proposal

## Why

The revisit fit of the passage chain runs on the whole walk between the rests (`tools/passage_chain.py`, `fit_range`).
Its cost grows with the walk: about 2 h and 7.5 GB for 3.5 minutes of recording, and a 30-minute cave walk is not
possible as it is (`rec9\results_fit.md`, section 2). The user decided that the fit must run on portions only
(`revisit-joint-fit` D21, D23) and on the order C, D, A (2026-12-03). Stage C is closed. This change is stage D: the fit
on portions, in Python, so that the C++ stage (A) is built from the form that scales.

Readings taken for this design on the accepted recording 9 result (`chain\gate_rec9`, no new run):
- The stations find one blind stretch, 36.3-195.4 s; with their margin of 5 s their placement covers 31.3-200.4 s. The
  fit covers 14.0-221.5 s. So the portion is 169 s of the 207.5 s fitted today.
- The accepted fit moved the sound part before the stretch (14-31.3 s) by 2.7 cm and the sound part after it
  (200.4-221.5 s) by 34.7 cm along the passage. Both moved as rigid pieces: what is left after the best rigid motion is
  0.5 cm and 1.0 cm rms (largest 1.2 and 4.7 cm), rotations 0.2 and 0.3 degrees (median).
- So "the poses outside a portion do not change" (criterion R25 of `revisit-joint-fit`, read literally) would leave the
  return's end 0.32 m from where the accepted result puts it. Nothing but the blind stretch ties that part to the start
  in the chain: on recording 9 the loop closure's pose graph is discarded as implausible.

## What Changes

- **Portions found by the chain, not given by hand.** A portion is one place the scans do not hold along: the blind
  stretches the stations already find from the loop closure's readings (`passage_stations.py`, `blind_stretches`), each
  with a margin into the sound walk on either side, and grouped when several stretches see the same place (a passage
  walked out and back with a sound room between). The chain names every portion with its times before any fit.
- **The fit of a portion** (`tools/revisit_fit.py`):
  - inside the portion's ranges the knots move, as today;
  - the walk outside is cut into sound parts, and each sound part keeps its shape (rigid);
  - the sound part that carries the reference does not move at all;
  - a sound part that hangs on the portion (nothing else ties it to the reference) is carried as one rigid piece, and its
    move is an unknown of the fit, reported;
  - views of the sound parts that see the portion's place observe: they give pairs, and they move only with their part.
- **The joins are judged** (R25, amended): no step in the written trajectory at a join; the rotation across a join
  agrees with the gyro as inside; the surfaces on both sides agree; a held part's poses are unchanged bit for bit; a
  carried part's shape is unchanged and its move is reported against a limit.
- **Several portions in one walk** are fitted one after another, the one with the shorter span first, each from the
  result of the one before.
- **The chain's option `--portions`.** The whole-walk fit stays the default until the gate; the user decides the default
  at the gate.
- **The cost measured, and a sparse solve tried** (roadmap D.3): where the time and the memory of one update go; the
  dense solve against a sparse one on the same update.
- **The gate on recording 9** (roadmap D.4), with its limits fixed in the design before any run: the frozen measures of
  the accepted result, the joins, the tail's move, and the user's look.

Not in this change:
- the stations across two stretches of one place (they place each stretch on its own today);
- starting from an accepted loop closure's trajectory (stage A's design; the chain starts from the odometry and the
  stations, as today);
- splitting one blind stretch that is too long for one fit (decided with D.3's numbers);
- any C++.

## Capabilities

### New Capabilities
- `passage-portions`: how the chain finds portions, what moves and what does not in a portion's fit, how joins are
  judged and reported, the order of several portions, the refusal instead of a crash when a portion is too large.

### Modified Capabilities

None. The whole-walk chain and its requirements (`passage-chain`) stay as they are. If the user makes portions the
default at the gate, the requirement "The chain from the repo reproduces the accepted result" is amended then.

## Impact

- `tools/passage_chain.py` (the portions step, `--portions`, the summary), `tools/revisit_fit.py` (sound parts, carried
  parts, observers, the joins' report), `tools/passage_stations.py` (its stretches written to a file the chain reads;
  no change to a placement).
- Tests: `tests/test_revisit_fit.py`, `tests/test_passage_chain.py` (made-up scenes: a portion with relief, one
  without, a join with a planted offset, a room between two stretches of one passage, two portions).
- Docs: `tools/README.md`, the guide's analysis tools, `docs/regions/back-end.md`, `checks/instruments.toml`,
  `docs/roadmap.md`.
- Runs: one fit of recording 9's portion (about 2 h, the odometry, capture and stations kept from `chain\gate_rec9`);
  one more with the boundary moved by 2 s if the user wants R27's check.
- No change to dMapper, its settings or its baselines.
