# Proposal

## Why

The revisit fit, in the Python reference (`tools/revisit_fit.py`) and in its C++ port in dMapper's passage stage,
carries three known flaws that the user chose to fix together in both, as one change of the method, after P2
(roadmap P3; back-end knowledge file, Known flaws, 2026-12-07):

1. **The gyro bias derivative is wrong in a turn.** The gyro term's columns for the bias knots take the derivative as
   the interval's length times the identity, weighted at the interval's middle. On a walk turning 0.06 rad/s a finite
   difference differs by about 2x on z (-684 against +1324). The C++ (`revisit_terms`) carries the same
   approximation; its test checks the bias columns only on a walk without turns.
2. **The gyro without the measured scale.** The Python fit reads the raw IMU file, so `gyro_scale_z` = 1.004, which
   dMapper's load applies and the odometry uses, never reaches its gyro terms.
3. **The stations and the witness on rounded values.** The Python fit reads the stations' placement from files
   printed with 2 to 3 decimals (a time 31.23 for 31.22804, a sigma 0.001 raised to 0.01, 322 station views where
   full digits give 319) and the witness judges values rounded to 4 decimals; the C++ stage rounds the same way on
   purpose, to follow the Python.

With a wrong derivative the solver takes the bias step in the wrong direction in turns: the fit converges more
slowly or to a worse bias, and the passage's placement inherits it. The other two make both implementations solve a
slightly different problem from the one the data pose (one update's step 1.3-4.7 mm different).

## What Changes

- The gyro bias derivative made exact (per node: the bias's weight on the bias knots at that node, carried through
  the rotation of the rest of the interval, and the right Jacobian of the residual), in the Python and the C++
  together; tested by finite differences on a walk with turns, in both.
- The gyro scale: the Python fit applies the same gyro scale as dMapper's load (from the settings it is given); the
  C++ stage reads the scaled samples it already has.
- Full precision: the Python's station and witness files written and read with full digits; the C++ stage's
  deliberate rounding (`round2` of the stations' differences where it imitates the printed values, the witness's 4
  decimals) removed. Where rounding is part of the method (a grid, a bin), it stays, and the design names it.
- The Python-C++ port check (`tools/passage_port_check.py`, one update exact) passes again on the new method.
- **Numbers change:** the reference fits are made again once (rule 3 of the roadmap): the Python reference on
  recording 9, the C++ stage on recording 9 (with more draws: the open question whether the C++ leans to a higher
  stations term), Livox 3 and Livox 4 with the passage settings; read with the gate's scripts. New references
  only after the user's decision on these numbers.

## Capabilities

### New Capabilities
(none)

### Modified Capabilities
- `passage-fit-stage`: the revisit fit's gyro term uses the exact bias derivative and the measured gyro scale; the
  stage reads stations and witness at full precision (no longer rounded to follow the Python's printed files).
- `passage-chain`: the Python reference fit applies the gyro scale and reads its stations and witness at full
  precision.

## Impact

- Code (back-end region): `tools/revisit_fit.py`, `tools/passage_stations.py` (its outputs' digits),
  `tools/passage_chain.py` (settings handed on), `src/domain/revisit_terms.*`, `src/domain/passage_stations.*`,
  `src/domain/revisit_witness.*`, `src/application/passage_stage.cpp` (rounding comments and calls); tests
  `tests/test_revisit_fit.py`, `tests/revisit_*_test.cpp`, `tests/passage_*_test.cpp`.
- Bit-identity: 44, 44_short and every run without `use_passage_fit` unchanged (the stage is off there); the step
  checks' replays unchanged. Runs with the passage fit change.
- Data: recording 9, Livox 3, Livox 4 (stage runs and the chain's gate folder); a night of runs.
- Check register: changed assertions in the passage tests go to the user.
