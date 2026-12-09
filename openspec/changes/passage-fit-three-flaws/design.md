# Design

## Context

See `proposal.md`. The state the design rests on:

1. **The gyro term** (`tools/revisit_fit.py` `gyro_products`, `gyro_rows`; C++ `src/domain/revisit_terms.*`). Per knot
   interval q -> q+1 the gyro's rotation G_q = prod_k exp((w_k - b_k) dt_k) over the IMU steps k of the interval, the
   bias b_k linear between bias knots (`BiasKnots.at`); residual e_q = log(G_q^T R_q^T R_{q+1}), weight
   1 / (arw^2 T + (scale_err * angle)^2 + floor^2). The bias columns today: (1 - g) T and g T times the identity, with
   g the weight at the interval's middle: the small-rotation approximation, and the sign and frame of the residual's
   dependence on b are not carried through the interval's rotation. Measured (2026-12-07, `experiments\regions\
   back-end\2026-12-07-fit-parts-1\fd\gyro_fd.py`): about 2x off on z on a walk turning 0.06 rad/s.
2. **The gyro scale.** dMapper's load multiplies the gyro by `gyro_scale_x/y/z` (1.004 on z for the Livox settings);
   the Python fit reads `imu*.csv` raw. The C++ stage reads the loaded samples, so it is scaled already, but the port
   check compares it with the unscaled Python through the state exchange.
3. **Rounding to follow the Python.** The Python stations step prints its placement with 2-3 decimals and the witness
   with 4; the C++ stage rounds the same way on purpose (`passage_stage.cpp`'s comment near line 340,
   `revisit_witness.cpp` near line 265, `round2` helpers in `passage_faces`, `passage_portions`,
   `passage_stations`). Some of those rounds are the method (the stations' candidate shifts on a 1 cm grid from
   `round(x - y, 2)`), some only imitate a printed file.
4. **The port check** (`tools/passage_port_check.py`, design D8 of `passage-fit-stage`): one update exact between the
   two, the whole fit within a tolerance, since the fit's own floor scatters about 0.4 m along in a blind stretch.

## Goals / Non-Goals

**Goals:** the same, correct problem in both implementations; each fix proved on its own by a test that fails
before it; the reference runs made once afterwards, and their numbers to the user.

**Non-Goals:** any other change to the fit's method (schedule, levels, damping, terms); the stations' search
itself; the odometry (P4); a new gate. The bias knots' spacing and the gyro's noise model stay.

## Decisions

### D1. The exact bias columns

For an interval with steps k = 1..n, G = E_1 E_2 ... E_n with E_k = exp((w_k - b_k) dt_k), b_k = sum_m c_km beta_m
(c_km the linear weights of bias knot m at step k). With e = log(G^T X), X = R_q^T R_{q+1} fixed:

  de / d beta_m = J_l^{-1}(e) * sum_k c_km * (E_{k+1} ... E_n)^T J_r((w_k - b_k) dt_k) dt_k

(the sign: G^T X with G depending on -b; the derivation and the sign checked by finite differences, D4). J_r and
J_l are the right and left Jacobians of SO(3). **Corrected 2026-12-09** from the agent's finite differences: the
residual's factor is J_l^{-1}(e), not J_r^{-1}(e) as first written (with J_r^{-1} the Jacobian stayed 6.3e-3 off,
with J_l^{-1} 1.6e-10). Computed in one backward pass per interval (the running product of the later steps), so
the cost stays O(steps). The Python and the C++ use the same formula; the existing rotation helpers (`rot_exp`,
`rot_log`, `skew`; manif or Eigen in the C++) give J_r and its inverse. *Alternatives:* keep T times the identity
and weight by the per-node c_km only (fixes the weights, not the turn: rejected, the 2x is the turn); numerical
differences in the solver (slower and noisier: rejected).

### D2. The theta columns stay, but are checked the same way

The knot rotations' columns (R_{q+1}^T rows) are not named as a flaw; the same finite-difference test covers them,
so a second error, if there is one, shows up and goes to the user before it is fixed.

**Outcome (2026-12-09):** the test found one: the theta columns take the residual's inverse Jacobian as the identity
(their cost gradient holds to 1.9e-8, their Jacobian is 4.0e-3 off). The user decided to fix it in this change, in
both, with J_l^{-1}(e) as for the bias columns. The changed test assertions listed in the hand-back were accepted
(the user, 2026-12-09: five range arguments of the chain's tests and one witness row now with every digit, the
fit's digest moved by 7.4e-9 m, the C++ witness case renamed with 0.00504 and 0.01004 where the rounded 0.005 and
0.01 stood).

The form as built, in both: the columns of knot q+1 are J_l^{-1}(e) G^T R_q^T (equal to J_r^{-1}(e) R_{q+1}^T),
those of knot q the negative; Jacobian 4.0e-3 -> 6.2e-11 relative.

**What "exact" covers** (the conclusion reviewer, 2026-12-09): the Jacobian of the gyro residual with its weight
held fixed. The tests set `gyro_scale = 0` in the rule (a constant sigma); with the production value 0.005 the sigma
depends on the turned angle, and the cost's gradient leaves that dependence out, as before (a Gauss-Newton step).
Not covered by a test and not changed here.

### D3. The gyro scale in the Python

The fit takes the scale from the settings file it is given (`gyro_scale_x/y/z`; 1 when absent) and multiplies the
raw samples once, where it reads them; one log line names it. The chain hands the settings on. The state exchange
(`DMPSTATE`) carries scaled samples from then on (its format notes it), so the port check compares like with like.

### D4. Full precision

Python files: `repr`-exact floats (`%.17g`), read back as written. C++: every round that only imitates a printed file
goes; every round that is the method stays, with a comment naming why (the stations' 1 cm grid of candidate
shifts). The list is made in the first task, each site with its class, and goes into the hand-back.

### D5. Tests that fail before the fix

- Python and C++: the finite-difference test of the gyro term on a walk turning at 0.06 and 0.3 rad/s, bias knots
  different, both columns (theta, bias); the straight walk as the known answer (T times the weight).
- Python: a settings file with `gyro_scale_z` 1.004: the fit's samples scaled.
- Python and C++: a station time of 31.22804 round-trips exact; the witness judged on full values.
- The port check: one update exact on the new method (the existing check, run again).

### D6. The reference runs, once, after the code (rule 3 of the roadmap)

Each a full run with `settings/livox-vertical-passages.toml` (Livox 3 and 4: the passage settings used in the stage
runs), one heavy job at a time, at night:

| Run | Read with | Time |
|---|---|---|
| Python chain on recording 9 (the reference, `passage_chain.py`) | the gate scripts of `rec9_checks.sh` against the accepted result | about 1.5 h |
| dMapper on recording 9, three draws (three full runs) | the same gate scripts; the stations term per draw against the Python's | 3 x 44 min |
| dMapper on Livox 3 and Livox 4 | wall pairs, the stairs piece, run health | about 22 + 35 min |

What is asked of the numbers, without a verdict until the user's look: does the gate on recording 9 still hold;
do the C++ draws' stations terms lie within the Python's spread; how far did the bias estimate and the placement
move against today's references. New references only after the user's decision.

## Risks / Trade-offs

- [The exact derivative changes the fit's path through the levels] → the fit's floor scatters 0.4 m along anyway;
  the gate's limits and the user's look judge it, not a bit-for-bit match.
- [A rounding that looked cosmetic was load-bearing (a station chosen or not at the third decimal)] → full digits
  were measured to give 319 station views against 322; the change in views is reported per run.
- [Bias columns slower to build] → one backward pass per interval; the update's time is reported against today's.
- [Bit-identity elsewhere] → the stage is off in every other settings file: 44, 44_short and the replays of the step
  checks must stay identical.

## Open Questions

None that changes the tasks. Whether the new numbers become the references is the user's decision at the stop.
