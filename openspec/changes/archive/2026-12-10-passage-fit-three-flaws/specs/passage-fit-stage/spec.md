## ADDED Requirements

### Requirement: The gyro term's bias columns are the exact derivative

The revisit fit's gyro term SHALL give, for every bias knot, the derivative of each knot interval's rotation residual
with respect to that knot's bias as the gyro's rotation over the interval actually depends on it: per IMU step, the
bias's weight on that knot at that step, carried through the rotation of the remaining steps of the interval, and the
inverse left Jacobian of the residual. It SHALL use the gyro samples as the load scaled them.

#### Scenario: A turning walk
- **WHEN** the gyro term is built on a synthetic walk turning at 0.06 rad/s and more, with bias knots that differ
- **THEN** every bias column equals the central finite difference of the term's cost to a relative 1e-4 (or an
  absolute 1e-6 where the column is near zero)

#### Scenario: A straight walk
- **WHEN** the walk does not turn and the bias and the knots' rotations are zero
- **THEN** the bias columns equal the interval's length times the bias's weight, as before, to 1e-9

### Requirement: The stage reads its own values at full precision

The stage SHALL hand the stations' placement (times, offsets, sigmas, station views) and the witness's displacement
and sigma to the fit and to the judgement at the precision it computed them. It SHALL NOT round them to imitate a
printed file. A rounding that belongs to the method (a grid of candidate shifts, a histogram bin) SHALL be named in
the code where it is made.

#### Scenario: A station time between printed digits
- **WHEN** a station's time is 31.22804 s
- **THEN** the fit receives 31.22804 s, not 31.23 s

#### Scenario: The port check
- **WHEN** one update is run in the C++ and in the Python from the same state and the same inputs
- **THEN** the two steps agree within the port check's existing tolerance
