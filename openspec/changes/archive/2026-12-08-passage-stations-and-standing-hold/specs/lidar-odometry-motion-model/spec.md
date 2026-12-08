## ADDED Requirements

### Requirement: Gait reading of a window
With `use_standing_hold = true` every window SHALL get a gait reading computed from the accelerometer alone:
`walking` with a step rate, `standing`, or `unknown`. `walking` SHALL require a true step peak in the vertical
acceleration, `standing` SHALL require the vertical motion to stay low and no clear step peak, with no condition on
the rotation rate, and every other window SHALL be `unknown`, as SHALL a window next to a change of state. A window
without accelerometer SHALL make only the readings whose spans reach it unknown. No term SHALL use the step rate.

#### Scenario: A walker with a known step rate
- **WHEN** the accelerometer shows a vertical motion of walking size at 2 Hz
- **THEN** the windows of that stretch read `walking` with a step rate within 0.1 Hz of 2 Hz

#### Scenario: Standing while the sensor turns
- **WHEN** the body does not travel and the sensor is turned on the arm
- **THEN** the windows of that stretch read `standing`, whatever the rotation rate

#### Scenario: Travel without steps
- **WHEN** the sensor moves with accelerations of walking size and no step peak
- **THEN** no window of that stretch reads `standing`

#### Scenario: A motion below the step band
- **WHEN** the strongest vertical motion is at 1.0 Hz, below the step band
- **THEN** no window reads `walking`

### Requirement: A standing window is held within reach
With `use_standing_hold = true` a window that reads `standing` SHALL have one place measurement: the mean position
of its nodes against the place where the standing began, free inside `standing_reach_m` and measured as zero beyond
it with `standing_reach_sigma_m`; and, unless it is at rest, its start and end velocity measured as zero with
`standing_velocity_sigma_mps`. The weights SHALL come from the noise model of the window, and the term SHALL have its
row in the per-term table. What the stop asserts SHALL NOT grow with the number of nodes in a window. A sigma that is
not positive and finite SHALL be refused at loading. A window that reads `walking` or `unknown` SHALL get neither
measurement.

#### Scenario: A stop with a turn where the scans hold nothing along the travel
- **WHEN** the walker stops for 8 s and turns the sensor by 90 degrees and back
- **THEN** the position along the travel changes by no more than `standing_reach_m` plus 0.15 m through the stop

#### Scenario: The number of nodes
- **WHEN** the same stop is solved with every second node removed
- **THEN** the stop's posterior uncertainty of its place changes by less than 1 %

#### Scenario: The hand moves inside the reach
- **WHEN** the sensor moves 0.2 m on the arm during a stop
- **THEN** the place measurement adds no cost

#### Scenario: Off keeps the results
- **WHEN** a parameters TOML without `use_standing_hold` is loaded
- **THEN** the setting is false, the settings hash is the one before the setting existed, and the results are
  bit-identical to the results before it existed

#### Scenario: A replay with the hold
- **WHEN** a window capture written with the gait states and the anchor is replayed with the capture's own settings
- **THEN** every window comes out bit for bit; a capture without them replayed with `use_standing_hold = true` exits 1
  and names what is missing
