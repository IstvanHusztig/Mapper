## ADDED Requirements

### Requirement: Revisits lifted apart by drift
With `loop_closure_height_drift_max_m` above 0 the loop closure SHALL use refused cross-floor registrations as loop edges
that hold the height, when registrations of at least five later segments agree on the move within 0.3 m.

#### Scenario: Many scans agree
- **WHEN** five later segments ask for the same 1.9 m move and the registrations bring the scans together
- **THEN** each of these segments gives one loop edge whose height is held

#### Scenario: A single large correction
- **WHEN** fewer than five later segments agree
- **THEN** no edge is added and the result equals the setting off

### Requirement: A measured section keeps its placement
The fine-time step SHALL leave a weak section as the odometry placed it when the floor pattern measured at least 80 % of its
weak windows.

#### Scenario: The floor was measured
- **WHEN** a weak section's windows had a clear floor match
- **THEN** the step logs it and moves no node of the section
