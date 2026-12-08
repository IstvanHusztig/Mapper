# Spec Delta

## MODIFIED Requirements

### Requirement: A portion's result is published or the trajectory does not change

For each portion the stage SHALL end with one of `published`, `not fitted` (one pass, or its loop edges were used),
`refused` (more unknowns than `passage_fit_max_unknowns`), `stopped` (the fit's own stop, memory that could not be
allocated, or points of the portion or of its witness that could not be read) or `contradicted` (a judged direction
of the witness worse by the Python rule). A portion stopped before its fit ran (unreadable points, memory outside the
fit) SHALL leave none of its tables; a fit that stops by its own rule SHALL keep its knots and updates tables, and
never a pieces table.

The stations' placement SHALL be written to the windows only for the blind stretches of portions that are to be
fitted, once the stations have placed them, whatever those portions' outcomes afterwards; the stretches of a portion
that is `not fitted` SHALL stay as the loop closure left them. With no portion to be fitted the stage SHALL write
nothing and the loop closure's trajectory SHALL stand. Beyond that only `published` SHALL change the windows' poses:
the fitted range and the walk carried beyond it. A later portion SHALL start from the trajectory the one before left.

A portion that the stage's list would fit but whose blind stretches do not all lie in a range the loop closure
protected (its loop edges were used) SHALL be `not fitted`, with that reason. A recording without a blind stretch, or
stations that fail, SHALL leave the loop closure's trajectory, with one line saying so. An error inside the stage
SHALL leave the loop closure's trajectory and the run SHALL go on to the saving, with the error in the log and in the
results file; with `passage_fit_strict` on the CLI SHALL exit 1 instead.

#### Scenario: No blind stretch
- **WHEN** a walk whose every window is held by the scans is processed with the stage on
- **THEN** the log says that there is no blind stretch and nothing is fitted, and the saved trajectory is bit for bit
  the loop closure's

#### Scenario: A stretch walked once
- **WHEN** a walk passes its only blind stretch once
- **THEN** the portion is listed `not fitted` with the reason, and the saved trajectory is bit for bit the loop
  closure's

#### Scenario: A walk with both kinds
- **WHEN** a walk has one portion that passes its place twice and one that passes its place once
- **THEN** the first is fitted from a trajectory in which only its own stretches are placed by the stations, and the
  second's range differs from the loop closure's trajectory only by the rigid carry of the walk around it

#### Scenario: A portion whose loop edges were used
- **WHEN** the loop closure protected no range and the stage's list finds a portion that passes its place twice
- **THEN** the portion is `not fitted`, the reason says that its loop edges were used, and nothing is written for it

#### Scenario: A contradicted witness
- **WHEN** a made-up fit leaves a judged direction of the witness 5 cm and five sigmas further apart
- **THEN** the portion is `contradicted`, its numbers are in the report, and the poses are the stations'

#### Scenario: The first portion stops
- **WHEN** the first of two portions stops by the fit's rule
- **THEN** the second is fitted from the unchanged trajectory, and the report names the first with its reason

#### Scenario: A later portion's points cannot be read
- **WHEN** the first of two portions is published and the second's points cannot be read
- **THEN** the second is `stopped` with the reason, the saved trajectory keeps the first portion's fit, and only the
  first portion's tables are in the report

#### Scenario: The report fails after a portion was published
- **WHEN** a portion is published and the report cannot take its knots table
- **THEN** the portion is `stopped`, its poses are undone, and no pieces table of it is in the report

#### Scenario: Too large
- **WHEN** a portion has more unknowns than `passage_fit_max_unknowns`
- **THEN** it is `refused` before any fit, with its size and the limit in the report
