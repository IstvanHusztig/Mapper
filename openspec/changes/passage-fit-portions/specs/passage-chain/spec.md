## MODIFIED Requirements

### Requirement: The chain from the repo reproduces the accepted result

On recording 9 the chain from the repo SHALL reproduce its accepted results within stated limits: by default (portions,
margin 20 s) the result accepted on 2026-12-05 (`chain\portions\gate_m20`), and with the whole walk asked for the
chain result accepted on 2026-12-02 (`chain\full_rec9`): the recess on both passes, the stairs, the walls between the
passes, and the report card.

#### Scenario: Recording 9, the default
- **WHEN** the chain from the repo runs on recording 9 without naming a fit
- **THEN** the recess edges, the stairs' differences, the walls' agreement and the report card are within the limits stated in the design against `chain\portions\gate_m20`

#### Scenario: Recording 9, the whole walk
- **WHEN** the chain from the repo runs on recording 9 with the whole walk asked for
- **THEN** the recess edges, the stairs' differences, the walls' agreement and the report card are within the limits stated in the design against `chain\full_rec9`
