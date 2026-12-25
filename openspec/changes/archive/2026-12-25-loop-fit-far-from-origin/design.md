## Context

`ndt_refine` solves for the pose's translation and Tait-Bryan angles about the world origin and adds
`1e-3 * trace / 6` to the diagonal. A turn about a place at the distance D needs a translation of D times the angle. The
trace grows with D², so the damping of that translation does too, and the turn is held back.

## Decisions

- **D1 Damp in the segment's own terms.** The normal equations are carried over to the move of the source's middle and the
  turn about it, damped there with the same factor, solved, and the step is carried back. Near the origin this is the old
  step. The stop test reads the same move and turn.
- **D2 Not the points moved to the origin.** That would also shift the cells of the fit, and the change could not be told
  apart from the shifted cells.
- **D3 The matrix handed on stays** the undamped one over the pose's parameters: the edges' weights are computed as before.
- **D4 Nothing else changes here.** What else the review found (no outcome returned, ties of the coarse search, the
  information ratio's cells, no distance gate) stays for P16.

## Risks

Edges change on every recording with loops away from the origin. Judged by the forest, Livox 3 and recording 9, before and
after, on the same odometry.
