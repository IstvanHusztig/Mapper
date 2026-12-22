# Design

## Context

- `tools/cavemap2svg.py` writes the walls as strokes in image pixels, y down, in `walls-1`, `walls-2` ... inside one
  group `map`. The lines inside a passage (steps, boulders, hatching) are in the same group as its walls.
- `tools/plan_fit.py` already lays the walls of recording 44 on a building plan by rotation and shift, with the plan's
  scale fixed and a start given. It is tied to that building, but its cost (distance to the nearest drawn line) carries
  over.
- The example: the Látó-hegyi-barlang's plan and profile. Its 5 m bar is 71.8 px, about 7 cm per pixel, so a drawn line
  2 px wide is about 14 cm. No scan of this cave exists in the project's data yet, so the first checks use made-up walls.

## Goals / Non-Goals

**Goals:** a placement that a wrong part of the old map does not pull away; a clear "no"; steps small enough for an agent.

**Non-Goals:** how the scan is cut (the measured walls are an input file); fitting parts of the map separately; dMapper's
window; speed beyond about a minute per search.

## Decisions

**D1. The measured walls come as a file of lines in metres** (CSV: line number, x, y). Any later way of cutting the scan
can write it, so this change does not wait for that decision and does not prejudge it. Alternative: read the cloud here;
rejected, it would decide the cut.

**D2. Both maps are compared as points along their walls**, one every 5 cm of the measured map's metres, so a long wall
counts by its length and not by how many strokes it has. Points in the drawing are respaced when the scale changes.

**D3. The score is a share, not a mean distance.** Each old wall point counts by a smooth weight that is 1 on a measured
wall and 0 from the matching distance on. A mean distance would be pulled by passages that only one map has, and shrinks
by itself when the map is scaled down. Against the second danger the score takes both directions: old to measured and
measured to old, inside the area both cover.

**D4. Search coarse to fine.** Scale over a range (from the bar +-15 % when it is given, else a factor of 4 either way
about the ratio of the drawings' sizes), rotation over the full turn (or about north when given), shift by correlating
the two wall pictures; the best 20 clearly different ones are then improved by robust least squares. Alternatives: ICP
from one start (falls into the nearest wrong passage); matching corners or junctions (an old drawing has few that are
reliable).

**D5. The agent steers, the tool measures.** `score`, `refine`, `search`, `overlay`. The agent reads the sheet (which
drawing, the bar's length, north) and looks at the overlay; it does not set the verdict, which follows from fixed limits.

**D6. The verdict's limits** are set before any real map is matched and then kept: proposed matching distance 0.3 m,
`matched` from 60 % of the old wall length inside the common area, `ambiguous` when another placement (more than 1 m, 5
degrees or 5 % away) reaches 90 % of the best score. These numbers are a proposal, not a measurement: task 2.3 measures
them on made-up maps, and the user decides them at the stop.

**D7. The lines inside a passage** take part with their full weight at first. If task 2.3 shows that they mislead, only
strokes that can be the outer wall are used; measured first, because telling them apart can itself go wrong.

## Risks / Trade-offs

- [A long, straight cave fits at many places] -> `ambiguous` with both placements; the agent names a point that belongs
  together in both maps.
- [The old map is distorted as a whole: survey errors grow along the cave] -> a single placement matches only part of
  it; that is reported, and is a finding about the old map, not a failure.
- [A profile may be drawn unrolled along the passage] -> it matches only measured walls made the same way; the tool
  cannot tell, so the user names the kind of drawing.
- [Low image resolution] -> the summary states the size of a pixel in metres; a better scan is the remedy.
- [Limits tuned to one cave] -> they are fixed on made-up maps first; one real cave confirms, a second one is needed
  before they are called general.
