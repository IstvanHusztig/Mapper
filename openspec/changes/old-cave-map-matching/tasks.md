# Tasks

Python only; no C++ code, setting or baseline changes. A **Stop** waits for the user.

## 1. Reading and scoring

- [ ] 1.1 Read the SVG: wall drawings as points along their strokes, curves included, metadata, straight lines; refuse a
      file without the `map` group. Verify with a test that writes an SVG with `cavemap2svg.py` and finds the drawn walls
      within 1 px.
- [ ] 1.2 Read the measured walls (D1) and write the format into `tools/README.md`; verify with a test of a good file and
      three faulty ones (no points, not a number, one point per line), each refused with a message.
- [ ] 1.3 `score` (D2, D3) with text and JSON; verify with tests: the true placement scores highest among 200 disturbed
      ones, a map scaled down to a tenth does not win, and nothing is written.

## 2. Finding the placement

- [ ] 2.1 `refine` from a start; verify with a test that starts 5 %, 5 degrees and 1 m off reach the known placement
      within the spec's limits.
- [ ] 2.2 `search` (D4) with the scale from a named straight line, north and the drawing as options; verify with tests of
      the spec's scenarios: known placement, a wrong passage, half the cave, several drawings; about a minute at most.
- [ ] 2.3 Measure the verdict's limits (D6, D7) on 50 made-up caves with drawing errors, missing parts and inner lines,
      and on 50 pairs of different caves; deliver the table of right, ambiguous and wrong answers per limit.
- [ ] 2.4 **Stop: the table to the user**, who decides the matching distance and the limits; record them in D6.
- [ ] 2.5 The verdict with those limits, and the comparison with the drawn scale; verify with tests of the scenarios "two
      places fit alike", "another cave" and "a paper copy that changed size".

## 3. Result files

- [ ] 3.1 The placed SVG with its metadata; verify with a test that a reader using only that file gets the walls in
      metres, and that the source file is unchanged byte for byte.
- [ ] 3.2 `overlay`: the measured walls, the matching old walls and those that do not match in three colours, with a
      scale bar; verify by looking at the picture of one made-up cave.
- [ ] 3.3 `tools/README.md`: the four steps with an example an agent can follow; verify by having an agent match a
      made-up cave from that text alone.

## 4. The first real cave

- [ ] 4.1 With the user: which cave has both an old map and a recording, and which measured walls are used (needs the
      later decision on cutting the scan). Verify: the two files named here.
- [ ] 4.2 Match it with the limits of 2.4 unchanged; deliver the numbers and the overlay.
- [ ] 4.3 **Stop: the user looks at the overlay** and decides whether the match is right.
