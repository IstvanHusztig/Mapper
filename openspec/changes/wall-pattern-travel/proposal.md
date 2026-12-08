# Proposal

## Why

In a passage whose shape is uniform at the scale dMapper's map sees (cells of 0.15 m), the travel along it comes from
the accelerometer alone. The user's idea (2026-12-08): the walls still carry a fine pattern, because cracks, joints,
edges and fittings displace the measured points by millimetres to centimetres, and that pattern fixes the position
along the passage. The repo already proves the idea as a check: the "along yardstick" of
`tools/passage_check_rec9.py` reads each return's relief against its own moment's wall level (cells of 2 x 3 cm, a
relief of 2 cm and more), and matches every 2 s of the walk against the rest of the recording by correlation. On
recording 9, a painted corridor, it places 164 of 231 moments within 4 cm and finds 5 that the passage fit left 0.5
to 0.9 m off. But it is used only to judge a result, it compares with returns recorded later as well as earlier, it
is tied to one straight corridor, and it has never been asked how fine a pattern it can use. So nothing in dMapper's
solution uses the pattern, and a stretch walked once gets no help at all.

## What Changes

A measuring change, in Python, with no change to dMapper's processing. It answers three questions on the recordings
we have, and decides what is built afterwards.

- **Earlier returns only.** The yardstick gains a mode in which a moment is matched only against returns recorded
  before it (all of them, or the last seconds). That is what an odometry term would have to work with, and what a
  stretch walked once offers. Measured on recording 9 on the result and on the trajectory before the passage fit.
- **How fine a pattern counts.** The relief threshold and the cell size become options, and a second way of matching
  is added for sparse patterns: distinctive spots (a crack's crossing, an edge's end) vote for the shift that brings
  them together. Measured: how many of today's unjudged moments (62 of 231) gain a place, and at what false rate.
- **The controls Codex asked for** in its review of the brightness idea: a picture of the point density alone, values
  shuffled within the same viewing conditions, and planted shifts of several sizes and both signs.
- **The LiDAR's reflectivity as a second picture** in the same cells, matched by the same code, so shape and
  brightness are compared like for like.
- **A report of what the pattern would correct:** per moment the measured offset along the passage, beside what the
  passage fit left, and the share of the blind stretch each mode covers.

Then a stop: the numbers to the user, and the decision which route, if any, becomes a change in dMapper: the pattern
in the odometry (helps a stretch walked once), ties in the passage fit (the moments it leaves off), or neither.

Not in this change: any C++; a wall frame for passages that bend (the yardstick stays on recording 9's straight axis;
a general frame is part of the route that follows); a test on rock, which needs a recording the user makes (a cracked
or veined wall: standing still at 1.5 m and 3 m, then two walks past it).

## Capabilities

### New Capabilities

- `wall-pattern-yardstick`: the along yardstick as a measuring instrument of its own: what it reads, its modes
  (against the rest, against earlier returns), its matching (correlation, voting of spots), its channels (relief,
  reflectivity), its controls, and what it must say when a wall carries no pattern.

### Modified Capabilities

None. (`passage-portions` names the yardstick as one of recording 9's gate measures; that use and its limits do not
change.)

## Impact

- **Code:** `tools/passage_check_rec9.py` (verification region: the yardstick's options and modes; its present
  defaults and output unchanged), `tests/test_passage_check_rec9.py` (additions), `tools/README.md`,
  `checks/instruments.toml` (the instrument's entry). No file under `src/`.
- **Results:** none. Recording 9's gate measures with the default options stay as they are, number for number.
- **Data:** recording 9 only (`experiments\passages\stage_runs\rec9`, the accepted `chain\gate_rec9`, and a cloud
  placed with the trajectory before the passage fit, made with the existing tools from the cache).
- **Roadmap:** a new step beside P2b; about one to two days with its runs (minutes each, offline).
