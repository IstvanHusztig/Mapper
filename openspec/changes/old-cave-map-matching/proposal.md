# Proposal

## Why

Many caves have an old drawn map, and the user wants to compare it with the map dMapper makes of the same cave. An old
map has no usable coordinates: its scale is a drawn bar (or missing), its north is an arrow, its sheet was scanned at
any size. `tools/cavemap2svg.py` turns the scan into a clean SVG with the walls apart from the lettering, in image
pixels. What is missing is the step that puts this SVG at the size and place where its walls lie on the measured ones.

## What Changes

- A **matching tool** in `tools/`: it takes the SVG's walls and the measured walls (lines in metres), and finds the one
  scale, rotation and shift that lays most of the old walls on the measured ones. One scale for both directions, never a
  stretch or a bend: a place where the old map is wrong must stay visible as a difference.
- **Steps an agent can run**: score a given placement, improve one from a rough start, search without a start, and draw
  the overlay. Each prints its numbers as text and JSON, so the agent can try, look and try again.
- **An honest answer**: the share of old wall length that matches, the distances, which walls do not match, how far the
  scale is from the one the drawn scale bar gives, and whether a clearly different placement fits about as well. "Not
  matched" is a normal result.
- **The placement stored**: a copy of the SVG with the transform on its `map` group and the metres per unit in its
  metadata; the source SVG is never changed.

Not in this change: how the scan is cut into a plan, profile or cross-section (a later step; here the measured walls are
an input), the import into dMapper's window, correcting the old map, and any change to C++ code or to a result.

## Capabilities

### New Capabilities
- `old-cave-map-matching`: placing an old cave map's walls on measured walls by one scale, rotation and shift, and
  saying how well and how surely they match.

### Modified Capabilities

None.

## Impact

- New: `tools/match_cave_map.py`, `tests/test_match_cave_map.py`, a section in `tools/README.md`.
- Reads the SVG of `tools/cavemap2svg.py` (roadmap C1); its groups and metadata become a contract between the two.
- numpy and scipy only, both already used by the tools; pymupdf for the overlay picture, as in `plan_fit.py`.
- No C++ code, setting, baseline or result changes.
- Roadmap: step C2.
