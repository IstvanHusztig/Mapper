# Merge two clouds into one map

## Why

A hard passage is easier to record on its own, and two teams may each record a part of a cave. Today their results stay
two maps. The user wants to mark the same distinctive things (a rock, a piece of passage) in both and have dMapper join
the maps (the user, 2026-12-24); it is the feature before the presentation of 9 January 2027.

## What changes

- **Merging spots**: a right click in the cloud offers "Mark a merging spot...". It is placed with the crosshair as other
  spots are and stands in the places list. It has only a name and a position: no note, no passes, no points of its own
  (the user, 2026-12-25); the merge reads the recorded points within 1.5 m of it itself.
- **The View menu becomes "Point cloud"**, its items grouped: Colour by, Display, Surfaces, Tools. The last holds
  **"Merge cloud..."**, grey with the reason while fewer than two results are open.
- **The Merge dialog** stays open while tabs are switched: Cloud 1, Cloud 2, Pair 1, Pair 2 (spots of the
  same name in both clouds by themselves, else chosen from the marked merging spots), a line that says whether the spots' distances agree, and Merge.
- **The merge**: the two pairs give the start position; the points in the balls, then the surfaces both clouds share, give
  the exact one. Cloud 2 is moved as one rigid piece; neither map is bent.
- **A preview in a tab of its own**, each cloud and its trajectory in one colour, with what the fit found, Save and Discard.
- **Saved as a normal result**: it opens, is marked, exported and merged again as any other. The two originals stay as they
  are. Cloud 2's times are shifted to after cloud 1's.
- The trajectory is always coloured by what the windows' verdicts say; the choice "One colour" goes.

Not in this change: spreading the leftover error over clouds that meet in several places (roadmap M4); more than two
clouds at a time; finding the common place without marks.

## Impact

- New: `src/domain/cloud_merge` (start position, fit, what holds it), `src/infrastructure/merged_result` (the merged result),
  the dialog and the preview tab.
- Used: the fitting functions `cloud_registration` (change `loop-fit-far-from-origin`), spots, full density, the result reader.
- No processing result changes: nothing of the odometry or the loop closure is touched.
