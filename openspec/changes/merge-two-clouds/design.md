# Design

## D1 Start position from two pairs
Both maps stand upright (gravity), so the start is a heading and a shift: the heading from the line between the two spots,
the shift from their middle. A click that is 0.3 m off turns the start by about 1 degree over 20 m and by 8 degrees over
2 m; the search takes up to 12. Spots under 5 m apart: a warning. The two distances (cloud 1's spots, cloud 2's spots)
differing by more than 1 m: Merge asks to check the pairs, as they are probably swapped or not the same things.

**Which spots belong together** (the user, 2026-12-25). The user's first idea was a target on every spot: the other cloud's
name and its spot's name. The target is chosen in the dialog instead: written on a spot it goes wrong when a folder is
renamed, a spot deleted or a third cloud merged, and the check of the distances needs both pairs at once. What the idea did
better is kept by the names: spots of the same name (without regard to capitals and to spaces around it) become a pair,
also when they are named while the dialog is open; the rest is filled in the order of marking; a spot the user chose stays.

**A merging spot is only the base of a spot** (the user, 2026-12-25). What both kinds share is the place: name, position,
where the walk measured it, going to it, deleting it. What only a spot to look into has is a part of its own
(`SpotAnalysis`: the passes near it, how far around it their points are looked for, the passes' colours); its note, what
was seen, its points at full density, their export and what the run recorded there are offered only with it. A merging spot
is a spot without that part, in the window, in the report and in the saved file. The file's key `merging` stays, so a list
saved before reads the same, its passes and radius left out. The slider said "within 0.34 m of the spot", read as the
scanner's distance; it now says "Looks for points around the spot up to:".

**The crosshair at full density** (the user's look, 2026-12-25: it lay on no surface seen). The rule of per-term-probes D36
took its patch from the overview's grid, 1 mm at full density, so it judged the sensor's noise. The patch now never comes
from a spacing under 0.10 m and reaches at least 0.15 m.

## D2 The fit
1. The points of both balls of cloud 2 are fitted together onto cloud 1's (its balls taken 0.8 m larger, for the clicks'
   error): coarse search, then the fine alignment on 0.5 and 0.25 m cells. Both balls in one fit, so that their distance
   holds the heading.
2. The best four different placements the coarse search gives are each taken on by the same fine alignment over the
   surfaces both clouds share, at most 10 m around the spots; the one with the most common surface is kept (the balls
   alone failed for 3 of 13 pairs on one recording cut in two).
Positions are taken relative to the spots' middle before the fit, so the distance from a map's origin does not matter.

## D3 What the fit says about itself
Given in the preview, in words: how much of cloud 2's surroundings that cloud 1 has too (at most 10 m around the spots) lies on
cloud 1's surfaces before and after, the median distance there, how far the fit moved from the marked start, and whether the surfaces hold it in every direction (a smooth passage
does not hold it along). A direction not held is a warning and leaves the place to the marks; a fit with too little on
common surfaces is refused. The limits are set on one recording cut in two, where the answer is known, before the user's
scans are looked at.

**When the surfaces hold it** (the user's go, 2026-12-25). The first rule took the mean of the squared plane directions; the
noise of a direction, squared, looks like a hold, so 6 of 20 made-up smooth passages got no warning. Now the direction of
each shared plane is taken once from each cloud, whose noise is not the same and averages out in the product; what is left
of it (3 sigma) is taken off, and the rest gives how exactly the surfaces fix the place, in metres. Over 2 cm: the warning.
The outer metre of the shared surroundings is left out, where the cut itself looks like a wall. 400 smooth passages: 5.0 cm
at best; 300 round ones: 8.2 cm. Of 60 passages with only two small rocks 57 are fixed to 0.9 cm or better; 3 get the
warning, two without need, one rightly (its fit ended 1.2 m off). The 12 right fits of the recording cut in two: under 1 mm.

## D4 The merged result
A result folder like any other: cloud 1's chunk files copied; cloud 2's numbered on after them, with the times shifted;
`session_poses.mrp` with cloud 2's poses moved; the merged cloud written from both if both have it. Cloud 1 keeps its
coordinates. The window records are joined, cloud 2's windows numbered on, so verdicts and places work; the record is
marked as merged and cannot be replayed. `merge.json` holds the names of both results, their recordings' hashes, the spots,
the transform and D3's values; the log says the same. The marked places of both are taken over. A merged result can be
cloud 1 or cloud 2 of the next merge.
The gap in time is 60 s, so no window, pass or section reaches from one cloud into the other.

## D5 Tidying up first (no number changes)
The result folder's file names in one place (four files know them today); a tab's view that can hold two clouds, each with
its placement; the places' code apart from the window's; one rule for what waits during scan processing, which the merge
follows too: reading, fitting and saving wait and go on after it.

## D6 Known answers
**Spots marked in the opposite order** (the review and the user's go, 2026-12-25). Two spots are as far apart either way, so
the distances cannot tell, and new spots are named in the order of marking. The surfaces around cannot either: in a passage
the walls lie on each other after a half turn (a share of 0.68 to 0.90 with the wrong pairing, once called good). So both
pairings are fitted and the points at the spots themselves compared, on 5 cm cells: the pairing with 1.25 times the other's
share is taken, and the preview says so when it is not the one marked. Neither: the pairs stay as marked, with a warning; so
does a marked pairing whose fit fails while the other's holds on the walls alone (two different things marked): refused, as
before. Measured: the right pairing had at least 4.3 times the other's share for 11 pairs of a recording cut in two, at least
1.3 times in 59 of 60 made-up passages with rocks, 0.94 to 1.03 times without rocks.

Tests without a recording: a synthetic passage with two rocks, clicks up to 0.3 m off, at 0 and 300 m from the origin; a
smooth passage reported as not held along; swapped spots refused; two rocks that look alike. On data: one recording cut in
two with a shared part and moved by a known amount; then the user's two scans, judged by the user's eye.
