# Design

## D1 Start position from two pairs
Both maps stand upright (gravity), so the start is a heading and a shift: the heading from the line between the two spots,
the shift from their middle. A click that is 0.3 m off turns the start by about 1 degree over 20 m and by 8 degrees over
2 m; the search takes up to 12. Spots under 5 m apart: a warning. The two distances (cloud 1's spots, cloud 2's spots)
differing by more than 1 m: Merge asks to check the pairs, as they are probably swapped or not the same things.

## D2 The fit
1. The points of both balls of cloud 2 are fitted together onto cloud 1's (its balls taken 0.8 m larger, for the clicks'
   error): coarse search, then the fine alignment on 0.5 and 0.25 m cells. Both balls in one fit, so that their distance
   holds the heading.
2. The best four different placements the coarse search gives are each taken on by the same fine alignment over the
   surfaces both clouds share, at most 10 m around the spots; the one with the most common surface is kept (the balls
   alone failed for 3 of 13 pairs on one recording cut in two).
Positions are taken relative to the spots' middle before the fit, so the distance from a map's origin does not matter.

## D3 What the fit says about itself
Given in the preview, in words: how much of cloud 2's balls lies on cloud 1's surfaces before and after, the median distance
there, how far the fit moved from the marked start, and whether the surfaces hold it in every direction (a smooth passage
does not hold it along). A direction not held is a warning and leaves the place to the marks; a fit with too little on
common surfaces is refused. The limits are set on one recording cut in two, where the answer is known, before the user's
scans are looked at.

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
Tests without a recording: a synthetic passage with two rocks, clicks up to 0.3 m off, at 0 and 300 m from the origin; a
smooth passage reported as not held along; swapped spots refused; two rocks that look alike. On data: one recording cut in
two with a shared part and moved by a known amount; then the user's two scans, judged by the user's eye.
