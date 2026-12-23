# Design

## Measured before the design (2026-12-22, saved results, no new runs)

`experiments/surface_pattern/sign/rematch.py`: every 1.2 s the scan of 0.8 s is laid on the surroundings of 2-6 s before
it, along the odometry's own path; the search goes 2 m to every side.

| | comparisons with enough points | clear | |
|---|---|---|---|
| forest, whole | 470 of 550 (search 0.8 m); 525 looks at 2 m | 3 | all at the sign, 48-53 cm at 2 m; the pole says 48 |
| Livox 4, whole | 288 of 305 | 0 | |
| recording 9, whole | 188 of 190 | 0 | one at the edge of the search, not used |

How far the best place stands above the next one: at the sign 2.0-2.4 times; the highest of a wrong place about 1.2 times
(Livox 4, recording 9). The limit is 1.5.

**What this does not show:** one real slip in one recording. In recording 9 the path slips by more than 30 cm in 93 of the
looks and the comparison sees none of them clearly: a passage that looks alike everywhere gives no place. There it stays
silent; it does not help. The limits below were read off these recordings.

## Decisions

### D1 What is compared
Points 1-14 m away and higher than 0.6 m under the sensor: trunks, bushes, signs, walls, ceiling. The ground is left out,
since it fits at every place. Thinned to 6 cm (before) and 10 cm (new). The fit is the share of new points with an old
one within 8 cm. Fewer than 200 new points: no answer.

### D2 When
A section without hold: at least 2 windows in a row with an information ratio under 0.02. The points of the last 4 s
before it are kept as they were placed. The windows are compared **from the section's second one on**, not only after it:
at the sign the hold stays under the limit after the turn too, because the path stands in the wrong place in the map. The
section ends with the move, with a held window for which the path stands right, or 3 s after hold is back. A section longer
than 10 s is left alone: the walker has moved on.

### D3 When it counts
All of: the fit is at least 15 points of a hundred better than where the path stands; at least 1.5 times the best fit at
any place more than 25 cm from it; not at the edge of the search (2 m); more than 12 cm; and **two windows in a row
agree within 10 cm**. Otherwise nothing happens. Level shift only: the heading is the gyro's, the height the ground's.

**The window's end is asked too** (added 2026-12-22 after the merge, tracker R76). When two windows agree, the second one's
second half alone is compared as well; it has to count and agree with the whole window within 10 cm, and the path moves by
what that half says. The scans often pull the path back by themselves as soon as they hold again: such a window is off at
its start and right at its end, and moved it would be off once more, the other way.

### D4 What is moved
The section's nodes by a share that grows evenly from 0 at its start to the whole shift at its end, the windows after it
by the whole shift. The carried speed keeps its value, but for the one window after the move its claim is widened to
shift / length of the section, since it was wrong by about that much. The pictures the patterns are matched against move
along. The solved windows keep their poses until the end of the odometry, since the window record replays from them; every
step that continues from a window asks for the moved end (`end_to_continue_from`; the code review of 2026-12-22 found that
the prediction did not).

### D5 The map
The ground points written during the section stay as they are at first. Whether they pull the path back is read from the
replay (G1); if they do, the section's windows are written into the map again.

**Read 2026-12-22, they stay as they are.** Slips planted at the forest's sign (one spot, one recording; distance from the
path without a slip about 8 s after the turn, repeatable to about 0.1 cm without a slip, to about 2 cm between cases):

| slip | as merged | with D3's end | with D3's end and the points written again |
|---|---|---|---|
| 25 / 30 / 35 / 40 cm lengthwise | 0.7 / **62** / 2.7 / 0.4 cm | 0.7 / 3.5 / 2.7 / 0.7 | 0.7 / 3.5 / 2.7 / 0.2 |
| 30 / 45 cm backwards | 1.7 / 5.4 | 1.5 / 5.4 | 2.7 / 5.4 |
| 30 / 40 / 50 cm sideways | 0.8 / 1.8 / 1.4 | the same | the same |
| 54 cm, the recording's own | 1.8 | 1.5 | 0.3 |

Writing the points again (a copy of the map from before the section) showed no clear gain for its code and memory and was
taken out again (the user's decision). Rows in `experiments/surface_pattern/place/slips/`.

### D6 Afterwards
A section whose place was found counts as measured for the loop closure, so the fine-time step leaves it alone. It has a
mark of its own (`place_found_again`), and a replay from a record sets it from its own moves. Where the replay would move
the path and the recorded run did not, or the other way round, before the windows it runs itself, it is refused and names
the window to start at: the saved path would have a step there.
Every answer is logged: the section, the fit before and after, the next best place, the shift, used or not and why.

## Alternatives not taken
- Less trust in the carried speed: fails (above).
- The comparison at every window: more time, and more chances for a wrong answer where nothing is lost.
- Leaving it to the loop closure: it needs a return after a longer walk; its fine-time step made the third copy.

## Gates (set before the C++)

- **G1 the sign** (forest, windows 300-345): the pole within 5 cm at every second; everything else above the ground fits
  best without a shift.
- **G2 no harm:** forest 30-82 s, Livox 4 whole and recording 9 whole: no move. The windows come out bit for bit.
- **G3 planted slips:** saved sections of the forest, Livox 3 and Livox 4, the later part moved by a known 0.2-1.5 m: of the
  answers that count none is wrong by more than 10 cm. How many are found is reported, without a limit.
- **G4 repeating things:** a made-up row of equal pillars 0.75 m apart: no answer counts.
- **G5 time:** under 1 % of the odometry.

**G3 passed** (2026-12-22, `tools/place_after_lost_hold.py planted`, rows in `experiments/surface_pattern/sign/planted/`;
Livox 3 left out by the user; the part before the known shift ends 1, 2 or 4 s earlier):

| | planted | found | wrong by more than 10 cm | off, median / largest |
|---|---|---|---|---|
| forest without 109-125 s | 100 | 90 | 0 | 1.3 / 6.3 cm |
| Livox 4 | 100 | 23 | 0 | 2.1 / 5.2 cm |

None wrong of 113 means at most about 3 in 100 (95 %). In Livox 4 most are not answered: another place fits nearly as well
(34), the best lies at the edge (21). The planted shifts are level, with the right heading and height; a real slip can have
a little of both. At the sign, with the section 113.8-115.8 s, the tool moves the path by 55 cm (the pole: 48).

**G1 and G2 in the C++** (2026-12-22, replays, `experiments/surface_pattern/place/`):

- **G1, all surfaces: met.** Moved by 54 cm at windows 310-317. The pole at 113 s and at 117-121 s within 4 cm (before: 48 cm
  apart). A replay begun at window 308 instead of 300 gives the same.
- **G1, floor version: missed by a little.** Moved by 70 cm at windows 310-319; the pole at 117 s is 8 cm off, from 118 s on
  within 3 cm (before: 55 cm). Not looked into: all surfaces replaced it the same day.
- **G2: met.** Livox 4 and recording 9 whole, the comparison over every window as recorded: no move. Forest 30-82 s: none.
- **G5:** not measured yet.

**What would show the idea wrong:** one counted answer in G2 or G3 that is wrong. Then it is not built in.
