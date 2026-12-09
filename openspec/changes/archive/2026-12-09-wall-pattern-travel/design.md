# Design

## Context

See `proposal.md`. The facts the design rests on:

1. **The yardstick as it is** (`tools/passage_check_rec9.py`, `along-moments`; tests `Moments.*` in
   `tests/test_passage_check_rec9.py`). Per return within 2.5 m of the walked line: its relief against the wall level
   of its own 2 s of the walk (the level per 25 x 30 cm bin is the mode of the returns' distance in 1 cm steps), so a
   moment placed wrongly along carries its relief with it. Cells of 2 cm along x 3 cm across on four surfaces; per
   cell the share of returns standing out by 2 cm and more minus the share lying in, high-passed over 0.4 m. A moment
   of 2 s is matched against all returns at least 8 s away, over shifts of +-1.5 m, by normalized correlation; it is
   judged when at least 8 cells carry relief on both sides, the correlation is at least 0.2 (0.35 to say "agrees")
   and no rival shift more than 0.10 m away reaches 0.6 of it. Resolution 4 cm.
2. **What it reads on recording 9** (2026-12-08, `experiments\passages\stage_runs\rec9_check\along_moments.out`):
   dMapper's result: of 231 moments 164 agree within 4 cm, 5 are off (0.5 to 0.94 m, at 50-52 s and 132-138 s), 62
   unjudged (no shift matches 30, weak match at zero 14, ambiguous 11, too little relief 7). The accepted Python
   result: 157 / 4 / 70. So a painted corridor carries enough fine relief to place about 70 % of its moments.
3. **Codex's review of the brightness idea** (`experiments\passages\codex_reflectivity_answer.md`): averaged over 10
   cm cells the reflectivity gave no usable match on one wall (best match 0.7-0.9 m off, broad); the number of
   returns per cell alone correlates 0.52 between the passes; the reflectivity value reaches dMapper's points
   unchanged; controls and a pass criterion are proposed there. A published system on the same sensor family
   (COIN-BIEVR) uses a brightness map with gradients inside the odometry.
4. **What dMapper's solution uses today:** the odometry's NDT cells of 0.15 m (a flat piece each), the passage fit's
   surface patches between passes (its repeatability along inside the blind stretch about 0.4 m), the stations'
   faces across the passage. None reads relief at centimetres, and none helps a stretch walked once.

## Goals / Non-Goals

**Goals:**
- Know, on recorded data, how much of a blind stretch the fine pattern can place from earlier returns alone, how fine
  a pattern counts, and whether the reading is the wall's and not the scanner's.
- Reuse the yardstick: its code, its tests, its known behaviour. Its default stays the gate's measure, unchanged.
- End with a decision the numbers carry: which route becomes a change in dMapper, or none.

**Non-Goals:**
- Any term in dMapper (the odometry, the passage fit, the stations). The next change, if the numbers hold.
- A wall frame for a passage that bends. The yardstick stays on recording 9's straight axis here.
- Rock. Recording 9 is plaster with door frames and fittings; the cave question needs the user's test recording.

## Decisions

### D1. The reference is an option: the rest, all earlier, the last seconds

`--reference rest` (default, as today: every return at least 8 s from the moment), `earlier` (every return at least
`--gap` seconds before the moment's start), `recent` (returns between `--gap` and `--window` seconds before it;
defaults 0 and 8). The moment's own returns never enter. *Why three:* "rest" is the check we have; "earlier" is what
a correction after the odometry could use on the first pass and in full on the way back; "recent" is what an
odometry term has: the wall it is about to pass, seen in the seconds before.

### D2. Two ways to ask the earlier-only question

- **Planted steps on a good map** (the accepted cloud and dMapper's result): for every 2 s T of the blind stretch,
  all returns from T on are slid by a step (0.05, 0.2, 0.4 m, both signs), as a slip of the odometry at T would do;
  the first moments after T are read against earlier returns. Counted: the steps whose reading equals the planted
  step within 4 cm, the steps read wrongly, the steps unjudged. This is the share of the stretch where a slip would
  be caught at once, and it needs no truth beyond the map being locally right.
- **The chain on the trajectory before the passage fit:** the cloud placed with the loop closure's trajectory (one
  `--from-snapshot` run with the stage off), read in the `recent` mode; the readings summed along the walk, against
  the travel the accepted result has. This is what the pattern alone would have made of the walk whose odometry ends
  17 m off. Indicative, because the accepted result is itself only repeatable to about 0.4 m along.

### D3. How fine a pattern: options, and a second matching

- `--soft` (the relief that counts: 0.02 today; tried 0.01 and 0.005), `--cell` (2 x 3 cm today; tried 1 x 1.5 and
  4 x 6), `--moment` (2 s; tried 1 and 4). A second picture type holds the cell's mean relief instead of the share
  standing out, for relief below the single return's noise.
- **Voting of spots** (`--match votes`): spots are the cells whose value stands out from their neighbourhood on
  their surface; each pair of a moment's spot and a reference spot of like sign, surface and height (within a cell)
  votes for its shift; the reading is the shift with the most votes, judged by the same rule against a rival
  (0.6) and a least number of votes. *Why not a graph match:* both pictures lie on the same surfaces in the same
  frame, so one number is unknown; votes for that number are a constellation match reduced to what is unknown here.

### D4. Reflectivity through the same code

`--channel reflectivity`: the cell's mean of the normalized value of the reliable returns (`mark` 0; the clouds'
extra fields), each surface's variation slower than 0.4 m along removed, matched like the mean-relief picture. Only
dMapper's own result has the fields; the accepted Python cloud is read through the row-by-row correspondence Codex
verified (same times, same raw values).

### D5. Controls (from Codex's review, section 2)

`--control density` (the picture is the number of returns per cell), `--control shuffle` (values exchanged among
returns of the same surface, height band, range band and incidence band; places kept), `--plant T0 T1 D` (as today)
and `--plant-steps` (D2). Each control's table is written beside the real one with the same moments. A reading that
the density control reproduces is the scanner's pattern.

### D6. The decision's criteria, proposed here and fixed by the user before any run

**Fixed by the user, 2026-12-09:** the bars below as proposed.

| Question | Measure | Proposed bar |
|---|---|---|
| Is the reading the wall's? | density and shuffle controls on the gate's default | at most 5 % of the moments the real reading judges are judged by a control with the same reading |
| Does it follow a planted slide? | slides of 0.05, 0.2, 0.4 m, both signs, on judged moments | the reading changes by the planted amount within 4 cm in at least 95 % |
| Earlier returns only: would a slip be caught? | D2's planted steps over the blind stretch (dMapper's result) | read right in at least 50 % of the steps, read wrong in at most 2 % |
| Does a finer pattern add coverage? | unjudged moments of the default that a finer option or the voting judges, with their readings near zero on the accepted map | reported; counts as a gain only if the planted-slide bar holds for the new moments too |
| Does reflectivity add anything? | the same tables for the reflectivity channel | reported; a gain only on moments the relief leaves unjudged |

A route into dMapper is proposed only if the first three bars hold. The earlier-only bar decides between the
odometry route (it holds in the `recent` mode) and ties in the passage fit (it holds only with the other pass).

## Risks / Trade-offs

- [The yardstick agrees with the map because the passage fit already aligned the passes' surfaces] → its relief is
  read against each moment's own level, so a slid moment carries its relief along (the existing tests plant slides
  and read them); D2's planted steps do not depend on the map's absolute placement.
- [A pattern of the scanner's sampling is read as the wall's] → D5's density and shuffle controls, beside every
  table.
- [Options tuned until recording 9 looks good] → D6 is fixed before any run; every option tried is reported, also
  the ones that lose.
- [One corridor is no evidence for rock] → said in the result; the cave question waits for the user's test
  recording and the first cave scan.
- [The gate's measure drifts with the new code] → the default's table on recording 9 must equal today's row for row
  (task 2.6), and the existing tests stay as they are.

## Open Questions

None that changes the tasks. After the numbers: which route, and whether the yardstick gets a wall frame for
passages that bend.
