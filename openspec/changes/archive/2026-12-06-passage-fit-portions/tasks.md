# Tasks

Every agent and every run needs the user's go that names it. Edits are made by the region agents in their standing
worktrees, on their own branches; the orchestrator merges after the step checks. Agents run no fit on a recording: the
runs of group 5 are the orchestrator's. Models: building on Opus medium; the stops marked "judgment" on Fable high, for
that step only. Groups 1 and 2 touch different files and can run side by side (at most two editing agents at once).

The interface both agents build to (design D1-D3, D6):
- `stretches.csv`, written by the stations into their `--out` folder: one row per blind stretch with its number, its
  first and last time, the direction the stations applied (x, y, at full precision), the number of weak windows and the
  name of its placement file. No stretch: the file with its header only.
- `revisit_fit.py fit --range T0 T1 --stations FOLDER --stretch N [N ...] --trajectory FOLDER`, with
  `--set end_handle_s=10`: one range; the direction and the stations' rows per stretch; the walk beyond the range moved
  rigidly with the handle; `trajectory` in `--out` is the whole walk, composed; `revisit_pieces.csv` beside it. With
  `end_handle_s=0` (the default) and without `--stretch` the fit is today's, bit for bit.
- `revisit_fit.py check --trajectory FOLDER --range A B --range C D --between --out FOLDER`: only pairs with one view
  in each range; `revisit_check.csv` gains the displacement of the later range against the earlier per direction
  (along the travel, sideways, vertical) with its sigma and number of pairs. Without `--between` as today.

## 1. The portions in the chain (verification agent)

- [x] 1.1 `passage_stations.py` writes `stretches.csv` (design D1). No placement changes.
      Verify: a test reads the file for a made-up capture with two stretches and for one with none; the direction in
      the file is the one the placement used, to the last digit; the placements and the trajectory of the existing
      stations tests are identical before and after.
- [x] 1.2 The chain's step `portions` behind `--portions` (design D1, D7, D8): stretches of the same place grouped (the
      share over path length), one range per portion, the margin (20 s, lengthened to 5 m of walk, at most 60 s, cut at
      the rests), ranges that share a time joined, two neighbours whose margins overlap cut in the middle of the sound
      walk between them or joined when it is under 20 s, the test "passes a place twice", the memory estimate;
      `portions.csv` and the log.
      Verify: `tests/test_passage_chain.py` on made-up stretches and walked lines:
      - one stretch walked out and back: its range is the stretch widened by 20 s, cut at the walk between the rests;
        to be fitted;
      - a slow walker (0.1 m/s beside the stretch): the margin is lengthened until 5 m are covered, and stops at 60 s;
      - one stretch walked once: listed "one pass: not fitted";
      - two stretches 80 s apart on the same line: one portion, one range that holds the 80 s between;
      - visits A, B, A, B: one portion, one range;
      - two places 80 s apart, each walked out and back: two portions with their full margins, in the order of the walk;
      - two places 30 s apart: two portions whose ranges meet 15 s into the sound walk between them;
      - two places 12 s apart: one portion;
      - a walker who stands for 60 s beside another passage: not grouped (the share is over path, not time);
      - no stretch: no portion, and the summary says nothing was fitted; no `stretches.csv`: the chain stops.
- [x] 1.3 `tools/trajectory_seams.py`: time windows on the stamps as they are (design D9), the largest 3-D distance
      inside given times and outside them, with the number of nodes compared. Its output without the new arguments is
      unchanged.
      Verify: a test on two made-up trajectories whose first stamp is not zero, with a planted difference inside and
      another outside a window.
- [x] 1.4 Docs: the `tools/README.md` sections of the four tools (the verification agent writes this file alone: the
      text for `revisit_fit.py` comes from the back-end agent's hand-back, added at task 3.1). The proposed text for
      the guide's analysis tools and for `checks/instruments.toml` goes in the hand-back (the orchestrator's files).
      Verify: `python tools/build_docs_index.py --check` holds after the orchestrator's part.

## 2. The fit of a portion (back-end agent)

- [x] 2.1 The direction and the stations' rows per stretch (design D2): `--stretch`; the direction per knot from
      `stretches.csv`, turned with the start where the start is turned against the stations' trajectory; in every use
      of the direction: `stations_of`, `prior_rows` (the steps, the walker's acceleration, the stations' rows, the
      gauge and its test on `along.t`), `stay_matrix` and `stay_along_sigma`, `step_sizes`, `step_ratio`, `jump_list`,
      the places where `Along` is rebuilt inside `fit`, `report_fit`. The stay along outside the placement's times
      takes the nearest row's sigma. Without `--stretch` as today.
      Verify: `tests/test_revisit_fit.py`:
      - without `--stretch`: every existing test's result is identical, bit for bit;
      - one range that covers the whole walk with the one stretch named: the result equals today's fit within 1e-6 m
        and 1e-6 deg on the made-up scene (the tolerance achieved is reported; if the fit's discrete choices make it
        larger, the hand-back says which choice and by how much);
      - one range that holds two made-up passages at right angles, each walked out and back, each with a planted error
        along: both are recovered within 3 cm, where one direction for the whole range leaves one of them;
      - the same portion from a start shifted as a whole by a whole number of voxels: the result is the first one's,
        shifted, within rounding (if the fit's grids do not allow that, the hand-back says which and what tolerance
        holds);
      - the same portion from a start turned as a whole by 30 deg about the vertical: the directions used are turned
        by 30 deg, and the planted error is recovered as before within 3 cm.
- [x] 2.2 The walk beyond the range (design D3): the handle's rigid motion (the mean rotation over `end_handle_s` and
      the shift that goes with it), the blend over the handle, at both ends; the whole trajectory written once;
      `revisit_pieces.csv` (the shift, the turn, the rotation's spread over the handle and its lever to the farthest
      node, the blend's largest rate against the start, the pose across each end in six components); the warnings; the
      saved state names its start, range and stretches, and `--resume` refuses another's.
      Verify: tests on made-up scenes:
      - for the walk before and after the range, every node's pose relative to the piece's first node equals the
        start's within 1e-9, and the pose across each end of the range equals the start's within 1e-9 (a reversed step
        or another axis fails the test);
      - the walk after the stretch starts 0.3 m off along the passage, on an out-and-back walk with relief at the
        start: the fit moves it back as a whole within 3 cm, and the report gives the motion;
      - a portion without relief (the featureless tube): the walk after it does not move along by more than the
        existing guard's 3 cm;
      - a correction with 0.3 deg of rotation changing from knot to knot about zero at the range's end: a node 100 m
        beyond moves by less than 5 cm, where today's carry with one node moves it by tens of centimetres; the report
        gives the lever and the warning is printed;
      - a correction that is one steady 0.5 deg about the vertical over the whole range: the written trajectory is the
        start turned as a whole within 1e-6 m, the walk beyond included;
      - a shift beyond the warning's size is warned about and still written;
      - a fit resumed at the finest level equals the same fit run through; a state resumed with another start, range
        or stretch list is refused with the reason.
- [x] 2.3 The check between two sides (design D6): `check --between`, only pairs with one view in each range; the
      displacement per direction with its sigma and number of pairs written to `revisit_check.csv`. Without the option
      the check's output is unchanged.
      Verify: tests on a made-up scene with two ranges on either side of a gap:
      - the later side planted 0.10 m off along: the displacement along reads 0.10 m within its sigma, the other two
        within theirs of zero;
      - a side 30 s long that passes its own start again: without `--between` its own pairs count as another visit,
        with it they do not;
      - no surface facing along the travel: along reads NOT MEASURED, the other two are given.
- [x] 2.4 The memory guard inside the fit (design D8): before the pair rows and before the normal matrix are
      allocated, their size from the pairs and unknowns found against the free memory; a stop with the numbers, nothing
      written; an override.
      Verify: a test with the free memory given as a small number: the fit stops before allocating, names the sizes
      and writes nothing; with the override it runs.
- [x] 2.5 Docs, in the hand-back only (the back-end agent edits no shared file): the text for `tools/README.md`
      (`revisit_fit.py`) and for `docs/regions/back-end.md` (the contract of a portion's fit, the design's recorded
      weaknesses).
      Verify: the hand-back holds both texts.

## 3. The chain fits the portions (verification agent, after groups 1 and 2 are merged)

- [x] 3.1 The fit per portion with the accepted schedule and its settings written out (design D2, D5, D7): the three
      stages per portion, the order of the walk, each from the last published trajectory, the stages published together
      or not at all; no second carry in the chain; the cloud and the measures from the last published trajectory; the
      speed read on the written trajectory (design D9); the stamps (the start's key, the range, the stretches, whether
      the portion before was published); `tools/README.md` with the back-end agent's text for `revisit_fit.py`.
      Verify: `tests/test_passage_chain.py` with the fake tools:
      - two portions: both fitted in the order of the walk, the second started from the first's trajectory, and the
        relative poses inside the first's range unchanged by the second;
      - the first portion's fit stops: its start stands, the second is fitted, the summary names the first and why;
      - a portion whose last stage stops after the first two finished: nothing of it is published;
      - a portion whose estimate exceeds the free memory is refused and named; `--force-memory` runs it;
      - a kept fit made for another list of portions, or from another start, stops the chain and names what to delete;
      - without `--portions` every existing test of the chain passes unchanged.
- [x] 3.2 The witness (design D6): per fitted portion, `revisit_fit.py check --between` on the walk up to 20 s outside
      the range on both sides, on the start and on the result; the outcome per direction and for the portion; a
      contradicted portion not published; the summary's section per portion (range, stretches, the pieces' motions and
      levers, the witness with its numbers per direction, time, peak memory, what the recording did not exercise).
      Verify: `tests/test_passage_chain.py` with the fake tools giving the check's rows:
      - along judged, every judged direction as good after as before: published, "supported";
      - a judged direction 5 cm and five sigmas further apart after: not published, the start stands, the summary gives
        the direction and both numbers;
      - 5 cm further apart but within three of its sigmas: not counted as worse;
      - across and height judged and fine, along not measured: published, "not judged along";
      - fewer pairs than the tool's `min_pairs` in every direction: published, "not judged along";
      - a witness range cut at the rest and at the next portion.
- [x] 3.3 Merge after `python tools/region_owners.py --diff` and `tools/step_checks.py` in the worktree.
      Verify: the step checks' last line on the main tree after the merge; the check register recorded (additions only).

## 4. The cost, and a sparse solve (back-end agent)

- [x] 4.1 The cost of one update measured (design D8) on recording 9's saved runs, nothing written into those folders:
      the coarsest level from the original start (level 1, its first update), the finest from a saved stage boundary
      and its recorded next update. Time per part of the update, peak memory and what holds it; the covariance at the
      end apart.
      Verify: the table in `experiments\passages\chain\portions\cost.md`; each update's result equals the saved run's
      recorded one (same state, same code).
- [x] 4.2 A sparse solve on the same normal matrix (design D8), behind `dense_max_unknowns`; above it the covariance at
      the end by solves for the blocks the report needs.
      Verify: a test: the dense and the sparse update agree within 1e-8 of the update's size on a made-up scene, and
      the report's sigmas agree within 1e-6 of their size; recording 9's update from 4.1 solved both ways, with both
      times and the factor's fill in `cost.md`; below the setting the fit's results are bit for bit today's.
- [x] 4.3 Stop, the numbers to the user (judgment). Verify: the user's decision is recorded here: the rule of design D8
      as proposed, another size, or dense only.
      **Decided 2026-12-05 (the user):** the rule of design D8 as proposed (dense up to `dense_max_unknowns` 12,000,
      sparse above); the memory guard counts the sparse factor's reservation above the size (follow-up on the branch).
      Numbers: `experiments\passages\chain\portions\cost.md`.

## 5. The gate on recording 9 (the orchestrator; each run on the user's go)

- [x] 5.1 The limits of design D10 and its table of earlier requirements confirmed by the user before the first run.
      Verify: the user's answer is recorded here with its date.
      2026-12-04, the user ("go by your suggestion"): the first version's limits, and the walk outside a portion as
      rigid pieces that may move. The design was revised three times the same day (the conclusion reviewer, Codex, the
      conclusion reviewer); the user on the revision after Codex: "i just want that design is robust and precise, in
      this sense you have my go". The table of D10 as it now stands needs the user's answer before the run.
      **2026-12-05, the user ("Yes confirm"):** D10's limits as they stand (the wall angle spread at most 1.5 deg
      included) and the table of earlier requirements confirmed.
- [x] 5.2 A reading before any fit (minutes, the orchestrator, on the user's go, after task 2.3 is merged): the witness
      of design D6 on the accepted result, `revisit_fit.py check --between` on `chain\gate_rec9` with the witness
      ranges of both margins, on the start and on the accepted trajectory.
      Verify: the four readings in `experiments\passages\chain\portions\gate.md`: per direction judged or not, and the
      numbers. If along is not judged with either margin, the user is told before the runs what the witness can then
      not show.
- [x] 5.3 The chain with `--portions` on recording 9 in a new work folder, the margin at 20 s, with the odometry and
      capture copied from `chain\gate_rec9`, the stations run again with `gate_rec9`'s faces cache (about 2 h, 10 GB
      free; nothing else running on the recording).
      Verify: the new stations' placement and trajectory are identical to `gate_rec9`'s; `summary.md`;
      `tools/passage_check_rec9.py` on the result; the gate table of design D10 filled in, in `gate.md`.
      Done 2026-12-05 (`portions\gate_m20`; odometry, capture and stations redone with today's dMapper, the user's
      choice): stations identical to `gate_rec9`'s; two limits missed: the yardstick 8 off (limit 6), the trajectory
      outside 50-76 s 0.353 m (limit 0.35); the table in `gate.md`.
- [x] 5.4 The same with the margin at 5 s (`portion_margin_min_m` 0, the handle 5 s; about 2 h).
      Verify: the second gate table in `gate.md`.
      Done 2026-12-05 (`portions\gate_m5`): stations identical; two limits missed: the yardstick 19 off (limit 6), the
      trajectory outside 50-76 s 0.407 m (limit 0.35); the table in `gate.md`.
- [x] 5.5 Stop, the numbers to the user, no verdict (judgment). Then the user's look at `four_places`,
      `stairs_sections`, `wall_shape`, `along_moments`, each beside `gate_rec9`'s.
      Verify: the user's decision is recorded here: accepted, a limit to be looked into, or not accepted.
      Decided 2026-12-05 (the user): the margin 20 s result accepted. The user's look: the stairs near 3 m a bit
      noisier, the rest ok. The two narrow misses (the trajectory 0.353 m against 0.35 m outside 50-76 s; the
      yardstick 8 off against 6) and the stairs near 3 m are recorded as weaknesses (design), not investigated.
      The margin 5 s result (19 off, 0.407 m) is not taken.
- [x] 5.6 The user's decision on the chain's default (portions or the whole walk). If portions: the delta spec gains
      the amended requirement of `passage-chain` ("The chain from the repo reproduces the accepted result"), and the
      chain's default and its tests follow.
      Verify: the decision recorded here; with a new default, the step checks hold.
      Decided 2026-12-05 (the user, on the orchestrator's recommendation): the chain's default becomes portions with
      the margin 20 s; the whole-walk fit stays as an option (`--whole-walk`), so the accepted result of 2026-12-02
      can still be reproduced. Delta spec amended (the passage-chain requirement, and "Without the option" now
      the whole-walk option). The default and its tests: the verification region's (it owns `tools/`), on its own go.
      Done 2026-12-05: merged 03612fe (c56043c: the default is portions, `--whole-walk` the old chain, `--portions` a
      no-op alias); register recorded c6cc1a5 (2 guarded tests changed, approved by the user; +2 cases); step checks on
      master ALL HOLD.

## 6. Close

- [x] 6.1 The knowledge file `docs/regions/back-end.md`, the guide's analysis tools and `checks/instruments.toml`
      written from the hand-backs; `docs/roadmap.md` (stage D done; stage A takes over the design's table of recorded
      weaknesses); `revisit-joint-fit` tasks 2.26-2.29 noted as replaced by this change, and its R25, D23 and R27 noted
      as the design's table of earlier requirements states. The witness (design D6) documented under that name in the
      guide: a term in Fundamentals (`#t-witness`) and its place in the passage chain (the user, 2026-12-05: "keep it
      by name, let's document it later").
      Verify: `python tools/build_docs_index.py --check` holds.
      Done 2026-12-05: back-end.md (experiment entry), instruments.toml (the witness), the guide (terms Portion and
      Witness, the passage_chain row), roadmap, revisit-joint-fit notes; the docs index check holds.
- [x] 6.2 The check register recorded from a clean tree (additions only); the step checks; the master reviewer on the
      push; archive.
      Verify: the register's diff lists only added cases; the reviewer's report has no open defect.
      **Done 2026-12-06:** register a666f39 (+8 cases; one assertion changed, the `voxels` column, approved by the
      user); the reviewer's R31, R32, R34 fixed (d865b0c, 2436996), R33 and R35 recorded weaknesses; step checks ALL
      HOLD on a666f39; pushed 91755de.
