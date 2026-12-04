# Tasks

Every agent and every run needs the user's go that names it. Edits are made by the region agents in their standing
worktrees, on their own branches; the orchestrator merges after the step checks. Agents run no fit on a recording: the
runs of group 5 are the orchestrator's. Models: building on Opus medium; the stops marked "judgment" on Fable high, for
that step only. Groups 1 and 2 touch different files and can run side by side (at most two editing agents at once).

The interface both agents build to (design D1-D3):
- `stretches.csv`, written by the stations into their `--out` folder: one row per blind stretch with its number, its
  first and last time, the direction the stations applied (x, y, at full precision), the number of weak windows and the
  name of its placement file. No stretch: the file with its header only.
- `revisit_fit.py fit --range T0 T1 --stations FOLDER --stretch N [N ...] --trajectory FOLDER`, with
  `--set end_handle_s=10 --set end_blend_s=2`: one range; the direction and the stations' rows per stretch; the walk
  beyond the range moved by a shift; `trajectory` in `--out` is the whole walk, composed; `revisit_pieces.csv` beside
  it. With `end_handle_s=0` (the default) and without `--stretch` the fit is today's, bit for bit.
- The witness uses the existing `revisit_fit.py check --trajectory FOLDER --range A B --range C D --out FOLDER`.

## 1. The portions in the chain (verification agent)

- [ ] 1.1 `passage_stations.py` writes `stretches.csv` (design D1). No placement changes.
      Verify: a test reads the file for a made-up capture with two stretches and for one with none; the direction in
      the file is the one the placement used, to the last digit; the placements and the trajectory of the existing
      stations tests are identical before and after.
- [ ] 1.2 The chain's step `portions` behind `--portions` (design D1, D7, D8): stretches of the same place grouped (the
      share over path length), one range per portion with the margin, ranges that overlap, touch or leave under 10 s
      joined, the test "passes a place twice", the memory estimate; `portions.csv` and the log.
      Verify: `tests/test_passage_chain.py` on made-up stretches and walked lines:
      - one stretch walked out and back: its range is the stretch widened by 20 s, cut at the walk between the rests;
        to be fitted;
      - one stretch walked once: listed "one pass: not fitted";
      - two stretches 80 s apart on the same line: one portion, one range that holds the 80 s between;
      - visits A, B, A, B: one portion, one range;
      - two stretches 80 s apart on lines 10 m apart, each walked out and back: two portions, in the order of the walk;
      - a walker who stands for 60 s beside another passage: not grouped (the share is over path, not time);
      - no stretch: no portion, and the summary says nothing was fitted; no `stretches.csv`: the chain stops.
- [ ] 1.3 `tools/trajectory_seams.py`: time windows on the stamps as they are (design D9), the largest 3-D distance
      inside given times and outside them, with the number of nodes compared. Its output without the new arguments is
      unchanged.
      Verify: a test on two made-up trajectories whose first stamp is not zero, with a planted difference inside and
      another outside a window.
- [ ] 1.4 Docs: the `tools/README.md` sections of the three tools. The proposed text for the guide's analysis tools and
      for `checks/instruments.toml` goes in the hand-back (the orchestrator's files).
      Verify: `python tools/build_docs_index.py --check` holds after the orchestrator's part.

## 2. The fit of a portion (back-end agent)

- [ ] 2.1 The direction and the stations' rows per stretch (design D2): `--stretch`, the direction per knot from
      `stretches.csv` in every use of the direction (the steps, the walker's acceleration, the stations' rows, the
      gauge, the stay, the step limits, the jump list), `--trajectory` as the start; the stay along outside the
      placement's times takes the nearest row's sigma. Without `--stretch` as today.
      Verify: `tests/test_revisit_fit.py`:
      - without `--stretch`: every existing test's result is identical, bit for bit;
      - one range that covers the whole walk with the one stretch named: the result equals today's fit within 1e-6 m
        and 1e-6 deg on the made-up scene (the tolerance achieved is reported);
      - one range that holds two made-up passages at right angles, each walked out and back, each with a planted error
        along: both are recovered within 3 cm, where one direction for the whole range leaves one of them;
      - the same portion from a start shifted as a whole by a whole number of voxels: the result is the first one's,
        shifted, within rounding (if the fit's grids do not allow that, the hand-back says which and what tolerance
        holds).
- [ ] 2.2 The walk beyond the range (design D3): the shift from the mean over `end_handle_s`, no turn, the blend over
      `end_blend_s`, at both ends; the whole trajectory written once; `revisit_pieces.csv` (the shift, the turn not
      carried with its spread and what it would move, the pose across each end in six components, the blend's largest
      change); the warnings; the saved state names its start, range and stretches, and `--resume` refuses another's.
      Verify: tests on made-up scenes:
      - for the walk before and after the range, every node's pose relative to the piece's first node equals the
        start's within 1e-9, every attitude there equals the start's exactly, and the pose across each end of the range
        equals the start's within 1e-9 (a reversed step or another axis fails the test);
      - the walk after the stretch starts 0.3 m off along the passage, on an out-and-back walk with relief at the
        start: the fit moves it back as a whole within 3 cm, and the report gives the shift;
      - a portion without relief (the featureless tube): the walk after it does not move along by more than the
        existing guard's 3 cm;
      - a correction with 0.3 deg of rotation changing from knot to knot at the range's end: a node 100 m beyond moves
        by the shift within 1 cm, where today's carry moves it by tens of centimetres;
      - a correction with a steady 0.5 deg about the vertical over the handle: the walk beyond is not turned, the
        report gives the turn and its lever, and the warning is printed;
      - a shift beyond the warning's size is warned about and still written;
      - a fit resumed at the finest level equals the same fit run through; a state resumed with another start, range
        or stretch list is refused with the reason.
- [ ] 2.3 The memory guard inside the fit (design D8): before the pair rows and before the normal matrix are
      allocated, their size from the pairs and unknowns found against the free memory; a stop with the numbers, nothing
      written; an override.
      Verify: a test with the free memory given as a small number: the fit stops before allocating, names the sizes
      and writes nothing; with the override it runs.
- [ ] 2.4 Docs: `tools/README.md` (`revisit_fit.py`), and the proposed text for `docs/regions/back-end.md` (the
      contract of a portion's fit, the design's recorded weaknesses) in the hand-back.
      Verify: `python tools/build_docs_index.py --check` holds after the orchestrator's part.

## 3. The chain fits the portions (verification agent, after groups 1 and 2 are merged)

- [ ] 3.1 The fit per portion with the accepted schedule and its settings written out (design D2, D5, D7): the three
      stages per portion, the order of the walk, each from the last published trajectory, the stages published together
      or not at all; no second carry in the chain; the cloud and the measures from the last published trajectory; the
      speed read on the written trajectory (design D9); the stamps (the start's key, the range, the stretches, whether
      the portion before was published).
      Verify: `tests/test_passage_chain.py` with the fake tools:
      - two portions: both fitted in the order of the walk, the second started from the first's trajectory;
      - the first portion's fit stops: its start stands, the second is fitted, the summary names the first and why;
      - a portion whose last stage stops after the first two finished: nothing of it is published;
      - a portion whose estimate exceeds the free memory is refused and named; `--force-memory` runs it;
      - a kept fit made for another list of portions, or from another start, stops the chain and names what to delete;
      - without `--portions` every existing test of the chain passes unchanged.
- [ ] 3.2 The witness (design D6): per fitted portion, `revisit_fit.py check` on the walk up to 20 s outside the range
      on both sides, on the start and on the result; the three outcomes; a contradicted portion not published; the
      summary's section per portion (range, stretches, the shifts, the turn not carried, the witness with its numbers,
      time, peak memory, what the recording did not exercise).
      Verify: `tests/test_passage_chain.py` with the fake tools giving the check's rows:
      - the two sides agree better after than before: published, "supported";
      - they lie 5 cm further apart after: not published, the start stands, the summary gives both numbers;
      - fewer pairs than the tool's `min_pairs`: published, "not judged";
      - a witness range cut at the rest and at the next portion.
- [ ] 3.3 Merge after `python tools/region_owners.py --diff` and `tools/step_checks.py` in the worktree.
      Verify: the step checks' last line on the main tree after the merge; the check register recorded (additions only).

## 4. The cost, and a sparse solve (back-end agent)

- [ ] 4.1 The cost of one update measured (design D8) on recording 9's saved runs, nothing written into those folders:
      the coarsest level from the original start (level 1, its first update), the finest from a saved stage boundary
      and its recorded next update. Time per part of the update, peak memory and what holds it; the covariance at the
      end apart.
      Verify: the table in `experiments\passages\chain\portions\cost.md`; each update's result equals the saved run's
      recorded one (same state, same code).
- [ ] 4.2 A sparse solve on the same normal matrix (design D8), behind `dense_max_unknowns`; above it the covariance at
      the end by solves for the blocks the report needs.
      Verify: a test: the dense and the sparse update agree within 1e-8 of the update's size on a made-up scene, and
      the report's sigmas agree within 1e-6 of their size; recording 9's update from 4.1 solved both ways, with both
      times and the factor's fill in `cost.md`; below the setting the fit's results are bit for bit today's.
- [ ] 4.3 Stop, the numbers to the user (judgment). Verify: the user's decision is recorded here: the rule of design D8
      as proposed, another size, or dense only.

## 5. The gate on recording 9 (the orchestrator; each run on the user's go)

- [ ] 5.1 The limits of design D10 and its table of earlier requirements confirmed by the user before the first run.
      Verify: the user's answer is recorded here with its date.
      2026-12-04, the user ("go by your suggestion"): the first version's limits, and the walk outside a portion as
      rigid pieces that may move. The design was revised twice the same day (the conclusion reviewer, then Codex); the
      user on the second revision: "i just want that design is robust and precise, in this sense you have my go". The
      table of D10 as it now stands needs the user's answer before the run.
- [ ] 5.2 A reading before any fit (about a minute, the orchestrator, on the user's go): the witness of design D6 on
      the accepted result, `revisit_fit.py check` on `chain\gate_rec9` with the ranges of both margins, on the start
      and on the accepted trajectory.
      Verify: the four readings in `experiments\passages\chain\portions\gate.md`: judged or not, and the numbers.
- [ ] 5.3 The chain with `--portions` on recording 9 in a new work folder, the margin at 20 s, with the odometry and
      capture copied from `chain\gate_rec9` and the stations run again (about 2 h, 10 GB free; nothing else running on
      the recording).
      Verify: the new stations' placement and trajectory are identical to `gate_rec9`'s; `summary.md`;
      `tools/passage_check_rec9.py` on the result; the gate table of design D10 filled in, in `gate.md`.
- [ ] 5.4 The same with the margin at 5 s (about 2 h).
      Verify: the second gate table in `gate.md`.
- [ ] 5.5 Stop, the numbers to the user, no verdict (judgment). Then the user's look at `four_places`,
      `stairs_sections`, `wall_shape`, `along_moments`, each beside `gate_rec9`'s.
      Verify: the user's decision is recorded here: accepted, a limit to be looked into, or not accepted.
- [ ] 5.6 The user's decision on the chain's default (portions or the whole walk). If portions: the delta spec gains
      the amended requirement of `passage-chain` ("The chain from the repo reproduces the accepted result"), and the
      chain's default and its tests follow.
      Verify: the decision recorded here; with a new default, the step checks hold.

## 6. Close

- [ ] 6.1 The knowledge file `docs/regions/back-end.md`, the guide's analysis tools and `checks/instruments.toml`
      written from the hand-backs; `docs/roadmap.md` (stage D done; stage A takes over the design's table of recorded
      weaknesses); `revisit-joint-fit` tasks 2.26-2.29 noted as replaced by this change, and its R25, D23 and R27 noted
      as the design's table of earlier requirements states.
      Verify: `python tools/build_docs_index.py --check` holds.
- [ ] 6.2 The check register recorded from a clean tree (additions only); the step checks; the master reviewer on the
      push; archive.
      Verify: the register's diff lists only added cases; the reviewer's report has no open defect.
