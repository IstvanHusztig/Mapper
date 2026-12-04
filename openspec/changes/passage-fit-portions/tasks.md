# Tasks

Every agent and every run needs the user's go that names it. Edits are made by the region agents in their standing
worktrees, on their own branches; the orchestrator merges after the step checks. Agents run no fit on a recording: the
runs of group 5 are the orchestrator's. Models: building on Opus medium; the stops marked "judgment" on Fable high, for
that step only. Groups 1 and 2 touch different files and can run side by side (at most two editing agents at once).

The interface both agents build to (design D1-D3):
- `stretches.csv`, written by the stations into their `--out` folder: one row per blind stretch with its first and last
  time, its direction (x, y), the number of weak windows and the name of its placement file.
- `revisit_fit.py fit`: `--range T0 T1` per range of the portion (as today); `--stations FOLDER --stretch N [N ...]` the
  portion's stretches (their placement rows and direction); `--trajectory FOLDER` the start. Nodes outside the ranges:
  before the first and after the last range carried with the end knot; between two ranges tied and carried as design
  D3.

## 1. The portions in the chain (verification agent)

- [ ] 1.1 `passage_stations.py` writes `stretches.csv` (design D1). No placement changes.
      Verify: a test reads the file for a made-up capture with two stretches; the placements and the trajectory of the
      existing stations tests are identical before and after.
- [ ] 1.2 The chain's step `portions` behind `--portions` (design D1, D6, D7): the ranges from the stretches and the
      margin of 20 s, ranges that touch joined, short sound pieces taken in, stretches grouped by place, the pieces,
      the memory estimate; `portions.csv` and the log; the stamp covers the list.
      Verify: `tests/test_passage_chain.py` on made-up stretches and walked lines:
      - one stretch: its range is the stretch widened by 20 s, cut at the walk between the rests;
      - two stretches 30 s apart, and two 45 s apart (5 s of sound walk left between the ranges): one range each time;
      - two stretches 80 s apart on the same line: one portion, two ranges, the 40 s between as a piece;
      - two stretches 80 s apart on lines 10 m apart: two portions, the shorter span first;
      - no stretch: no portion, and the summary says nothing was fitted;
      - a kept fit made for another list of portions stops the chain and names what to delete.
- [ ] 1.3 `tools/trajectory_seams.py`: time windows (design D8), the largest difference inside given times and outside
      given times. Its output without the new arguments is unchanged.
      Verify: a test on two made-up trajectories with a planted difference inside and another outside a window.
- [ ] 1.4 Docs: the `tools/README.md` sections of the three tools. The proposed text for the guide's analysis tools and
      for `checks/instruments.toml` goes in the hand-back (the orchestrator's files).
      Verify: `python tools/build_docs_index.py --check` holds after the orchestrator's part.

## 2. The fit of a portion (back-end agent)

- [ ] 2.1 The portion's own stations (design D2): `--stretch`, the direction and the placement rows of the portion's
      stretches from `stretches.csv`, with `--trajectory` as the start; without `--stretch` as today.
      Verify: `tests/test_revisit_fit.py`:
      - one range that covers the whole walk, with the one stretch named: the result is identical to today's fit, bit
        for bit;
      - two made-up passages at right angles, each fitted as its own portion: each fit's direction is its passage's
        within 1 degree, where today's one direction for all moves lies between them.
- [ ] 2.2 The walk beyond the ranges (design D2, D3): the pieces before the first and after the last range carried with
      the end knot; `revisit_pieces.csv` with each piece's motion and its largest node's move, the step at each end of
      every range, the warning.
      Verify: tests on made-up scenes:
      - for the walk before and after the ranges, every node's pose relative to the piece's first node equals the
        start's within 1e-9 m and 1e-9 in the rotation matrix's entries; the step across each end of a range equals
        the start's own within the same;
      - the walk after the stretch starts 0.3 m off along the passage, on an out-and-back walk with relief at the
        start: the fit moves it back as a whole within 3 cm, and the report gives the motion;
      - a portion without relief (the featureless tube): the walk after it does not move along by more than the
        existing guard's 3 cm;
      - a piece moved by more than the warning's size is warned about and still written.
- [ ] 2.3 A sound piece between two ranges (design D3): the tie between the two ranges' end knots with its sigma from
      the piece's duration, the piece carried with the knot before it and the residual spread evenly in time, the
      residual in the report, the refusal beyond three sigma.
      Verify: tests on a made-up passage with relief along it (so that the two passes' agreement along is held),
      walked out and back with a sound room of 60 s between:
      - the room's shape right: the two passes agree as well as in the whole-walk fit of the same scene, no step at
        either end of the room, the residual under one sigma;
      - the room's length planted off by 0.02 m (half a sigma): written, the residual reported, under three sigma;
      - the room's length planted off by 0.3 m (about eight sigma): refused, nothing written, the message names the
        room and the residual; the same scene with the limit set to twenty sigma is written and the room bends by the
        residual (so the refusal is the limit's doing);
      - saved state and `--resume` with two ranges: a fit resumed at the finest level equals the same fit run through.
- [ ] 2.4 Docs: `tools/README.md` (`revisit_fit.py`), and the proposed text for `docs/regions/back-end.md` (the
      contract of a portion's fit, the known limits of the design's risks) in the hand-back.
      Verify: `python tools/build_docs_index.py --check` holds after the orchestrator's part.

## 3. The chain fits the portions (verification agent, after groups 1 and 2 are merged)

- [ ] 3.1 The fit per portion with the accepted schedule (design D4, D5, D7): the three stages per portion, the order,
      each from the last trajectory, a stopped or refused portion keeps its start and the chain goes on; the whole
      trajectory, the cloud and the measures from the last fit; the summary with a section per portion (ranges, the
      pieces' motions, a piece's residual, time, peak memory, what the recording did not exercise).
      Verify: `tests/test_passage_chain.py` with the fake tools:
      - two portions: both fitted in the stated order, the second started from the first's trajectory;
      - the first portion's fit stops: its start stands, the second is fitted, the summary names the first and why;
      - a portion whose estimate exceeds the free memory is refused and named; `--force-memory` runs it;
      - without `--portions` every existing test of the chain passes unchanged.
- [ ] 3.2 Merge after `python tools/region_owners.py --diff` and `tools/step_checks.py` in the worktree.
      Verify: the step checks' last line on the main tree after the merge; the check register recorded (additions only).

## 4. The cost, and a sparse solve (back-end agent)

- [ ] 4.1 The cost of one update measured (design D6) on recording 9's saved state (`chain\gate_rec9\fit_coarse` and
      `fit\revisit_state.npz`, one update each, nothing written into those folders): time per part of the update, peak
      memory and what holds it.
      Verify: the table in `experiments\passages\chain\portions\cost.md`; the update's result equals the saved run's
      next update (same state, same code).
- [ ] 4.2 A sparse solve on the same normal matrix (design D6), behind `dense_max_unknowns`.
      Verify: a test: the dense and the sparse update agree within 1e-8 of the update's size on a made-up scene;
      recording 9's update from 4.1 solved both ways, with both times and the factor's fill in `cost.md`; below the
      setting the fit's results are bit for bit today's.
- [ ] 4.3 Stop, the numbers to the user (judgment). Verify: the user's decision is recorded here: the rule of design D6
      as proposed, another size, or dense only.

## 5. The gate on recording 9 (the orchestrator; each run on the user's go)

- [ ] 5.1 The limits of design D9 confirmed by the user before the run.
      Verify: the user's answer is recorded here with its date.
      2026-12-04, the user ("go by your suggestion"): the first version's limits, and the walk outside a portion as
      rigid pieces that may move. No portion fit had run. The design was revised the same day after the conclusion
      reviewer's reading (three rows revised, three dropped): the revised table needs the user's answer again.
- [ ] 5.2 The chain with `--portions` on recording 9 in a new work folder, with the odometry, capture and stations
      copied from `chain\gate_rec9` (about 2 h, 10 GB free; nothing else running on the recording).
      Verify: `summary.md`; `tools/passage_check_rec9.py` on the result; the gate table of design D9 filled in, in
      `experiments\passages\chain\portions\gate.md`.
- [ ] 5.3 Stop, the numbers to the user, no verdict (judgment). Then the user's look at `four_places`,
      `stairs_sections`, `wall_shape`, `along_moments`, each beside `gate_rec9`'s.
      Verify: the user's decision is recorded here: accepted, a limit to be looked into, or not accepted.
- [ ] 5.4 Only on the user's wish (R27), asked after 5.3's numbers: the run again with the margin at 5 s and at 10 s
      (about 2 h each).
      Verify: both gate tables in `gate.md`.
- [ ] 5.5 The user's decision on the chain's default (portions or the whole walk). If portions: the delta spec gains
      the amended requirement of `passage-chain` ("The chain from the repo reproduces the accepted result"), and the
      chain's default and its tests follow.
      Verify: the decision recorded here; with a new default, the step checks hold.

## 6. Close

- [ ] 6.1 The knowledge file `docs/regions/back-end.md`, the guide's analysis tools and `checks/instruments.toml`
      written from the hand-backs; `docs/roadmap.md` (stage D done, what stage A takes over: the anchor of design D3,
      one solve for all portions, a stretch too long for one fit, a later sound visit of a portion's place);
      `revisit-joint-fit` tasks 2.26-2.29 noted as replaced by this change.
      Verify: `python tools/build_docs_index.py --check` holds.
- [ ] 6.2 The check register recorded from a clean tree (additions only); the step checks; the master reviewer on the
      push; archive.
      Verify: the register's diff lists only added cases; the reviewer's report has no open defect.
