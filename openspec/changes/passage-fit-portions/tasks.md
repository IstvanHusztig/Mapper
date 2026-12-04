# Tasks

Every agent and every run needs the user's go that names it. Edits are made by the region agents in their standing
worktrees, on their own branches; the orchestrator merges after the step checks. Agents run no fit on a recording: the
runs of group 5 are the orchestrator's. Models: building on Opus medium; the stops marked "judgment" on Fable high, for
that step only. Groups 1 and 2 touch different files and can run side by side (at most two editing agents at once).

The interface both agents build to (design D1-D4):
- `stretches.csv`, written by the stations into their `--out` folder: one row per blind stretch with its first and last
  time, its direction (x, y), the number of weak windows and the name of its placement file.
- `revisit_fit.py fit`: `--range T0 T1` per range of the portion (as today); `--walk T0 T1` the walk between the rests
  (everything in it outside the ranges is sound parts); `--observe T0 T1` per stretch of observing views;
  `--stations FOLDER --stretch N [N ...]` the portion's stretches (their placement rows and direction);
  `--trajectory FOLDER` the start.

## 1. The portions in the chain (verification agent)

- [ ] 1.1 `passage_stations.py` writes `stretches.csv` (design D1). No placement changes.
      Verify: a test reads the file for a made-up capture with two stretches; the placements and the trajectory of the
      existing stations tests are identical before and after.
- [ ] 1.2 The chain's step `portions` behind `--portions` (design D1, D4, D7, D8): the ranges from the stretches and
      the margin, short sound pieces taken in, stretches grouped by place, the sound parts, the observers' times, the
      memory estimate; `portions.csv` and the log; the stamp covers the list.
      Verify: `tests/test_passage_chain.py` on made-up stretches and walked lines:
      - one stretch: its range is the stretch widened by the margin, cut at the walk between the rests;
      - two stretches 8 s apart: one range; two stretches 60 s apart on the same line: one portion, two ranges, the
        room between as a sound part;
      - two stretches on lines 10 m apart: two portions, the shorter span first;
      - no stretch: no portion, and the summary says nothing was fitted;
      - the observers: 20 s at each join, and a later view within 5 m of the portion's line;
      - a kept fit made for another list of portions stops the chain and names what to delete.
- [ ] 1.3 Docs: the `tools/README.md` sections of both tools. The proposed text for the guide's analysis tools and for
      `checks/instruments.toml` goes in the hand-back (the orchestrator's files).
      Verify: `python tools/build_docs_index.py --check` holds after the orchestrator's part.

## 2. The fit of a portion (back-end agent)

- [ ] 2.1 Sound parts as rigid pieces (design D2): a part knot per sound part with its lever about the join node; the
      reference's place and heading as the gauge; the start's prior on a part knot; the portion's own direction for the
      stations' rows; the written trajectory carries each part with its part knot.
      Verify: `tests/test_revisit_fit.py` on made-up scenes:
      - one range that covers the whole walk, no sound part: the result is identical to today's fit, bit for bit;
      - a portion with relief between two sound parts: the planted error inside is recovered as well as the whole-walk
        fit recovers it (the existing scene's tolerance), and every sound part's relative poses are unchanged within
        1e-9 m and 1e-9 deg;
      - a portion without relief (the featureless tube): it does not move along by more than the existing guard's
        3 cm, and the report names it as not held along;
      - the reference: the first sound part's place and heading at the join are the start's.
- [ ] 2.2 The joins as measurements, their report and their limit (design D3): the tie at each join, a part between
      two ranges tied at both ends, `revisit_joins.csv`, the warning on a part's motion, the refusal beyond the limit.
      Verify: tests on made-up scenes:
      - a join with a planted offset: the walk after the stretch starts 0.3 m off along the passage; the fit moves the
        part back as a whole within 3 cm, and the report gives the motion;
      - the written step at every join is within 3 mm and 0.03 deg;
      - a sound part between two ranges with a planted error of 0.3 m in its own length: the fit refuses, nothing is
        written, the message names the join and the step;
      - a part moved by more than the warning's size is warned about and still written.
- [ ] 2.3 Observers (design D4): the views of `--observe`, their patches moving only with their part knot, pairs with
      the portion and with observers of another part, none inside one part.
      Verify: tests on made-up scenes:
      - a step edge seen from the sound walk before the stretch and again from inside it, placed 0.2 m apart by the
        start: together within the existing scene's tolerance after the fit, the sound walk's shape unchanged;
      - no pair has both ends in one sound part (counted on the last update's matches);
      - without `--observe` the fit runs and says that no sound view observes.
- [ ] 2.4 Docs: `tools/README.md` (`revisit_fit.py`), and the proposed text for `docs/regions/back-end.md` (the
      contract of a portion's fit, the known limits of the design's risks) in the hand-back.
      Verify: `python tools/build_docs_index.py --check` holds after the orchestrator's part.

## 3. The chain fits the portions (verification agent, after groups 1 and 2 are merged)

- [ ] 3.1 The fit per portion with the accepted schedule (design D5, D6, D8): the three stages per portion, the order,
      each from the last trajectory, a stopped or refused portion keeps its start and the chain goes on; the cloud and
      the measures on the last trajectory; the summary with a section per portion (ranges, parts' motions, joins,
      time, peak memory, what the recording did not exercise).
      Verify: `tests/test_passage_chain.py` with the fake tools:
      - two portions: both fitted in the stated order, the second started from the first's trajectory;
      - the first portion's fit stops: its start stands, the second is fitted, the summary names the first and why;
      - a portion whose estimate exceeds the free memory is refused and named; `--force-memory` runs it;
      - without `--portions` every existing test of the chain passes unchanged.
- [ ] 3.2 Merge after `python tools/region_owners.py --diff` and `tools/step_checks.py` in the worktree.
      Verify: the step checks' last line on the main tree after the merge; the check register recorded (additions only).

## 4. The cost, and a sparse solve (back-end agent)

- [ ] 4.1 The cost of one update measured (design D7) on recording 9's saved state (`chain\gate_rec9\fit_coarse` and
      `fit\revisit_state.npz`, one update each, nothing written into those folders): time per part of the update, peak
      memory and what holds it.
      Verify: the table in `experiments\passages\chain\portions\cost.md`; the update's result equals the saved run's
      next update (same state, same code).
- [ ] 4.2 A sparse solve on the same normal matrix (design D7), behind `dense_max_unknowns`.
      Verify: a test: the dense and the sparse update agree within 1e-8 of the update's size on a made-up scene;
      recording 9's update from 4.1 solved both ways, with both times and the factor's fill in `cost.md`; below the
      setting the fit's results are bit for bit today's.
- [ ] 4.3 Stop, the numbers to the user (judgment). Verify: the user's decision is recorded here: the rule of design D7
      as proposed, another size, or dense only.

## 5. The gate on recording 9 (the orchestrator; each run on the user's go)

- [x] 5.1 The limits of design D9 confirmed by the user before the run.
      Verify: the user's answer is recorded here with its date.
      2026-12-04, the user ("go by your suggestion"): the limits of design D9 as proposed; sound parts as rigid pieces
      that may move (design D2). No portion fit had run.
- [ ] 5.2 The chain with `--portions` on recording 9 in a new work folder, with the odometry, capture and stations
      copied from `chain\gate_rec9` (about 2 h, 10 GB free; nothing else running on the recording).
      Verify: `summary.md`; `tools/passage_check_rec9.py` on the result; the gate table of design D9 filled in, in
      `experiments\passages\chain\portions\gate.md`.
- [ ] 5.3 Stop, the numbers to the user, no verdict (judgment). Then the user's look at `four_places`,
      `stairs_sections`, `wall_shape`, `along_moments`, each beside `gate_rec9`'s.
      Verify: the user's decision is recorded here: accepted, a limit to be looked into, or not accepted.
- [ ] 5.4 Only on the user's wish (R27), asked after 5.3's numbers: the run again with the margin at 3 s and at 7 s
      (about 2 h each).
      Verify: both gate tables in `gate.md`.
- [ ] 5.5 The user's decision on the chain's default (portions or the whole walk). If portions: the delta spec gains
      the amended requirement of `passage-chain` ("The chain from the repo reproduces the accepted result"), and the
      chain's default and its tests follow.
      Verify: the decision recorded here; with a new default, the step checks hold.

## 6. Close

- [ ] 6.1 The knowledge file `docs/regions/back-end.md`, the guide's analysis tools and `checks/instruments.toml`
      written from the hand-backs; `docs/roadmap.md` (stage D done, what stage A takes over: the anchor of design D3,
      one solve for all portions, a stretch too long for one fit); `revisit-joint-fit` tasks 2.26-2.29 noted as
      replaced by this change.
      Verify: `python tools/build_docs_index.py --check` holds.
- [ ] 6.2 The check register recorded from a clean tree (additions only); the step checks; the master reviewer on the
      push; archive.
      Verify: the register's diff lists only added cases; the reviewer's report has no open defect.
