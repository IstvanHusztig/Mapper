# Tasks

Rules as in the roadmap (`docs/roadmap.md`): the back-end agent works in the standing worktree `region-a` on its own
branch and edits only its region's files; a run or an agent starts on the user's go; numbers before any verdict; a
changed or removed check goes to the user; Release builds only; one heavy job at a time; documentation last
(`CLAUDE.md` gets only the lines that would otherwise be wrong).

## 1. The decisions

- [x] 1.1 **Stop: the user confirms** design D2 (edges unused only inside a portion to be fitted; changes the answer
      of 2026-12-07 "any weak run") and D4 (the stations' placement only for the stretches of portions to be fitted;
      narrows the decision of 2026-12-07 on R49).
      Verify: both answers written into the design with their date.
      **Confirmed by the user, 2026-12-08:** yes to both.

## 2. The rule in the loop closure (back-end agent)

- [x] 2.1 The protected ranges (design D1): one domain function beside the portions' rule (the blind stretches, the
      walked line from the windows' nodes, `passage_list_portions` with the whole walk, the to-fit portions' ranges
      as window ranges).
      Verify: `tests/passage_portions_test.cpp` (additions): a made-up walk out and back through a blind passage gives
      one range that covers its weak windows; the same passage walked once gives none; a walk with one of each gives
      the first's range only; windows without readings give none.
- [x] 2.2 `loop_blind_touch` and `close_loops` (design D2): an edge is unused only where a range is protected; the
      log, the report (`LoopClosureReport`: the ranges) and the replay's JSON name the range.
      Verify: `tests/loop_closure_test.cpp`: the existing cases of the setting adapted (each listed for the user as a
      changed check) and new ones: a stretch walked once keeps its edges and the result equals the setting off; a
      short weak run outside the portion keeps its edge while the portion's edge is unused; with the setting off the
      graph bit for bit.
- [x] 2.3 The capture's format 5 (design D5): the ranges stored and compared; an older capture made with the setting
      on replayed without identity, with the line saying why; older captures made with the setting off bit for bit.
      Verify: `tests/loop_closure_replay_test.cpp` or the capture file's tests (additions): a format 5 round trip; a
      format 4 file with the setting on replays, exits 0 and says why; the loop guard of the step checks IDENTICAL.

## 3. The stage (back-end agent; the hand-over: orchestrator)

- [x] 3.1 The stage follows the loop closure (design D3): the ranges in `PassageStageOptions`; a portion the stage
      would fit outside them is `not fitted` with the reason; the opposite case warns. The pipeline and the passage
      replay hand the ranges on (the orchestrator's files: reported by the agent, edited by the orchestrator on the
      agent's branch before the merge).
      Verify: `tests/passage_stage_test.cpp` (additions): a portion to be fitted with no range handed in is fitted as
      today; with ranges that do not cover it, it is `not fitted` with the reason and nothing is written.
- [x] 3.2 The base (design D4): nothing written when no portion is to be fitted; in a walk with both kinds only the
      to-fit portions' stretches are placed.
      Verify: `tests/passage_stage_test.cpp`: the one-pass case's windows bit for bit the input's (the existing R49
      case for a one-pass portion changed: listed for the user); a made-up walk with two stretches, one passed twice
      and one once: the once-passed range differs from the input only by a rigid motion; a walk whose every portion
      is to be fitted gives the base of today bit for bit.
- [x] 3.3 The review's R57 (the pieces table last; a test that fails the report on the knots table) and R59 (a stopped
      portion's held knots out of the summary's count).
      Verify: the new test fails on the code before the fix; the R51/R55 case still passes.

## 4. Measured (design D7)

- [x] 4.1 The step checks in the worktree (the setting off: IDENTICAL), the ownership check, the register's
      difference listed (additions, and the changed cases of 2.2 and 3.2).
      Verify: ALL HOLD but the register line, which names only those cases.
- [x] 4.2 Recording 9: the loop closure replay bit for bit with the capturing run; the passage replay's stations and
      portions parts and one whole fit byte for byte `stage_runs\rec9`'s tables and trajectory. If the first does not
      hold, stop and hand back (design, Risks).
      Verify: the comparison's output in the evidence folder.
- [x] 4.3 Livox 3 and Livox 4 by replay: the protected ranges, the edges not used, the stage's outcome, the
      trajectory against `map_check\lc_noskip_rec3` (Livox 3: equal), wall pairs on the frozen sets
      (`map_check\rec3_pairs.npz`, `rec4_pairs.npz`).
      Verify: design D7's limits for Livox 3; Livox 4's numbers given.
- [x] 4.4 Livox 3 from its snapshot once (`--from-snapshot`, the passage settings): the cloud, and the picture of the
      stairs beside the baseline (`map_check\render_stretch.py`).
      Verify: the picture and the two clouds' paths for the user.
      **Groups 2-4 done 2026-12-08** (branch `region/back-end/2026-12-08-blind-edges-fitted-portions`, merged
      81698285; evidence `experiments\regions\back-end\2026-12-08-blind-edges-fitted-portions\`). D4's mixed case:
      the subset is composed exactly (`passage_placed_positions`; the stations add each stretch's shift in turn).
      Step checks ALL HOLD but the register (6 assertions changed, the R49 one-pass case replaced, 18 cases
      added). Recording 9: every node identical, the same 65 edges unused, one range (windows 43-597); the whole
      fit 25 of 26 files byte for byte, `passage_result.csv` differing only in `wall_s` and `peak_gb`. Livox 3:
      no range, no edge unused, equal to the setting-off replay; the portion not fitted, nothing written; wall
      pairs 0.008 / 0.051 / 103 / 0 / 0.248 (limits met); from the snapshot (`stage_runs\rec3_p2`, 477 s) the
      same. The wall piece seen from the stairs (216-218 s) still lies 0.23 m from its other visits (before
      0.35-0.42, the normal settings 0.01-0.04). (Stated here on 2026-12-08 as caused by the refused fine-time
      placement; measured on 2026-12-09 that it is not: see `docs/regions/back-end.md`, Known flaws.) Livox 4: one range (windows 425-562), 10 of 34 edges unused (not 11: the summary
      script's window times were approximate), the portion contradicted in height (-2.3 -> -6.6 cm), wall pairs
      0.014 / 0.059 / 97 / 0 / 0.231 (the old rule 0.364 largest, every edge 0.404). Not exercised on data: the
      stage overruling a portion (D3) and a walk with both kinds (D4).
- [x] 4.5 **Stop: numbers to the user**, then the user's look at the Livox 3 stairs; the change is merged, or the
      design goes back.
      **The user, 2026-12-08:** merged (yes to the numbers and to the changed checks). The remaining 0.23 m at
      the Livox 3 stairs: taken on as the next step (roadmap P2b; its first measurement of 2026-12-09 showed the
      fine-time placement is not the remedy).

## 5. Close

- [x] 5.1 Merge after the conclusion reviewer on the numbers' summary (on the user's go), the register recorded, the
      step checks on master, push; the tracker's R57 to R59 and the back-end knowledge file (the known flaw of
      2026-12-08 closed or narrowed, the experiment entry); `CLAUDE.md`'s paragraph on the loop edges corrected.
      Verify: master's step checks ALL HOLD.
      Done: merged 81698285 (2026-12-08), register 98de614f, documents bf837817.
- [x] 5.2 The roadmap's P2 marked done; `blind-stretch-zigzag` decided again on these numbers (the user); the master
      reviewer on the push (on the user's go); the delta specs synced and this change archived.
      Verify: `openspec validate` holds before the archive.
      Closed 2026-12-25 (the user): P2 is done; `blind-stretch-zigzag` stays parked (the user, 2026-12-08).
