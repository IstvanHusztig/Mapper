# Tasks

**Outcome (2026-12-09): rejected by the user after the measurement.** Tasks 2.1-3.5 were done on the branch
`region/verification/2026-12-09-wall-pattern-yardstick` (ae7e7edb; the tool at f3d667db) and are ticked there, not
here; the branch was not merged, so the spec delta `wall-pattern-yardstick` was not synced and groups 4 and 5 were
not done (no conclusion review, no merge). The bars of design D6 were not met: planted slides right 76-78 %
(bar 95 %), earlier returns only wrong 14-18 % (bar 2 %), density control 11-14 % (bar 5 %). Every table:
`experiments\passages\wall_pattern\result.md`; the summary: `docs/regions/verification.md` (Ideas rejected).

Rules as in the roadmap (`docs/roadmap.md`): the verification agent works in a standing worktree on its own branch
and edits only its region's files (`tools/passage_check_rec9.py`, its tests); a run or an agent starts on the user's
go; numbers before any verdict; a changed or removed check goes to the user; no C++ and no dMapper build in this
change; documentation last (`tools/README.md` and `checks/instruments.toml` at the close).

## 1. The criteria

- [x] 1.1 **Stop: the user fixes** the bars of design D6 before any run.
      Verify: the bars written into the design with the date.
      **Fixed 2026-12-09:** as proposed.

## 2. The yardstick's modes and controls (verification agent)

- [ ] 2.1 The reference as an option (design D1): `rest` (default), `earlier`, `recent`, with `--gap` and `--window`;
      the table names its mode.
      Verify: `tests/test_passage_check_rec9.py` (additions): a slide planted on a made-up corridor walked once is
      read in the earlier-only mode; a moment whose wall no earlier return reached is unjudged with that cause; no
      return at or after the moment enters the reference (a test that plants a pattern only in later returns reads
      nothing).
- [ ] 2.2 The scale as options (design D3): `--soft`, `--cell`, `--moment`, and the mean-relief picture.
      Verify: additions: the defaults give the present pictures bit for bit; a relief of 1 cm on a made-up wall is
      unjudged at the default and read with `--soft 0.005`.
- [ ] 2.3 The voting of spots (design D3).
      Verify: additions: a dozen irregular spots slid 0.3 m read 0.3 m within a cell; a feature repeated every 0.5 m
      is ambiguous for both matchings; smooth walls are unjudged.
- [ ] 2.4 The reflectivity channel (design D4).
      Verify: additions: a flat wall with a painted pattern slid 0.3 m: the relief unjudged, the reflectivity 0.3 m;
      a cloud without the extra fields is refused for this channel with a message naming them.
- [ ] 2.5 The controls (design D5): density, shuffle, planted steps; each written beside the real table.
      Verify: additions: smooth walls with a repeating density: the relief unjudged, the density control judged; a
      planted step of 0.2 m at T is read by the first moment after T against earlier returns.
- [ ] 2.6 The gate's measure unchanged: the default on recording 9's two clouds against
      `experiments\passages\stage_runs\rec9_check\along_moments.csv`, row for row; the Python tool tests.
      Verify: the comparison's output; the tool tests pass; the register's difference is additions only.

## 3. Measured on recording 9 (verification agent; offline, minutes each)

- [ ] 3.1 The cloud of the trajectory before the passage fit: one `--from-snapshot` run of recording 9 with the
      passage settings and the stage off (on the user's go; about 5 min).
      Verify: its trajectory equals `stage_runs\map_check\lc_rec9` node for node.
- [ ] 3.2 Is the reading the wall's, and does it follow a planted slide (design D6, rows 1 and 2): the controls and
      the slides on the default, both clouds.
      Verify: the two tables with the bars beside them.
- [ ] 3.3 Earlier returns only (rows 3): the modes `earlier` and `recent` on dMapper's result (coverage per stretch
      of the walk, the way out and the way back apart), the planted steps, and the chain on the cloud of 3.1 against
      the accepted travel.
      Verify: the tables; the chain's picture (travel from the pattern, from the odometry, accepted).
- [ ] 3.4 Finer patterns and reflectivity (rows 4 and 5): the options' sweep, the voting, the reflectivity channel,
      each with the planted-slide check on the moments it adds.
      Verify: one table: option, moments judged, agree, off, gained over the default, wrong on planted slides.
- [ ] 3.5 The result written up: `experiments\passages\wall_pattern\result.md` with every table, what was not
      measured, and no verdict.
      Verify: every number in it traces to a file in that folder.

## 4. The decision

- [ ] 4.1 The conclusion reviewer on the result's summary (on the user's go).
      Verify: its findings answered or the summary corrected.
- [ ] 4.2 **Stop: the numbers to the user.** Which route becomes a change in dMapper (the pattern in the odometry,
      ties in the passage fit, or none), and whether the user makes the rock test recording.
      Verify: the decision written here with its date.

## 5. Close

- [ ] 5.1 Merge after the ownership check and the tool tests; the register recorded; `tools/README.md` (the
      yardstick's options) and `checks/instruments.toml` (its entry: known answer, smallest effect, planted fault,
      valid for, guards); the roadmap's step; this change archived with its spec synced.
      Verify: `python tools/build_docs_index.py --check` and `openspec validate` hold.
