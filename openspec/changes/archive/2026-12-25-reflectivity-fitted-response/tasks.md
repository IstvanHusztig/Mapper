# Tasks

The model and effort a group needs are named in its title. Runs and merges each wait for the user's go.

## 1. The reference tool (Fable, high)

- [x] 1.1 The response in `tools/reflectivity.py` (design D1-D6, D9: `--response fitted`, both sources), with tests in
      `tests/test_reflectivity.py` on made-up data: the planted step, material against range, nothing to correct, a bin
      without data, too little overlap, the near and the saturated point.
      Verify: the tests pass, and the planted-step test fails with the range part switched off.
      Done 2026-12-18: the fit is `tools/reflectivity_response.py` (tests `tests/test_reflectivity_response.py`, 13
      cases), the tool's part in `tests/test_reflectivity.py` (`FittedResponseTests`, 7 cases); 29 cases pass in 41 s.
      The planted step (0.22 below 1.5 m): every measured range factor within 0.7 % (limit 5 %), the angle within 1.1 %,
      one surface from both sides 1.0015; with the range left out of the model (`fit(..., range_part=False)`, a case of
      its own) the same reading is off by more than half. Found on the way and built in (design D2): the angle as a
      line, not a value per bin.
- [x] 1.2 The forest result converted with it; its table against the prototype's `table.out`, bin by bin, and the scatter on
      chunks not used for the fit against x1.30.
      Verify: both numbers here and to the user; a difference above 10 % in a bin with more than 1 % of the points
      means a new look before group 2.
      Measured 2026-12-18 (`experiments\reflectivity\forest_response\new_tool_check.out`, 14 chunks), not interpreted:
      - range factor, prototype -> new: 0.3-0.6 m 0.604 -> 0.129; 1.2-1.3 m 0.242 -> 0.169; 1.45-1.475 m 0.225 -> 0.180;
        1.55-1.575 m 0.920 -> 0.656; 1.8-2 m 1.033 -> 0.964; 3-4 m 0.937 -> 1.038; 5-6 m 0.713 -> 0.815. Over 10 % in 19
        bins with more than 1 % of the points;
      - angle factor at 45-50 deg 0.984 -> 0.766, at 75-80 deg 0.968 -> 0.654;
      - chunks not used for the fit, one piece's scatter within (pooled): recorded x1.723, cosine x1.900, prototype
        x1.547, new x1.507; (median) x1.414, x1.614, x1.312, x1.303;
      - the last of the 5 rounds still moved the table by up to 4.5 %.
      STOP: the new look is for Fable (why the two differ, which is right, whether the rounds suffice) before group 2.
      The look (Fable, 2026-12-18; scripts and outputs in `experiments\reflectivity\forest_response\`: `why_A.out`,
      `why_BCD.out`, `why_EFGH.out`, `step_shape.out`, `range_check.out`, `regime_by_direction.out`,
      `regime_by_signal.out`, `raw_range.out`, `raw_fields.out`; one forest walk, one sensor unit):
      - **The rounds:** the largest move of a bin with 2000 points 4.5 % in round 5, 0.7 % in round 8, 0.5 % in round
        10, 0.1 % in round 40. The near range and the far part stand after 5 rounds; the bins at the jump do not (0.41
        after 5 rounds, 0.46 after 40 at 1.525-1.55 m). `ROUNDS` is 10 now.
      - **The prototype's table was not finished:** its own alternation, run on in its own bins, moves toward the new
        table and is still moving after 120 rounds (at the jump it stays apart: 0.51 against 0.41 at 1.525-1.55 m)
        (0.3-0.6 m: 0.55 after 8 rounds, 0.28 after 30, 0.15 after 120, new 0.13; 1.2-1.3 m: 0.24, 0.19, 0.17, new
        0.17; angle at 47.5 deg: 0.97, 0.82, 0.76, new 0.77).
      - **Where the forest's points lie:** 82 % of the fit's points are within 0.25 m of one distance of the sensor from
        the surface's plane (1.25 m: the ground under the carried sensor), where range and angle go together. Over all
        the fit's points the angle's law changes nothing in one piece's scatter (range alone x1.529, range and angle
        x1.526), so that measure cannot judge it; the two tables
        agree on how the ground changes from near to far and differ in its level against the other surfaces.
      - **The other 18 %** (1.04 M points, range and angle not tied), fitted alone: near factor 0.155-0.157 at
        1.1-1.45 m (all points 0.17, prototype 0.22-0.25), angle factor 0.73 at 47.5 deg (all 0.77, prototype 0.98).
        They lie on the new table's side and a little beyond it, except at the jump (0.60 at 1.525-1.55 m, the
        prototype's 0.63, new 0.41). The cut uses the measured angle and leaves other surfaces (trunks, plants): it
        speaks for the new table, it does not prove it. Not shown by anything here: that either table is right in the
        map. The user's look and a second recording decide.
      - **With the new table** the ground comes out 29-39 % brighter against surfaces seen at 2-2.5 m straight on than in
        the copy the user looked at (the tables' ratio along the ground at 1.3, 2.25 and 5 m).
      - **The jump is two regimes, not a slope:** between 1.40 and 1.70 m a point reads either about 0.17 or about 1 of
        its surface's level, almost nothing between (`step_shape.out`). The range is the best single sign of which
        (one threshold tells 83 % right, 55 % by chance), and nothing recorded tells the rest: the written range is the
        node's to 0.1 mm and the sensor's own within 0.5 mm; the return's strength tells fewer; by the beam's direction
        the half-way range moves only between 1.53 and 1.58 m (direction and kind of surface go together, so this is
        not excluded as a part of it); of the raw file's fields the place in the packet shows a little (one laser of
        four 39 % bright against 55-57 %). A quarter of the fit's points lie in the band (25.5 %). A table by range alone
        gives them a factor between the two, so a point is off by a factor of up to 4-5 at the band's ends: a known
        flaw of this change, the prototype's copy had it too.
        Not built, and not to be built for this sensor alone (the user, 2026-12-18: "If the issue is specific for my
        sensor and cant be generalized leave it"): telling a point's regime from its piece's other views or from its
        neighbours. One sensor unit cannot show whether the band is the unit's, the model's or general; the table stays
        one by range and angle measured on each recording, with no number of a sensor in the code.
      - New copy for the user's look: `raw data\livox\erdő\lio_result_0_refl_fitted` (all 36 chunks, no merged cloud),
        beside the prototype's `lio_result_0_refl_test`. Written 2026-12-18 in 110 s (the fit 77 s): 91,472,886 points;
        the fit on 5,607,654 points in 229,973 pieces (share drawn 0.219), 139 of 164 range bins and 16 of 16 angle bins
        measured, 85.0 % of the points in measured range bins, the last of the 10 rounds moved the table by at most
        0.73 %. Chunk 9: positions, times, recorded values and the extra fields identical with the source; the median by
        range (recorded / prototype's copy / new copy): 1.0-1.4 m 7 / 29 / 43, 1.4-1.7 m 10 / 31 / 43, 1.7-2.5 m
        39 / 39 / 48, 2.5-4 m 28 / 29 / 28, 4-8 m 14 / 18 / 17, beyond 8 m 8 / 13 / 10; no value clipped.
      - Not to be assumed (the user, 2026-12-18): how much of a cave lies between 1.40 and 1.70 m from the sensor. Caves
        have no standard size, and one cave recording tells nothing about the next. The band is a property of the
        sensor and hits whatever is at that range, so the flaw is judged as one of every distance, not by how often a
        surface might be there.
      - The user's look at the two copies (2026-12-18): "I like the new reflection normalization better fitted, lets keep
        it". Group 2 builds this table (10 rounds, the angle as a line) into dMapper.
- [x] 1.3 A second recording (the user names it; a result with the extra fields, no new run): does the step show there
      too, and where.
      Verify: its table beside the forest's, to the user.
      The user, 2026-12-18: not Livox 9 (no saved result at hand); the recording they make in an underground car park
      that evening is the second one. It needs a run with `normalize_reflectivity` first (the user's go).
      Not done here: moved to the roadmap, after 9 January (the user, 2026-12-25).
- [x] 1.4 `tools/README.md`: the option, the converter, what the table says and does not say; `build_docs_index.py`.
      Verify: `python tools/build_docs_index.py --check`.
      Done 2026-12-18: the section "The measured response" under `reflectivity.py`; the check passes (38 pages).

## 2. dMapper (Opus, high)

- [x] 2.1 `src/domain/reflectivity_response.{h,cpp}` (D1-D6) with doctest cases of the same made-up data and known answers as
      1.1, and one that 1 thread and many give the same bits.
      Verify: the cases pass; a planted fault (the reference bin shifted) makes one fail.
      Done 2026-12-19: 12 cases pass (715 unit test cases in all, 0 failed, Release). The planted fault (reference range
      3-3.5 m for 2-2.5 m) fails one check, the reference's name; no numeric check sees it, the planted step being the
      same at both ranges. The floor case failed at first (worst range error 0.0316 against 0.03): the angle bins are now
      2.5 deg wide, in the Python tool too (design, "The angle bins' width"); with them the case passes.
- [x] 2.2 The setting (D8): config, TOML tables, refusals, golden TOML files (own commit).
      Verify: a round trip test; the two refusals tested; a snapshot accepted with the other value.
- [x] 2.3 `ReflectivityNormalizer` and `save_result` (D5-D7), the CSV through the `ResultSink`, the log's summary and the
      warning.
      Verify: 44_short (cosine) IDENTICAL with its manifest but for the parameters file; complexity check and the
      clean-code review before the commit.
      Done: on master with 69648c59 (2026-12-20).
- [x] 2.4 The C++ against the reference tool on one Livox recording: 44_short's sensor has no usable values, so Livox 3 or
      the forest from its odometry snapshot (the user's go for the run).
      Verify: the spec's tolerances; the saving time before and after.
      Done 2026-12-19 on Livox 3 (`experiments/reflectivity/livox3_fitted`, `settings/livox-vertical.toml` with
      `reflectivity_response = 'fitted'`, the branch's build): the fit on 12,875,508 points in 421,674 pieces (share drawn
      0.514; the Python tool 12,875,442 in 421,718), 141 of 164 range bins and 32 of 32 angle bins measured in both,
      99.5 % of the points in measured range bins, the last round moved the table by at most 0.90 %, one piece's scatter
      x1.675 recorded, x1.377 corrected. The factors of the bins both call measured differ by at most 0.065 % (range,
      at 9.1 m) and 0.013 % (angle), the medians 0.004 % and 0.006 %. The written values of all 38,912,317 points: equal
      for 99.50 %, 1 apart for the rest, none further; positions, times and raw values identical. The saving stage 74.4 s
      (the baseline of 2026-12-04 with the cosine, older code: 69.3 s); the Python tool's fit alone 70 s.
- [x] 2.5 The result view's words: the tooltip of "Reflectivity, normalized" names both ways. The guide and `CLAUDE.md`.
      Verify: `python tools/build_docs_index.py --check`.

## 3. Switching it on

- [x] 3.1 `reflectivity_response = 'fitted'` in `livox-vertical.toml`, `default_settings.toml` and
      `livox-vertical-passages.toml` (the user, 2026-12-18).
      Verify: the test that the default file is a copy of the Livox one.
      Done: b084cde1 (2026-12-20).
- [x] 3.2 The user's look at one recording processed with it, against the cosine's. Stop.
      Verify: the user's words here.
      Done: accepted by the user, 2026-12-20.
- [x] 3.3 Step checks; the end runs with the new baseline of Livox 3 (own commit, after the go); merge on the user's go; push;
      master review.
      Verify: the last line of the step checks on master.
      Done: merged 69648c59, baselines ed8d797c, register 65211058 (2026-12-20).

## 4. The decision

- [x] 4.1 On the first cave recording: both ways beside each other, the tables and the user's look. The one that loses is
      removed (its code, settings and tests).
      Verify: the user's decision here.
      Not done here: moved to the roadmap, after 9 January (the user, 2026-12-25).
- [x] 4.2 The test copy `lio_result_0_refl_test` (2.2 GB) deleted when the user no longer needs it.
      Verify: the folder is gone.
      Not done: the copy is left until the user decides.
