# Tasks

The model and effort a group needs are named in its title. Runs and merges each wait for the user's go.

## 1. The reference tool (Fable, high)

- [ ] 1.1 The response in `tools/reflectivity.py` (design D1-D6, D9: `--response fitted`, both sources), with tests in
      `tests/test_reflectivity.py` on made-up data: the planted step, material against range, nothing to correct, a bin
      without data, too little overlap, the near and the saturated point.
      Verify: the tests pass, and the planted-step test fails with the range part switched off.
- [ ] 1.2 The forest result converted with it; its table against the prototype's `table.out`, bin by bin, and the scatter on
      chunks not used for the fit against x1.30.
      Verify: both numbers here and to the user; a difference above 10 % in a bin with more than 1 % of the points
      means a new look before group 2.
- [ ] 1.3 A second recording (the user names it; a result with the extra fields, no new run): does the step show there
      too, and where.
      Verify: its table beside the forest's, to the user.
- [ ] 1.4 `tools/README.md`: the option, the converter, what the table says and does not say; `build_docs_index.py`.
      Verify: `python tools/build_docs_index.py --check`.

## 2. dMapper (Opus, high)

- [ ] 2.1 `src/domain/reflectivity_response.{h,cpp}` (D1-D6) with doctest cases of the same made-up data and known answers as
      1.1, and one that 1 thread and many give the same bits.
      Verify: the cases pass; a planted fault (the reference bin shifted) makes one fail.
- [ ] 2.2 The setting (D8): config, TOML tables, refusals, golden TOML files (own commit).
      Verify: a round trip test; the two refusals tested; a snapshot accepted with the other value.
- [ ] 2.3 `ReflectivityNormalizer` and `save_result` (D5-D7), the CSV through the `ResultSink`, the log's summary and the
      warning.
      Verify: 44_short (cosine) IDENTICAL with its manifest but for the parameters file; complexity check and the
      clean-code review before the commit.
- [ ] 2.4 The C++ against the reference tool on one Livox recording: 44_short's sensor has no usable values, so Livox 3 or
      the forest from its odometry snapshot (the user's go for the run).
      Verify: the spec's tolerances; the saving time before and after.
- [ ] 2.5 The result view's words: the tooltip of "Reflectivity, normalized" names both ways. The guide and `CLAUDE.md`.
      Verify: `python tools/build_docs_index.py --check`.

## 3. Switching it on

- [ ] 3.1 `reflectivity_response = 'fitted'` in `livox-vertical.toml`, `default_settings.toml` and
      `livox-vertical-passages.toml` (the user, 2026-12-18).
      Verify: the test that the default file is a copy of the Livox one.
- [ ] 3.2 The user's look at one recording processed with it, against the cosine's. Stop.
      Verify: the user's words here.
- [ ] 3.3 Step checks; the end runs with the new baseline of Livox 3 (own commit, after the go); merge on the user's go; push;
      master review.
      Verify: the last line of the step checks on master.

## 4. The decision

- [ ] 4.1 On the first cave recording: both ways beside each other, the tables and the user's look. The one that loses is
      removed (its code, settings and tests).
      Verify: the user's decision here.
- [ ] 4.2 The test copy `lio_result_0_refl_test` (2.2 GB) deleted when the user no longer needs it.
      Verify: the folder is gone.
