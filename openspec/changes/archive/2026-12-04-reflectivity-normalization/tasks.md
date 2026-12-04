# Tasks

Every agent and every run needs the user's go that names it. Edits are made by the region agents in their standing
worktrees, on their own branches. The orchestrator merges after the step checks and the user's decision. Models:
building on Opus medium; the stops marked "judgment" on Fable high, for that step only.

## 1. The reference tool, level A (verification agent)

- [x] 1.1 `tools/reflectivity.py` on a finished result: the sensor's position per point (design D1), the normals from
      the thinned cloud (D2), the normalization (D3), the marks (D4), a copy of the merged cloud with the fields of D6.
      A missing trajectory, cloud or point times stops before writing and names what is missing.
      Verify: `tests/test_reflectivity.py` on made-up clouds:
      - one Lambertian plane seen from several positions: normalized values equal within 1 %;
      - two materials at a factor of 2: still 2 within 2 %;
      - a point at 80° marked grazing, keeping its raw value;
      - a value at the saturation value marked;
      - the written file: same points, same positions, the raw value in its field, the source folder unchanged;
      - a result missing its trajectory refused.
- [x] 1.2 Docs: the `tools/README.md` section. The proposed text for `checks/instruments.toml` goes in the hand-back,
      because that file is the orchestrator's.
      Verify: `python tools/build_docs_index.py --check` holds.
- [x] 1.3 Merge into the main tree after `python tools/region_owners.py --diff` (verification's files only) and
      `tools/step_checks.py` in the worktree.
      Verify: the step checks' last line on the main tree after the merge.
      Done 2026-12-03: merged into master (a887a24, follow-ups a986b5e, register 9a5c074); step checks on master: ALL HOLD.

## 2. The reading on a real recording (no dMapper run)

- [x] 2.1 The reference tool on the Livox 3 baseline result (`raw data/livox/3_baseline`, minutes):
      - the range reading and the views reading of design D8;
      - top views coloured by raw and by normalized reflectivity;
      - the LAZ for the user's look.

      Verify: the outputs in `experiments\reflectivity\livox3\` (`range.out`, `views.out`, the two pictures, the LAZ).
      2026-12-04: done with the defaults (k = 0), 4 min 43 s. `reflectivity.out` (the whole log), `range.out`,
      `views.out`, `top_raw.png`, `top_normalized.png` (mean of the reliable points per 5 cm pixel, the same points in
      both; `refl_topviews.py`), `scan_lio_merged.laz`. Reliable 60.6 %, no stable normal 23.4 %, near 14.6 %.
- [x] 2.2 Stop, numbers and pictures to the user (judgment). Verify: the user's decision is recorded here:
      - the parameters as they are;
      - a range factor (with its k);
      - other defaults;
      - or the change is dropped.
      2026-12-04, the user: the parameters as they are (k = 0); go with group 3.

## 3. The setting in dMapper (after 2.2; the agent of the region that owns the saving, per `owners.toml`)

- [x] 3.1 The settings of design D5: `OdometryConfig`, `TomlIO::POINTERS`, the `[output]` table in `CATEGORIES`,
      `[output]` in `not_odometry` of `odometry_settings_hash`; the two sensor files with their saturation value.
      Verify: a unit test loads and saves the table; a snapshot made with one `[output]` value is accepted with another;
      the golden TOML files regenerated with `LO_UPDATE_GOLDEN=1` in their own commit.
      2026-12-04: merged 4ecc325 (81a5187, golden a31a793); the sensor files' saturation values (L2 255, Livox 151, the
      user's decision) d159dfa, golden 7796e01. Tests: the table loaded and saved; a snapshot accepted with other
      `[output]` values.
- [x] 3.2 `src/domain/reflectivity.{h,cpp}` (design D1-D4, the parallel search of D2), called from `save_result`; the
      LAZ writer's extra fields (D6); the log line with the parameters and the shares of the marks.
      Verify: doctest cases with the same made-up known answers as 1.1; with the setting off every output file
      byte-identical (44_short against its manifest: IDENTICAL); with it on, the trajectories and point positions
      identical.
      2026-12-04: 8 doctest cases with the reference's known answers. 44_short with the setting off: every LAZ,
      trajectory, session and results file IDENTICAL; the written params TOML differs by the new `[output]` table only
      (the user accepted this as "off = identical"; the new manifests take it). With it on: positions, times,
      trajectories identical; the LAZ files gain the four fields (about 1.7x larger). Computed on the positions as
      written (0.1 mm; a constant, the user's decision).
- [x] 3.3 The C++ output against the reference tool on the same Livox 3 result with the same parameters.
      Verify: the normalized values agree within the stated tolerance for the points marked alike, and the marks agree
      for at least 99.9 % of the points.
      2026-12-04, on 44_short (saturation 255 in both): marks agree 100.0000 % of 1,734,375 points, normalized values
      identical, scale factor 0.936179 in both. Livox 3 (the 3.6 end run against `experiments\reflectivity\livox3`,
      `compare_cpp.out`): marks agree 100.0000 % of 38,912,317 points, normalized difference max 0, incidence max
      0.000°, positions, times and raw values equal; scale factor 0.935410.
- [x] 3.4 The cost: the saving's duration on 44 and Livox 3 with the setting off and on (the run's stage timing).
      Verify: both numbers reported.
      2026-12-04, 44_short: saving 1.8 s off, 3.6 s on (normals and scale 1.3 s). From the 3.6 end runs, setting on:
      44 saving 39.8 s (normals and scale 15.0 s), Livox 3 69.3 s (22.5 s). No off run of 44 and Livox 3 (its logs
      were overwritten); the on numbers taken as enough.
- [x] 3.5 Docs: `CLAUDE.md` (the output files and the setting), the guide's parameter table and output files, the
      sensor files' comments, `default_settings.toml`.
      Verify: `build_docs_index.py --check` holds.
- [x] 3.6 Merge after the step checks in the worktree; then the end runs of 44 and Livox 3 and 44_short against the old
      manifests (expected: only the LAZ files and the written settings file differ; positions checked equal), the
      Livox 3 cloud for the user's look, and the new baselines in their own commit after the user's go.
      Verify: the end runs' lines, the user's decision recorded here, the new manifests IDENTICAL on a repeat.
      2026-12-04: step checks on master (1d6e35c): FAILED only where expected (44_short's LAZ and params, the register)
      and one tool test, fixed (8ccbc4a, the user's decision (a)). End runs at 1d6e35c: 44, Livox 3, 44_short differ
      only in the LAZ files and the params TOML (16 of 35, 16 of 35, 4 of 11); merged clouds against the old baselines:
      X, Y, Z, time equal for every point (16,420,620 / 38,912,317 / 1,734,375), raw_intensity = old intensity. The
      user's look at the Livox 3 cloud and its cross sections (`experiments\reflectivity\livox3\sections\`): good; new
      baselines: the end-run results, old folders `*_2026-12-04`; the new manifests IDENTICAL on the new folders. The
      repeat at df09dec: end runs 44 IDENTICAL 35 files, Livox 3 IDENTICAL 35, 44_short IDENTICAL 11.

## 4. Close

- [x] 4.1 The check register recorded from a clean tree (additions only); the step checks; the master reviewer on the
      push; archive.
      Verify: the register's diff lists only added cases; the reviewer's report has no open defect.
      2026-12-04: register dd4631d (additions only); step checks at df09dec ALL HOLD; master reviewer on the push
      (a4a8b35): no defect of results, crashes or data; R25-R30 recorded in `docs/code-review-tracker.md`, R25 (the
      normal grid's memory on long caves) a known weakness, the user's remedy: region by region. Pushed b5f1834.
