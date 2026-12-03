# Tasks

Every agent and every run needs the user's go that names it. The tool is in the verification region (`tools/**`); its
agent works in a standing worktree on its own branch, and the orchestrator merges after the step checks and the user's
decision. Models: building on Opus medium; the stop marked "judgment" on Fable high, for that step only.

## 1. The tool, level A (verification agent)

- [ ] 1.1 `tools/reflectivity.py`: the sensor's position per point (design D1), the normals from the thinned cloud
      (D2), the normalization (D3), the marks (D4) and the written file (D5); a missing trajectory, cloud or point
      times stops before writing and names what is missing.
      Verify: `tests/test_reflectivity.py` on made-up clouds:
      - one Lambertian plane seen from several positions: normalized values equal within 1 %;
      - two materials at a factor of 2: still 2 within 2 %;
      - a point at 80° marked grazing, keeping its raw value;
      - the written file: same points, same positions, the raw value in its extra field, the source folder unchanged;
      - a result missing its trajectory refused.
- [ ] 1.2 Docs: the `tools/README.md` section (what it does, options, marks, what it is not). The proposed text for the
      guide's analysis tools row and for the entry in `checks/instruments.toml` goes in the hand-back, because those
      files are the orchestrator's; the orchestrator writes them.
      Verify: `python tools/build_docs_index.py --check` holds; `python checks/check_register.py` exits 0 after the
      orchestrator's entry.
- [ ] 1.3 Merge into the main tree after `python tools/region_owners.py --diff` (verification's files only) and
      `tools/step_checks.py` in the worktree (all hold; the register shows additions only).
      Verify: the step checks' last line on the main tree after the merge.

## 2. The reading on a real recording

- [ ] 2.1 The tool on the Livox 3 baseline result (`raw data/livox/3_baseline`, minutes, no dMapper run):
      - the range reading and the views reading of design D6;
      - top views coloured by raw and by normalized reflectivity;
      - the written cloud's path for the user's look in CloudCompare.

      Verify: the outputs in `experiments\reflectivity\livox3\` (`range.out`, `views.out`, the two pictures, the LAZ).
- [ ] 2.2 Stop, numbers and pictures to the user (judgment). Verify: the user's decision is recorded here:
      - A is good as it is;
      - a range factor is to be set (with its k);
      - level B or C is to be proposed;
      - or the change is dropped.

## 3. Close

- [ ] 3.1 The check register recorded from a clean tree (additions only); the master reviewer on the push; archive.
      Verify: the register's diff lists only added cases; the reviewer's report has no open defect.
