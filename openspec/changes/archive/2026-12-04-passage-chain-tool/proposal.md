# Proposal

## Why

The passage work places a blind stretch correctly on recording 9 (the recess on the return, the stairs at 3, 20 and
32 m; `passage-bridge-placed-first`, accepted 2026-12-02). But it runs only as a chain of experiment scripts outside the
repo (`experiments\passages\chain\scan_chain.py` and helpers in `experiments\passages\rec9\`).
- The paths to the repo, the executable and recording 9's settings are written into the code.
- Two of its measures assume one straight passage.
- Its tests are not in the suite.
- Its parts that came from the passage work (`passage_stations.py`, `along_check.py`) have not been reviewed line by
  line (master review R5). The fit has two open reporting defects (R3, R4).

The user decided on 2026-12-03 (`revisit-joint-fit` 3.2) the order C, D, A: first the chain as a supported tool (C),
then the fit on portions in Python (D), then the C++ stage in dMapper (A). This change is stage C. From it on, every new
scan, including the cave scans, can be corrected with one command from the repo, and stages D and A start from reviewed
code.

## What Changes

- **The chain in the repo:** `tools/passage_chain.py`, with the same eight steps as today's `scan_chain.py`: rests, IMU
  copy with the gyro bias removed, odometry, capture, stations, fit (the three stages of the accepted schedule), cloud,
  measures.
  - **No path written into the code:** the repo is the tool's own; the executable is found the way the verification kit
    finds it (`tools/kit_lib.py`) or given; the recording and the work folder are arguments.
  - **Settings from the shipped sensor file:** the chain writes its two settings files into the work folder from a
    sensor settings file (default `settings/livox-vertical.toml`) plus a fixed, documented list of changes:
    - gyro bias estimation off, and the acceleration offset held (random walk 1e-4);
    - the loop closure off for the odometry run, on for the capture;
    - the fine-time step off for the capture;
    - the odometry snapshot, the loop closure capture and the window diagnostics and verdicts on.

    Today these are copies kept beside recording 9 (`settings_bias_off_g.toml`, `settings_bias_off_lc_g.toml`); the
    derived files must equal them in every setting.
  - **The ends carried** (`extend_and_cloud9.py`) become part of the tool; the behaviour stays the chain's (rigid with
    the first and last fitted node), and the write-up's requirement of anchored joins (R25) is left to stage D.
- **The general measures and the recording-9 check apart:**
  - general, run on every recording: the odometry's run health, the motion reading per level, the stations' report,
    the fit's own report, the share of the walk not judged;
  - **recording 9 only**, a separate tool `tools/passage_check_rec9.py`: the walls against one straight axis
    (`wall_shape.py`), the yardstick along per moment (`along_moments.py`), the recess, stairs and four places
    (`four_places.py`, `stairs_sections.py`), the report card (`report_card.py`), the frame of fixed places
    (`fixed_places.py`). Its limits are the ones the user accepted on recording 9.
  - The chain's summary says which measures ran, and names a straight-axis measure as not valid on a passage that is
    not straight.
- **Tests in the suite:** the chain's own tests (`test_scan_chain.py`) and new ones on made-up recordings: the rests
  found, the IMU copy, the settings derived, a step skipped when its output exists, refusal below the free memory.
- **The review of R5:** `tools/passage_stations.py`, `tools/along_check.py`, the chain and the moved helpers, line by
  line; findings recorded in `docs/code-review-tracker.md`; the ones that change no result fixed here with a test each,
  the others to the user.
- **R3 and R4 fixed** in `tools/revisit_fit.py`, with a test each:
  - R3: a pair's class from the confirmed normal;
  - R4: the "after" costs of the last update of a level.

  Neither changes a fitted position (reporting only), and that is checked.
- **The gate:** the chain from the repo on recording 9 reproduces today's result (`chain\full_rec9`: the recess, the
  stairs, the walls, the report card) within stated limits, then the user's look.

Nothing in dMapper (C++) or `settings/` changes.

## Capabilities

### New Capabilities
- `passage-chain`: one command from the repo that corrects a recording's blind stretches with the stations and the
  revisit fit; the settings it derives; its general measures and the separate recording-9 check; its refusals.

### Modified Capabilities
(none)

## Impact

- **New in `tools/`:** `passage_chain.py`, `passage_check_rec9.py`, and the moved helpers (the ends carried, the
  measures). In the verification region, except the fit's and the stations' own files: `revisit_fit.py` is the
  back-end's, `passage_stations.py` the orchestrator's.
- **Tests:** `tests/test_passage_chain.py`, `tests/test_passage_check_rec9.py`; additions to `tests/test_revisit_fit.py`
  (R3, R4).
- **Docs:** `tools/README.md` (both tools), the guide's analysis tools, `docs/roadmap.md` (stage C),
  `docs/code-review-tracker.md` (R5's findings).
- **The experiment chain** in `experiments\passages\chain\` stays as the record; it is not deleted.
- **Cost:** about 1-2 days of agent work; one chain run of about 2 h for the gate (10 GB free memory needed).
