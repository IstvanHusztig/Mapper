# Design

## Context

- **Today's chain:** `experiments\passages\chain\scan_chain.py` (373 lines, tests `test_scan_chain.py`), eight steps.
  It writes into a work folder and skips a step whose output exists.
- **Written-in paths:**
  - `REPO`, `EXE`;
  - recording 9's two settings files in `rec9\bias\`;
  - helpers called by path from `rec9\`: `extend_and_cloud9.py` (the ends carried), `wall_shape.py`,
    `along_moments.py`, `fixed_places.py`;
  - helpers that insert those paths into `sys.path`.
- **Its settings** differ from `settings/livox-vertical.toml` in seven settings only:
  - `use_gyro_bias_estimation` false;
  - `imu_acceleration_offset_rw_mps2_sqrt_s` 0.0001;
  - `use_loop_closure` false for the odometry run;
  - `loop_closure_fine_time_placement` false for the capture run;
  - `save_odometry_snapshot`, `capture_loop_closure`, `log_window_diagnostics`, `log_window_verdict` true.
- **The fit and the stations** are already in the repo (`tools/revisit_fit.py`, back-end; `tools/passage_stations.py`,
  orchestrator; `tools/along_check.py`, verification).
- **The accepted result** to reproduce: `chain\full_rec9` (code 5908e75), with the inputs kept there. The fit takes
  about 2 h and 7.5 GB.

## Goals / Non-Goals

**Goals:** the chain as a supported tool, general and tested; the recording-9 measures apart; R3, R4 and the review
of R5; the gate on recording 9.

**Non-Goals:**
- Portions and anchored joins (stage D).
- Any change of the fit's maths or schedule.
- C++ (stage A).
- A change to `settings/`.

## Decisions

### D1. One tool, the steps unchanged

`tools/passage_chain.py` keeps `scan_chain.py`'s steps, their order, their outputs' names and the skip-when-present
rule. It is moved and cleaned, not rewritten: it is the accepted chain.
- The executable: `--exe`, else the repo's `out/build/x64-Release/bin/dMapper.exe` through `kit_lib`'s path handling.
- The repo is the tool's own folder's parent.

**Rejected:** folding the chain into `step_checks.py`'s kit. The chain is a user's tool, not a check.

### D2. Settings derived, never copied

`derive_settings(sensor_toml, role)` writes `odometry.toml` and `capture.toml` into the work folder: the sensor file's
text with the seven changes of the context applied, each with a comment naming the chain. The list is one constant in
the tool and is printed in the log.

A test compares the derived files with recording 9's two files, setting by setting (the fixture holds their values,
read once). `--settings` and `--settings-lc` stay as overrides for experiments, and the log says when they are used.

### D3. The general part and the recording-9 check

- **General, in `passage_chain.py`'s measure step:**
  - `run_health.py` on the odometry log;
  - the fit's `revisit_levels.csv` motion reading per level;
  - the stations' log (joins, what was not placed);
  - the fit's report (updates, last update, not held along);
  - the walked line's departure from a straight axis, as a number.
- **`tools/passage_check_rec9.py`:** `wall_shape`, `along_moments`, `four_places`, `stairs_sections`, `report_card` and
  `fixed_places`, moved from `rec9\` as one tool with subcommands, paths as arguments. Its limits are the ones accepted
  on recording 9 (`passage-bridge-placed-first` D4). It refuses a recording whose walked line departs from a straight
  axis beyond 0.5 m (the measure's own assumption), unless forced.
- `summary.md` lists the general measures, and points to the check when the recording is recording 9.

### D4. The ends carried

`extend_and_cloud9.py`'s carrying (rigid with the first and the last fitted node) moves into `passage_chain.py`
unchanged. Anchored joins (R25) are stage D's.

### D5. The review of R5 and the fixes

- **The review:** one review agent, read-only, on `passage_stations.py`, `along_check.py`, `passage_chain.py` and the
  moved helpers.
- **What gets fixed here:** findings that change no result, each with a test.
- **What goes to the user:** findings that would change a result. They are not fixed here.
- **R3:** the class from the confirmed normal.
- **R4:** the "after" costs of each level's last update.
- Both are reporting only: a test runs the fit on the test walk before and after and requires identical positions.

### D6. The gate on recording 9

The chain from the repo on recording 9 into a new work folder, about 2 h and 10 GB free. Its result is compared with
`chain\full_rec9`.

Same code and same inputs should give the same numbers. The fit is deterministic for the same inputs, but the odometry
depends on timing (`real_time_threshold`), so small differences are possible. The limits:
- recess edges between the passes within 0.13 / 0.11 m (`fit_d29`'s) and the recess within 5 cm of `full_rec9`'s;
- the stairs pass;
- the walls' agreement within 0.2 cm of `full_rec9`'s;
- the report card not worse.

Then the user's look.

## Risks / Trade-offs

- **[The odometry run differs by timing]** → the time-limit count is reported; the limits of D6 allow small
  differences; if a window hits the time limit, the run is repeated on an idle machine.
- **[Moving the helpers breaks the experiment scripts that import them by path]** → the experiment folder keeps its
  copies; nothing there is deleted.
- **[The review finds a defect that changes a result]** → it goes to the user, as a decision, and is not fixed silently
  here.
- **[A cave recording without rests]** → the chain stops and says so, as today. A rule without rests is stage D's
  design question.
