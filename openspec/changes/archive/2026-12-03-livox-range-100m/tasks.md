# Tasks

## 1. The value and its effect

- [x] 1.1 `settings/livox-vertical.toml`: both cut-offs 100.0 with their comments; the golden TOML regenerated; the
      Livox pin's literal updated with the value the test prints. Done when the unit tests pass and the check register
      shows the one changed pin call.
      Done 2026-11-25 (d12d6aa); ticked 2026-12-03. The Livox 3 manifest (2026-11-24) predates it: its end run fails
      until 1.3.
- [x] 1.2 The effect: Livox 3 and Livox 4 with the new file; position differences to the results with 40 m
      (`tools/trajectory_seams.py`), the run check of each, the share of returns beyond 40 m in each recording. Done when
      the numbers and the clouds' paths are with the user.
      Done 2026-12-03 (`experiments\livox_range_100m`, code 5435a83, one run each, no window at the time limit):
      returns beyond 40 m: Livox 3 0.014 %, Livox 4 0.086 %; 100 m against 40 m: Livox 3 at most 0.42 m (216 s),
      Livox 4 at most 0.77 m (178 s); run checks alike except Livox 4 at 100 m: 3 windows of gyro bias just over
      0.5 deg/s (298 s, worst 0.53), and at 40 m one loop edge dropped by the match check and a top speed of 1.89 m/s.
      The user's look (2026-12-03): "they are good".
- [x] 1.3 After the user's look: the new Livox 3 manifest and baseline folder in their own commit (the old folder renamed
      with the date); `tools/end_runs.py` IDENTICAL against it; the step checks; the master reviewer on the push; archive.
      2026-12-03: new manifest and baseline folder in eff3e82 (old folder raw data/livox/3_baseline_2026-12-03);
      `tools/end_runs.py --only livox3` at eff3e82: IDENTICAL 35 of 35. Step checks on master at 9a5c074: ALL HOLD; master reviewer on 5865f85..4ae68eb: nothing
      on this change. Archived.