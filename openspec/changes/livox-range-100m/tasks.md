# Tasks

## 1. The value and its effect

- [x] 1.1 `settings/livox-vertical.toml`: both cut-offs 100.0 with their comments; the golden TOML regenerated; the
      Livox pin's literal updated with the value the test prints. Done when the unit tests pass and the check register
      shows the one changed pin call.
      Done 2026-11-25 (d12d6aa); ticked 2026-12-03. The Livox 3 manifest (2026-11-24) predates it: its end run fails
      until 1.3.
- [ ] 1.2 The effect: Livox 3 and Livox 4 with the new file; position differences to the results with 40 m
      (`tools/trajectory_seams.py`), the run check of each, the share of returns beyond 40 m in each recording. Done when
      the numbers and the clouds' paths are with the user.
- [ ] 1.3 After the user's look: the new Livox 3 manifest and baseline folder in their own commit (the old folder renamed
      with the date); `tools/end_runs.py` IDENTICAL against it; the step checks; the master reviewer on the push; archive.
