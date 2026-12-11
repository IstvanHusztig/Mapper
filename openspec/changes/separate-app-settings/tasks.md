# Tasks

## 1. App settings

- [x] 1.1 `AppSettings` (view options, panels, analysis options) and its table-driven file, without ImGui. Verify: tests
      for a round trip of every entry, a missing file, a damaged file, an unknown key and a wrong type.
- [ ] 1.2 The GUI loads it at start-up and saves it on change and at exit (D4). Verify: by hand, theme and point size
      survive a restart.

## 2. The editor

- [x] 2.1 `setting_list` leaves out `lidar_odometry_debug_info`. Verify: a test that every section of D1's table is
      listed or left out as the table says, so a new section needs a decision.

## 3. Analysis options

- [x] 3.1 The Analysis menu in the toolbar; disabled during a run.
- [x] 3.2 A run's diagnostics come from the app settings (D3), with the log line for an ignored key; the result's
      parameters file records them. Verify: view-model tests for both directions.
- [x] 3.3 The per-term files saved with a GUI result (D5). Verify: a test with the option on and off.
- [ ] 3.4 GUI run of 44_short with the table off and on (user's go first). Verify: both match the manifest apart from the
      parameters file and the two CSV files; the added time and memory are reported.

## 4. Documents

- [x] 4.1 In `gui-target-layout`, its delta "Settings only from TOML files" still forbids a settings editor: bring it in
      line with its "Settings editor" requirement before that change is archived.
- [ ] 4.2 `CLAUDE.md` (Run, Settings and state) and the user guide: the two kinds of settings, the Analysis menu.
- [ ] 4.3 Full unit tests and, with the user's go, `tools/step_checks.py`.
