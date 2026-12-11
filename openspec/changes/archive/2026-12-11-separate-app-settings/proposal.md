# Proposal

## Why

One settings type and one file hold three different things: what makes the map (odometry, loop closure, passage fit,
consistency, output), what only looks into a run (logs, the per-term table, captures), and what only concerns the window
(`[misc] clear_color`). The new GUI makes this visible: its settings editor lists all of them together, while its own
choices (theme, colours, point size) are lost at every exit. The user asked for the per-term table to run only when its
option is set, and for app settings to be separated from odometry settings (2026-12-11).

## What Changes

- **Two kinds of settings**, sorted by one question, *can it change a result file?* (D1 has the full list):
  - **Run settings**: everything that can. They stay in the parameter file, as today, and in the pencil's editor.
  - **App settings**: the GUI's view and its analysis options. They get their own file, `app_settings.toml`, which the
    GUI reads at start-up and writes when one changes. The command line never reads it.
- **Analysis options in the GUI**, all off by default: the per-term table and the other window diagnostics. A GUI run
  computes one only when it is switched on there. A GUI run with the per-term table on also saves its two CSV files with
  the result; today it writes only log lines.
- **The command line is unchanged**: `[lidar_odometry_debug_info]` in a parameter file still works, for runs, replays
  and the tools. The GUI ignores the section and says so in the log when a file switches something on in it.
- **The view is remembered**: theme, colour mode, point size, edge shading, what is shown, the open panels.
- No parameter file becomes invalid and no result changes.

Not in this change: showing the per-term table in the node card or colouring the trajectory by it, "analyse this
stretch", the remaining probes (`per-term-probes`), and which run settings should exist at all (`settings-audit`).

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `gui-workflow`: adds the app settings and the analysis options.
- `processing-pipeline`: adds that run settings and app settings are kept apart.

## Impact

- Code: `src/presentation/gui` (app settings and their file, an Analysis menu, the editor's list, the per-term files in
  the view-model), `src/infrastructure/setting_list`, `src/domain/odometry_config.h` (grouping only), tests.
- Files: shipped parameter files keep every key. `app_settings.toml` is new, in the user's `%APPDATA%\dMapper`.
- Unchanged: the odometry settings hash, snapshots, captures, baselines, command line, tools.
- Needs `gui-target-layout` (its editor and View menu); archived after it.
