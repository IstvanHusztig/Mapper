## MODIFIED Requirements

### Requirement: Live point cloud preview
While a run's odometry is going, the GUI SHALL show a thinned point cloud of every window the odometry has finished, placed with that window's optimized trajectory and coloured by the chosen colour mode (height by default). When the run has finished and its result is saved, the GUI SHALL replace the preview with the saved result, read through the result loader (requirement "A saved result opens in the result view"), so the view shows what was saved. Building and drawing the preview SHALL NOT change the processing or its results, and SHALL NOT noticeably slow the run.

#### Scenario: Cloud grows during a run
- **WHEN** the user processes `44_short` in the GUI
- **THEN** the view shows the point cloud growing along the trajectory while the odometry runs

#### Scenario: Final map after post-processing
- **WHEN** a run with loop closure has finished
- **THEN** the view shows the saved result's cloud, placed with the corrected trajectory

#### Scenario: Results unaffected
- **WHEN** the GUI processes `44_short` with `settings/l2-vertical.toml` with the preview shown and edge shading on
- **THEN** every output file compares identical with the `44_short` manifest, and the run time stays within 1.3 times the CLI's

### Requirement: Trajectory shown during a run
While a run's odometry is going, the GUI SHALL draw the trajectory of the windows the odometry has finished only, with the cross at the last finished pose. During loop closure, consistency and saving it SHALL keep showing that trajectory. When the run has finished and its result is saved, the GUI SHALL show the saved final trajectory, read through the result loader. The GUI SHALL NOT read a window's poses while the run may still change them, and drawing SHALL NOT change the processing or its results.

#### Scenario: Trajectory grows with the processing
- **WHEN** the user processes `44_short` in the GUI
- **THEN** the drawn trajectory grows window by window with the odometry, and the cross is at the end of the processed part, not at the end of the recording

#### Scenario: Final trajectory after post-processing
- **WHEN** a run with loop closure has finished
- **THEN** the drawn trajectory is the corrected one, as saved

#### Scenario: Results unaffected
- **WHEN** the GUI processes `44_short` with `settings/l2-vertical.toml`
- **THEN** every output file compares identical with the `44_short` manifest

### Requirement: No result editing or partial export in the GUI
The GUI SHALL NOT offer exporting parts of a result, writing RESSO pose files, or moving parts of the trajectory by
hand. Marking a section of a result (design D28 of `per-term-probes`) SHALL NOT change the trajectory or a point cloud.
Besides the result folder written by a run, the GUI SHALL write only into a result's own subfolders: the overview of its
cloud, the marks with what was found on them, and the report the person saves; no file of the result itself SHALL change.

#### Scenario: After a run
- **WHEN** a run has finished
- **THEN** the GUI shows the trajectory, and there is no export or editing action

#### Scenario: A result with marks
- **WHEN** the person marks a section of a result and saves the report
- **THEN** the result's own files have the same hashes as before, and the marks and the report are in subfolders of it

### Requirement: Limited redraw rate
The GUI SHALL redraw its window only when something to show has changed: an input, a change of the run's state, a new
finished window, a new log line, a running camera transition, more of a result loaded, or the full-detail frame that
follows a camera move in the result view. While a run is going it SHALL redraw at most about 10 times per second, except
while the user drags in the view. Processing in the GUI SHALL therefore take about as long as the same run through the
CLI, and its result SHALL be identical to the CLI's.

#### Scenario: GUI run of the short reference dataset
- **WHEN** the GUI processes `44_short` with `settings/l2-vertical.toml` loaded, on an otherwise idle computer
- **THEN** the elapsed time recorded in the results JSON is at most 1.3 times the CLI's elapsed time for the same run, and every output file compares identical with the `44_short` manifest

#### Scenario: Idle window
- **WHEN** no run is going, nothing is loading and the user doesn't interact with the window
- **THEN** the GUI does not redraw

#### Scenario: The camera moves in the result view
- **WHEN** the person moves the camera over a result with marked sections loaded at full density
- **THEN** every frame draws the overview and the marked sections whole, nothing vanishes while moving, and when the camera stops no more frames are drawn

### Requirement: Run panel workflow
The GUI SHALL offer a run panel with, in this order: the parameter file with a Load action, the recording folder with
a Load action (also Ctrl+O), and a Start processing action; and an Open result action that opens a saved result in the
result view. Picking a recording folder SHALL NOT start processing. Start processing SHALL load the recording, process
it and save the result in one go; it SHALL be disabled while no recording folder is picked and while a run is going.
Processing SHALL be possible without loading parameters first, using the start-up settings. The GUI SHALL NOT offer
another way to start processing, and none to load a recording without processing it or to process loaded data again.
Open result SHALL NOT process anything and SHALL NOT need the recording.

#### Scenario: Parameters, then data
- **WHEN** the user loads `settings/l2-vertical.toml` in the run panel, picks `44_short` and presses Start processing
- **THEN** the result folder is identical to the CLI's result for `44_short` with that file

#### Scenario: Picking a folder does not start
- **WHEN** the user picks a recording folder
- **THEN** the panel shows the folder, nothing is processed, and Start processing becomes available

#### Scenario: No recording picked
- **WHEN** the GUI has started and no recording folder is picked
- **THEN** Start processing is disabled

#### Scenario: A saved result opened
- **WHEN** the program is started anew and the person opens a saved result whose recording folder is gone
- **THEN** the result view shows its map and trajectory, and nothing is processed

### Requirement: Result card after a run
When a run has been saved, the GUI SHALL show where the result was saved with an action that opens that folder, the
trajectory's length, the run's duration, the number of loops closed, the passage fit's outcome per portion when that
stage ran, and the number of windows with a verdict flag. The values SHALL be the ones the run logged and saved, not
recomputed by the GUI. The finished run SHALL be shown in the result view through the same loader as a saved result.

#### Scenario: A finished run
- **WHEN** a run of `44_short` has been saved
- **THEN** the run panel shows the `lio_result_<n>` folder, the path length and the duration as in the results JSON,
  and the open-folder action opens that folder

#### Scenario: The finished run in the result view
- **WHEN** a run has been saved
- **THEN** the result view shows what the loader reads from its folder, the same as when that result is opened later

### Requirement: App settings are kept apart from run settings
The GUI SHALL keep its own settings (theme, colour mode, trajectory colouring, point size, edge shading, what the view
shows, the open panels and the log's height, the analysis options, and the result view's limits: the overview's points, its finest and coarsest grid, whether marked
sections are loaded at full density and the marked points) in a file
of their own in the user's application-data folder. It SHALL read the file at start-up and save it when a setting
changes. A missing, unreadable or partly wrong file SHALL leave the default of each setting it doesn't give, with a log
message, and SHALL NOT stop the GUI. Loading a parameter file SHALL NOT change an app setting, and the settings editor
SHALL NOT list one. Every app setting a person sets SHALL be in one Settings window, opened from the menu button (☰) at
the toolbar's right end; that menu SHALL also hold Lock Z and the axes in the map, and nothing else: the fixed views are the view
cube's, the rotation centre is its key's (the user, 2026-12-15). The View
and Analysis menus MAY stay as quick ways to the same settings.

#### Scenario: All settings in one place
- **WHEN** the person opens the menu (☰) and chooses Settings...
- **THEN** one window shows the view's, the theme's, the result view's and the analysis settings, each changed value
  is saved, and the run's settings are not among them

#### Scenario: The view is remembered
- **WHEN** the user sets the light theme and a point size of 4 pixels, closes dMapper and opens it again
- **THEN** the theme is light and the point size 4 pixels

#### Scenario: A damaged file
- **WHEN** `app_settings.toml` can't be read
- **THEN** the GUI opens with its defaults and the log says why

#### Scenario: A stronger machine
- **WHEN** the person raises the points drawn while the camera moves to 10 million
- **THEN** the result view draws up to 10 million points while moving, and the setting is kept at the next start

### Requirement: Analysis runs only when switched on
The GUI SHALL offer the window record before a run, on by default, and the stage timing, off by default (and, once the
later stages' probe points of `per-term-probes` I4 and I5 exist, their options, until a replay can give them); a GUI run SHALL compute one only when it was on at the run's start. The
odometry's diagnostics (the per-term table, window verdicts, window noise, window diagnostics, iteration convergence)
SHALL be asked of a marked section in the result view instead, from the rows the run saved or from a replay of the
section from its record. Diagnostics of the loaded parameter file SHALL NOT switch anything on in the GUI; when the
file switches one on, the log SHALL say that the GUI ignores it. An analysis option SHALL NOT change the trajectory or
the point clouds. The options SHALL NOT be changeable while a run is going. An app settings file that still holds the
options that moved SHALL load without error, and its window record value SHALL be kept; a run with the record off SHALL
say so in the log.

#### Scenario: Off by default
- **WHEN** a recording is processed in the GUI with the analysis options as they start
- **THEN** the result holds one window record, no per-term table is computed and the result folder holds neither CSV file of it

#### Scenario: The per-term table switched on
- **WHEN** the person asks the Analysis menu in the result view for the per-term table of a marked section of that result
- **THEN** the section is replayed from the record, the table equals that of `dMapper --replay-from` on the same record and windows with `log_window_terms = true`, bit for bit, and the trajectory and point clouds are unchanged

#### Scenario: A parameter file that asks for diagnostics
- **WHEN** the loaded file has `log_window_terms = true`
- **THEN** the run computes no table and the log says that the file's setting was ignored

## ADDED Requirements

### Requirement: A saved result opens in the result view
The GUI SHALL open a saved result, also after a restart and without the recording or its cache, from the result's
folder alone: an overview of the whole map, the final trajectory coloured by window verdict, and the places to check.
The overview SHALL be built from the saved final cloud at a result's first opening and saved in a subfolder of the
result, and read from there afterwards. It SHALL be thinned by the cloud's shape between a finest and a coarsest grid
(app settings), as design D28 of `per-term-probes` describes: the inside of large flat surfaces toward the coarsest
grid; lines, small objects, creases and the rims of surfaces at the finest; each kept point a measured point, in time
order. With the two grids equal it SHALL hold the uniform grid's points. Above the points drawn while the camera moves
it SHALL be made coarser in that design's order and SHALL NOT drop a part of the walk, and the view SHALL name the
grids used when they are not the two asked for. An overview saved with other grids SHALL be built again. Which points are loaded at full density, what is drawn while the camera moves
and after it stops, and the app settings behind them are as `solve-probes` requires ("The GUI opens the end result and
shows where to look"), with design D28 of `per-term-probes`: full density only for the sections marked for
analysis, when that option is on, at most the marked points in all, the least recently used section dropped at that
limit; every frame draws the overview and the marked sections whole. On the reference machine named in design D28 of `per-term-probes`, with the default settings, the view SHALL
meet the limits that design gives: 95 % of the frames within 33 ms, moving or not; a marked section of the trajectory
at full density within 6 s. Reading a result, building its overview,
the report and the search for passes SHALL run off the main thread; besides drawing, the result view's work on the main
thread SHALL stay below 2 ms per frame on the reference result of design D28 (the Livox 4 result of 56 million points).

#### Scenario: A large result
- **WHEN** a result of 56 million points is opened on the reference machine with the default settings
- **THEN** the overview is shown first, and while the camera moves 95 % of the frames take at most 33 ms

#### Scenario: A wall and a rail
- **WHEN** a result that holds a large flat wall with a rail in front of it is opened with a finest grid of 2.5 cm and a coarsest of 10 cm
- **THEN** the inside of the wall is shown on the 10 cm grid, and the rail and the wall's border on the 2.5 cm grid

#### Scenario: A doubled wall
- **WHEN** the result holds two images of a wall 8 cm apart, with the flat limit at its default (0.03 m)
- **THEN** that wall is not shown on the coarsest grid

#### Scenario: Both grids equal
- **WHEN** the finest and the coarsest grid are both 5 cm
- **THEN** the overview holds one point per 5 cm voxel, the first in time order, as a uniform grid gives

#### Scenario: More points than are drawn while moving
- **WHEN** the overview at the two grids would hold more points than are drawn while the camera moves
- **THEN** it is made coarser over the whole walk, the end of the walk is shown as densely as its start, and the view names the grids used

#### Scenario: Opened a second time
- **WHEN** a result is opened again after its overview was saved
- **THEN** the overview is read from its subfolder, and no point of the full cloud is read before it is shown

#### Scenario: A marked section of a large result
- **WHEN** full density for marked sections is on and the person marks a section of the trajectory
- **THEN** only the chunk files that cover the section's times are read, only the section's points are kept, the section is drawn at full density in place of the overview's points there, and nothing else is loaded at full density

#### Scenario: Over the marked points
- **WHEN** a new section would bring the marked sections over the marked points
- **THEN** the section used longest ago goes, the overview's points come back there, and a single section larger than the marked points is thinned evenly in time

### Requirement: Mark a section and read its card
In the result view the person SHALL be able to mark a section, at any time and whether or not the readings flag it, as
a spot on the cloud or a section of the trajectory from one node to another, with a symptom and a note, to undo it and
to see that it was saved; and SHALL see, for a marked section or a place to check, its card as
`solve-probes` requires ("The GUI opens the end result and shows where to look"). Picking a node SHALL work as before.
Marks and what was found on them SHALL be saved with the result and shown when it is opened again, drawn only on the
result they were made on.

#### Scenario: A mark where nothing was flagged
- **WHEN** the person marks a section of the trajectory where every window is green
- **THEN** the mark is saved with its symptom, note and "no automatic warning here", and its card opens

#### Scenario: Picking a node
- **WHEN** the person picks a node outside the mark mode
- **THEN** the view shows its window as before
