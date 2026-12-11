# Spec Delta

## REMOVED Requirements

### Requirement: Start menu workflow
**Reason**: The menu bar goes; the run is set up and started from the run panel, and starting is its own action.
**Migration**: Use the run panel: load a parameter file (optional), pick a recording folder (Ctrl+O), press Start
processing. See "Run panel workflow".

### Requirement: Remaining view options
**Reason**: The menu bar and the separate progress window go; their options move to the toolbar and the run panel, and
the background colour comes from the theme.
**Migration**: The view options are toolbar buttons with the same keys; Lock Z is in the toolbar's "more" menu;
`[misc] clear_color` still loads and is ignored. See "Toolbar and view options" and "Dark and light theme".

## ADDED Requirements

### Requirement: Run panel workflow
The GUI SHALL offer a run panel with, in this order: the parameter file with a Load action, the recording folder with
a Load action (also Ctrl+O), and a Start processing action. Picking a recording folder SHALL NOT start processing.
Start processing SHALL load the recording, process it and save the result in one go; it SHALL be disabled while no
recording folder is picked and while a run is going. Processing SHALL be possible without loading parameters first,
using the start-up settings. The GUI SHALL NOT offer another way to start processing, and none to load data without
processing it or to process loaded data again.

#### Scenario: Parameters, then data
- **WHEN** the user loads `settings/l2-vertical.toml` in the run panel, picks `44_short` and presses Start processing
- **THEN** the result folder is identical to the CLI's result for `44_short` with that file

#### Scenario: Picking a folder does not start
- **WHEN** the user picks a recording folder
- **THEN** the panel shows the folder, nothing is processed, and Start processing becomes available

#### Scenario: No recording picked
- **WHEN** the GUI has started and no recording folder is picked
- **THEN** Start processing is disabled

### Requirement: Run states are shown in the window
The GUI SHALL show the state of the run inside its window, without a message box: nothing loaded (what to do first),
running (the stages), finished (the result card), and failed or refused (the reason). A run the settings refuse, a
recording that cannot be loaded and a run that fails SHALL each show their reason in the run panel and in the log
panel, and SHALL leave the GUI ready for another run.

#### Scenario: Refused by the settings
- **WHEN** the loaded settings switch the passage fit on without loop closure and the user presses Start processing
- **THEN** nothing is processed, the run panel shows the refusal's reason, the log panel has it as an error, and no
  message box opens

#### Scenario: Recording cannot be loaded
- **WHEN** the user starts a run on a folder without a usable recording
- **THEN** the run panel names the folder and the cause, and Start processing is available again

### Requirement: Result card after a run
When a run has been saved, the GUI SHALL show where the result was saved with an action that opens that folder, the
trajectory's length, the run's duration, the number of loops closed, the passage fit's outcome per portion when that
stage ran, and the number of windows with a verdict flag. The values SHALL be the ones the run logged and saved, not
recomputed by the GUI.

#### Scenario: A finished run
- **WHEN** a run of `44_short` has been saved
- **THEN** the run panel shows the `lio_result_<n>` folder, the path length and the duration as in the results JSON,
  and the open-folder action opens that folder

### Requirement: Read-only summary of the loaded settings
The GUI SHALL show, for the active settings, the file they came from, whether loop closure, the passage fit and the
consistency pass are on, and the version warning when the file's version does not match the program's. The summary
SHALL NOT let the user change a value.

#### Scenario: After loading a file
- **WHEN** the user loads a parameter file with loop closure on and consistency off
- **THEN** the summary names the file and shows loop closure on and consistency off, and none of it can be edited

### Requirement: Settings editor
Beside the parameter file's Load action the run panel SHALL have a pencil without a text that opens a list of the active
settings, grouped and named as in a parameter file, with a search, and for each a description of what it is for when the mouse
rests on it (the user, 2026-12-11). A setting that is on or off
SHALL have a switch; a number SHALL have a field that takes only a number, a whole one where the setting is whole; a text
a text field. The changes SHALL take effect on Apply only, which SHALL also save them in the loaded file (the user,
2026-12-11), leaving the rest of the file, its comments too, as it is. If they can't be saved they SHALL hold until
another file is loaded, with the file's name marked as edited and the reason shown. The editor SHALL NOT open while a run is going.

#### Scenario: A setting edited
- **WHEN** the user opens the editor, turns loop closure off and presses Apply
- **THEN** the summary shows loop closure off, the file holds the new value, the next run goes without loop
  closure, and the result's parameter file says so

#### Scenario: Cancel
- **WHEN** the user changes a value and presses Cancel
- **THEN** the settings are as before

### Requirement: Toolbar and view options
The GUI SHALL offer, in a toolbar above the view: Reset (the fixed views are set by the view cube, by their keys and
in the "more" menu), orthographic projection, Show point cloud, Show trajectory, Show view cube and scale bar, the theme,
and a menu "View" with the colour modes, the point size (1 to 10 pixels) and the edge shading's strength. Lock Z and the program's version SHALL be reachable from the
toolbar. Every toolbar action with a key SHALL name the key in its tooltip. There SHALL be no menu bar, no Info window
and no separate progress window.

#### Scenario: Toolbar
- **WHEN** the GUI has started
- **THEN** the window shows the run panel, the toolbar, the view, the log panel and the status bar, and no menu bar

#### Scenario: A view key
- **WHEN** the user presses T with the pointer over the view
- **THEN** the view changes to the top view, as the Top button does

### Requirement: No system title bar
On Windows the window SHALL have no title bar of the system. The toolbar SHALL have minimize, maximize or restore, and
close at its right end, and the window SHALL be moved by the toolbar's empty part. Resizing at the edges, snapping to the
screen's edges and double click to maximize SHALL work as with a title bar. The window's title SHALL still be the one the
taskbar shows.

#### Scenario: Moving and closing
- **WHEN** the user drags the empty part of the toolbar, then presses the close button at its right end
- **THEN** the window moves with the mouse, and then closes as with the system's close button

### Requirement: Dark and light theme
The GUI SHALL offer a dark and a light theme, switched in the toolbar; the theme SHALL set every colour of the window,
the view's background included. `[misc] clear_color` of a parameter file SHALL still load and SHALL NOT change the
view. Text against its background SHALL have a contrast of at least 4.5:1 in both themes.

#### Scenario: Switching the theme
- **WHEN** the user switches from the dark to the light theme
- **THEN** the panels, the view's background, the overlays and the log change together, and the run goes on unchanged

#### Scenario: A file with another clear colour
- **WHEN** the user loads a TOML whose `[misc] clear_color` differs from the current one
- **THEN** the file loads and the view's background stays the theme's

### Requirement: Colour modes and edge shading
The GUI SHALL colour the point cloud by height, x, y, reflectivity, recording time or distance from the sensor, chosen in
a menu of the toolbar whose button is marked as one (the user, 2026-12-11), and SHALL
show a legend with the colour ramp and the values at its ends. The reflectivity shown SHALL be the recorded value (the
normalized one exists only in the saved result), and the legend SHALL say so. It SHALL offer edge shading, which darkens the cloud
where the depth seen from the camera jumps, with a strength from none to full; switching it or the colour mode SHALL
NOT need the cloud to be read again.

#### Scenario: Edge shading
- **WHEN** the user switches edge shading on and raises its strength
- **THEN** the walls' outlines darken at once, and the colours elsewhere stay

#### Scenario: Colour by reflectivity
- **WHEN** the user chooses reflectivity
- **THEN** the cloud is coloured by its points' reflectivity and the legend shows that range

### Requirement: Picked node shows its window
A click on the trajectory in the view SHALL pick the nearest node and show its window's number, its time from the
start, and that window's verdict readings where the run has them. A click elsewhere SHALL clear the pick. The status
bar SHALL show the picked node.

#### Scenario: Picking a node
- **WHEN** a run has finished and the user clicks on the trajectory
- **THEN** a marker appears on the nearest node with its window's number and time, and the status bar names it

#### Scenario: A window without readings
- **WHEN** the picked node's window has no verdict readings
- **THEN** the number and the time are shown and the readings are marked as not measured

### Requirement: Trajectory coloured by window verdict
The GUI SHALL be able to colour the trajectory by each window's verdict, and SHALL do so from its start (the user,
2026-12-11): green for windows without a flag, orange for flagged windows and for windows in which the LiDAR did not hold
the travel, red for windows bent severely. The colours SHALL differ
in lightness as well as hue, and a legend SHALL name them. It SHALL use the readings the run produced and SHALL NOT
compute a verdict of its own.

#### Scenario: A run with a flagged window
- **WHEN** a finished run has a window flagged as bent
- **THEN** that window's part of the trajectory is drawn in orange, in red if it is bent severely, and the legend names it

### Requirement: View cube, scale bar and status bar
The view SHALL show a cube in its upper right corner that turns with the map: its faces named after the fixed views, the
map's x, y and z axes along its edges (dMapper has no north, so no compass letter). A click on a face SHALL set that
face's view, and a click on one of its cut corners the isometric view from that corner. The cube SHALL stay within its corner in every view. The view SHALL show a scale bar with its length in
metres in orthographic projection only. The status bar SHALL show the number of points drawn, the picked node, the
active parameter file and the program's version.

#### Scenario: A click on the cube
- **WHEN** the user clicks on the cube's face "Top"
- **THEN** the view changes to the top view, as the Top button does, and the cube then shows that face

#### Scenario: A click on a corner of the cube
- **WHEN** the user clicks on the cut corner between the faces "Top", "Front" and "Left"
- **THEN** the map is seen from that corner, upright, with the three faces turned alike

#### Scenario: Perspective view
- **WHEN** orthographic projection is off
- **THEN** no scale bar is shown

#### Scenario: Orthographic view
- **WHEN** orthographic projection is on and the user zooms
- **THEN** the scale bar's length in metres follows the zoom

### Requirement: Text is sized for the screen
The GUI's text and controls SHALL scale with the screen's content scale, so that they have the same physical size and
are sharp on a high-resolution screen, also after the window moves to another screen.

#### Scenario: A screen at 200 %
- **WHEN** the GUI runs on a screen with a content scale of 2
- **THEN** its text is twice as many pixels high as at a scale of 1, and not blurred

## MODIFIED Requirements

### Requirement: Settings only from TOML files
The GUI SHALL change processing settings only by a loaded file or in the settings editor ("Settings editor"), and SHALL NOT offer presets. At start-up the settings SHALL be the built-in defaults, overlaid by `default_settings.toml` from the exe folder. Each TOML file the user loads SHALL replace them by the built-in defaults overlaid by that file alone, as in the CLI; a file that can't be loaded SHALL change nothing.

#### Scenario: Convention flags are kept
- **WHEN** a loaded TOML sets `fusionConventionEnu = true`
- **THEN** that value is used for processing, and no window resets it

#### Scenario: A second file
- **WHEN** the user loads a TOML that switches a stage on, then another one that doesn't name that stage
- **THEN** the stage is at its built-in default, as in a CLI run with the second file

### Requirement: Active parameter file is shown
The GUI SHALL show which parameter file the current settings came from, in the run panel and in the status bar, also
while a run is going. It SHALL show the start-up `default_settings.toml` if no other file was loaded, the last loaded
file after a Load, or "built-in defaults" if no file was loaded at all. While a run is going it SHALL show the file
that run started with.

#### Scenario: After loading a file
- **WHEN** the user loads `l2-vertical.toml` and then starts processing
- **THEN** the run panel and the status bar both name `l2-vertical.toml`

### Requirement: Application name and window title
The application SHALL be named dMapper. The executable SHALL be `dMapper` (`dMapper.exe` on Windows), and the GUI window title SHALL be exactly "dMapper v 0.1": the name and dMapper's version, without a folder name. The GUI's texts (dialogs, tooltips) SHALL NOT refer to other products' workflows, such as Mandeye or HDMapping's registration steps.

#### Scenario: Window title during a run
- **WHEN** the GUI has started and a recording folder has been picked and is being processed
- **THEN** the window title still reads exactly "dMapper v 0.1"

#### Scenario: Folder dialog
- **WHEN** the user chooses the recording's Load action in the run panel
- **THEN** the folder dialog asks for a recording folder (lidar*.laz + imu*.csv) and does not mention Mandeye

### Requirement: Limited redraw rate
The GUI SHALL redraw its window only when something to show has changed: an input, a change of the run's state, a new
finished window, a new log line, or a running camera transition. While a run is going it SHALL redraw at most about 10
times per second, except while the user drags in the view. Processing in the GUI SHALL therefore take about as long as
the same run through the CLI, and its result SHALL be identical to the CLI's.

#### Scenario: GUI run of the short reference dataset
- **WHEN** the GUI processes `44_short` with `settings/l2-vertical.toml` loaded, on an otherwise idle computer
- **THEN** the elapsed time recorded in the results JSON is at most 1.3 times the CLI's elapsed time for the same run, and every output file compares identical with the `44_short` manifest

#### Scenario: Idle window
- **WHEN** no run is going and the user doesn't interact with the window
- **THEN** the GUI does not redraw

### Requirement: Live point cloud preview
While a run's odometry is going, the GUI SHALL show a thinned point cloud of every window the odometry has finished, placed with that window's optimized trajectory and coloured by the chosen colour mode (height by default). When the run has finished, the GUI SHALL rebuild the preview once from the final, post-processed trajectory, so it matches the saved result. Building and drawing the preview SHALL NOT change the processing or its results, and SHALL NOT noticeably slow the run.

#### Scenario: Cloud grows during a run
- **WHEN** the user processes `44_short` in the GUI
- **THEN** the view shows the point cloud growing along the trajectory while the odometry runs

#### Scenario: Final map after post-processing
- **WHEN** a run with loop closure has finished
- **THEN** the preview is rebuilt from the corrected trajectory

#### Scenario: Results unaffected
- **WHEN** the GUI processes `44_short` with `settings/l2-vertical.toml` with the preview shown and edge shading on
- **THEN** every output file compares identical with the `44_short` manifest, and the run time stays within 1.3 times the CLI's
