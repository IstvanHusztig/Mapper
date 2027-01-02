# Region: gui

<!-- docs-nav -->
> [dMapper docs](../README.md) › Region knowledge files · [All documents](../README.md) · [Regions](README.md)

The window `dMapper.exe` and the result view: the run panel, the tabs, the toolbar, the log, the 3D view and everything a
person does with a saved result (places to check, notes, full-density sections, export, merging two results), and the
Downloader tab (scans fetched from a dLidar). A region of its own since
2026-12-23 (the user's decision; one job, not to be split for its size).

## Contract

The window and the result view: they show a run and a saved result as they are, take the user's input, join two results
into a new one, copy scans from a dLidar, and never change a number of the processing.

**Takes**
- From the orchestrator: `OdometryPipeline` with its ports, the settings and their refusals, `ProgressReporter`, the
  settings list and its descriptions (`setting_list`), `setting_file` for saving an edit.
- A saved result folder (`lio_result_<n>` or a CLI output folder): the trajectory, the window record, the parameters file
  and the chunk clouds.
- The user's mouse, keys and dialogs.
- A dLidar's scans, through `RemoteLogin` / `PasswordStore` and the network search (the Downloader).

**Gives**
- The window, the live preview and the trajectory while a run goes, the result view, its places and notes
  (`places_to_check.json` in the result folder), the overview (`overview/overview.bin` in the result folder), a place
  exported as LAZ, the session log file, the window's own settings (`%APPDATA%\dMapper\app_settings.toml`).
- Scans copied into the destination folder, each in a folder of its own, and a Processing tab, started, for each ticked for
  processing, once all downloads have ended. Nothing on dLidar is written; the password goes only to Windows' password
  store.
- Two open results merged into one new result folder (`merged_result_<n>`, change `merge-two-clouds`), written by
  `src/infrastructure/merged_result.*` after the user's look at a preview tab; the two results are only
  read. The fit is `src/domain/cloud_merge.*` (back-end).

**What the others rely on**
- For the same input and settings a run started in the window gives the same result as the command line's.
- The preview and the trajectory read a run's windows only inside `GuiProgress::read_finished_windows`, only during the
  odometry; during a run the window draws at most about 10 frames per second, because a slower run would change results
  through `real_time_threshold_seconds`. Idle it draws nothing.
- While a run computes the Downloader's copying waits (`hold_others`), and `continue_run` waits until it has stopped.
- The PC does not go to sleep by itself while a scan is copied or processed or waits for its turn (`KeepAwake`, asked
  once a frame by `App::follow_runs` from `GuiViewModel::must_stay_awake`); not while the run is paused and nothing is
  copied. The screen may turn off; the lid, the sleep button and an empty battery still put it to sleep, and on battery
  Windows may after a while (plug it in for long jobs).
- A copy that goes on after an interruption reads the last 64 MB again (after a power cut that part can be empty
  although the size is right) and writes over them in place: the file never gets shorter. Within one running dMapper it
  goes on exactly where the connection was lost (`WrittenHere`: only what is forced to the disk counts, an interrupted
  copy is forced to the disk first; if that fails, the last 64 MB are read again). Each file is forced to the disk every 32 MB and at its end (`DurableFile`). A point cloud
  whose end is missing is deleted on the PC and copied again by the next Start. Host names are compared without regard
  to capitals or a dot at the end (`same_host`). A typed password is wiped after a failed connection unless a lost
  connection still needs it.
- While a run computes nothing is read from disk for the result view and no place is exported (an open, a section, a
  spot's passes and an export wait); they go on while the run is paused and has come to its checkpoint, has ended or its
  tab was closed (D42).
- The view's logic is free of ImGui, GLFW and GL (`lo_gui_view_model`, built with the infrastructure's include
  directories only), so tests reach it.

## Owns

- `src/main_gui.cpp`, `src/presentation/gui/**` (the app and frame loop, the panels, the view-model, tabs, run queue and
  follower, renderer, scene, camera, picking and surface placing, preview, themes, shortcuts, settings).
- The result view's logic: `src/application/cloud_cubes.*`, `full_density.*`, `overview_thinning.*`, `place_notes.*`,
  `result_places.*`, `saved_result.*`; `src/infrastructure/overview_file.*`, `place_export.*`, `place_notes_file.*`,
  `saved_result_folder.*`.
- A place's card and a spot's passes: `src/application/lidar_hold.*`, `place_card.*`, `spot_passes.*`; tests
  `card_words_test.cpp`, `place_card_test.cpp`, `place_report_test.cpp`, `spot_passes_test.cpp`, `spot_seen_test.cpp`.
- A session's places: `session_places.*` (from the saved notes and back, adding a place, section, spot or tie point, where
  on the walk they lie); `run_view.*` keeps the live preview, the trajectory, showing a saved result and the tabs' sessions.
- `held_worker.*`: the thread that stops when scan processing starts and does its job again afterwards, shared by
  `PlaceExporter` and `CloudMerger` (test `held_worker_test.cpp`). The Downloader (pauses in the middle of a copy) and the
  marked sections (take turns across tabs) keep their own on purpose.
- The merged result on disk: `src/infrastructure/merged_result.*`, `result_layout.h`; test `merged_result_test.cpp`.
- The merge's window side: `cloud_merger.*` (its thread; waits while a run computes), `merge_choice.*` (what the dialog
  offers and says), `merge_follower.*` (the preview tab), `panels/merge_panels.cpp`; test `gui_merge_test.cpp`.
- The Downloader (change `scan-downloader`): `scan_downloader.*` (state and its thread: connect, list, copy, wait; no
  ImGui), `downloader_tab.*` (login, found dLidars, known keys, the panel's requests), `download_follower.*` (the
  Processing tabs after the downloads), `panels/downloader_panel.cpp`; `TabBook` keeps one Downloader tab; app settings
  `[downloader]` (never the password). Test `tests/scan_downloader_test.cpp`.
- The Downloader's ports and adapters: `src/application/remote_login.h`, `remote_scanner.h`, `remote_scans.*`;
  `src/infrastructure/{sftp_scanner,scan_copier,durable_file,keep_awake,windows_password_store,dlidar_search}.*`; tests
  `remote_scans_test.cpp`, `scan_copier_test.cpp`, `keep_awake_test.cpp`, `tests/memory_scanner.h`.
- Tests: `tests/gui_*_test.cpp` (`gui_panel_test.cpp` is the program `gui_panel_tests`), `cloud_cubes_test.cpp`,
  `full_density_test.cpp`, `overview_thinning_test.cpp`, `place_notes_test.cpp`, `result_places_test.cpp`,
  `saved_result_test.cpp`.
- Not owned, though close: the report of a run (`report_*`), the settings, their list and descriptions, the command line
  (orchestrator); `tools/render_bench/` (verification, although it compiles `renderer.cpp`); the loader's use of the
  `ResultSink`'s files (orchestrator); `3rdparty/libssh2`, `tools/dlidar_check` (orchestrator).

## Decided by the user

Do not undo any of these without a new decision.

- **Live preview, the rotation point** (2026-12-21, 10.6r): while a run is shown live, the view turns about the red cross
  (the run's last finished pose) and the point moves with it, **never with the mouse**. It applies when a run's preview is
  shown (a run is going, the run is this tab's, and no Results tab is in front); it is held while a button is down in the
  view or the camera moves on its own; the result view stays as it is (`src/presentation/gui/live_pivot.h`,
  `App::follow_red_cross`). It first followed the mouse (b3a94fb6) and was changed.
- **Tabs** (2026-12-21 and -22, design D38): the type dropdown in the upper left corner sets the type of a new tab and of an
  empty one; "+" adds a tab of that type; the type of a non-empty tab can't change. Several Processing tabs run one after
  the other, never at once (Start while another goes queues). A finished run opens a new Results tab, in front only if the
  run's tab was. A tab is named after its type and what it holds, "Processing-<name>".
- **Merge** (2026-12-24 and -25, `merge-two-clouds`): two clouds at a time, two tie points in each (the window says "tie point" since 2026-12-30; the code and `places_to_check.json` still say "merging spot"); a merged result
  can be merged again. A tie point is only its name and position (no note, passes or points of its own); what only a
  spot to look into has is `SpotAnalysis`. Tie points of the same name become a pair; the dialog stays open while tabs are
  switched. The trajectory is always coloured by the windows' verdicts (the choice "One colour" is gone). The radius
  slider reads "Looks for points around the spot up to:". The crosshair's patch never comes from a spacing under 0.10 m
  and reaches at least 0.15 m.
- **Menus:** the view and the analysis options are in the toolbar's Point cloud and Analysis menus only (2026-12-21; the
  View menu was renamed 2026-12-24); the Settings
  window holds only what no menu holds. Every setting is explained on mouse over, with its name (`name_tooltip`).
- **Folded groups** (2027-01-02, 10.6s): a click on a group's heading in the Point cloud menu folds or unfolds it;
  which are folded is kept in the app settings (`[view] fold_colour_by`, `fold_display`, `fold_surfaces`, `fold_tools`);
  a folded "Colour by" names the mode in use. A press on an open menu that lies over the row of tabs belongs to the
  menu (`over_open_menu` in `widgets`); before, it moved the window and closed the menu.
- **Input:** no Ctrl + click (2026-12-17); the rotation point is set from a node's or the cloud's menu, R or Shift+R. The
  fixed views are the view cube's only, no key (2026-12-15). Marking places is by spot or section, not "Mark a place
  here" at a node (2026-12-17).
- **The report of the marked places** (10.7, 10.8, 2026-12-24): `places_report.txt` in the result folder, UTF-8 without paths
  (`places_report`, `src/presentation/gui/place_report.{h,cpp}`), written anew after each save of the places
  (`write_places_report`, `place_notes_file`); without a mark of the user's only over one already there. "Found here too"
  and "No automatic warning here" are gone from a place's box and the report (the list shows it); "Not judged: <why>"
  stays (`not_judged`, `place_marks`). A spot whose points are not loaded keeps the passes and the "dMapper:" sentences
  the file already has of it, while its position, radius and the walk (length, duration, start time) are the same; the
  report is written again when a spot's points are loaded, also with another radius. `SavedResult::record_note` names
  paths from the result's folder on, so the report holds no full path.
- **Density** (2026-12-15 and -17): no fixed limit of points (the limits follow the free memory); the overview is coarsened,
  never a part of the walk dropped; flat surfaces thinned harder than edges and rails. Full density is loaded only for what
  is marked for analysis (2026-12-15), a spot's passes only within 1.5 m of the spot. "Most points" is not a setting
  (2026-12-17). A whole result loaded in the background and drawn in layers was tried and rejected (2026-12-15).
- **Settings files:** the window's own settings (theme, colour, point size, panels, density, Analysis options) are kept in
  the app settings, never written into a run's settings file (change `separate-app-settings`).
- **Surfaces** (2026-12-18, -19): hiding points behind surfaces is an option, off by default; the web and the discs were
  removed. The crosshair's limits are the measured ones: wrong at most 10 % and at most a quarter of `pick_point`'s, lookup
  at most 4 ms, sorting at most 115 ms (2026-12-17).
- **Waiting and Pause** (2026-12-23, D42): a paused run lets what waits go on; Resume stops it first.
- **Closing a running tab** (2026-12-23): a countdown with Cancel, then the run stops and nothing of it is kept.
- **One recording** (2026-12-23): one laz and one IMU csv in a folder of its own; more is an error with their number.
- **The card** (2026-12-23, D40, D41): a sentence or two, numbers in the result's files, no "why".
- **Downloader** (2026-12-26, `scan-downloader`): three columns Download, Process, Recording name; the password only in
  Windows' password store; a click on a dLidar found connects with the stored password; processing starts only after all
  chosen downloads have ended.
- **No levels:** no "simple" / "advanced" switch in the result view (design D28, 2026-12-14).

## How to check your work

- **Unit tests** (Release): `cmake --build --preset x64-Release --target lidar_odometry_tests gui_panel_tests` (vcvars
  loaded), then `ctest --test-dir out/build/x64-Release`. The `tests/gui_*` files drive the view-model, camera, picking,
  placing, tabs, run queue and click gate without a display; `gui_panel_tests` draws the panels by ImGui without a window
  and clicks them; the result view's tests are those named above.
- **Drawing and loading:** `render_bench <result> [--loader | --surface <million> | --hide [<folder>] | --card | --tiles]`
  and `render_bench - --hide-check` (known answer); a display is needed, run it alone and with dMapper closed
  ([tools/README.md](../../tools/README.md)). Times are this computer's: compare two rows of one run.
- **No replays.** Never start a run, never change `settings/`, never write into a user's result folder (`--hide` saves the
  overview there: give it a copy). Put logic where a test reaches it, not into a drawing function.
- **The user judges** how it looks and feels: say what to try, step by step, and what you could not test.

## Known flaws

- **R27** (recorded, cosmetic): during the saving's two extra passes the Saving stage stands still for 40-70 s and Pause is
  not honoured there; the cause is in `lidar_odometry.cpp` (orchestrator).
- **R79** (open, minor; reporting after a move of the path by a place found again). This region's: the live view keeps the
  unmoved path until the run ends (`run_view.cpp`); the wording of a moved section in the window and the log was fixed
  2026-12-22. Not this region's: `--probe report` counts the move as work of the later stages and still says "held by the
  surface pattern" (orchestrator); `placed_move` keeps the slipped move (lidar-matching; slightly in the back-end's weak
  rule).
- **Two dMapper windows on one result** (noted, not fixed: the user, 2026-12-24): the window whose list was refused (the
  other one changed `places_to_check.json`) can still write its older `places_report.txt` over the newer one when a spot's
  points finish loading (`PlaceMarks::follow_report` does not check the refusal). The list is safe (its fingerprint).
  Remedy: open the result in one window only; the next change in the window with the newer list writes the right report.
- Listed as open in `openspec/changes/per-term-probes/tasks.md` (not re-checked against the code): two dMapper windows share one
  `gui_log.txt` (10.4c); `Camera::go_to` during a view transition freezes its angles midway; two separate edits of one field
  merge into one undo step; a section being read when the marked points or the spot radius change is filed with the old
  values; an error out of the window just as a run ends can free the view-model under its last notification; a section no
  longer shown still reads all its chunks; `PlaceMarks::add_place` is reached only by tests and is to be removed (10.4b).
  The room for points is known only while the cloud is drawn.
- **Memory after Resume** (suspicion from reading the code, NOT MEASURED; master review of 2026-12-23, `eed54aa2..5724ed39`;
  noted, not fixed: the user, 2026-12-24): results, sections and spot passes read in a pause (`may_read`) are not given back at
  Resume, so a large recording could run short. A section's limit (half) and the overview's (a quarter) come from the free memory
  at the time of reading, not from what the run still needs. To do: measure when a large recording is processed anyway.

- **Merge, limits** (`openspec/changes/archive/2026-12-26-merge-two-clouds/design.md`): cloud 2 moves as one rigid piece, neither map is
  bent; the common place is not found without marks; a smooth passage does not hold the position along it (warned, the
  marks decide); spots under 5 m apart hardly give the heading (warned), under 1.5 m not at all (refused); a merged
  result cannot be replayed from. Clouds meeting in several places: roadmap M4. The user's test with two separate scans worked (2026-12-26).

## To split in the first job

From `python tools/function_sizes.py src --min 80` (2026-12-23): `toolbar` (`panels/toolbar.cpp`, 88 lines),
`read_overview_file` (`overview_file.cpp`, 87), `LogPanel::draw` (86), `view_cube` (`panels/overlays.cpp`, 85).

## Experiments

One line each; evidence in `openspec/changes/per-term-probes/` (design and tasks, group 10) and its folders.

- **2026-12-23:** passes over a spot (10.5, D39), the card of a place (10.6, D40), results, sections and exports wait
  for a computing run (10.6k, D42), Pause also while loading and in the later stages, a running tab closed after a
  countdown, a cancelled load no longer waited for by the window, one laz and one csv per recording.
- **2026-12-23:** a tab reads its parameter file again when selected and at Start (R80); section reads stop at a run's start
  (R81); a node clicked in the hiding's wait is bounds-checked (R84).
- **2026-12-21 .. 22:** tabs built (D38), run queue, Results tabs; the user's look 2026-12-22 good.
- **2026-12-18:** cloud drawn by cubes of 3 m, one point per pixel by distance (D37): forest 40.7 M whole map 8 ms median,
  inside 20 ms (worst 30); building 4.9 M whole 3 ms, inside 8 ms (worst 15). `render_bench/2026-12-18_card_and_tiles/`. Point limit by measured
  card time failed (80 changes in 12 minutes).
- **2026-12-17:** surface pick (D36): wrong 5.5-9.5 % against `pick_point`'s 40-51 %, lookup 1.6-3.3 ms, sorting up to
  113 ms; spot pick median 33-41 ms on 4.9 M plus 4.5 M points.
- **2026-12-15:** overview thinned by shape (D28); levels of the overview under marked sections (6.6 M points at 1.4 px in
  33 ms); Livox 4 open 2.2 -> 4.2 s with the levels.
- **2026-12-14 .. 16:** result view, places to check and notes (10.3, 10.3b), the user's look passed.

## Ideas rejected

- A whole result loaded in the background and drawn in 16 layers in time order (2026-12-15): parts vanished at every move.
- Drawing limit from the points a card draws within 33 ms (10.6e): not one number; replaced by cubes and a spacing.
- Discs and the "web" drawn to close walls (10.6l, removed 2026-12-19 for the surface hiding).
- The rotation point following the mouse in the live preview (2026-12-21).

## Open questions

- The Analysis menu in the result view (10.6c) is dropped (the user, 2026-12-24).
- A slab or box that shows only part of the cloud (a plan view of a cave) is wished for, not planned.
- A fly mode (10.6f) is proposed and waits for the user's go.

## See also

- [Regions](README.md)
- [User guide: Inputs and outputs](../index.html#inputs)
- [Code-review tracker](../code-review-tracker.md)
- [Performance](../PERFORMANCE.md)
- [All documents](../README.md)
