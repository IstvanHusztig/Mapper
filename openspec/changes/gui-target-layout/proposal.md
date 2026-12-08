# Proposal

## Why

The GUI is a menu bar over a 3-D view, built on freeglut and the fixed-function OpenGL 2 path. The design the user drew
on 2026-11-17 (the canvas "dMapper target layout", https://claude.ai/artifact/4CifpNooZMKzEuWEPqoCr5) asks for a run
panel, a stage list, a toolbar, edge shading, a log panel and a status bar. The present base cannot carry it: edge
shading needs a shader and a depth texture, the log's Copy needs a clipboard, and text is not scaled on
high-resolution screens. The GUI also grew features the design does not show yet (the passage fit stage, refusals
before a run, normalized reflectivity, the windows' readings). This change replaces the base once and builds the
layout on it, so that later features (opening a finished result, measuring, sections, the map quality report,
georeferencing) plug in without another rewrite.

## What Changes

- **The base:** GLFW replaces freeglut for the window and its input; OpenGL 3.3 with shaders replaces the
  fixed-function path; the point cloud and the trajectory are drawn from GPU buffers. Dear ImGui stays. Vendored
  additions: GLFW, a generated OpenGL loader file, the fonts Inter and JetBrains Mono. freeglut is removed.
- **The layout of the design:** a run panel on the left (parameter file, recording folder, Start), the stage list with
  times, the progress bar and the estimate, Pause; a toolbar (fixed views, Ortho, Cloud, Trajectory, Compass, edge
  shading with its strength, colour mode, theme); the 3-D view; a log panel; a status bar. **BREAKING** for the GUI's
  users: the menu bar (Start, View, Camera) and the separate progress window go.
- **Four run states in the window** instead of message boxes: nothing loaded, running, finished (a result card: where
  it was saved, path length, time, loops closed, passage outcomes, windows flagged), failed or refused (the reason,
  inline and in the log).
- **The stage list comes from the run**, not from a fixed list: a stage the settings switch on appears by itself (the
  passage fit today).
- **A log panel** with the run's messages, filters by level and Copy. The console keeps getting every message; still
  no log file.
- **The view:** edge shading (eye-dome lighting) with a strength; colour by height, reflectivity or time; a legend
  for the colour; the trajectory coloured by each window's verdict; a picked node shows its window, time and readings;
  the map's axes instead of a compass with "N" (dMapper has no north); the scale bar only in orthographic view.
- **A read-only summary of the loaded settings** (the file, the sensor's key switches, the version warning). Still no
  widget that changes a processing setting.
- **A dark and a light theme.** `[misc] clear_color` still loads and is ignored.
- **Start is its own action:** picking a recording folder no longer starts processing by itself.
- **Redraw on demand:** the window redraws when something changed (an input, a new window of the run, a log line),
  at most about 10 times per second during a run.
- **The structure underneath:** the scene (what is drawn) apart from a run; a camera object instead of the viewer's
  globals; one unit per panel; the theme as one table; a log buffer and a stage model in the view-model, tested
  without a display.

Not in this change (the base is prepared for them): opening a finished result, measuring, 2-D contours and sections,
the map quality report, georeferencing, level of detail for very long recordings, stopping a run (the pipeline has no
cancel path for the user), rearrangeable panels.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `gui-workflow`: the Start menu workflow becomes the run panel's (parameters, recording, Start as its own action);
  the menu bar and its view options become the toolbar; the active parameter file is shown in the panel and the status
  bar; the background comes from the theme; the redraw rule becomes redraw on demand; the preview gains colour modes
  and edge shading; added: the run's states in the window, the result card, the settings summary, the picked node, the
  trajectory's colour by verdict, the axes, scale bar and legend, the text's scale on high-resolution screens.
- `run-progress`: the GUI shows every stage of the run with its state and time, the passage fit included, in the run
  panel; added: the GUI's log panel.

## Impact

- **Code:** `src/presentation/gui/` (all of it: `lidar_odometry_gui.cpp` and `viewer.{h,cpp}` are split and largely
  rewritten; `gui_view_model.{h,cpp}` and `gui_progress.h` gain the stage model, the log buffer, the run's state and
  the result summary), `src/main.cpp` unchanged, `CMakeLists.txt` and `cmake/imgui.cmake` (backends, GLFW, the
  loader), `3rdparty/` (GLFW, glad, fonts added; freeglut removed), `tests/gui_view_model_test.cpp` and new tests.
  No file of the domain, the application's use cases or the infrastructure's adapters changes behaviour; the
  application layer gains nothing the CLI uses.
- **Results:** none. A GUI run must still give the CLI's result bit for bit (44_short against its manifest).
- **Settings:** no new TOML key. `clear_color` stays loadable and is ignored by the view.
- **Docs:** `CLAUDE.md` (Run → GUI, Architecture: the GUI's parts), the guide's GUI sections, `docs/ARCHITECTURE.md`,
  `3rdparty` licences.
- **Owners:** the GUI's files are the orchestrator's (`docs/regions/owners.toml`: the unnamed rest); new files stay so.
