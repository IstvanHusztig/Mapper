# Design

## Context

See `proposal.md` for the motivation. The facts that shape the approach (read on 2026-12-08, master d1a85f1):

1. **The GUI today** is 2,400 lines in `src/presentation/gui/`: `lidar_odometry_gui.cpp` (698: the GLUT callbacks, the
   menus, the progress window, `PreviewCloud`, `TrajectoryCopy`), `viewer.{h,cpp}` (1,166: camera, input, menus,
   compass, taken from HDMapping's `core`, with some thirty file-scope globals), `gui_view_model.{h,cpp}` (the state
   and actions, built as `lo_gui_view_model` without ImGui, GLUT or GL, and tested without a display),
   `gui_progress.h`, `file_dialogs`.
2. **The base under it:** freeglut for the window; Dear ImGui 1.92.5 (the master line, no docking) with the backends
   `imgui_impl_glut` and `imgui_impl_opengl2`; drawing with `glBegin` and client arrays; GLU for the camera. ImGui's
   GLUT backend calls GLUT obsolete in its own header and lists what it lacks: clipboard, cursor shapes, reliable key
   events. It gives no content scale of the screen. The backends `imgui_impl_glfw` and `imgui_impl_opengl3` are
   already vendored with ImGui; GLFW itself is not.
3. **The design** (the canvas of 2026-11-17) needs a shader pass over a depth texture (edge shading), a clipboard
   (the log's Copy), two fonts and a theme.
4. **What the pipeline already gives the view:** stages through `ProgressReporter` (`stage_started`, `progress`),
   messages through `Logger` (`write(level, message)`), finished windows under a lock
   (`GuiProgress::read_finished_windows`), every window's readings (`Window::readings`), the passage fit's summary
   (`OdometryState::passage_fit`), the outcome of a run through `RunNotifier` (refused, load failed, failed, saved),
   which the GUI answers with message boxes.
5. **Constraints of the repo:** every dependency vendored, no network at build; the layers' include rules; a GUI run
   equals the CLI's bit for bit; the redraw must not slow the run (a slower run changes results through
   `real_time_threshold_seconds`); no widget changes a processing setting; Release builds only.

## Goals / Non-Goals

**Goals:**
- One replacement of the base that the design and the later features both stand on.
- The view split into parts that can be worked on one at a time, with everything that is logic tested without a
  display.
- The run's numbers untouched at every step; each group of the tasks leaves a usable GUI.

**Non-Goals:**
- Opening a finished result, measuring, sections and contours, the map quality report, georeferencing, level of
  detail, rearrangeable panels: later changes. This design names where each plugs in (D3, D10).
- Stopping a run: the pipeline has no cancel path for the user (a run only cancels itself on a value that is not a
  number). It needs its own change in the application layer.
- A screen reader's access to the GUI: Dear ImGui has none (Risks).
- Any change to the CLI, the pipeline's behaviour or a setting.

## Decisions

### D1. Dear ImGui stays; GLFW and OpenGL 3.3 replace freeglut and the fixed-function path

- **Window and input:** GLFW (vendored source under `3rdparty/glfw`, zlib licence, built by its own CMake without a
  network), with `imgui_impl_glfw`. It gives the content scale, the clipboard, cursor shapes, key events with
  modifiers, and waiting for events with a wake-up from another thread (D9).
- **Drawing:** an OpenGL 3.3 core context, `imgui_impl_opengl3`, and our own shaders. The functions come from a
  generated loader file (glad, vendored as two files); ImGui's own stripped loader is not meant for other code.
- **Removed:** freeglut, the GLUT and OpenGL 2 backends from the build, GLU.

*Why not stay on freeglut:* the design's edge shading is impossible on the fixed-function path, and the clipboard and
the content scale are missing; each would be a workaround on a library its own backend calls obsolete.
*Why not SDL:* it does the same as GLFW here and is several times larger to vendor.
*Why not Qt:* native widgets, a screen reader's access and partial redraw are real advantages, but it cannot be
vendored as the repo requires (hundreds of MB, its own build system, the LGPL's conditions), every line of the view
would be written again, and the tool has one window. The view-model is already free of the toolkit, so the door stays
open: a later move costs the view only.
*Why not ImGui's docking line now:* the design is a fixed layout; the docking line is a superset of the same API and
can replace the vendored copy later without rework.

### D2. The parts of the view

```
src/presentation/gui/
  gui_view_model.{h,cpp}   state and actions (as today) + RunState, StageModel, LogBuffer, RunSummary   [no ImGui/GL]
  gui_progress.h           the ProgressReporter adapter (as today) feeding the StageModel                [no ImGui/GL]
  camera.{h,cpp}           Camera: orbit, presets, orthographic, transitions; view and projection as Eigen  [no GL]
  picking.{h,cpp}          nearest node to a cursor position                                              [no GL]
  colour.{h,cpp}           the ramps, the verdict colours                                                 [no GL]
  theme.{h,cpp}            Theme: one table of colours and sizes, dark and light; applied to ImGui's style
  scene.{h,cpp}            what is drawn: cloud chunks with their attributes, the trajectory with its windows, the pick
  renderer.{h,cpp}         GL: buffers, shaders, the cloud pass, the edge-shading pass, lines, overlays
  panels/run_panel, stage_list, toolbar, log_panel, status_bar, overlays (.cpp each, one function over the view-model)
  app.{h,cpp}              the window, the frame loop, input routing, fonts; `run_gui`
  file_dialogs.{h,cpp}     as today
```

- The files marked "no ImGui/GL" build in `lo_gui_view_model` (camera, picking and colour join it) and are tested.
- `viewer.{h,cpp}` is retired: its camera becomes `Camera` (an object, no globals), its menus the toolbar, its compass
  the axes overlay; what dMapper does not use (the ellipse drawing, the dock space) goes.
- GLFW's callbacks take a user pointer, so the one file-scope `view_model` pointer goes too.

### D3. The scene is apart from a run, and holds a list of sessions

`Scene` holds a list of sessions and the pick. A session is one recording's part of the picture: its cloud chunks
(positions and per-point attributes), its trajectory (node positions, the window each node belongs to, each window's
readings), a name, a colour, whether it is shown, and a rigid placement in the scene (the identity today). This change
only ever fills one session, the current run's; the list is there from the start because 2027's merge of several
sessions (the roadmap's M1 to M5) needs it in the scene, the renderer, the picking and the status bar, and adding it
later would touch all of them again (the user, 2026-12-08). Today's `PreviewCloud` and `TrajectoryCopy` become the
code that fills a session from a run: during the odometry from the finished windows under `read_finished_windows`, after the run
once from the final trajectory, exactly as today's rules (the specs "Live point cloud preview" and "Trajectory shown
during a run" are unchanged in that). The renderer draws a scene, session by session with its placement, and knows no run; a picked
node is a session and a node. *Why:* a finished result opened from disk later is another filler of a session; a second
session is another entry of the list; a section view is another camera on the scene.

### D4. The cloud on the GPU, the colour in the shader

Each chunk is one vertex buffer: position, the recorded reflectivity, the time. The vertex shader computes the colour
from the chosen attribute through a ramp passed as a small texture; the height comes from the position. Switching the
colour mode or the theme's ramp sets a uniform and reads nothing again. The preview stays thinned to 0.10 m voxels
across all windows, at most 4 windows per frame, as today. The reflectivity in the view is the recorded value: the
normalized one needs the final cloud's normals and exists only in the saved files.

### D5. Edge shading as a second pass

Pass 1 draws the cloud into an off-screen target with a colour and a depth texture. Pass 2 draws that to the window:
for each pixel the depth (log2) is compared with its neighbours at a small radius, and the colour is darkened by the
sum of the positive differences times the strength (eye-dome lighting: Boucheny and Ribes, 2011; as in CloudCompare,
Potree and ArcGIS); it writes the depth through. Pass 3 draws the trajectory, the pick and the overlays against that
depth, unshaded. With the strength at zero pass 2 only copies. The off-screen target follows the framebuffer's size.

### D6. The stage list comes from the run

The application layer gains one pure function, `planned_stages(config)`: the stages a run with these settings will
report, in order (today Loading, Odometry, then Loop closure, Passage fit and Consistency as switched on, Saving).
`GuiProgress` records each stage's start, end and progress into a `StageModel`; the panel draws the model. A new stage
in the pipeline then needs its name in `RunStage` and its place in `planned_stages`, and no change in the GUI. A test
holds `planned_stages` against the stages a run on the synthetic recording really reports.

### D7. The log panel: a second logger beside the console

`LogBuffer` implements `Logger`: a bounded ring (10,000 messages; a count of the dropped ones) of level, wall-clock
time and text, under a mutex, with a running sequence number so the panel reads only what is new. The view-model owns
it and hands the pipeline a logger that writes to the console and to the buffer. The console's behaviour and the rule
"no log file" stay. Copy puts the filtered lines on the clipboard through GLFW.

### D8. The run's state replaces the message boxes; the theme replaces `clear_color`

- The view-model keeps a `RunState` (nothing loaded, ready, running, finished, failed, refused) with its text, set by
  what `RunNotifier` reports today; the run panel draws it. The out-of-memory box of `file_dialogs` stays a box: the
  program cannot go on then.
- A `RunSummary` for the result card is read from the run after it is saved: the folder, the trajectory's length, the
  duration, the loops closed, the passage fit's outcomes, the windows flagged. A value that is only logged today is
  kept in `OdometryState` by the code that logs it (the same number, no new computation); the GUI computes none.
- The read-only settings summary reads `OdometryConfig` and the version check's result.
- The theme decides every colour. `[misc] clear_color` stays in the TOML table and in `GuiPreferences`, so every
  parameter file still loads and saves as before; the view does not read it.

### D9. Redraw on demand

The frame loop waits for events (`glfwWaitEventsTimeout`). The worker thread asks for a frame with
`glfwPostEmptyEvent` when a stage changes, a window finishes or a message arrives; during a run such requests are
answered at most about 10 times per second (the rule of `gui-frame-rate-cap`, kept), and input is answered at once.
With no run and no input the loop sleeps. *Why:* less work beside a run than today's timer, and none when idle.

### D10. Fonts, icons, scale, layout

- Inter (text) and JetBrains Mono (the log, numbers), both under the SIL Open Font Licence, embedded in the executable
  as compressed arrays (ImGui's own tool), so no file has to be found at run time. ImGui 1.92 scales fonts with
  `style.FontScaleDpi`; the sizes and paddings with `ScaleAllSizes`; both follow GLFW's content-scale callback.
- Icons are drawn as paths by small functions (play, pause, folder, file, sun, moon: six shapes), not an icon font:
  no further dependency for six shapes.
- The layout is computed from the window's size each frame: the run panel at a fixed width on the left (collapsible),
  the toolbar, the view, the log panel at the bottom with a draggable height (collapsible), the status bar. No docking.
- Where later features plug in: a new panel is a function over the view-model; a new overlay a function over the scene
  and the camera; a new colour mode an attribute and a ramp.

### D11. What proves each step

- **Results:** after every group, a GUI run of `44_short` with `settings/l2-vertical.toml` against its manifest, and
  its elapsed time against the CLI's (at most 1.3 times); the step checks on the branch.
- **Logic:** doctest cases for the stage model, the log buffer, the run's states (extending
  `tests/gui_view_model_test.cpp`), the camera's matrices, the picking, the ramps. Only additions to the check
  register are expected; a changed case of `gui_view_model_test.cpp` (the notifier's replacement) goes to the user.
- **The look:** the user's look at the running GUI at the end of each group (the canvas is the reference).
- **Debug:** group 1 changes the threading between the worker and the window (the wake-ups) and the build system; a
  Debug build of the GUI and the tests is asked of the user there, once.

### D12. The view cube

(The user, 2026-12-11: the axes in the corner point to the window's margin; a cube as in FreeCAD.) The cube is drawn with
ImGui's draw list over the view, from the camera's rotation alone, so it needs no shader and no depth buffer: a cube is
convex, its faces towards the viewer never cover one another. `view_cube.{h,cpp}` holds the geometry (which face is which
fixed view, where a face is on the screen, which face is under the mouse) without ImGui, and is tested; each face's
orientation is checked against the camera's fixed view of the same name. The names lie in the faces: ImGui lays the text
out flat, and its vertices are then moved by the face's two edges. The cube's corners are cut (the user, 2026-12-11): a
click on one gives the isometric view from there (`Camera::look_from`). Only a face or a corner takes the mouse, the
space around the cube still turns the map.

## Risks / Trade-offs

- [The base swap breaks something the old viewer did silently] → Group 1 changes the base only and keeps today's menus
  and windows; it is compared with the old GUI feature by feature before the layout changes.
- [The GUI slows the run and changes its result through the time limit] → the 1.3 times limit and the manifest after
  every group; redraw on demand; the cloud pass costs the GPU, not the run's threads.
- [OpenGL 3.3 is missing on an old machine or a remote desktop] → the start fails with a message that says so and
  names the CLI, which needs no display. Not solved further.
- [No screen reader's access, and a non-native look] → accepted with Dear ImGui (D1); contrast, text size, keys for
  every toolbar action and tooltips are in the specs.
- [Vendoring GLFW grows the repo] → about 1 MB of source; freeglut (larger) is removed.
- [Edge shading at very large clouds] → the preview is thinned to 0.10 m; level of detail is a later change (D3 keeps
  chunks so it can cull them).
- [Two sessions on one repo] → this change stays on `feature/gui-target-layout` in the standing worktree `region-b`
  (its own build tree); it touches `CLAUDE.md` and the guide only in its last group, after a rebase on master.

## Migration Plan

Each group of `tasks.md` is merged or left on the branch as a whole; the branch is rebased on master before each
group. Rollback is a revert of the group's merge: no setting, file format or result changes. A parameter file with
`clear_color` keeps loading.

## Open Questions

None that changes the specs or the tasks. The three points of task 1.1 were the review's recommendations of
2026-12-08; the user confirmed all three on 2026-12-09 ("confirm U0"):

- **The base (D1), confirmed 2026-12-09:** Dear ImGui stays; GLFW, the generated OpenGL 3.3 core loader (glad) and
  the two fonts (Inter, JetBrains Mono) are vendored; freeglut, the GLUT and OpenGL 2 backends and GLU leave the build.
- **The scope, confirmed 2026-12-09:** as the proposal's "not in this change": no opening of a finished result, no
  measuring, no 2-D contours or sections, no map quality report, no georeferencing, no level of detail for very long
  recordings, no stopping of a run, no rearrangeable panels.
- **`clear_color` (D8), confirmed 2026-12-09:** the theme decides every colour; `[misc] clear_color` stays loadable
  and is ignored by the view.
