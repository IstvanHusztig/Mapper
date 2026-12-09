# Tasks

Rules: the work stays on the branch `feature/gui-target-layout` in the standing worktree
`C:/Repo/dMapper-worktrees/region-b` (its own `out/build/x64-Release`); the branch is rebased on master before each
group. Release builds only; one heavy job (a build or a run) at a time on this PC. A run starts on the user's go. A
changed or removed test case goes to the user; additions need no decision. Every group ends with the GUI usable, the
check of design D11 (a GUI run of `44_short` against its manifest and at most 1.3 times the CLI's time) and the user's
look. Nothing is merged to master without the user's decision. **Documentation is last** (the user, 2026-12-08): the
guide, `ARCHITECTURE.md` and the other pages are written once, in the roadmap's step D1; a group only keeps
`CLAUDE.md` true in the few lines other sessions work from.

## 1. The base: GLFW and OpenGL 3.3, the GUI as it is today

- [x] 1.1 **Stop: the user confirms** design D1 (Dear ImGui stays; GLFW, glad and two fonts vendored; freeglut
      removed), the scope (the proposal's "not in this change") and D8's `clear_color`.
      Verify: the three answers written into the design with their date.
      Done 2026-12-09: the user confirmed all three; written into the design's Open Questions.
- [ ] 1.2 Vendor GLFW (`3rdparty/glfw`, its licence file) and the generated OpenGL 3.3 core loader (`3rdparty/glad`);
      `CMakeLists.txt` and `cmake/imgui.cmake` build `imgui_impl_glfw` and `imgui_impl_opengl3`; nothing uses them yet.
      Verify: `cmake --build --preset x64-Release --target dMapper` succeeds without a network; the unit tests pass.
- [ ] 1.3 `camera.{h,cpp}`: the viewer's camera as an object (orbit, the fixed views, orthographic projection, Lock Z,
      the transitions), with view and projection as Eigen matrices; in `lo_gui_view_model`.
      Verify: `tests/gui_camera_test.cpp`: each fixed view looks along its axis, the orthographic and the perspective
      projection map a known point to the known pixel, a transition ends at its target.
- [ ] 1.4 `app.{h,cpp}` and `renderer.{h,cpp}`: the GLFW window and frame loop, the ImGui backends, a shader for points
      and one for lines, the cloud and the trajectory from vertex buffers; today's menus, progress window, compass and
      keys kept as they are on the new base. freeglut, the GLUT and OpenGL 2 backends and GLU leave the build;
      `viewer.{h,cpp}` is reduced to what the menus still need.
      Verify: a list of today's GUI features (each menu item, each key, the preview growing, the trajectory, the
      final rebuild, Pause, the message boxes) checked one by one on the new base and written into this task.
- [ ] 1.5 Redraw on demand (design D9): waiting for events, wake-ups from the worker thread, at most about 10 frames
      per second during a run.
      Verify: the number of frames drawn, logged at exit, does not grow over a minute with no run and no input; D11's
      run check.
- [ ] 1.6 The Debug build (the wake-ups between the threads and the build system changed): decided by the user on
      2026-12-08, once for everything at the year's freeze (roadmap V2: dMapper and the tests in Debug, the GUI
      started in it), not here.
      Verify: the freeze's Debug result written here before this change is archived.
- [ ] 1.7 `CLAUDE.md`: what the GUI is built on and the vendored libraries (the lines that would otherwise be wrong).
      Verify: every library and file `CLAUDE.md` names for the GUI exists in the tree.
- [ ] 1.8 The program's icon from the user's logo (`resources/dMapper.png` on master since b7a00e78, 1254 x 1254;
      added 2026-12-09): a `resources/dMapper.ico` with the sizes 16, 24, 32, 48, 64 and 256 made from it once and
      committed, a Windows resource file that gives it to the executable (Explorer, the taskbar), and the window's
      icon set at start-up (`glfwSetWindowIcon`) from the same images. The logo's dark background is kept or made
      transparent as the user decides when the small sizes are shown.
      Verify: `dMapper.exe` shows the icon in Explorer and in the taskbar, and the window's title bar shows it;
      **stop: the user looks at the 16 and 32 pixel sizes** (the dots may need a simpler drawing at that size).

## 2. The layout: theme, fonts, panels, the run's states

- [ ] 2.1 `theme.{h,cpp}`: the canvas's colours and sizes as one table, dark and light, applied to ImGui's style and
      read by the renderer; Inter and JetBrains Mono embedded; the scale from GLFW's content-scale callback.
      Verify: `tests/gui_theme_test.cpp`: every text colour against its background has a contrast of at least 4.5:1
      in both themes; on a screen at another scale the text is sharp (the user's look).
- [ ] 2.2 The view-model's `RunState`, `StageModel` and `RunSummary` (design D6, D8); `planned_stages(config)` in the
      application layer; `GuiProgress` records each stage's start, end and progress; a value the result card needs
      and the run only logs is kept in `OdometryState` by the code that logs it.
      Verify: `tests/gui_view_model_test.cpp` (additions): the states through a refused run, a failed load and a
      saved run; the stage list for settings with and without loop closure, passage fit and consistency;
      `planned_stages` equals the stages a run on the synthetic recording reports.
- [ ] 2.3 The panels: the run panel (parameter file, recording folder, Start as its own action, the settings summary,
      the four states, the result card with its open-folder action), the stage list with times, the progress bar, the
      estimate and Pause, the toolbar (fixed views, Ortho, Cloud, Trajectory, axes, theme, the "more" menu with Lock Z
      and the version), the status bar. The menu bar, the progress window and the message boxes of `RunNotifier` go;
      `viewer.{h,cpp}` is removed.
      Verify: every scenario of the delta spec `gui-workflow` for the run panel, the states, the result card, the
      summary, the toolbar and the theme walked through by hand and ticked here; a refused run opens no box.
- [ ] 2.4 `CLAUDE.md`: Run → GUI as it now is (the panel, the toolbar, no menu bar), in short.
      Verify: the user's look at the running GUI against the canvas; no line of `CLAUDE.md`'s GUI section describes
      a menu or window that is gone.

## 3. The log panel

- [ ] 3.1 `LogBuffer` (design D7) in the view-model, with the logger that writes to the console and to it.
      Verify: `tests/gui_log_buffer_test.cpp`: order and levels kept, messages from several threads whole, the 10,001st
      message drops the first and is counted, reading from a sequence number returns only what is new; the console
      still gets every line.
- [ ] 3.2 The log panel: time, level and text, the level filter, staying at the newest message unless scrolled up,
      the dropped count, Copy to the clipboard, a draggable height.
      Verify: the scenarios of "GUI log panel" by hand during a run of `44_short`; D11's run check.
- [ ] 3.3 `CLAUDE.md`, Reporting: the GUI's log panel beside the console; still no file.
      Verify: the Reporting section names `LogBuffer` and no longer says the console is the only place.

## 4. The view: attributes, colour modes, edge shading

- [ ] 4.1 `scene.{h,cpp}` (design D3): a list of sessions, each with its cloud chunks (position, reflectivity, time),
      its trajectory with its windows, a name, a colour, shown or hidden and a rigid placement; `PreviewCloud` and
      `TrajectoryCopy` become the fillers of the run's session, under the same reading rules as today. The renderer
      draws session by session.
      Verify: the preview and the trajectory behave as the unchanged scenarios of "Live point cloud preview" and
      "Trajectory shown during a run" say (by hand); `tests/gui_scene_test.cpp`: a scene with two made-up sessions,
      the second placed 1 m aside, gives the second's points and nodes 1 m aside and none when it is hidden; D11's
      run check.
- [ ] 4.2 `colour.{h,cpp}` and the colour in the shader (design D4): height, reflectivity, time; the legend with its
      ends; the mode in the toolbar.
      Verify: `tests/gui_colour_test.cpp`: the ramp's ends and middle, values outside the range clamped; switching the
      mode reads no points again (a counter in the scene's filler stays).
- [ ] 4.3 Edge shading (design D5): the off-screen target, the second pass, the strength, the trajectory and overlays
      drawn after it.
      Verify: by hand: strength zero equals edge shading off pixel for pixel on a screenshot pair; walls outline at
      full strength; the window resized keeps the picture sharp; D11's run check with edge shading on.
- [ ] 4.4 The axes overlay, and the scale bar in orthographic projection only.
      Verify: the two scenarios of "Axes, scale bar and status bar" by hand; the bar's length against a known distance
      in the preview of `44_short`.

## 5. Picking and the windows' verdicts

- [ ] 5.1 `picking.{h,cpp}`: the nearest node to a cursor position within a pixel radius.
      Verify: `tests/gui_picking_test.cpp`: the right node of two near ones, none beyond the radius, a node behind
      the camera never picked.
- [ ] 5.2 The pick in the view: marker, the window's number, time and readings (not measured where missing), the
      status bar; a click elsewhere clears it.
      Verify: the two scenarios of "Picked node shows its window" by hand on a finished run.
- [ ] 5.3 The trajectory coloured by window verdict, with its legend; the readings read only under the rules of
      "Trajectory shown during a run".
      Verify: on a finished run with a flagged window (a recording the user names), the flagged stretch has the
      flag's colour and `tools/run_health.py` on the same run's log names the same windows.
- [ ] 5.4 `CLAUDE.md`: the view's parts (scene and sessions, renderer, colour modes, edge shading, picking).
      Verify: every file the section names exists.

## 6. Close

- [ ] 6.1 The check register recorded from a clean tree (additions; any changed case listed for the user); the step
      checks on the branch; D11's run check once more on the final commit.
      Verify: the register's difference is additions only or approved; the step checks pass.
- [ ] 6.2 The canvas "dMapper target layout" brought in line with what was built (the sixth stage, the states, the
      axes, the colour mode), on the user's go.
      Verify: the user's look at the canvas beside the running GUI.
- [ ] 6.3 **Stop: the user's decision to merge**; then the merge by the orchestrator, the step checks on master, the
      master reviewer on the push (on the user's go). The archive follows 6.4.
      Verify: `openspec validate` holds; master's step checks pass.
- [ ] 6.4 The guide's GUI sections, `docs/ARCHITECTURE.md` (the presentation layer) and the third-party licences
      page, written with the roadmap's documentation step D1, after the merge.
      Verify: `python tools/build_docs_index.py --check` holds; the delta specs synced and this change archived then.
