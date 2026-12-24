# dMapper documentation

Start with the guide: open [index.html](index.html) in a browser. Its chapters are written in `guide/body/`; this file is the
map of every other page. The heading over a page names the chapter of the guide it belongs to. The guide is built from this
map: each chapter lists its pages, and "All documents" lists them all.

## Looking at a result

- [The result view's overview](guide/pages/result-overview.html): What the GUI's result view shows of a saved result, and how its cloud is thinned by shape (fewer points on flat walls, more on rails and edges), with its settings, constants and costs.

## How it works

- [How a run works: windows](PIPELINE.md): How a run cuts the recording into windows and processes one window (short, technical).
- [Poses, windows and window chaining](guide/pages/window-chaining.html): What a pose is, how a window's trajectory and its points' positions are computed, and the window-chaining fix.
- [Degeneracy information](guide/pages/degeneracy-information.html): When the LiDAR can't see where the sensor moved, how dMapper measures it, and how to read its log line.
- [Back-end corrections](guide/pages/back-end-corrections.html): What happens after the odometry: loop closure, consistency and the passage fit (the revisit fit, with its reversal damping), how each works step by step, and their known limits.
- [Performance](guide/pages/performance.html): How the full recording got 2.2 times faster: the overview.

## Measuring tools

- [The per-term tool](guide/pages/per-term-tool.html): From a question about a window to its answer: what a run records, how it is asked later, and how a replay with one change shows a cause.
- [The per-term table](guide/pages/window-terms.html): What the per-term table is (which term of the optimization holds a window and where it pulls it), how to get it and read it, with an example reading on a real stretch.
- [Honesty readings and truth tests](guide/pages/honesty-readings.html): Whether a window's claimed uncertainty fits what it does: the normalised moves in every run, the prepared and handed-on state, and the truth tests on synthetic data; how to get, run and read them.
- [The analysis tools](../tools/README.md): Every analysis and verification tool in `tools/` and how to use it.

## How the code is built

### The code and its rules

- [Working rules and layout](../CLAUDE.md): How the code is built, tested and laid out, and the rules of the project; what an agent reads first.
- [Architecture](ARCHITECTURE.md): The target architecture (layers, ports, SOLID) and the migration roadmap (steps 0-11, done).
- [Code split and region agents](code-split-and-region-agents-plan.md): The current plan, stages 0-8, with its progress.
- [Performance fixes](PERFORMANCE.md): Every performance fix with its method and numbers.
- [Fixes and map sharpness](guide/pages/fixes.html): Bugs found and fixed, and what each did to the sharpness of the map.

### The regions of the code

- [Regions: who owns what](regions/README.md): The ten regions, who owns which file and function (`owners.toml`), the rules for a region agent, worktrees and the replay gate, the protocol from a question to a merged change, the hand-back form, the weekly region check.
- [Region: front-end](regions/front-end.md): Loading, the AHRS orientation, cutting windows, attaching points to nodes.
- [Region: map](regions/map.md): The NDT map: cell statistics, the seed, the update after each window, the sliding rebuild.
- [Region: lidar-matching](regions/lidar-matching.md): What the LiDAR says about where a window is: a point against its cell, the degeneracy projection, the surface pattern, the place found again.
- [Region: inertial](regions/inertial.md): A window's guess, the motion edges, the accelerometer terms, the states carried from window to window, the hand-off.
- [Region: solver](regions/solver.md): The normal equations, the Levenberg-Marquardt iterations and why they stop, the step, the window verdict.
- [Region: back-end](regions/back-end.md): Loop closure, the consistency pass, the odometry snapshot.
- [Region: passage-fit](regions/passage-fit.md): The passage fit after the loop closure: stations, portions, the revisit fit and its Python prototype.
- [Region: gui](regions/gui.md): The window and the result view, and what the user has decided about them.
- [Region: noise-budget](regions/noise-budget.md): Every weight of a window (the noise model), the per-term table, the weak-axis and heading diagnostics.
- [Region: verification](regions/verification.md): The verification kit and its gate, the verify skills, the baselines, the analysis tools.

## All documents

### Plans

- [Roadmap](roadmap.md): The order of the work agreed on 2026-12-03 and where each step stands: the passage work into dMapper first, then the solve probes, the normalized reflectivity, the inertial biases, the settings audit and the documentation rework.
- [Narrow passages: roadmap](narrow-passages-roadmap.md): Plan of 2026-11-28: the stations into dMapper first, then the fit prototype, its production form and the close; where each stands against its limits.
- [Sensor-neutral retune (draft)](sensor-neutral-retune-plan.md): Draft of 2026-11-10: findings and direction for settings grounded in the sensor; its current status is in agents/roadmap.md.

### Reviews and history

- [Code-review tracker](code-review-tracker.md): The findings of the code review of 2026-10-13 and their status.
- [Provenance of the changes](guide/pages/provenance.html): Every change that can move the trajectory or the cloud, in date order: where the idea came from (HDMapping, a paper, standard practice, Claude, Codex, the user) and what evidence says it helped, with the rejected ones.
- [dLidar time alignment (task text)](dlidar-timestamp-fix-prompt.md): Historical task text for the recorder (dLidar): the LiDAR-IMU time alignment of L2 recordings. The recorder is outside dMapper's scope.

### Research and learning

- [Loop closure research](guide/pages/loop-closure-research.html): Loop closure in dMapper: diagnosis, and how other systems do it.
- [Machine-learning learning guide](guide/pages/ml-research-roadmap.html): Modules M1-M9 to work through before any machine-learning work on dMapper.

### Working notes of the agents

- [Roadmap](agents/roadmap.md): Current status of the retune and Livox work as the agents keep it.
- [Handoff](agents/handoff.md): The latest save point of an agent session.
- [Shared preferences](agents/preferences.md): Working preferences shared by the agents.
- [Environment](agents/environment.md): Local environment and workflow for builds and runs.
- [Removal validation](agents/removal-validation.md): Validation record of the accelerometer-mode removal.
- [Turn calibration measurements](agents/turn-calibration-measurements.md): Measurements of the turn recording, 2026-11-12.

## Changing the documentation

- Edit a chapter in `guide/body/<chapter>.html`, a page of its own in `guide/body/pages/<name>.html` or the `.md` file, a
  diagram in `guide/diagrams/<name>.toml`. Never the files in `guide/` and `guide/pages/`: they are made.
- Then run `python tools/build_guide.py`: it makes the pages and the search index and names every dead link.
- A new page gets a line in this map, under the chapter it belongs to. `python tools/build_guide.py --check` fails while a page
  has no line here.
