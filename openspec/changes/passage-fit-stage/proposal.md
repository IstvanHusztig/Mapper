# Proposal

## Why

A normal dMapper run does not place the blind stretches of a walk correctly: on recording 9 the recess on the return lies
1.2 m off and the far stair is drawn twice. The Python chain after dMapper (`tools/passage_chain.py`: the rests, the
stations, the fit on portions, the witness) repairs this, and its result on recording 9 is accepted
(`passage-fit-portions`, archived 2026-12-06). But it is a second program: about 2 h and 7 GB for 3.5 minutes of walk, a
corrected copy of the recording, Python with numpy and scipy, and dMapper's own result stays wrong.

The user decided the order C, D, A on 2026-12-03. C and D are done. This change is stage A: the accepted chain becomes a
stage of dMapper itself, off by default.

## What Changes

- **A passage stage in dMapper** (C++), after the loop closure and before the saving: the stations, the list of
  portions, the fit of each portion with the accepted schedule, the walk beyond a portion carried with the handle, and
  the witness that decides whether a portion's result is published. It is the accepted Python chain, ported as it is;
  no improvement of the method is part of this change.
- **The chain's pre-step in dMapper**: a new setting takes the gyro bias from the rests at the start and the end of the
  recording when it is loaded (linear between them). The odometry settings the chain derives (the running bias estimate
  off, the acceleration offset held) are existing settings; a settings file for the stage carries them.
- **Off by default, and off means unchanged**: with the stage off every result is bit for bit today's. On, it refuses
  settings it has never run with (the fine-time step, the consistency stage, the loop closure off) before the run
  starts.
- **Fails safe**: a recording without a blind stretch, a portion walked once, a portion too large, a fit that stops, a
  witness that contradicts: the loop closure's trajectory stands there, and the log, the results file and the stage's
  report files say why.
- **A replay**: `dMapper --replay-passages` runs the loop closure's replay and the stage from a loop closure capture and
  the recording's cache, without the odometry. The port is checked against the Python chain on the same capture, part
  by part, with the solve probes (`per-term-probes`).
- **Measured in Python before the port's wiring**: whether the stage may start from the loop closure's trajectory (the
  chain starts from the odometry's), and how far two Python fits of the same portion differ after a meaningless change
  (the floor the port's tolerance comes from).
- **The standing hold** (`use_standing_hold`, off, findings R1 and R2) is not part of the accepted chain: proposed to be
  removed (the user's decision).
- The Python chain stays, as the reference and as the place where the method is changed first.

Not in this change (they stay in the table of recorded weaknesses): a common solve over portions with the loop closure's
edges, grouping by seen surfaces, a stretch walked once, a split of a portion that is too large, on by default (roadmap
A.5, after a second recording).

## Capabilities

### New Capabilities
- `passage-fit-stage`: dMapper's own passage stage: where it runs, its settings and refusals, the gyro bias from the
  rests, what it does to the trajectory, when a result is published, failing safe, its reports, the replay, and the
  agreement with the Python chain.

### Modified Capabilities

None. `passage-chain` and `passage-portions` keep describing the Python chain, which does not change. The standing
hold has no requirement in a main spec.

## Impact

- **New code** (about 4,100 lines of Python to port; an estimate of weeks): `src/domain` (rests, faces, stations,
  portions, patches, pairs, the fit's terms, its solve, the carry, the witness), `src/application` (the stage and its
  replay), `src/infrastructure` (the report files, the probe snapshot), `src/presentation/cli` (the replay mode), tests.
- **Changed code**: `OdometryPipeline::post_process`, `load_data` (the gyro bias from the rests), `OdometryConfig` and
  `TomlIO` (new settings; golden TOML files regenerated), `RunStage` and the GUI's progress window (a stage name),
  the results JSON (a block for the stage), `docs/regions/owners.toml`.
- **Removed, if the user decides so**: the standing hold in the odometry (`use_standing_hold`,
  `standing_reach_sigma_m`, `add_standing_hold`, its tests).
- **Settings**: a new section `[passage_fit]` (outside the odometry settings hash) and `gyro_bias_from_rests` (inside
  it); a new file `settings/livox-vertical-passages.toml`.
- **Dependencies**: none new (Eigen's dense and sparse Cholesky, already vendored). No Python at run time.
- **Other changes**: `per-term-probes` (its snapshot file, group 4, and the per-update bias and offset in the Python
  fit's saved moves, task 2.3) is needed for the part-by-part check; `passage-stations-and-standing-hold`,
  `revisit-joint-fit` and `blind-stretch-zigzag` are closed after this one (roadmap A.6).
- **Baselines**: none change (off by default). The regions: back-end (the stage), inertial (the rests), verification
  (the comparison tools), the orchestrator (settings, pipeline, CLI, docs).
