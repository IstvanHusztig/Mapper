# Roadmap

<!-- docs-nav -->
> [dMapper docs](README.md) › Plans and research · [All documents](README.md) · [User guide](index.html)

Terms used here: [trajectory](index.html#t-trajectory), [window](index.html#t-window).

The order of the work, agreed with the user on 2026-12-03. Every step waits for the user's go. Each step's details are
in its OpenSpec change (`openspec/changes/<name>/`); this page only gives the order and where each stands. Update it
when a step finishes or the order changes.

## Where we stand

As of 2026-12-03:
- The narrow-passage work (`passage-bridge-placed-first`) is accepted and archived.
- `check-register` is archived.
- The Livox 3 baseline is renewed for the 100 m range.
- Group 1 of `per-term-probes` and of `reflectivity-normalization` is merged (Python only).
- Housekeeping is done: the old branches, worktrees and experiment data are removed, and so are the Hungarian pages.

## 0. Finishing (done 2026-12-03)

Step checks on master: all hold; `per-term-probes` 1.8 and `reflectivity-normalization` 1.3 ticked; pushed; the
master review's findings R6-R12 are in the [code-review tracker](code-review-tracker.md) (R6, a query range that
reads the neighbouring stretches, is to be fixed before `per-term-probes` group 3); `livox-range-100m` archived.

## 1. The passage work into dMapper (main track)

Today the stations, the revisit joint fit with reversal damping and the bridge placed first run only through the Python
chain after dMapper (`experiments\passages\chain\scan_chain.py`). A normal dMapper run does not place the recess and the
stairs of recording 9 correctly. This track is the largest gain for caves.

| Step | What | Kind |
|---|---|---|
| 1.1 | `revisit-joint-fit` 3.1: write up what the joint fit recovers and what it cannot, and what a production form has to do (with the master review's R3-R5) | writing (orchestrator) |
| 1.2 | `revisit-joint-fit` 3.2: **the user's decision on the production form**: a C++ stage after the loop closure, or dMapper calling the Python fit; the standing hold fixed (R1, R2) or dropped; `blind-stretch-zigzag` kept or dropped | judgment (Fable high) |
| 1.3 | A new change: the stations, the joint fit with reversal damping, the bridge placed first and the chain's settings (`stay_from_stations`, the stages, the per-knot cap) built into dMapper | C++, region agents (weeks if ported) |
| 1.4 | Recording 9 through dMapper alone matches the chain's result (recess within the limits, stairs pass, no new report card failure); Livox 3 and 4 for side effects | runs, the user's look |
| 1.5 | New baselines and docs; `revisit-joint-fit`, `passage-stations-and-standing-hold` and `blind-stretch-zigzag` closed | runs, docs |

## 2. Solve probes (`per-term-probes`)

The debugging tool over every solving stage. It also checks the port of step 1.3 probe by probe against the Python fit.

| Step | What | Kind |
|---|---|---|
| 2.1 | Group 2: the revisit fit's probe point, live and from saved runs (back-end agent) | Python |
| 2.2 | Group 3: the questions of 148 s on the saved fits; the user's decision on the warnings' limits | Python, no new fit |
| 2.3 | Groups 4-5: the probe points in the odometry, the loop closure and the consistency stage | C++, off by default |
| 2.4 | Group 6: the stations; close | Python |

## 3. Normalized reflectivity (`reflectivity-normalization`)

| Step | What | Kind |
|---|---|---|
| 3.1 | Task 2.1: the reference tool on Livox 3, readings and pictures for the user's look | Python, minutes |
| 3.2 | Group 3: the setting in dMapper, on by default; new baselines after the user's look | C++, runs |

## 4. The two inertial biases

`start-velocity-over-gap`, then `tail-repropagation-acceleration`. Both are C++ and change numbers: region agent work,
full runs, and the user's look.

## 5. Settings audit (`settings-audit`)

Its table redone against today's settings, then the user's decisions. It comes before step 6, because its tables feed
the docs.

## 6. Documentation rework

The whole guide reworked once the work above has settled (the user, 2026-12-03).

## Next

1. Step 0.
2. Then 1.1 (the write-up, no runs).
3. Then 3.1 (minutes, pictures for the user).
4. Then 1.2 (the user's decision).

## See also

- [Narrow passages: roadmap](narrow-passages-roadmap.md): the earlier plan of the passage work
- [Code-review tracker](code-review-tracker.md): the findings and their status
- `openspec/changes/`: every open change with its tasks
- [All documents](README.md)
