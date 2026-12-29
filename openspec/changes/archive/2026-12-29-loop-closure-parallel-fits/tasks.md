# Tasks

Side branch from master in a standing worktree. No existing test changes. Nothing is merged without the user's go.

## 1. Before the code

- [x] 1.1 Livox 3 and the garage walk with the largest clouds with master's build, shipped Livox settings, with the
      odometry snapshot and the loop closure capture saved: the captures, times and peak memory to compare with

## 2. The fits on all cores

- [x] 2.1 `LoopClosureRegistrations::prepare` (does nothing by default) and the list of the pairs of a group in
      `LoopEdgeSearch` (D1-D3)
- [x] 2.2 `PointRegistrations`: `ready_`, the fits with the `ParallelExecutor`, `registration()` as the only place that
      adds to `tries_`; `checkpoint()` before each group (D1, D4)
- [x] 2.3 `run_loop_closure` with the optional executor, the pipeline passes its own (D5)
- [x] 2.4 Tests: one by one against several at a time in reverse and mixed order, bit for bit (poses, candidate lines,
      capture); fits computed but not asked for appear nowhere; a stop between two groups; a replay asks for nothing more

## 3. The time of the parts

- [x] 3.1 The times of each fit's parts, summed in one log line (D6); a test that it is there once and not in a replay

## 4. Checks

- [x] 4.1 The walks of 1.1 again from their snapshots: captures byte for byte identical; times and peak memory side by
      side; group sizes 16, 32 and 64, the longest wait for Pause
- [x] 4.2 `tools/complexity_check.py` and the structure review; the fixes from it
- [x] 4.3 Step checks on the branch; the full 44 and Livox 3 identical with their manifests
- [x] 4.4 The numbers to the user, with the question about the merge

## 5. After the user's go

- [x] 5.1 Merge into master, the check register recorded, step checks on master, push
- [x] 5.2 Documents by `sonetd` (back-end notes, `docs/PERFORMANCE.md`, roadmap), then this change archived
- [ ] 5.3 With the new log line: whether a cheaper rough search is worth proposing (a question to the user, no code)
      Left open at the archiving (2026-12-29): the user has not decided it; the rough search is about 95 % of the fits'
      computing time.
