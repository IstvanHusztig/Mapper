# Tasks

Release only. No run, replay or batch without the user's go. **Stop** waits for the user.

- [x] 0.1 **Stop: this design to the user.** (accepted 2026-12-22)

## 1. Python first (saved data)
- [x] 1.1 `tools/place_after_lost_hold.py` from `rematch.py`, with D1-D3 as written, and its tests on made-up scenes (G4).
- [x] 1.2 G3, the planted slips (2026-12-22, forest and Livox 4; Livox 3 left out by the user): 200 planted, 113 found, none
      wrong by more than 10 cm.
- [x] 1.3 **Stop: the numbers to the user.**

## 2. C++ (own branch)
- [x] 2.1 The comparison in `src/domain`, equal to the Python on made-up scenes (not compared on recorded scans); tests.
- [x] 2.2 The step in the window loop, the carry, capture and record, the setting, the log; tests.
- [x] 2.3 `complexity_check.py`, the clean-code reviewer, the test suite.

## 3. Replays
- [x] 3.1 G1 at the sign, with all surfaces and with the floor version.
- [x] 3.2 G2: the whole of Livox 4 and recording 9, the forest's 30-82 s.
- [ ] 3.2b G5, the time.
      not done: not measured; kept as gate G5 in the design and in `docs/roadmap.md`.
- [x] 3.3 **Stop: the numbers to the user.**

## 4. Full runs and the look
- [x] 4.1 (2026-12-22: the sign's pole within 6 cm; one move in the walk, at the sign; 3985 s with builds beside it) The forest in full (all surfaces; without the stricter fine-time rule, which is its own step: roadmap P16).
- [x] 4.1b (2026-12-22, the user's go) Small slips planted at the sign; the window's end asked too, the mark of its own and
      the refused replay (tracker R76-R78); the section's points are not written into the map again.
- [x] 4.2 (the user accepted the forest and the window 2026-12-22, merged 9423027d and f9e39165; baselines f60121f7; step checks hold 2026-12-23) **Stop: the user looks at the sign.** Then the step checks, the baselines, the merge.
