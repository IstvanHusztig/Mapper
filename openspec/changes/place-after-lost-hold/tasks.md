# Tasks

Release only. No run, replay or batch without the user's go. **Stop** waits for the user.

- [x] 0.1 **Stop: this design to the user.** (accepted 2026-12-22)

## 1. Python first (saved data)
- [x] 1.1 `tools/place_after_lost_hold.py` from `rematch.py`, with D1-D3 as written, and its tests on made-up scenes (G4).
- [x] 1.2 G3, the planted slips (2026-12-22, forest and Livox 4; Livox 3 left out by the user): 200 planted, 113 found, none
      wrong by more than 10 cm.
- [x] 1.3 **Stop: the numbers to the user.**

## 2. C++ (own branch)
- [ ] 2.1 The comparison in `src/domain`, equal to the Python on recorded scans; tests.
- [ ] 2.2 The step in the window loop, the carry, capture and record, the setting, the log; tests.
- [ ] 2.3 `complexity_check.py`, the clean-code reviewer, the test suite.

## 3. Replays
- [ ] 3.1 G1 at the sign, with all surfaces and with the floor version.
- [ ] 3.2 G2 on the sections, G5.
- [ ] 3.3 **Stop: the numbers to the user.**

## 4. Full runs and the look
- [ ] 4.1 The forest in full, together with the stricter fine-time rule.
- [ ] 4.2 **Stop: the user looks at the sign.** Then the step checks, the baselines, the merge.
