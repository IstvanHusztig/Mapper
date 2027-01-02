## 1. Build

- [x] 1.1 Prototype on five saved captures, sigma and alternatives (design D1-D4)
- [x] 1.2 `loop_level`, the pose graph's level term, the turn, walks without loops, settings, tests
- [x] 1.3 Golden settings files, owners

## 2. Check

- [x] 2.1 Five captures: bit for bit with the setting off; on: heights, agreement between passes
  Result: off, the map files of five recordings are identical to master; on, forest lowest point -11.39 -> -3.62 m, mean gap between passes: design, last table
- [x] 2.2 Real runs from the saved snapshots; the forest's lowest point against the user's roughly 4 m: -3.62 m (master -11.39)
- [x] 2.3 Recording 9 with the passage settings
  Result: gap 10.48 -> 10.45 mm, over 8 cm 1.10 % both, fit published both times; the fitted path moves by up to 0.71 m along the blind passage
- [x] 2.4 Structure review (six findings, fixed), unit tests
- [x] 2.4b Step checks
  Result: 970 C++ tests passed; four differences: the `livox8` map (expected), the settings file of 44_short, one log message's wording, and the passage tool's settings test (changed on the user's decision)
- [ ] 2.5 The user's look at the forest's map

## 3. Ship

- [ ] 3.1 master, then `release/27.1a`
- [ ] 3.2 Documents (sonetd), check register, baselines
