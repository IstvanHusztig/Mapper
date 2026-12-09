# Tasks

Rules: tools only (no `src/`, no settings); pure Python with numpy, scipy, laspy/lazrs; one heavy job at a time;
numbers before any verdict; the bars and the thresholds are the user's. Starts after the running P2b batch.

## 1. The tool

- [ ] 1.1 `tools/blind_passage.py windows <recording> <out.csv>`: read the LAZ files, cut 1 s windows on the
      recording's times, thin, normals, scatter, ratio and weak axis per window (design D1-D3), with the parameters
      as options and their defaults printed. Verify: runs on Livox 3 and writes one row per second.
- [x] 1.2 `events <windows.csv> <events.csv>`: hysteresis and persistence (D4), decision time and event time both
      written. Verify: the unit tests of 1.4.
- [ ] 1.3 `compare <windows.csv> <events.csv> <dMapper result folder> <loop closure capture>`: the agreement of
      D5 (coverage, false alarm, delays, axis angle in the world frame via dMapper's trajectory); refuses mismatched
      times. Verify: on recording 9 it prints the measures; with Livox 3's capture on recording 9's windows it refuses.
- [x] 1.4 Tests on synthetic clouds and series (spec scenarios: tube, wall across, too few points, short dip,
      flicker, refused times), beside the other tool tests. Verify: they pass with the other Python tool tests.

## 2. Calibration

- [x] 2.1 **Stop: the user fixes the bars** of design D5 before any sweep number is shown. Verify: the bars written
      into the design with the date.
- [ ] 2.2 The sweep of D5 on recording 9, Livox 3 and Livox 4 (one background script, one job at a time), tables per
      setting in `experiments\passages\blind_passage\sweep\`. Verify: every setting has a row for all three
      recordings, failures visible.
- [ ] 2.3 **Stop: the numbers to the user**; the user picks the definition (or none, if no setting meets the bars).
      Verify: the choice written into the design.

## 3. The hand-over

- [ ] 3.1 The reference folder of D6 (definition, windows and events per recording, identity, the counts for the
      cost); `--check` reproduces it. Verify: `--check` exits 0 on all three; a changed parameter makes it fail.
- [ ] 3.2 The definition and the folder's path sent to dLidar's agent (on the user's go). Verify: the message sent.
- [ ] 3.3 `tools/README.md` section, `checks/instruments.toml` entry (known answer: the tube; smallest effect;
      planted fault: a wall removed), the check register recorded, `python tools/build_docs_index.py` if a doc page
      changes. Verify: `checks/check_register.py` shows only additions.
- [ ] 3.4 Archive after the user's look.
