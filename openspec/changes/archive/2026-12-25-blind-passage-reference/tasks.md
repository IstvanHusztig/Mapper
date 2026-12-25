# Tasks

Rules: tools only (no `src/`, no settings); pure Python with numpy, scipy, laspy/lazrs; one heavy job at a time;
numbers before any verdict; the bars and the thresholds are the user's. Starts after the running P2b batch.

## 1. The tool

- [x] 1.1 `tools/blind_passage.py windows <recording> <out.csv>`: read the LAZ files, cut 1 s windows on the
      recording's times, thin, normals, scatter, ratio and weak axis per window (design D1-D3), with the parameters
      as options and their defaults printed. Verify: runs on Livox 3 and writes one row per second.
      Done 2026-12-09: 254 rows for 254 s, 253 read, 96 s.
- [x] 1.2 `events <windows.csv> <events.csv>`: hysteresis and persistence (D4), decision time and event time both
      written. Verify: the unit tests of 1.4.
- [x] 1.3 `compare <windows.csv> <events.csv> <dMapper result folder> <loop closure capture>`: the agreement of
      D5 (coverage, false alarm, delays, axis angle in the world frame via dMapper's trajectory); refuses mismatched
      times. Verify: on recording 9 it prints the measures; with Livox 3's capture on recording 9's windows it refuses.
      Done 2026-12-09 the other way round too: Livox 3's windows with its own capture print the measures, with
      recording 9's capture they are refused (exit 1); the sweep compares all three recordings.
- [x] 1.4 Tests on synthetic clouds and series (spec scenarios: tube, wall across, too few points, short dip,
      flicker, refused times), beside the other tool tests. Verify: they pass with the other Python tool tests.

## 2. Calibration

- [x] 2.1 **Stop: the user fixes the bars** of design D5 before any sweep number is shown. Verify: the bars written
      into the design with the date.
- [x] 2.2 The sweep of D5 on recording 9, Livox 3 and Livox 4 (one background script, one job at a time), tables per
      setting in `experiments\passages\blind_passage\sweep\`. Verify: every setting has a row for all three
      recordings, failures visible. Done 2026-12-09: 720 rows; the judge's hole and the second reading in design D5.
- [x] 2.3 **Stop: the numbers to the user**; the user picks the definition (or none, if no setting meets the bars).
      Verify: the choice written into the design. Done 2026-12-09: an advisory, the false-alarm bar recorded
      as not met (D5), with the limit of 2.4.
- [x] 2.4 The limit (the user, 2026-12-09; design D4): a warning shown for `limit` seconds ends and stays silent
      until the reading is back. Verify: the two tests of the limit pass; on the three recordings only recording
      9's corridor is cut (shown 42-72 s).

## 3. The hand-over

- [x] 3.1 The reference folder of D6 (definition, windows and events per recording, identity, the counts for the
      cost); `--check` reproduces it. Verify: `--check` exits 0 on all three; a changed parameter makes it fail.
      Folder written 2026-12-09 (`freeze_reference.py`, tool commit a0cc9b8f), in the repository as
      `tools/baseline/blind_passage/` (af54017c). `check` on that folder: recording 9 232 windows and 4 events,
      Livox 3 254 and 6, Livox 4 367 and 10, none differs (exit 0 each); with `radius` 0.31 in a copy every window
      of recording 9 differs (exit 1) (`check_reference.out`). dLidar's C++ port reproduces all 853 windows too
      (counts equal, readings within 1e-6; its message of 2026-12-09); its limit and the events' means still to port.
- [x] 3.2 The definition and the folder's path sent to dLidar's agent (on the user's go). Verify: the message sent.
      Sent 2026-12-09 to the session "dLidar-pityu format version and docs" (the definition in the message itself,
      the limit of 30 s, the asks: thresholds as settings, the per-window table every second); not confirmed read.
- [x] 3.3 `tools/README.md` section, `checks/instruments.toml` entry (known answer: the tube; smallest effect;
      planted fault: a wall removed), the check register recorded, `python tools/build_guide.py` if a doc page
      changes. Verify: `checks/check_register.py` shows only additions. Done 2026-12-09 (d322e40a, cb66cb49).
- [x] 3.4 Archive after the user's look.
      Archived 2026-12-25 on the user's word.
