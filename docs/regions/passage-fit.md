# Region: passage-fit

<!-- docs-nav -->
> [dMapper docs](../README.md) › Region knowledge files · [All documents](../README.md) · [Regions](README.md)

The passage fit is the stage after the loop closure, for a walk that passes a place more than once. It finds the blind
stretches, places them by the **stations** (surfaces across the passage seen from both ends), lists the **portions** and
fits each portion that was walked more than once, so that its visits lie on each other. Its Python prototype is
`tools/revisit_fit.py`. A region of its own since 2026-12-23 (the user's decision); before, it was the back-end's.

## Contract

The passage fit after the loop closure: a passage walked more than once is placed by what both ends see and its visits are
laid on each other; a portion that cannot be shown to fit is not published.

**Takes** (from the orchestrator's `OdometryPipeline::post_process`, only with `[passage_fit] use_passage_fit`)
- The windows as the loop closure left them, the recording's points, the IMU, and `PassageStageOptions`. These include
  `protected_ranges`, the portions the loop closure listed (`loop_closure_skip_blind_edges`, back-end).
- The gyro bias from the rests is already taken off the gyro at load (`gyro_bias_from_rests`, `passage_rests`: inertial).
  Since the fix of 2026-12-26 (branch `fix/2026-12-26-rests-bias-once`) the start-up bias is no longer taken on top of
  it. The settings hash did not change: an odometry snapshot made before the fix with the rests on is still accepted by
  `--from-snapshot`, although its windows had a bias removed twice, and `--replay-from` of an older record made so is
  not expected to come out bit for bit.

**Gives**
- The trajectory. The stations' placement of the stretches of portions that are to be fitted becomes the stage's base,
  whatever those portions' outcomes (code-review R49). A portion walked once keeps the loop closure's trajectory, and with
  no portion to be fitted nothing is written.
- Per portion one outcome: `published | not fitted | refused | stopped | contradicted`. Only `published` moves the
  trajectory beyond the stations. A portion it would fit outside `protected_ranges` is `not fitted`.
- Reports through the `PassageReport` port: `passage_stretches.csv`, `passage_faces_<n>.csv`, `passage_ties_<n>.csv`,
  `passage_placement_<n>.csv`, `passage_joins_<n>.csv`, `passage_stations_nodes.csv`, `passage_portions.csv`,
  `passage_result.csv`, `passage_witness*.csv`, per fitted portion `passage_fit_p<n>.csv`, `passage_updates_p<n>.csv`,
  `passage_pieces_p<n>.csv`; a `passage_fit` block in the results JSON and a `passage fit summary` log line.

**What the others rely on**
- The result does not depend on the free memory or the thread count. A failure inside the stage keeps the loop closure's
  trajectory and is logged; `passage_fit_strict` makes it exit 1 (for the checks).
- The pipeline's call, the `[passage_fit]` settings, their refusals (`settings_refusals.cpp`: refused without
  `use_loop_closure`, with `loop_closure_fine_time_placement`, `use_consistency` or `use_gyro_bias_estimation`, without
  `gyro_bias_from_rests` or `loop_closure_skip_blind_edges`, or with a schedule value below 1) and the command line are the
  orchestrator's.
- Portions are fitted in levels 1 to 5: whole updates, then a cap per knot, then reversal damping
  (`passage_fit_updates_whole/capped/damped` = 4/12/30); dense up to `passage_fit_dense_max_unknowns`, sparse above; a
  portion over `passage_fit_max_unknowns` is refused. The walk beyond the range is carried rigidly; the **witness** (the
  walk just outside the range, before and after) is read.
- On only in `settings/livox-vertical-passages.toml`. Not on by default until a second passage recording (roadmap A.5).
  The stage does what the accepted Python chain does (`openspec/specs/passage-fit-stage/spec.md`).

## Owns

- `src/domain/passage_faces.*`, `passage_stations.*`, `passage_portions.*`, `passage_fit_summary.h`, `revisit_*`
  (patches, pairs, terms, solve, fit, carry, witness).
- `src/application/passage_stage.*`, `passage_checks.*` (the checks against the Python chain, `--replay-passages` with
  `--passage-parts` and `--passage-state`; a run asks none), `passage_inputs.*` (what the stage and the checks both read);
  `src/infrastructure/folder_passage_report.*`, `passage_state_file.*`.
- Tests `tests/passage_faces_test.cpp`, `passage_stations_test.cpp`, `passage_portions_test.cpp`,
  `passage_stage_test.cpp`, `passage_frame_test.cpp`, `passage_state_file_test.cpp`, `tests/revisit_*_test.cpp`.
- `tools/revisit_fit.py` and `tests/test_revisit_fit.py`: the prototype (named exactly, so not the verification's
  `tools/**`).
- Not owned, though close: `src/domain/passage_rests.*` (inertial), `loop_blind_touch` and the portions list the loop
  closure starts from (`loop_closure.cpp`, back-end), the pipeline's call, settings, refusals and the CLI
  (`loop_closure_replay_cli.cpp`, orchestrator), `tools/passage_stations.py`, `tools/along_check.py`,
  `tools/passage_chain.py` and `tools/passage_port_check.py` (verification).

## How to check your work

- **Unit tests** (Release `lidar_odometry_tests`, from `out/build/x64-Release/bin`): `-tc="passage*,revisit*"`, and
  `tests/test_revisit_fit.py` (85 cases, about 30 min).
- **Passage replay** (the port's check): `dMapper-cmd --replay-passages <loop closure capture> <recording folder>
  <params.toml> <output folder> [--passage-parts stations|portions|fit] [--passage-state F --update L.I]` runs the stage
  alone from a capture's loop-closed trajectory. Parts and single updates are short; a whole replay is long and needs the
  recording (ask for it as "runs wanted"). Never two on the same recording folder.
- `--passage-state` resumes a portion's fit from a state file of `tools/revisit_fit.py --export-update L.I --export-dir F`
  (format DMPSTATE); the stage writes `passage_fit_state_p<n>.bin`, from which the Python resumes.
- **Port check:** `python tools/passage_port_check.py stations|portions|pairs|update|fit` compares the tables part by part
  with the Python's. The fit holds within design D8's tolerance: the fit's own floor scatters 0.4 m along in a blind
  stretch.
- The stage is not covered by `tools/step_checks.py`'s replays (they run the window loop); its unit tests are.
- **Gate:** recording 9 through dMapper (the spec's "Recording 9 through dMapper alone holds the limits"), judged against
  the accepted `experiments\passages\chain\gate_rec9`. It is a full run: the orchestrator's.
- **Yardstick along:** `tools/along_check.py` (the verification's, kept apart on purpose); `tools/passage_check_rec9.py`
  is the report card.
- **Probes:** `revisit_fit.py fit --set probes=... probe_range=... probe_stretch_s=...` writes `probe_rows.csv`, read by
  `dMapper-cmd --probe`; `revisit_fit.py probes <capture> <recording> --saved <fit folder> --update L.I` rebuilds one update.

## Known flaws

- **The revisit fit's placement along a blind stretch scatters by about 0.36 m between runs of the same walk** (a recorded
  weakness, the user, 2026-12-10; roadmap P3b, closed 2026-12-11 without a fix). Recording 9, three runs of the stage whose
  odometry snapshot, loop closure capture and stations are byte-identical and whose input differs in one gyro sample by
  1e-6 rad/s: run 2 ends 0.362 m from runs 1 and 3 at 173.6 s, runs 1 and 3 0.113 m apart; above 5 cm only between 56 and
  177 s. Two runs of 2026-12-07, before P3, ended 0.346 m apart, so it is not new. The gate's limit there (0.35 m from the
  accepted result, outside 50-76 s) is no larger than the scatter: one run that misses it is neither a regression nor
  proof of none. Between about 165 and 185 s almost no moment of the along yardstick is judged, so nothing says which run
  is right (`experiments\passages\p3_refs\gate_rows.out`, `moments.out`; read by the conclusion reviewer). P3b
  (`experiments\passages\p3b`): runs 1 and 2 differ only at 167-177 s, by at most 36.1 cm, total costs at the probe by
  0.1 % (48,214 and 48,254), and after about update 10 a run's cost wanders over 48,050-48,480 without a trend. Run 1
  ended unsettled at the limit of 30 updates (at about 172 s it still wanted 12-14 cm in updates 24, 26, 27), run 2
  settled by the damping after 21 still wanting 1.3 cm; at the end states no source pushes by more than 1.5 cm per 2 s on
  average. Reading: nothing reliable holds the position along there. Not shown: that no term pulls wrongly; whether more
  updates settle it; why 150-158 s and 184-188 s, which look alike, agree between the runs. **The sigma along that the
  fit publishes there (1.0-1.4 cm) is not to be trusted:** the scatter is 25 times larger.
- **The level by gravity moves the fitted path along the blind passage** (`loop_closure_hold_level`, 2027-01-02, one run
  each way; the user accepted merging with it): recording 9 by up to 0.71 m (170-174 s; about 0.4 m at 52-56 s), more
  than the known scatter along of about 0.4 m. Which path is right is not known; the gap between passes cannot show it.
  A distance along the passage measured by tape or laser would settle it.
- **The stage's gyro input is rounded to single precision** (port check of `passage-fit-three-flaws` 5.1, 2026-12-10).
  With the C++'s own inputs the gyro item of one update misses its limit of 1e-9 relative (gradient 7.82e-7 at update 1.1,
  1.29e-6 at 1.2; the applied step within 1e-8 m); with the Python's inputs it holds. The inputs differ by 2.19e-7 rad/s;
  two float roundings in `remove_gyro_bias_from_rests` (`passage_rests.cpp`, inertial's) give 2.187e-7 in a simulation,
  not measured in the C++.
- **A blind stretch the stage does not fit gets no placement along its passage** (Livox 3's stairs; narrowed 2026-12-08 by
  `blind-edges-in-fitted-portions`: loop edges are now left out only inside a portion to be fitted, and a one-pass portion
  keeps the loop closure's trajectory). The map is back at the normal settings' level (8 mm, no pair at 0.30 m), but the
  wall piece seen from the stairs at 216-218 s still lies 0.23 m from its other visits (normal settings: 0.01-0.04 m).
  **Not the fine-time step** (measured 2026-12-09, `stage_runs\rec3_finetime`: eligible, sigma 4.49 m, not applied, edge
  55 -> 99 contradicted; with the normal settings edge 55 -> 98 contradicted). The difference is in the odometry: the loop
  closure's largest segment correction is 0.30 m with the normal settings, 1.81 m with the passage settings (gyro bias
  from one rest, running estimate off, acceleration offset held). Neither alone (`stage_runs\rec3_runA`, `rec3_runB`,
  `rec3_ab.out`): offset walk back at 0.01 gives 0.32 m and stairs 0.08-0.13 m off to the other side (wall pairs 10 mm
  median, 115 at or above 80 mm against 101); running estimate on with the rests off (stage off) gives 0.67 m and stairs
  0.07-0.10 m; both differ most from the baseline at 214-216 s (0.21 m). Recorded (the user, 2026-12-09). **This wall
  cannot rank the settings: one loop registration decides it.** Noise floor of the normal settings (base and six
  perturbations, no window at the time limit; `stage_runs\rec3_noise`, `p2b_next.out`): odometry moves at most 0.042 m,
  the final result 0.689 m (thinning -1 mm) and 0.745 m (+1 mm) at 216.0 s (limit 0.50 m), 0.324 m with the averaging
  span +5 %. The visit at 216 s ends a weak run (windows 585-601, 210.6-216.7 s, sigma 2.12 m; 587-601 and 1.67 m with
  thinning -1 mm). Registration 54 -> 100 is accepted in base, span -5 % and edge sigma +-10 % (correction 0.01 m),
  rejected with the thinning changed (overlap 0.52 -> 0.50 and 0.45; no threshold named in the log); cross-floor 91 => 100
  is accepted in every member: with 54 -> 100 present it is dropped (residual 0.63 m), without it it stays and the wall
  lies 0.44-0.51 m off (4 pairs at or above 0.30 m; with it 0.01-0.06 m, none); span +5 % keeps both (83 edges),
  0.14-0.24 m. The match check passes 91 => 100 (T 2.6-3.3, limit 20.5); the fine-time reading puts it at -0.50 m against
  0.35-0.37 m and drops no edge, by design. Four members with the edge against two without; the passage settings' own noise
  floor is not measured. Recording 9 with the offset walk at 0.01 (`stage_runs\rec9_offset`, one run): report card 17 of
  17, but 10 windows above 2.5 m/s (up to 5.17 m/s at 63-66 and 74 s; none with 0.0001), largest loop correction 1.62 m
  against 1.48 m, 0.66 m from the accepted chain at 169.6 s against 0.17 m: the passage settings keep 0.0001. Remedy for
  the normal settings: the back-end's time-support limit (takes 91 => 100 out); the passage settings run without it. Not
  exercised on data: a walk with a fitted and a one-pass portion; the stage overruling a portion whose loop edges were used.
- **A moment that starts more than a metre off along a passage is not repaired by the coarse levels** and is placed, or
  not, by a slow creep at the finest level; the outcome turns on a few decimetres of the start (recording 9, 147-149 s;
  design D34, D35). Codex's open findings: the pair rows' projection, the pair search against the gate, a same-level
  resume, the accelerometer's even-second rows.
- **R45** (open): smaller points of a master review: `tools/passage_port_check.py` leaves out items silently when a Python
  input is missing; `--replay-passages --passage-state` logged "one update" before the stage read it; `passage_horizontal`
  gives NaN for a weak axis near vertical, as the Python does (a vertical shaft: to be confirmed that it reaches no index
  or pose).
- **R33** (Python chain only, recorded): whether a portion is fitted depends on the free memory at run time. The C++ stage
  does not.
- **R35** (recorded): the prototype's handle is clipped to half the fitted span only; a margin shorter than `end_handle_s`
  (near a rest) lets the handle's mean motion include nodes of the blind stretch.

## To split in the first job

From `python tools/function_sizes.py src --min 80` (2026-12-27): `revisit_fit` (`revisit_fit.cpp`, 649 lines),
`passage_fit_portions` (319) and `run_passage_stage` (124, `passage_stage.cpp`), `passage_run_stretch`
(`passage_stations.cpp`, 256), `passage_list_portions` (`passage_portions.cpp`, 171), `revisit_force_rows`
(`revisit_terms.cpp`, 165), `passage_build_map` (155), `revisit_find_pairs` (134), `revisit_carry_with_handle` (132),
`read_passage_state` (112), `passage_epochs` (110), `revisit_prior_rows` (109), `revisit_form_patches` and
`revisit_class_displacement` (108), `passage_views` (99), `revisit_jacobian_normals` (92), `passage_peaks` (80). The
CLI's `run_passage_replay` (128) is the orchestrator's. `report_start_pairs`, `carry_and_witness`, `one_update` and
`update_file` are done (2026-12-27, the checks moved out of the stage).

## Experiments

- **2026-12-10, the fit's three flaws closed** (`passage-fit-three-flaws`, merged ec3f8a19): the gyro term's columns for the
  bias and the knots' rotations are the residual's exact Jacobian with the weight held fixed (relative 1e-10 in Python,
  finite differences at 0, 0.06 and 0.3 rad/s in both); the Python applies the settings' gyro scale; stations and witness
  keep full digits. Updates 1.1 and 1.2 hold in every item with the Python's inputs (levels 2-5 and later not checked,
  `experiments/regions/back-end/2026-12-10-port-check/`). References (the user; `experiments\passages\p3_refs\`, do not
  delete): Python `py_chain` (17 moments of the along yardstick off against the gate's 6), C++ `rec9_d1` (port check ran on
  its capture), `rec9_d2`, `rec9_d3` as its spread. Recording 9 gate: recess, stairs, walls between passes (median 0.3 cm,
  p90 0.7-0.9 cm), walk after the stretch (0.016-0.024 m) and witness hold on all four; outside 50-76 s the C++ is 0.456,
  0.302, 0.441 m from the accepted result (limit 0.35), Python 0.155 m; moments off C++ 2, 1, 3, Python 17 (8 on
  2026-12-05); report card 0, 1 (wall angle spread 1.05 deg, within 1.5), 0 of 17 fail. P3's effect at 160-190 s cannot be
  separated from the scatter. Stations' cost C++ 53.4, 57.8, 55.8 (58.0 on 2026-12-08), Python 66.0 (the lean to a higher
  C++ cost, 85.5 and 81.5 on 2026-12-07, not seen). Livox 3 and 4 unchanged (one pass, not fitted; contradicted, -2.3 to
  -6.8 cm in height, not published).
- **2026-12-08, loop edges inside a portion to be fitted** (`blind-edges-in-fitted-portions`): recording 9 bit for bit (65
  edges unused), Livox 3 no range (equal to the setting off; wall pairs 0.008 / 0.248 m), Livox 4 range 425-562, 10 of 34
  unused, contradicted (wall pairs 0.014 / 0.231 m). The stage places only the to-fit portions' stretches; pieces table last
  (R57), stopped portions' held knots out of the count (R59).
  `experiments/regions/back-end/2026-12-08-blind-edges-fitted-portions/`.
- **2026-12-08, review R54-R56:** unreadable points stop only their portion; off-IMU node stamps fail the stage (R52 path);
  a portion's tables reach the report only when its outcome is final. Stations and portions byte for byte master's; whole
  fit published and supported in 2005 s. Open: a drop method on `PassageReport` for a port that fails mid-portion.
  `experiments/regions/back-end/2026-12-08-review-r54-r56/`.
- **2026-12-08, the loop's review** (`passage-fit-stage` 6.2b, R49-R51): the stations' trajectory is the base; later
  stretches turned with their start; a failed allocation stops only its portion, write undone.
  `experiments/regions/back-end/2026-12-08-stage-review/`.
- **2026-12-07, stage wired** (6.1, 6.2): loop over portions, outcomes (D5), size limit (D6), reports (D7), pause per update;
  on made-up corridors every outcome, threads bit for bit, pause equals unpaused; updates 1.1, fit 5.2 and carry bit for
  bit. `experiments/regions/back-end/2026-12-07-stage-loop/`.
- **2026-12-07, update, carry, witness** (5.4-5.7): updates from the Python's inputs within 2.6e-13 relative, step within
  1.3e-11 m; from the stage's own all but the gyro (matrix 1.8e-9, gradient up to 8.6e-7), step within 4e-9 m; carry and
  witness within 1e-12; C++ 17-28 s per update against 11-207 s; 6.0 GB at the finest level.
  `experiments/regions/back-end/2026-12-07-fit-parts-2/`.
- **2026-12-07, patches, pairs, terms, solve** (5.1-5.3): recording 9 sets equal the Python's (level 1: 230444 pairs, levels
  3-5 about 6.5 million), values within 1e-11 relative, start within 2.75e-9 m, C++ serial 2-11 s per level against 6-60 s;
  the gyro bias derivative is the Python's approximation (about 2x off on z in a turn).
  `experiments/regions/back-end/2026-12-07-fit-parts-1/`.
- **2026-12-07, stations and portions** (4.1-4.3, merged 21d738f): directions within 2.8e-17, faces 7e-15, node positions
  2.75e-9 m against `gate_m20`; two single-wall joins swap order (rms tie; accepted by the user); 41 s and 0.68 GB against
  2 min. `experiments/regions/back-end/2026-12-07-passage-stations/`.
- **2026-12-06, per-update bias and offset saved** (`per-term-probes` 2.3, 8840f9f): `revisit_moves.npz` has `bias_before`,
  `offset_before`; saved against live at most 3.8e-9 m, 3.7e-8 deg, 6.9e-12 rad/s, 4.9e-10 m/s2 (before: bias and offset
  rows off by up to 1.5x their value). Every other file unchanged.
- **2026-12-06, the fit's probe point** (`per-term-probes` group 2, 4ceefdc): `probe_rows.csv` per update, results identical
  with probes on and off; rebuild without gyro within 5e-9 m; all probes 113-119 s against about 50 s (test walk); refused
  above `dense_max_unknowns`.
- **2026-12-05, fit on portions** (`passage-fit-portions`, a28139d, b769d7c; default decided by the user): per-stretch
  directions, `end_handle_s=10` (pose across the range end the start's own, largest difference 1e-15), `check --between`
  witness, SuperLU above 12,000 unknowns (the user's rule D8; fill 1.9-2.1, fine update 139 s, peak 7.5 GB). Gate
  (`experiments/passages/chain/portions/gate.md`, `experiments/passages/chain/portions/cost.md`): margin 20 s (range 16.3-215.4 s) published and supported, 107 min,
  7.3 GB; missed narrowly: 0.353 m outside 50-76 s (0.35) and 8 along moments off (6); report card 0 of 17. Margin 5 s (19
  off, 0.407 m) not taken. Accepted by the user, stairs near 3 m a bit noisier (recorded). The chain fits portions by
  default (`--whole-walk` for the whole walk). Review fixes R31, R34 (d865b0c): witness sigma with G/(G-1), `nan` below 5
  voxels; arguments refused before the first level; the fit bit-identical.
- **2026-12-02, the bridge placed by the inertial rows** (`passage-bridge-placed-first`, D36): accelerometer windows every
  T/2 with full covariance (0.72 / 0.25 / 0.03, plus 0.004 m/s2; cond over 232 s 2.65e8 -> 73); `stay_from_stations` default
  off, set by the chain (the user). Recording 9 both starts: recess gap +4 / +3 / +4 cm (-122 at start), recess edges 0.08 /
  0.09 m (`fit_d29` 0.13 / 0.11), stairs pass, report card 1 of 17 as `fit_d29`, 50-76 s up to 0.9-1.0 m behind `fit_d29`;
  accepted by the user's look; last level does not settle (2.8-3.0 cm). `experiments/passages/chain/bench/coarse_read.py`,
  `experiments/passages/chain/full_rec9`, `experiments/passages/rec9/bias/accel_stay_full`.
  Exact pair rows (db69e92, not merged): common shift change 0.100 -> 0.000 per m, four Fit tests fail (see Open
  questions). `experiments/regions/back-end/2026-12-02-accel-phase-and-pair-jacobian/`.
- **2026-11-20 .. 12-02, the prototype** (`revisit-joint-fit`, D1-D35): knots every 0.2 s moved by planar patch pairs, gyro,
  accelerometer, stations, priors; five levels (voxel / gate 0.6/1.5 to 0.15/0.1 m). Recording 9 `rec9/bias/fit_d29`
  accepted (2026-11-30): walls of two passes within 0.3 cm median, 0.8 cm p90, width 117-121 cm, 2 h, 7.5 GB. The chain
  reproduces it only with `local_cap_s = 1` (D35, `chain/full_rec9/local_cap_fine`: recess within 5 cm, 40-42 s 16-26 cm
  off). The return past the recess (147-149 s) starts 1.1-1.3 m off along inside the stations' bridge 137.75-153.75 s,
  coarse stages leave it 1.3-1.6 m off, the finest creeps back 2-5 cm per update; a 0.17 m other coarse result ended 0.73 m
  off (support-span fix changes the pull there under 1 %). So one run against `fit_d29` there is noise, not evidence.
  `experiments/passages/chain/scan_chain.py`, `experiments/passages/codex_creep_review_prompt.md`.

## Ideas rejected

- **Fit margin 5 s** instead of 20 s (2026-12-05): 19 along moments off and 0.407 m against 8 and 0.353 m.
- **The standing hold** (in the stage's plan until 2026-12-06): removed on the user's decision (inertial's experiment); its
  C++ gait reading was removed too (R37).
- **Exact pair rows** are not merged (four guard tests fail); this is an open question, not a rejection.

## Open questions

- **The exact pair derivative** (branch `region/back-end/2026-12-02-accel-phase-and-pair-jacobian`, db69e92): the pair rows
  project each end with its own knot's held motions, so a common shift changes a pair's predicted distance by 0.08-0.18 per
  m (lidar-matching, 2026-12-02); exact rows break four guard tests (featureless tube 5.21 cm along, two layers 11.61 cm,
  step edge 5.09 cm, last level seed 23 26.0 mm). How can a pair stay exact and still not slide on its normals' noise in a
  motion it does not hold? Candidate: add the normal's direction variance times the squared tangential separation to the
  pair's variance.
- **The whitened accelerometer rows' `drop`:** 1e-9 -> 1e-6 changes the normal matrix by 3.9e-8 relative and keeps about
  30 % fewer entries (reach 24 windows instead of 37). A speed question, not taken.
- **Which length along is right:** from 46 s the D36 fit lies about 0.15 m further along than `fit_d29` at the recess and
  far stair, and the stretch without relief (50-76 s) up to 0.9-1.0 m behind; to be checked against ranges to both end
  walls (D34 "the length is short").
- **Is the fit the place to repair a blind stretch's error along**, or should its start be placed first by a search over
  offsets (as the stations' ties and the back-end's fine-time placement do)? The production form (second odometry pass or
  batch fit) is the user's decision.
- Is the C++ stage's scatter along (Known flaws) reduced by more updates? Not tried.

## See also

- [Regions](README.md)
- [Back-end region](back-end.md) (the loop edges the stage depends on)
- [Back-end corrections](../back-end-corrections.html)
- [Narrow passages: roadmap](../narrow-passages-roadmap.md)
- [Code-review tracker](../code-review-tracker.md)
- [All documents](../README.md)
