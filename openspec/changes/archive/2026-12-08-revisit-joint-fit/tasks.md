# Tasks

All code on the branch `narrow-experiment`; nothing goes to master before the user says so. Recording 9 is the only
recording (the user, 2026-11-28). Python only: no dMapper run, no agent, no build. Experiment folder:
`C:\Users\User\Downloads\dLidar\experiments\passages\rec9\` (results in `results_fit.md` there). Numbers before
verdicts; the user judges the clouds. Each task starts on the user's go. Building: Opus, high effort; the conclusions:
Fable, high.

## 1. The patches and the yardstick (design D2, D7)

- [x] 1.1 `tools/revisit_fit.py`: the `Rule` constants; reading a capture, the cache and a trajectory folder; views,
      patches, block patches, pairs by separation class; tests on made-up points.
- [x] 1.2 `check`: the report by separation class and direction with coverage, NOT MEASURED below `min_pairs`,
      thickness, `--hold`; tests.
- [x] 1.3 The generator of made-up passages in `tests/test_revisit_fit.py` (design D9).

## 2. The joint fit (design D2 to D6)

- [ ] 2.1 The correction on knots; the pair residual with both sides in the Jacobian, the weights, the cap, the
      kernel; the levels with their gates; the stop when a class loses its pairs. Tests: planted errors on both visits
      recovered; the start beyond the coarsest gate stops with the message and writes nothing.
- [ ] 2.2 The gyro term with its bias, the report of the start's departure from the gyro. Tests: a planted gyro bias
      is recovered.
- [ ] 2.3 The stations as measurements along, the priors, the gauge and its naming. Tests: a step edge between two
      stations moves the second visit back while station views stay within their sigma; visits swapped and the gauge
      at the other end give the same relative geometry.
- [ ] 2.4 Sigmas per knot and the "held by the prior" flags; the outputs. Tests: the featureless tube, the two-layer
      scene, the dwell, the output scenario of the spec.
- [x] 2.6 The coarse tie along the travel (D10), with tests.
- [x] 2.8 D11 in the tie stage, with tests.
- [ ] 2.5 `tools/README.md` entries (`revisit_fit.py`, `along_check.py`); the sections in `checks/instruments.toml`.
      Done when the tool tests pass in `tools/step_checks.py` and the change validates.

## 2b. Ties and free space in the fit (design D12, D13; only on the user's decision at 2.29)

- [x] 2.10 D14, the faults with their tests.
- [ ] 2.11 D12: the tie factor between two groups of knots, targets against the original start, one optimisation.
      Tests: an injected 0.40 m tie changes the visits' relative place by 0.40 m within 3 cm; a station's place kept.
- [ ] 2.12 D13: rays from the optical origin, occupancy, unknown space, places with their curves and opportunity,
      bounds. Tests: a ledge seen from below and from on top; a real overhang, a grazing ray and a true opening; a far
      fault that does not outvote a near place.

## 2c. The accelerometer (design D15 to D19)

- [x] 2.14 D15's check (`motion`), with its known-answer tests.
- [x] 2.15 D15's term: the accelerometer rows with the offset; the gyro bias on its own knots; tests.
- [x] 2.16 D16: sigmas of far places per source removed, settling, the jump list, the pairs gated again; tests.
- [x] 2.19 D18: disjoint windows, the derivative, coverage on made-up walks; tests.
- [ ] 2.20 D19, first part (Opus high; about 3 hours): one window rule for the term and the check; the check with a
      declared offset; the term withheld in blocks (an option of its own); the guard's three outcomes. Tests: a
      planted 1 degree tilt at a fixed heading read with the declared offset; a held block gives no row and the check
      is read there; planted shifts of 8, 20 and +-32 ms; a flat record.
- [ ] 2.21 D20's sigma of far places (only if a far height is to be stated in centimetres, on the user's go).
- [ ] 2.22 D19 and D20, the rest (with 2.28): unbroken spans for every term; the jump list from the rows' own
      residuals, pairs followed by their returns; candidates through confirmation; tests.

## 2e. Recording 9 (design D21 to D27; each task on the user's go)

- [x] 2.23 R22, the comparison set of recording 9 frozen (`rec9\freeze_r22.py`, `rec9\r22\`); closed 2026-11-28 with
      the limits fixed by the user (D27).
- [ ] 2.24 D22, the free-space measure (Opus high; about a day): a command of its own; tests on the scene made per
      firing; tolerances fixed there. Then read, no fit: recording 9's frozen places on the stations' and the fits'
      trajectories. **Stop: the numbers to the user.**
- [x] 2.25 D25: the rests read on recording 9 (6.0 s and 227.0 s), the ends carried, pairs per leg, the state saved,
      the check's largest stretches listed; 57 tests pass.
      **Replaced 2026-12-05 (2.26-2.29):** by change `passage-fit-portions` (stage D), whose gate on recording 9 the
      user accepted; R25, D23 and R27 as its design's table of earlier requirements states. These four tasks stay
      open here and are closed with this change (roadmap A.6).
- [ ] 2.26 D23, the fit of a place (Opus high; about a day): the times that see a place, named; knots that move and
      views that observe; anchors as measurements; the join's report (R25). Tests: a made-up stair fitted without one
      of its viewing intervals stays doubled and says which is missing; a misplaced anchor does not bend the inside
      beyond its sigma; nothing outside moves. Then the first portion (the far end with the raised part, about 108-152
      s) set up, not judged.
- [ ] 2.27 D24's test on that portion (Opus high; about 2 hours). **Stop (Fable high): the step rule is chosen.**
- [ ] 2.28 The chosen rule built, with 2.22. The portion fitted until settled: R25, R26, R27, R18 and R21, the prior on
      and negligible (D17); then a second portion of recording 9 with the same constants. **Stop: the numbers to the
      user; a regression holds 2.29.**
- [ ] 2.29 The acceptance on recording 9: the portions named beforehand, fitted; the cloud of the whole recording; the
      table R18 to R27 with every place not judged and every stretch unresolved. **Stop (Fable high): the user's look.**
      Then, with the user: 2.11 and 2.12 (free space into the fit), group 3.

## 2f. The position along (design D26)

- [x] 2.30 The stations' "hidden" rule and report (with `passage-stations-and-standing-hold` task 2.8): recording 9
      18 -> 20 joins, the view at 154 s placed +3.49 m, sigma 1.74 -> 0.30 m; Livox 3 unchanged, Livox 4 still without
      a join; 33 tests.
- [x] 2.31 The exploratory fit of recording 9 from the corrected stations (`rec9\fit9_d26`): ghosts and the doubled
      stair gone, the floor rises 0.7 degrees at 33.5-40 m; the user: "yes except the bent it looks better".
- [x] 2.32 The measure of the position along (`tools/along_check.py`, 10 tests); read on recording 9 (D27).

## 2g. After the first good map (2026-11-29)

The chain (`experiments\passages\STATE.md`): gyro bias from both rests, the running estimate off, gravity held, the
stations, this fit. The user calls the cloud good (`rec9\bias\scan9_fit_best.laz`). Two audits (mine,
`rec9\audit_good_chain.md`; Codex's, `codex_good_chain_audit_answer.md`) found:
- the fit not settled;
- the fit tilting the far half of the floor (+0.4 to +0.8 deg; the user: the floor does not rise);
- its coarse shape tie moving the walk at 50-57 s by up to 3.2 m against a plausible walk (the stations: a steady
  0.6 m/s between two stops; the fit: 0.9 m back, then 6.4 m in about 5 s);
- different gyro inputs for the odometry and the fit;
- a chain that does not rerun unaided.

The user's facts, as checks only: the corridor is straight, the floor between the stairs is level, and there are
several recesses on the right side (seen from the start towards the far end).

- [x] 2.33 The report card (Opus high; about 2 to 3 hours; saved results only): one script
      (`rec9\report_card.py`) that takes trajectories with their clouds and checks each against what no stage
      optimises, pass or fail per line:
      - the end pose against the raw rest scans (0.127-0.131 m, about 33.2 deg);
      - the floor slope per flat and pass, with the flats chosen by time (level: the user);
      - the wall angle per 10 s slice (straight: the user);
      - the walk's plausibility against the step detection (no travel while standing, no stepping back while walking,
        a human speed);
      - the travel against the range changes to far surfaces (Codex: +5.65 m at 43.75-59.75 s, about 37.7 m at
        34.75-137.25 s);
      - the three stairs on both passes (the shift that best aligns the passes' floor profiles, and their difference
        unshifted).

      Run on the odometry, the stations, D26 and the fit from the best run.
      Done 2026-11-29 (`rec9/report_card.py`, `rec9/report_card.txt`; two checks corrected before reading: the
      stairs by the mean profile difference, the median being blind on flat floor; the backwards walk not within
      3 s of the turn-around; the standing limit one step, 0.7 m, since every version moves 0.2-0.65 m while
      standing and scanning). Fails out of 17: odometry 11, stations 7, D26 5, fit from the best run 6.
      - The stairs pass for both fits and fail for the stations and the odometry, as the user saw.
      - Only the fit from the best run passes the end pose (0.124 m, 33.22 deg).
      - It fails the walk at 49-62 s (0.95 m back while walking, 1.05 m while standing), where the shape tie moved it.
      - Every version fails the far floor (34.5-37.5 m): the fits rise +0.5 to +0.75 deg, the stations and the
        odometry fall 0.35-0.43 deg.
      - Every version fails the wall angle spread (1.3-2.0 deg against a limit of 1.0).
- [ ] 2.34 The fit's faults, each fixed on its own and judged by 2.33: the coarse shape tie against a plausible
      walk, the tilt against the accelerometer, settling.
      - [x] 2.34a The coarse shape tie off (`tie_reach_m=0`, `rec9\bias\fit_notie`): the walk at 49-62 s plausible,
        stairs and end pose still pass, 5 of 17 fail (was 6); the user: "on the right track". The tie leaves the chain.
      - [x] 2.34b D28, overlapping accelerometer windows with their correlation (the user's go and OK to change D18's
        tests, 2026-11-29): the term, its test with the place held weakly along, D18's tests kept or restated; then
        the fit from the best run without the coarse tie (`rec9\bias\fit_overlap`), judged by the report card with
        the pass rule of D28. Done 2026-11-30 (1f92b8e; 59 tests pass, the derivative test now on the rows before
        whitening): 2 of 17 fail (was 5); every floor within 0.13 deg (the far one +0.06 / -0.07); the check at the far
        end within 0.18 deg by the mean per phase (phase 3 scatters 0.78 rms over 6 windows); stairs, end pose,
        travel, standing and backwards walk pass. Still failing: 2.09 m/s for 1 s near 147 s (there before, at
        146.8 s), the wall angle spread 1.74 deg. No level settles (last updates 5-42 cm).
      - [ ] 2.34c Settling (planned 2026-11-30 by Fable; parts 1-6 done; 8-11 planned 2026-11-30 after the Codex review,
        design D30, on the user's go; 7 last). Read at the start: every update of the last run
        was scaled down to its cap (5 cm at the finest level, the whole update shrunk by its largest move), the pairs'
        distances no longer change (median 0.3 cm), no cost is compared before and after a step, 4 updates per level.
        Suspected (not shown): a few weakly held knots ask for large moves and the global scaling slows the rest.
        1. DONE (1d23659): the fit reports per update (results unchanged): the scale factor, where and in which direction (along,
           sideways, up, turn) the largest wanted moves lie, how many knots exceed the cap, the cost per source before
           the update against the step's prediction.
        2. DONE (1d23659): a resume: the fit continued from a saved state at the finest level.
        3. DONE: one run, 12 more updates from `rec9\bias\fit_overlap` (`rec9\fit_settle.sh`, `rec9\bias\fit_settle`,
           21 min): NOT SETTLED (last update 5.00 cm, capped); the knots over the cap 241 -> 3; the walk moved up to
           44 cm (149 s); report card 2 -> 1 fail (speed passes, wall spread 1.74 -> 1.18 deg).
        4. DONE (Fable): the rule is D29: levels run until they settle, a reversing update is shortened, the wanted
           update reported. On the made-up passage the last level reverses itself (22 of 25 updates); on recording 9
           the moves were steady progress (a swing of 0.66 deg beyond 12 m, slides along of a few seconds).
        5. DONE (7de1a70): D29 built in `tools/revisit_fit.py`: the factor, the wanted update and the factor per update
           (log, CSV), settled by damping in the level report; tests (the factor by hand; the made-up passage settles
           at the last level with no larger error).
        6. DONE: one run, `fit_settle` continued at the last level (`rec9\fit_d29.sh`, `rec9\bias\fit_d29`, 30 updates
           in 52 min): NOT SETTLED (last update 4.07 cm 0.039 deg, factor 1); 1 of 30 updates reversed; the walk moved
           up to 1.00 m (148.8 s), nearly all along; the recess of the two passes about 1 m apart before, 0.12 m
           after; report card 1 of 17 fail before and after (wall spread 1.18 -> 1.12 deg). Read in D30: the fit
           walks, it does not go back and forth; D29 neither confirmed nor contradicted on recording 9.
        8. DONE: readings, no result changed (D30). In `tools/revisit_fit.py`: per update every knot's wanted (as
           solved) and applied move (`revisit_moves.npz`, updates x knots x 6); the pairs' cost after the update on
           the same pairs (`same_pair_cost`: the same patches, normals, weights; logged with the share of the
           predicted drop) and for the sources that follow from the state their cost at the next update
           (`cost_*_after` in `revisit_updates.csv`); per level over its last `stretch_updates` (4) updates, per
           stretch of `stretch_s` (2 s), the distance moved and the net move at the knot that moved farthest, read
           at rest / back and forth (net below `cycle_ratio` 0.5 of the distance) / still moving, lengths in three
           dimensions only (`stretch_reading`, `revisit_stretches.csv`, counts in `revisit_levels.csv`, one log line
           per level). Tests: the moves add up to the correction; the same-pair drop is the predicted one within 30 %
           on the made-up passage (there it is within about 0.2 of the cost; the rises between updates come from new
           pairs); both readings by hand. `rec9\fixed_places.py`: the recess's back wall and the three stairs' tread
           levels frozen from `scan9_fit_overlap.laz` (385437 returns, frame and passes from its trajectory), measured
           for any trajectory in that frame (`bias\fixed_places_d30.out`): the recess's gap back minus out, along /
           sideways, -110.7 / +12.8 cm (`fit_overlap`), -75.1 / +15.3 (`fit_settle`), +1.7 / +0.1 (`fit_d29`); the
           stairs' returns moved alike on both passes (far stair +13 to +14 cm along, -23 to -25 cm sideways from
           `fit_overlap` to `fit_d29`). Runner for points 9 and 10: `rec9\fit_d30.sh`.
        9. DONE (2026-11-30, `bias/fit_d30_fine`, 50 min): one run with the readings: the finest level continued
           from `fit_d29` (at most 30 updates). Level 5 not settled after 30 more (last 5.00 cm 0.062 deg, factor 1);
           last 4 updates by stretch: at rest 28, back and forth 12, still moving 65; the pairs' cost on the same
           pairs fell by a median 72 % of the predicted drop (-36 to 110 %, 2 rises). Recess gap back-out along
           +3.4 cm (`fit_d29` +1.7); largest position difference from `fit_d29` 0.22 m at 173.8 s.
        10. DONE (2026-11-30, `bias/fit_d30_all`, 3 h): one run with the readings: the whole fit from the start, every
            level until it settles (at most 30 updates each). No level settled: last updates 11.58 / 8.33 (factor
            0.25) / 25.57 / 10.00 / 2.61 cm; by stretch (rest / back and forth / still moving) level 1 0/101/4, 2
            25/29/51, 3 0/81/24, 4 0/46/59, 5 38/9/58; same-pair drop median 100 / 94 / 92 / 75 / 90 % of the
            predicted. Recess gap +3.2 cm; largest position difference from point 9 0.70 m at 63.2 s (above 5 cm
            from 51 s); report card 1 of 17 fail for all three (wall angle spread 1.12 / 1.69 / 1.04 deg for
            `fit_d29` / point 9 / point 10). The runner was stopped for memory during the fit; the fit went on, and
            the clouds and checks were run again once by `rec9\fit_d30_rest.sh`.
        11. DONE (2026-11-30, design D31): Fable read 8-10, the conclusion reviewer checked the reading. Decided: a
            level ends when it has stopped gaining over several updates ("settled" keeps its meaning); no local
            damping at the spot near 61 s (point 10 holds it quietly, 40-50 cm from where point 9 cycles); the fit
            with the recess's returns withheld stays wanted. The two results differ by 25-50 cm along the travel at
            12.5-14.5 m on both passes; which is right is not shown.
        12. DONE (2026-11-30, `rec9\level_end_rule.py`, `bias\level_end_rule.out`; no fit; checked by the conclusion
            reviewer): a patience rule on the cost at the start of an update per pair (all sources; patience 4-8,
            gain 0.2-1 %) tried on the recorded series. On point 10 it would have ended level 1 after update 9-13
            (40-63 % above the lowest cost that level reached later, its knots with up to 50 cm of net move still to
            go) and level 3 after update 15-19 (3-4 % above, 76-81 cm to go); whether the finer levels would have
            absorbed that is not measured. On `fit_d29`'s level 5 the end depends on the constants (after update 7
            up to never). Every level of point 10 ended above the lowest cost per pair it had reached (level 1
            +17 %, 2 +12 %, 3 +2 %, 4 +0.6 %, 5 +0.3 %). Not safe to build in this form.
        13. DONE (2026-11-30, `rec9\far_face_check.py`, `bias\far_face_check.out`; no fit; checked by the conclusion
            reviewer): where a far face stands (the sensor's place along plus the stations' range to the face) per
            sighting, for the three results. NOT DECIDED: the far-end wall at 59.75 / 60.25 s (29.7 m away) agrees
            with its sightings at 85-131 s within 5 cm in point 10 and is 44-50 cm off in `fit_d29` / point 9; the
            face at about 21 m in the same views (9.8 m away) is 10-12 cm off in `fit_d29` / point 9 and 27-28 cm
            off the other way in point 10; against the far wall's sightings at 31-48 s both are off (+23 / -15 cm,
            as the report card's travel check). All three results put the far wall 19-28 cm farther seen from the
            first 48 s and from 195 s (35-41 m away) than seen from 85-131 s, and the start-end wall shows the same
            from the other side, but the face at 21 m does not: the faces disagree among themselves by 20-40 cm, so
            they cannot arbitrate. No far face is sighted in 48-60 s, 60-85 s or 164-179 s.
        14. DONE (2026-11-30, design D32): Codex's deep review of D31 (`codex_settling_result_answer.md`) and the
            user's confirmation: one pair of light switches about 15 m from the start (the user looked at the real wall) is drawn twice, its copies 60-88 cm
            apart along in every result (the long schedule the farthest), hidden by walls and floor that agree
            within millimetres across. Decided: a yardstick along before any further fit.
        15. DONE (2026-11-30, `rec9long_witness.py`, runner `rec9long_witness_runs.sh`, `biaslong_witness.out`,
            `.csv`, `.png`; no fit, about 4 min for six clouds): the yardstick along from the small relief of the walls,
            ceiling and floor (per pass, per 2 m window: the one shift at which the return's relief matches the walk's).
            Known answer: the switches' window reads -66 cm on `fit_d29` (the user's real wall: one pair). Planted
            fault: the return moved +30 cm comes back as +22 to +32 cm in all 141 windows judged both times. Result:
            in every fit the passes agree along within about 2 cm wherever the passage has relief (88-96 % of the
            metres judged), except one stretch at about 12-16 m, smooth but for the switches, where they disagree by
            44-102 cm (`fit_best` +96, `fit_overlap` -102, `fit_d29` -66, point 9 -44, point 10 -90); the stations
            alone are also 30-96 cm off at 30-39 m. Agreement between the passes, not the length of the passage.
        16. DONE (2026-11-30, design D33): the user chose to report a stretch without relief, not to change the fit
            for it ("it's a cave: important is the size, not necessarily counting formations"). The settling work is
            closed: `fit_d29`'s schedule, no settling rule, no local damping, no further fit; the recess-withheld
            fit dropped.
        17. DONE (2026-11-30; `rec9\along_moments.py`, tests `rec9\test_along_moments.py` (6 pass), runner
            `rec9\along_moments_runs.sh`, `bias\along_moments.out`, `.csv`, `.png`; no fit, about 2 min per cloud):
            the yardstick along read per moment: each 2 s of the walk (step 1 s) against all moments at least 8 s
            away, by the surfaces' small relief; a moment AGREES (within 4 cm, correlation at least 0.35), is OFF
            (with its amount) or is UNJUDGED (with the reason). Each moment's relief is read against the surface
            level of its own 2 s (a level shared by the whole walk made every moment agree). Tests on made-up
            corridors: a clean one has no moment off; a slide of 3 s is read with its size and sign and only there;
            a repeating pattern and the turn give no false shift; smooth walls stay unjudged. Planted on `fit_d29`:
            50 cm and 30 cm for 3 s, 15 cm for 2 s and 1.1 m at the recess's time are read off with their size; 60 cm
            for 1.5 s and anything in the smooth stretch stay unjudged. On the saved results (231 moments; agree /
            off / unjudged): stations only 35 / 6 / 60 %, `fit_best` 54 / 3 / 43, `fit_overlap` 53 / 6 / 40 (off by
            about 24 cm over 124-142 s, the far end and the turn), `fit_d29` 68 / 1 / 31 (off: -69 cm at 135-138 s,
            -64 cm at 169-171 s, the return's view of the switches), point 9 68 / 1 / 31, point 10 69 / 5 / 26 (off
            +92 cm at 69-75 s, the switches). NOT caught: the recess doubled by 1.1 m in `fit_overlap` reads as a
            weak match at zero (0.28; the limit of 0.35 was set after it, on this one case), so unjudged, not off;
            why is not understood (design D34). Not done: it stays in `rec9\` (it uses one straight axis; into
            `tools/` when a second recording needs it) and is run beside the report card, not from it.
        18. DONE (2026-11-30): the user's look at `scan9_fit_d29.laz` with the measurements of five maps side by side
            (walls across 0.3 cm in all; outline 3.7 cm rms against a straight line; along 68 % of the moments agree,
            1 % off; recess 1.7 cm; switches 66 cm; report card 1 of 17): "I like d29, looks good." The prototype's
            chain on recording 9 is accepted as `fit_d29`'s, with the weaknesses of design D34.
        7. (After 18.) When the settling fix is finished, the documentation gets it too (the user, 2026-11-30): what settling
           is and why a fit that has not settled gives a map that depends on where it stopped; the rule under its
           name, **reversal damping** (the user, 2026-11-30; "settling" and "reversal damping" go into the guide's
           Fundamentals first, `#t-settling`, `#t-reversal-damping`); and what
           holds in a cave (the rule looks at no wall or floor; the fit takes flat pieces of any surface in any
           direction; rough rock and the yardstick for a cave are not measured).

## 3. Close

- [x] 3.1 `rec9\results_fit.md`: what the joint fit recovers and what it cannot, and what a production form has to do.
      Includes the master review of 2026-12-03 (`docs/code-review-tracker.md`): R3 (a pair's class taken from its own
      normal, not the confirmed one: counts and term table only), R4 (the last update of a level gets no "after"
      costs) and R5 (`passage_stations.py`, `along_check.py` and their tests not yet reviewed line by line).
      The conclusion reviewer on it (one agent, on the user's go).
      2026-12-03: written (`rec9
esults_fit.md`, section "Task 3.1": what it recovers, what it cannot, ten requirements
      for any production form, forms A-C). The conclusion reviewer (2026-12-03): section 1 holds; corrected in sections 2-4
      (the joins outside the range, the placement never run after fine-time or before consistency, portions as the user's
      decision D21/D23, the IMU pre-step, the cost's source, line counts; form D, portions only, added).
- [ ] 3.2 The check register recorded from a clean tree. **Stop: the user decides on the production form (a new
      change) and on what goes to master.**
      Decided 2026-12-03 (user): the order C, D, A of `rec9
esults_fit.md` section 4: first the chain as a supported
      tool in the repo (C), then the fit on portions in Python (D's scope, D21/D23), then the C++ stage in dMapper (A) built
      from the portion version. The standing hold and `blind-stretch-zigzag` are decided later (at A and after D).


## Archived 2026-12-08 without its spec delta

Replaced by `passage-fit-stage` (archived the same day): the revisit fit and the stations now run inside dMapper and are specified in the main spec `passage-fit-stage`; the standing hold was removed (code review R37). The open tasks above were not done here and are not owed.
