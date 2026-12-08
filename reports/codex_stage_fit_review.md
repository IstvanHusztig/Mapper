# dMapper passage fit — C++ and Python cross-review

The first observed difference in accepted pair counts is at coarse level 3, update 1. Most of the accelerometer gap between C++ run 1 and the Python reference develops in the undamped settle stage. Both handoffs preserve the station and accelerometer costs in all three traces examined. I found one implementation difference that matters when a later portion starts with a changed yaw. The measured first portion has zero yaw change.

## Scope and evidence

This answers `stage_fit/codex_brief.md` for portion 1. Source paths below are relative to `C:\Repo\dMapper`. Experiment paths are relative to `C:\Users\User\Downloads\dLidar\experiments\passages\chain\portions`. Source was reviewed at `fe7e920f`. The experiment records `cd3ef43` for the binary. The passage-stage source, revisit domain sources and the two Python drivers compared here had no changes between those revisions.

The review used source, archived logs, CSVs and saved states. No new fits were run. The existing eight frozen-state comparisons establish agreement for a single update supplied with Python inputs. The findings below address what happens across updates and stage boundaries.

## 1. What crosses each handoff?

| Quantity | Python reference | C++ port |
|---|---|---|
| Base trajectory and corrections | The chain passes the same portion-start trajectory to each process. Resume validates the original start, range, stretch and node times, restores the full-precision saved base pose, checks the knot IDs and copies cumulative rotation and translation corrections (`theta`, `u`). | The stage loop supplies the same portion start to all three calls and copies the preceding result's `theta` and `u`. The starting trajectory advances for the next accepted portion. |
| Gyro bias and accelerometer offset | Copies compatible fitted bias knots and a finite offset when the accelerometer term is active. The original start supplies the initial bias estimate. With measured rests, those rests anchor the bias prior and supply its initial interpolation. Resume then restores the fitted bias. | Copies the fitted bias and offset. The portion-start inertial inputs continue to supply the bias estimate, measured rests and random-walk settings. |
| Inertial observations, rests and time-shift guard | Each invocation reloads the recording and prepares inertial inputs against the same portion start. Gyro rest measurements and still intervals used to choose the gauge have separate roles. | Prepares the inertial inputs once per portion and reuses them. Both implementations report gyro rest centres at 6.0 and 227.0 s. The time shift is reported as unmeasured and the accelerometer term stays active. |
| Gauge and step history | Chooses the gauge again from the first qualifying still midpoint, falling back to the first knot. Starts the new level with factor 1 and no previous direction. | The ordinary stage resume leaves gauge and step history at their defaults. The recorded gauge is 20.6 s across stages, with 997 knots. |
| Observations evaluated at the current fit | Places the returns at the corrected pose, rematches pairs, updates their normals and evaluates inertial terms on the current solution. | Reuses the raw portion points and performs the corresponding placement, rematching and term evaluation on the current solution. |

Python evidence: `tools/passage_chain.py:1416–1432`, `tools/revisit_fit.py:3115–3120, 3155–3186, 3203–3244, 3844–3858, 4106–4131`. C++ evidence: `src/application/passage_stage.cpp:1199, 1266–1268, 1312–1348`, `src/domain/revisit_fit.h:80–88`, `src/domain/revisit_fit.cpp:648–742, 754–803, 820–831`. Confidence is high for the ordinary production stage path.

## 2. Last-stage reversal damping and per-knot cap

The implementations use the same order. First they compute divisors from the raw update. Coarse uses one global divisor. Settle and fit use the same one-second taper within each knot chain. Both construct the direction from capped translations and capped rotations, scaling rotation by the ratio of the settling translation and angle thresholds. On a negative dot product with the preceding direction they halve the factor. Otherwise it doubles up to 1. The remembered direction is the capped vector before multiplication by the factor. Each knot gets its own divisor, while bias and offset use the largest divisor.

Every new stage starts with factor 1 and an empty direction history. Its first update is still subject to the cap. The frozen-update diagnostic can restore previous damping state explicitly, which is a separate entry point. Confidence is high for the order, stored values and reset semantics.

In C++ run 1, final-fit updates 20 and 21 both used factor 1. The station cost rose from 73.209 to 78.668 to 86.655 across the two updates. This accounts for 13.446 of the 29.425 net rise during fit, about 46%. The factor dropped to 0.5 on update 22, after the rise.

Python evidence: `tools/revisit_fit.py:2311–2338, 3233–3244, 3358–3372`. C++ evidence: `src/domain/revisit_fit.cpp:403–452, 820–831, 934–951, 1043–1072` and `src/application/passage_stage.cpp:889–898, 1337–1344`. Trace: `stage_fit/fit_run/passage_updates_p1.csv:53–55`.

## 3. Stations and the stay prior

For portion 1, all 1,693 placement times and sigmas agree row for row at the placement-file precision. Of those views, 322 pass the station cutoff and map to 165 distinct constrained knots. The stay prior takes its widths from the wider placement grid. Its displacement reference remains the original portion start through all three stages. Both implementations rebuild the projection onto directions that the current pairs leave unconstrained.

I independently scored all six archived final states with one common station list. For each admitted knot I projected its cumulative translation onto the stretch direction, divided by its effective station sigma and squared the result. The sums reproduce the recorded station term in every run.

| Final state | C++ original | C++ perturbed gyro | Python reference | Python same | Python x | Python y |
|---|---:|---:|---:|---:|---:|---:|
| Common-list station cost | 85.5214 | 81.4851 | 71.4571 | 67.9425 | 60.6759 | 70.6743 |

The knots at **31.2 s and 31.4 s** contribute **4.35 and 2.79** of the 14.06 excess in the original C++ run over the Python reference. The same knots contribute 3.16 and 2.04 of the perturbed C++ excess. The final score difference is therefore traceable to different fitted along-passage displacements at shared stations. The archived per-update tables give aggregate station costs and cannot identify the individual knots responsible for the jumps at updates 20 and 21.

Station and prior evidence: `gate_m20/stations/placement_0.csv`, `stage_fit/fit_run/passage_fit_state_p1.bin`, `gate_m20/fit_p1/revisit_state.npz`, `stage_fit.md:36–52, 78`, `tools/revisit_fit.py:2085–2096, 2142–2178, 3341–3346`, `src/domain/revisit_terms.cpp:1083–1104, 1147–1207`, `src/domain/revisit_fit.cpp:839–845, 888–912`.

**Confirmed source difference for later portions.** Python compares the stations' orientation and the portion-start orientation at the first node at or after the stretch start. It uses their yaw difference to rotate the stretch axis and each assigned station direction. C++ computes the axes for all portions up front and continues to pass the stored axis even when an accepted preceding portion has changed the new start orientation. This can affect station residuals, along-direction smoothness and the directional stay prior. For the measured first portion Python logs +0.000° and the two direction vectors agree to numerical precision. Confidence is high in the code difference. Its effect on a later portion with nonzero yaw was not measured here.

Python evidence: `tools/revisit_fit.py:3912–3942, 4106–4110`, `gate_m20/fit_p1_coarse.log:7`. C++ evidence: `src/application/passage_stage.cpp:304–332, 1199, 1324–1329, 1598–1605`, `stage_fit/fit_run/run.log:554`.

## 4. Where the traces diverge

Each cell gives **accelerometer cost / station cost**. At both handoffs, the preceding stage's final after-update values agree with the new stage's first before-update values to recorded precision.

| Point | C++ original | C++ perturbed gyro | Python reference |
|---|---:|---:|---:|
| Coarse end → settle start | 262.899 / 73.481 | 262.899 / 73.481 | 261.562 / 75.410 |
| Settle end → fit start | 299.710 / 56.096 | 296.043 / 65.770 | 224.709 / 61.588 |
| After final-fit update 30 | 258.474 / 85.521 | 294.192 / 81.485 | 222.547 / 71.457 |

The original C++ run's accelerometer excess over the reference grows from **1.34 to 75.00 during undamped settle**. It enters the final fit with a lower station cost than Python. The Python reference moves relatively little over final fit. Another Python draw, x, moves from 253.806 to 379.47 in accelerometer cost and from 79.2445 to 60.6759 in station cost.

The C++ original and Python reference have the same accepted pair counts through the eight updates at coarse levels 1 and 2. Equal counts leave pair membership unverified. The first count difference is one pair at level 3, update 1, and grows over subsequent updates.

| Coarse level and update | C++ original | Python reference |
|---|---:|---:|
| 3.1 | 7,474,149 | 7,474,150 |
| 3.2 | 7,660,919 | 7,660,937 |
| 3.4 | 7,820,173 | 7,822,534 |
| 4.1 | 7,807,560 | 7,800,088 |

At the end of level 3 the rest / back-and-forth / still-moving percentages are 0 / 24 / 76 in C++ and 0 / 21 / 79 in Python. Comparing the archived bases directly also shows a maximum absolute translation-component difference of **2.75 nanometres** between C++ and the Python reference. Their rotation arrays match exactly. The two C++ draws share the same base and all 20 coarse pair counts. These observations identify an input difference and the first visible association-count difference. They do not establish which perturbation changed the first pairing.

Trace evidence: `stage_fit/fit_run/run.log:614–634`, `gate_m20/fit_p1_coarse.log:59` onward, `gate_m20/fit_p1_coarse/revisit_pairs.csv:10–14`. For the boundary costs see `stage_fit/fit_run/passage_updates_p1.csv` and `stage_fit/fit_run_moved/passage_updates_p1.csv`, lines 21–22, 33–34 and 63, plus `gate_m20/fit_p1_coarse/revisit_updates.csv:21`, `gate_m20/fit_p1_settle/revisit_updates.csv:2,13` and `gate_m20/fit_p1/revisit_updates.csv:2,31`.

## Conclusion

Both C++ station scores exceed all four Python scores. The original C++ run also exceeds the experiment's station limit of 82.2, while the perturbed run ends at 81.5. The evidence supports keeping the portion-1 handoff, cap, damping reset and station weights out of the list of demonstrated defects. It identifies a separate stretch-axis discrepancy for later portions with a rotated start. Whether C++ systematically favours higher station costs on this capture remains unresolved by the six archived runs.
