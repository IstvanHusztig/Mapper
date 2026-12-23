# Design

> 2026-11-25: layer 2 of honest-inertial-carry (`imu_carry_joint_covariance`, the joint path named below) was removed from the code; only the plain path remains.

## Context

`prepare_velocity_state` (`src/application/run_odometry.cpp:136`) takes `mean = carry.velocity_mean` when a carried
velocity is valid and below `max_prior_velocity_mps`, with `gap = window start time − carry.velocity_time_s`. The
covariance goes through `velocity_prior_cov_over_gap` (or `joint_prior_cov_over_gap` with the joint switch), which
propagates it over `gap` with the accelerometer noise (density, floor); the mean gets no counterpart. At 500 Hz the gap
is one sample interval (2 ms), so the lag a·gap is 2 mm/s per m/s². The audit also noted that the last node's
accelerometer sample is used by no term (`accelerometer_term.cpp`): that sample is exactly the acceleration across this
gap, which suggests the source of the advance.

## Goals / Non-Goals

**Goals:**
- The mean equals the true start velocity under constant acceleration (K3, 0.1 mm/s).
- Nothing changes at rest, at constant velocity, or without a carried velocity.

**Non-Goals:**
- No change to the covariance, to the offset fold or to which windows carry a velocity.
- No tail re-propagation (F2b), no first-pose change (step 6).

## Decisions

1. **Source of the acceleration (settled 2026-12-12, task 1.1):** the previous window's last accelerometer sample,
   turned into the world frame with that window's **solved** last-node attitude, minus the gravity vector **after** the
   offset fold: `a = (R_N f_N - g) * to_mps2`, with `g` and `to_mps2` the values the new window's own terms use
   (`carry.acc_gravity` after `update_acc_term_after_window`), and `mean = carried end velocity + a * gap`. Why:
   - *Which sample.* Every term and the guess read sample k for the interval that starts at node k
     (`add_acceleration_term` and `integrate_window_translations` stop at `k + 1 < n`), so the previous window's last
     sample is the gap's and is read by no term and no integration (it enters only the smoothed rest test, the smoothed
     guess of a window that is not integrated from the accelerometer, the first window's gravity average, and the
     `log_window_diagnostics` line, which changes no result): with it
     every sample of the recording is integrated exactly once. The
     new window's first sample is read by its own start-velocity term, and the previous window's end span (b) by its
     end-velocity term; either would put a measurement into the prior that its neighbours already used. (b) also lags by half
     its span: with the shipped 10 ms span the mean of the last 10 ms differs from the last sample by 0.19 m/s²
     (median, the L2 recording, whose samples scatter by 0.07), a seventh of the correction. On the Livox 3 recording
     (b) would average the samples' scatter (below) instead; there neither is clearly the less noisy, and (a) is the
     one that is exact under the estimator's own rule.
   - *The covariance is the measured advance's.* `velocity_prior_cov_over_gap` adds density² · gap + floor² · gap², the
     noise of one measured acceleration integrated over the gap (the floor is a measurement error). The reason to
     advance is the measured size below, 0.4 of the prior's sigma in every accelerating window; the covariance only
     shows that nothing else has to change with it.
   - *Which attitude.* The solved one, taken at the hand-off together with the end velocity
     (`update_acc_term_after_window`, before `repropagate_window_tail`): the prior is then the previous window's
     posterior (velocity, attitude, gravity with the folded offset) carried over the gap. The re-propagated last node
     differs from the solved one by 0.83° (median, 1.36° max) on the L2 recording's 20-40 s and 0.09° (0.38° max) on the
     Livox 3 recording's 100-130 s, which is 0.16 (0.26) and 0.03 (0.13) mm/s over the gap; it carries the gyro's error
     (C32), and P4b changes the tail: an advance read from it would change again with P4b.
   - *Which gravity.* After the fold: the offsets are 0.002 m/s² (L2) and 0.0004 m/s² (Livox 3) in the median, 0.002 and
     0.0008 mm/s over the gap, and `to_mps2` changes by less than 1e-3; before or after is the same number, and after is
     the state that is handed on.
   - *Size and cost, measured on the two guard stretches:* the gap is 1.12-1.13 ms (L2) and 1.66-2.97 ms (Livox 3,
     median 1.98); the advance is 1.6 mm/s in the median (3.1 max) and 1.9 mm/s (5.4 max), which is 0.40 (0.76 max) and
     0.44 (1.39 max) of the prior's sigma (4.0 and 4.4 mm/s). One Livox sample scatters: consecutive samples differ by
     0.44 m/s² (median; 0.07 on the L2), so the advance carries about 0.6 mm/s of sample scatter there, against the
     1.9 mm/s it removes; the covariance over the gap claims 0.2 mm/s per axis for it (floor 0.1 m/s²), the same order,
     both far below the prior's sigma. Not changed here (non-goal).
2. **Where:** the world-frame specific force of the last node (`R_N f_N`, in the accelerometer's units) is taken into the
   carry in `update_acc_term_after_window` (one vector and its flag; window capture format 4, a capture of an older
   format loads without it and its first replayed window gets no advance, said in one log line). The mean is advanced
   inside `prepare_velocity_state`, where the covariance is grown.
3. **Guard:** no advance when the new window is at rest (its true acceleration is zero and the zero-velocity term holds
   it; the at-rest case stays bit for bit), when no velocity is carried or it is over `max_prior_velocity_mps` (as
   today, judged on the carried velocity), when the carry holds no sample, or when the gap is not positive or longer
   than 3 times the new window's median node spacing. The spacing's jitter reaches 1.5 times the nominal on the Livox 3
   recording and a single lost sample is 2 times, both still described by the sample; a longer gap is a data gap, where
   one sample says nothing, and the mean stays the carried one (the covariance grows as today). Not guarded: a window
   too short for its end-velocity term hands on an end velocity that is only weakly tied to its start
   (`add_weak_end_velocity_tie`); that value is carried as it is today, and the advance adds the gap's increment to it.
4. **What the change alters besides the runs' numbers** (review of 2026-12-12): the K3 characterisation case asserts
   the unmoved mean and becomes the positive case, with the carry's sample set in its fixture; the other tests that set
   the carry by hand (`loop_chains_test.cpp`, `window_covariance_test.cpp`) hold no sample, get no advance and stay as
   they are, so they do not test it; both window captures of the step checks and their references are recorded again
   (the numbers change by design, and a format 3 capture's first window gets no advance). The velocity chi² and the
   normalised start-velocity move are measured from the advanced mean: same meaning, another distribution, so logs
   and `window_features.csv` from before and after are not compared value by value. `handed_velocity_end` stays the end
   velocity at the last node; the next window's `prepared_velocity_prior` differs from it by a · gap.
5. **Order of work:** red marker first (exists), implementation, then replays: the per-term table of a few windows and the
   normalised start-velocity move (which should shrink slightly), then `44_short`, 44 and the Livox runs as a measurement
   (not bit-identical by design), the sweep contract on Livox 4 if the maps differ, and the user's look at the maps before
   baselines are re-recorded.

## Risks / Trade-offs

- A change of about 0.4 sigma in the prior mean in every accelerating window may move maps: the whole-run effect is not
  known and must be measured, not assumed small. The known fragility of Livox 4 (a 5 % change moved results by metres)
  means one run cannot judge it.
- If the world-frame acceleration at the hand-over is biased (gravity leak from the tilt, F5), the advance copies that
  bias into the prior. At 2 ms it is bounded by gap × bias.
- One sample decides the advance. On the Livox 3 recording a sample differs from the mean of its four neighbours by
  0.37 m/s² in the median, 0.96 m/s² at the 99.9th percentile (1.9 mm/s over the gap) and 13.9 m/s² once in 126,607
  samples (28 mm/s over the gap, 6 sigma of the prior); on the L2 recording the largest is 0.67 m/s². No clamp is added:
  the same sample inside a window is integrated by the guess and the terms as it is, and a clamp would be a new limit to
  tune. If a hand-off falls on such a sample, the window's normalised start-velocity move shows it; the measurement
  (tasks 2.2, 2.4) reports the largest advance of each run.
- Precision comes before speed: no cost to report beyond one vector operation per window.
