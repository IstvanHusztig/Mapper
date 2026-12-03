# Proposal

## Why

Two per-term tables exist, and each answers one fixed question.
- The C++ odometry's table (`log_window_terms`, `window_terms.csv`, read by `tools/window_terms.py`) gives, per window,
  each term's hold and pull for four motions.
- The Python revisit fit's table (`term_table`, `revisit_terms.csv`, built 2026-12-01 at the user's request) gives, per
  update and 2 s stretch, each source's share of the solved move along, sideways and up, and one turn size.

The fit's table found the recess cause on 2026-12-01: every source pulled the right way, and the step cap made the
moment slow. But it has hard limits:
- **Every new question needed a one-off script beside it:**
  - how much the cap took (`chain\bench\cap_fixed.py`);
  - the single pairs at 148 s (2026-12-02);
  - whether matches switch partner between updates (the wrong match at levels 2-3).
- **It runs only inside a live fit**, so a new reading costs a new fit of 1-2 hours.
- **It reads one run at one moment.** It can't compare two runs or follow a moment through the updates.
- **It knows only the fit**, and turns lose their sign.
- **Nothing watches the whole walk.** The fit's report card passed on recording 9 while the recess was 1.5 m off.
- **A table can miss a term without anyone noticing.** The master reviewer found on 2026-12-03 that the odometry's
  per-term table has no row for the standing hold (`add_standing_hold`, `accelerometer_term.cpp`), which the window
  problem does add (`window_term_table.cpp`, `term_rows`). With the hold on, the table would not show the term that
  holds those windows: the tool meant to find what holds a window gives a wrong answer exactly there. Nothing checks
  that a table's rows add up to the solve's own equations.

On 2026-12-01 the user decided that the tables should become one tool that can be used flexibly for debugging,
wherever needed. The form is the user's proposal: the table takes plug-in functions, so its behaviour can be adapted and
extended. On 2026-12-03 the user asked that every point below be part of this change. The user set the tool for after
the recess work, which is now done (`passage-bridge-placed-first`, archived 2026-12-03).

## What Changes

The ten points (numbered P1-P10; design and tasks refer to them):

- **P1. Any question is a plug-in.**
  - At each solve, a read-only snapshot is handed to the probes that are switched on.
  - A probe is a small function in a probes folder, found by name. A new probe needs no change to the solve or to the
    tool.
  - Probes can build on other probes' rows (for example "fights" reads "shares").
  - Today's term tables become the first probes, and their files stay byte for byte the same.
- **P2. The reader's questions plug in too.** The reader's queries are plug-ins found by name in the same way, so a new
  way of looking at the rows needs no change to the reader.
- **P3. No new run is needed to ask.** Probes run on saved states, without a new fit:
  - the fit's saved stage states and per-update moves, from which any update's snapshot is rebuilt;
  - the odometry's window captures, through the replay;
  - the loop closure's capture, through its replay.

  A question about last night's run takes minutes, not hours.
- **P4. Any range, any resolution.** One moment, a stretch, or the whole walk, with the stretch length chosen per
  question instead of fixed at 2 s.
- **P5. Every unknown, signed.** Along, sideways and up; signed roll, pitch and yaw (today, opposite turns add up); the
  gyro bias and the accelerometer offset where the solve has them. A heading or tilt problem reads as easily as a
  forward one.
- **P6. Two runs side by side.** Before and after a fix, or two starts, at the same moment:
  - which pairs were kept, dropped or new, and which changed partner;
  - which source moved the moment differently.
- **P7. A moment through time.** How one moment's pulls change from update to update and from level to level, so it
  shows where the moment got stuck or turned back. It also shows how far each limit cut the moment's step at each
  update, the reversal damping (design D29 of `revisit-joint-fit`) by name, so its damping can be seen building up
  and easing off.
- **P8. Every stage, not only two.** The odometry, the revisit fit, the loop closure, the consistency stage and the
  stations each get the same snapshot-and-probe point, so the same questions work wherever a map goes wrong.
- **P9. One form, one reader.** Every producer writes the same row form with the same names for the unknowns, and one
  reader reads all of them, including old `window_terms.csv` and `revisit_terms.csv` through converters.
- **P10. From looking to warning, and learning data.**
  - Over a whole walk, the warnings list suspect moments with their times and readings:
    - sources that fight;
    - a step cut away by the limits;
    - a moment that goes back and forth between updates.
  - The list is a ranking: limits are set only after the user reads it on recording 9. The known answer is the fit of
    2026-12-02 (span fix), whose recess at 148 s was 0.7 m off and must be listed.
  - Every probe's rows go to one file with stable columns, as learning data for the later tuner.

**Completeness.** Every source a solve adds to its equations is in its snapshot and its table, and a test per stage
requires the sources to add up to the solve's own normal matrix and right-hand side. The standing hold gets its row in
the odometry's table.

What does not change: a probe never changes a result. A test on every producer requires every number to be bit for bit
the same with probes on and off. No setting or result of dMapper or of the fit changes, and probes other than today's
tables are off by default.

## Capabilities

### New Capabilities
- `solve-probes`: the read-only snapshot of a solve in every stage; probes and reader queries as plug-ins; probes on
  saved states; ranges and resolution; every unknown signed; comparisons of two runs; a moment through time; the shared
  row form and the one reader; the whole-walk warnings; the rows as learning data.

### Modified Capabilities
(none: the per-term window table keeps its spec text in `processing-pipeline`; its output is unchanged)

## Impact

- **Python, back-end region:** `tools/revisit_fit.py` (snapshot, probe point, rebuilding a snapshot from saved states,
  today's table as a probe) and `tests/test_revisit_fit.py`.
- **Python, orchestrator:** `tools/passage_stations.py` (its probe point).
- **Tools, verification region:**
  - a new `tools/term_probes.py` (reader, query plug-ins, comparison, time course, warnings, converters);
  - a probes folder `tools/probes/`, with one file per probe and per query;
  - `tests/test_term_probes.py`;
  - an entry in `checks/instruments.toml`.
- **C++, noise-budget region:** `src/domain/window_term_table.{h,cpp}`, `src/application/window_term_sink.h`,
  `src/infrastructure/window_term_csv.{h,cpp}`, `run_odometry.cpp::record_window_terms`, `tests/window_terms_test.cpp`.
- **C++, back-end region:** the probe points of the loop closure's pose graph (`loop_closure.cpp`, its replay) and of
  the consistency stage (`consistency.cpp`), with their tests.
- **Docs:**
  - `tools/README.md`;
  - `CLAUDE.md` (the per-term table bullet);
  - the guide's instruments chapter (`docs/index.html#instruments`) and a "how to add a probe" section;
  - the noise-budget, back-end and verification region files.
- **Cost:** probes run only in the chosen range. Snapshots refer to the solve's arrays and do not copy them; the fit's
  normal matrix, the largest piece, already exists for the solve. Probes on saved states rebuild one update's arrays,
  which takes minutes.
- **Not in this change:** a change to any term, weight or step rule; the learned tuner itself; a GUI view.
