# Proposal

## Revision of 2026-12-12: one instrument

**Why the change is revised.** Half built, the change left three things side by side: the C++ per-term table, the
Python probes on a snapshot file, and the older window diagnostics, verdict and noise switches, each with its own
reader. On 2026-12-12 a small odometry change (`start-velocity-over-gap`) moved Livox 4 by 43.5 cm, and the tool did not
find where: the place was looked for by hand with throwaway scripts and was dated wrongly (the largest difference at
179-183 s was named; the two odometry runs part from window 455 on and are 24 cm apart before that stretch). The next
planned step was a sweep of 14 full runs, about 7.5 hours. The user's decisions of that day:

- one debug instrument, "where these separate tools work together and complement each other, and are basically a single
  tool", used "to pinpoint exactly where issues come from" without "losing time for 14 runs";
- the same instrument in the GUI: the trajectory coloured by where things started going wrong, the per-term readings in
  the Analysis section;
- no question maintained twice, once in C++ and once in Python.

Two independent reviews of the plan (Codex, 2026-12-12: `C:\workspace\probes_p6a\codex\analysis.md` and `review2.md`)
are folded in. The second found three defects that would have blocked building (the two builds at hand cannot give
the experiment's four cells; a passing experiment could explain wrongly without signed differences and controls; the
guards would break on new files or pass on old ones) and led to the shorter first cut of design D25.

**The user's direction after the reviews (same day).** The instrument's first purpose is one run and one map: how
the map was built and where it went wrong. In the GUI it serves the person who made the scan, who is no expert in the
method and cannot fix the code: they see where things went wrong, mark what looks wrong and send a report, and the
developer and an agent use that report with the recording to find the cause quickly. What does not help that person
is not shown in the GUI and stays on the command line. Comparing two results and the paired experiment are tools for
judging a change; they no longer set the order (R4, R9, R11 to R13 below; design D21, D25 to D29).

**After a third review (Codex, `review3.md`), the user's decisions.** The instrument helps the developer too: the
user marks a section of the map, and the cause is read from that run's own recorded data, without a new full run. The GUI loads the end result, the final map with every stage applied, and the coloured
trajectory belongs on it. The Analysis menu moves to the result view, asked of a marked section (revised 2026-12-14, design D28). And the per-term tool this
change was started for is built as agreed and is the engine under the report and the view (R14; design D30).

**What changes with the revision** (design D12-D30; they replace D3's "all probes in Python", D7b's example and D11's
order for the work that is still open):

- **R1. Four actions on one selection.** Record (what every window did), Locate (where two runs part, and which stretch
  is unsettled), Explain (which term, and whether the change or the inherited state caused it) and Stress (how much a
  stretch amplifies a small change). A selection names the recording, the run or pair of runs, the stage and the exact
  windows; the command line and the GUI address the same selection.
- **R2. One place per question.** The C++ application layer owns every question that is used in practice, for the GUI
  and for `dMapper --probe`. Python keeps only the bench: questions that do not exist in C++ yet, on saved rows and
  snapshot files, and the probes of the Python prototype fit, among them the fit's `compare` and `warn`. A question that
  is ported moves with its meaning, its fixtures and its consumers and loses its Python copy in the same commit; a test
  refuses a name that exists on both sides, and design D24 lists the overlaps a name check cannot see.
- **R3. A record in every run.** Every run, CLI and GUI, writes a compact per-window record and a run manifest by
  default, from values it computes anyway, into a diagnostics folder of its own, so that the result folder's file set
  stays as it is. A forgotten switch can no longer leave a run that cannot be judged. It becomes the default only after
  its cost has been measured and the user has decided; until then it has a test control.
- **R4. The report of one run first.** From one result it says how the run went, where the places to check are, what
  the situation was there in plain words, what the windows relied on, and what the later stages did (design D26).
  Locate on two results (where they part, per stage, the incoming difference of each window apart from its response)
  is the tool for judging a change.
- **R5. Explain is observation plus an experiment.** The observation is the per-term table with the projected
  contribution kept apart from the coupled share and from the motion the solver accepted. The experiment replays a
  stretch from before the split in four cells, each code on each run's state, so that a difference that follows the code
  is told from one that was inherited.
- **R6. What the experiment needs first.** A capture for exact windows, a run that stops once its capture is written,
  a replay mode for experiments that writes each member's per-window results (the strict replay stays as it is), and
  two codes that read the same capture completely: one revision with the change under test behind a test control. The
  experiment's reading uses signed differences and each run's own strict reproduction as a control, and states its
  scope: from the first captured window on, given these two histories.
- **R7. Stress is a screen.** The same replay machinery with the sweep's settings members that apply to a capture; on
  one run it says how far a section moves under changes that mean nothing physically. Its
  scope is stated with every result: one stretch from one state; it does not replace the full sweep for a map decision.
- **R8. One Analysis control.** Summary (the record; the default after R3's decision), Terms and Deep with their ranges and the stage replace
  `log_window_terms`, `log_window_verdict`, `log_window_noise`, `log_window_diagnostics` and the `probe_snapshot_*`
  keys. Old keys in a TOML are translated at load and named in the log.
- **R9. The result view in the GUI.** A result loader opens the end result (the final cloud, the final trajectory,
  the readings, the record, the per-term rows). The trajectory coloured by trouble and places to check in plain words;
  the person marks a section first, at any time and with or without a warning there (a spot on the map and its
  passes, or a section of the trajectory), with a symptom and a note; the card of a marked section holds everything
  the run recorded there, stage by stage (odometry, loop closure, consistency, ...) down to the final pose, and "why"
  (what held and what pushed) at once from the per-term rows or, from the record, by a replay of the section on a
  click. No "simple" or "advanced" levels or switch: the Analysis menu is in the result view and asks for more of a
  marked section, from the saved rows or a replay from the record (revised with the user 2026-12-14). A large result
  opens as a saved overview, full density only for the marked sections, and moves smoothly with levels of detail. Marks and what was found on them are saved with the result. No comparison,
  experiment or Stress in the GUI (design D28).
- **R10. Proof, not assumption.** The table's completeness is tested against the solve's own equations; that collection
  changes no number, and what it costs in time and bytes, is measured per level before it is switched on for every run.

- **R11. A first cut.** The per-term tool's C++ core; the report of one run on it, from saved results (no run;
  first on the saved Livox 4 run, alone); the result view; what a run saves for it; the later stages' probe points.
  Then, each on the user's decision: checkpoints and trying a fix, the one settings control, Stress, judging a
  change.
- **R12. The report is one file to send.** A JSON file with the report, the effective settings, the recording's
  content hash, a compact row for every window, the person's marks bound to their result, and the rows of the
  places and marked stretches; only allow-listed fields, no points, no paths (design D27).
- **R13. Trying a fix.** The cause is read from the report, without a run. To try a fix, `dMapper --probe
  reproduce` makes the capture of the stretch from the report and the recording and says exactly what it
  reproduced; whether a run should save replay checkpoints is measured first and decided by the user (design D29).
- **R14. The per-term tool is the engine.** The report's and the view's "what held, what pushed" are the tool's own
  queries on its own rows; its open C++ work comes first; every analysis in this work uses it; the design keeps a
  table of the goals P1 to P10 with what serves each and what is still open (design D30).

**What stays:** P1-P10 as goals, the row form (D6), the snapshot's shape (D1), read-only by construction (D2), group 1
and the finished tasks of group 2 (2.3 stays open with 3.1), the snapshot file of 4.2 (it is the bench's input), the
fit's `compare` and `warn` with their spec text, the later probe points of the loop closure, the consistency stage and
the stations.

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
requires the sources to add up to the solve's own normal matrix and right-hand side (design D22; the standing hold this
was first written for was removed on 2026-12-06).

What does not change: a probe never changes a result. A test on every producer requires every number to be bit for bit
the same with probes on and off. No setting or result of dMapper or of the fit changes, and probes other than today's
tables are off by default.

## Capabilities

### New Capabilities
- `solve-probes`: the read-only snapshot of a solve in every stage; probes and reader queries as plug-ins; probes on
  saved states; ranges and resolution; every unknown signed; comparisons of two runs; a moment through time; the shared
  row form and the one reader; the whole-walk warnings; the rows as learning data. Since the revision of 2026-12-12 also:
  the record of every run, the report of one run and its file, the result view in the GUI with the mark, Locate, the
  paired experiment and the screen, one implementation per question and the one settings control.

### Modified Capabilities
- `gui-workflow`: the result loader, the report file as a second output, the mark of a section and its card (design
  D21, D28). Its delta file is written at the start of the result view's group and shown to the user before any
  code.
- `processing-pipeline` and `gui-workflow`, with the one settings control (design D20): the old log lines and the
  saved keys. Their delta files are written at the start of that group and shown to the user before any code.
- The per-term window table keeps its spec text in `processing-pipeline`, and its output is unchanged.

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
- **C++ and GUI, revision of 2026-12-12:** the record and the manifest (`run_odometry.cpp`, a new sink and file
  adapter), Locate, the experiment comparison and the screen (application layer, `src/presentation/cli`), the capture's
  window form and `--capture-only` (`window_capture`, `odometry_pipeline`, `cli.cpp`), the experiment replay
  (`window_replay`), the settings (`odometry_config.h`, `toml_io.h`, the golden TOML files, `app_settings`), the GUI
  (`scene`, `run_view`, `node_facts`, `panels`, the view-model); `tools/run_health.py`, `tools/run_replay.py`,
  `tools/term_probes.py` and `tools/probes/` (removals), `tools/window_terms.py` (removed), the verify-run skill.
- **Cost:** probes run only in the chosen range. Snapshots refer to the solve's arrays and do not copy them; the fit's
  normal matrix, the largest piece, already exists for the solve. Probes on saved states rebuild one update's arrays,
  which takes minutes.
- **Not in this change:** a change to any term, weight or step rule; the learned tuner itself. (A GUI view is in scope since the revision of 2026-12-12.)
