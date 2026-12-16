"""The solve probes' runner and reader (OpenSpec change per-term-probes, design D3-D6, D9).

Probes are files in tools/probes/, queries files in tools/probes/queries/, both found by name; a new one is a new file
and needs no change here. The row form, the snapshot and the grouping into stretches are in probe_lib.py.

The per-term tool's questions who, fights, dominates (and the odometry table's table and summary) are C++:
`dMapper-cmd --probe <action> <rows or result>` (src/application/probe_registry.cpp). One question is answered in one
place: a name is a Python query or a C++ action, never both (cpp_probe_actions, names_in_both).

Usage:
  term_probes.py probes                      the probes found, with what each reads
  term_probes.py queries                     the queries found
  term_probes.py convert <file> --out <probe_rows.csv> [--run NAME] [--stage NAME] [--recording NAME]
                                             [--settings-hash H] [--commit C]
      an old window_terms.csv or revisit_terms.csv in the row form (design D6). Old fit tables have no signed turn:
      their roll, pitch and yaw read NOT MEASURED.
  term_probes.py run <solve_snapshots.bin> --probes NAME[,NAME...] --out <probe_rows.csv> [--range T0,T1]
                     [--stretch S] [--recording NAME]
      the probes on a C++ stage's solve snapshot file (probe_snapshot_*; tools/solve_snapshot_file.py), one record at a
      time; the records the stage could not compute are listed and skipped.
  term_probes.py <query> [query arguments] <input>... [--range T0,T1] [--unknown U]
      a query over rows. An input is a probe_rows.csv, an old table (converted on the fly), or a folder holding one
      (probe_rows.csv first, then revisit_terms.csv, then *window_terms.csv). `term_probes.py <query> -h` lists the
      query's own arguments. A range [T0, T1] keeps the stretches [t0, t1) with t0 <= T1 and t1 > T0 (half-open: a
      moment T0 = T1 keeps exactly the stretch that holds it), and the rows of one time (pairs, windows) inside it.

The probes run on snapshots (probe_lib.Snapshot) handed over by the producers: `run_probes(snapshots, names, ...)`.
The producers' probe points (the revisit fit live and from saved states, the odometry's, loop closure's and
consistency stage's snapshot files, the stations) are later groups of the change.

Exit codes: 0 done, 2 an unknown probe or query name, a refused query or an unreadable input.
"""
import argparse
import csv
import importlib.util
import math
import re
import sys
from pathlib import Path

TOOLS = Path(__file__).resolve().parent
if str(TOOLS) not in sys.path:
    sys.path.insert(0, str(TOOLS))

import probe_lib as pl  # noqa: E402

PROBES_DIR = TOOLS / "probes"
QUERIES_DIR = PROBES_DIR / "queries"


UnknownName = pl.UnknownName
QueryRefused = pl.QueryRefused


# ---------------------------------------------------------------------------------------------------------------
# The registry (D3)
# ---------------------------------------------------------------------------------------------------------------

def _load(path, prefix):
    name = f"{prefix}_{abs(hash(str(path.parent)))}_{path.stem}"
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def find_modules(folder, prefix, entry):
    """{name: module} of the .py files of a folder (not recursive; files starting with '_' skipped). Each declares NAME
    (default: the file's stem) and `entry` (a function, or a class `Probe` for a stateful probe)."""
    out = {}
    folder = Path(folder)
    if not folder.is_dir():
        return out
    for path in sorted(folder.glob("*.py")):
        if path.name.startswith("_"):
            continue
        module = _load(path, prefix)
        name = getattr(module, "NAME", path.stem)
        if not (hasattr(module, entry) or hasattr(module, "Probe")):
            raise ValueError(f"{path}: declares neither {entry}() nor a class Probe")
        if name in out:
            raise ValueError(f"{path}: the name {name!r} is taken by {out[name].__file__}")
        module.FILE = str(path)
        out[name] = module
    return out


def find_probes(folder=None):
    return find_modules(folder or PROBES_DIR, "probe", "probe")


def find_queries(folder=None):
    return find_modules(folder or QUERIES_DIR, "query", "query")


CPP_REGISTRY = TOOLS.parent / "src" / "application" / "probe_registry.cpp"


def cpp_probe_actions(path=CPP_REGISTRY):
    """The names of `dMapper-cmd --probe`'s actions, read from the registry's source (the table in probe_actions()): the
    per-term tool's queries in C++ (per-term-probes 8.8). One question is answered in one place: no name may be both a
    Python query and a C++ action."""
    text = Path(path).read_text(encoding="utf-8")
    body = text[text.index("probe_actions()"):]
    body = body[:body.index("};")]
    return re.findall(r'\{\s*"(\w+)",\s*"', body)


def names_in_both(queries, cpp_actions):
    return sorted(set(queries) & set(cpp_actions))


def check_names(names, known, what):
    missing = [n for n in names if n not in known]
    if missing:
        raise UnknownName(f"unknown {what} {', '.join(repr(m) for m in missing)}; the known {what} names are: "
                          f"{', '.join(sorted(known))}")


def probe_order(names, probes):
    """The probes to run for `names`, each after the probes it reads (D3: 'fight' reads 'share', so 'share' runs
    first even if it was not asked for). Unknown names stop here, before any work."""
    check_names(names, probes, "probe")
    order, state = [], {}

    def visit(n, path):
        if state.get(n) == "done":
            return
        if state.get(n) == "busy":
            raise ValueError(f"probes read each other in a circle: {' -> '.join(path + [n])}")
        state[n] = "busy"
        for dep in getattr(probes[n], "READS", ["snapshot"]):
            if dep == "snapshot":
                continue
            if dep not in probes:
                raise UnknownName(f"probe {n!r} reads {dep!r}, which is no probe; the known probe names are: "
                                  f"{', '.join(sorted(probes))}")
            visit(dep, path + [n])
        state[n] = "done"
        order.append(n)

    for n in names:
        visit(n, [])
    return order


# ---------------------------------------------------------------------------------------------------------------
# Running probes on snapshots (D4, D5)
# ---------------------------------------------------------------------------------------------------------------

def _warn_default(text):
    print(f"term_probes: {text}", file=sys.stderr)


def run_probes(snapshots, names, t_range=None, stretch_s=pl.DEFAULT_STRETCH_S, probes_dir=None, warn=None,
               keep_dependencies=False, probes=None):
    """Runs the named probes on each snapshot whose span overlaps the range, in order. -> rows (full row form), the
    run_info rows first. Probes with many rows (MANY_ROWS) warn without a range and keep at most
    MAX_ROWS_PER_SOLVE rows per solve. `probes`: the found probes (to keep a stateful probe's state across calls)."""
    warn = warn or _warn_default
    probes = probes if probes is not None else find_probes(probes_dir)
    order = probe_order(names, probes)
    if stretch_s <= 0:
        raise ValueError(f"stretch length {stretch_s}: must be above 0")
    instances = {}
    for n in order:
        m = probes[n]
        instances[n] = m.Probe() if hasattr(m, "Probe") else m
        if getattr(m, "MANY_ROWS", False) and t_range is None:
            warn(f"probe {n} has no range: it writes up to {pl.MAX_ROWS_PER_SOLVE:,} rows per solve; give a range")
    rows, seen_runs = [], set()
    for snap in snapshots:
        t0, t1 = snap.span
        if not pl.span_overlaps(t0, t1, t_range):
            continue
        run_key = (snap.producer, snap.run)
        if run_key not in seen_runs:
            seen_runs.add(run_key)
            rows.append(pl.run_info_row(snap.producer, snap.run, snap.settings_hash, snap.commit,
                                        snap.recording or "not recorded"))
        done = {}
        for n in order:
            wanted = pl.Wanted(t_range=t_range, stretch_s=stretch_s,
                               rows={d: done[d] for d in getattr(probes[n], "READS", []) if d != "snapshot"})
            partial = instances[n].probe(snap, wanted)
            if getattr(probes[n], "MANY_ROWS", False) and len(partial) > pl.MAX_ROWS_PER_SOLVE:
                label = pl.solve_label(pl.make_row(**snap.meta()))
                warn(f"probe {n}, solve {label}: {len(partial):,} rows, kept the first {pl.MAX_ROWS_PER_SOLVE:,}; "
                     f"give a narrower range")
                partial = partial[:pl.MAX_ROWS_PER_SOLVE]
            done[n] = pl.with_meta(partial, snap, n)
        for n in order:
            if n in names or keep_dependencies:
                rows += done[n]
    return rows


# ---------------------------------------------------------------------------------------------------------------
# Converters for the old tables (D6)
# ---------------------------------------------------------------------------------------------------------------

REVISIT_HEADER = ["level", "iteration", "take", "t0", "t1", "term", "along_cm", "side_cm", "up_cm", "turn_deg"]
WINDOW_HEADER_START = ["window", "time_s", "state", "term"]
WINDOW_MOTIONS = ("shift", "stretch", "curve", "turn")
WINDOW_DIRECTIONS = {"along": 0, "sideways": 1, "vertical": 2}
NOT_RECORDED = "not recorded"


def convert_revisit_terms(path, run=None, stage=None, recording=NOT_RECORDED, settings_hash=NOT_RECORDED,
                          commit=NOT_RECORDED):
    """An old revisit_terms.csv (one row per update, stretch and term: the term's mean share of the solved move per
    knot [cm], the update's take) in the row form, producer revisit_fit. Per stretch and update:
    - probe share: 'share_wanted' (the file's value) and 'share' (times take, the applied share) along / side / up [m],
      the turn's size as 'turn_norm_wanted' [deg] without an unknown (no signed roll / pitch / yaw: NOT MEASURED), and a
      nodes row of 1 (the file holds stretch means);
    - probe step_taken: 'wanted' (the terms' sum), 'applied', 'taken' and the take as the factor of 'take_mixed' (the
      cap and the reversal factor together: the old file can't tell them apart).
    The stretches are made contiguous like new rows: the old file's t1 is the stretch's last knot (t0 + 1.8 s for 2 s
    stretches), so each stretch becomes [t0, t0 + step) with step the file's stretch length, the smallest gap between
    its successive t0 (a file of one stretch keeps its t1). Without that, a moment between the last knot and the next
    stretch would read NOT MEASURED and the old rows could not be compared with new ones."""
    path = Path(path)
    run = run or path.parent.parent.name
    stage = stage or path.parent.name
    meta = dict(producer="revisit_fit", run=run, settings_hash=settings_hash, commit=commit, stage=stage)
    rows = [pl.run_info_row("revisit_fit", run, settings_hash, commit, recording)]
    groups = {}
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames != REVISIT_HEADER:
            raise pl.RowFormError(f"{path}: not a revisit_terms.csv (columns {reader.fieldnames})")
        for r in reader:
            key = (int(r["level"]), int(r["iteration"]), float(r["t0"]), float(r["t1"]))
            g = groups.setdefault(key, dict(take=float(r["take"]), terms=[]))
            g["terms"].append(r)
    starts = sorted({k[2] for k in groups})
    step = min((b - a for a, b in zip(starts, starts[1:])), default=None)
    for (level, update, t0, t1), g in groups.items():
        if step is not None:
            t1 = round(t0 + step, 9)
        base = dict(meta, level=level, update=update, t0=t0, t1=t1)
        take = g["take"]
        rows.append(pl.make_row(**base, probe="share", quantity="nodes", value=1.0, unit="nodes"))
        wanted = {u: [] for u in pl.TRANSLATION}
        for r in g["terms"]:
            for u, col in zip(pl.TRANSLATION, ("along_cm", "side_cm", "up_cm")):
                cm = float(r[col])
                wanted[u].append(cm)
                rows.append(pl.make_row(**base, probe="share", source=r["term"], unknown=u, quantity="share_wanted",
                                        value=cm / 100.0, unit="m"))
                rows.append(pl.make_row(**base, probe="share", source=r["term"], unknown=u, quantity="share",
                                        value=cm * take / 100.0, unit="m"))
            rows.append(pl.make_row(**base, probe="share", source=r["term"], quantity="turn_norm_wanted",
                                    value=float(r["turn_deg"]), unit="deg"))
        rows.append(pl.make_row(**base, probe="step_taken", quantity="nodes", value=1.0, unit="nodes"))
        for u in pl.TRANSLATION:
            w = math.fsum(wanted[u]) / 100.0
            rows.append(pl.make_row(**base, probe="step_taken", unknown=u, quantity="wanted", value=w, unit="m"))
            rows.append(pl.make_row(**base, probe="step_taken", unknown=u, quantity="applied", value=w * take, unit="m"))
            rows.append(pl.make_row(**base, probe="step_taken", unknown=u, quantity="taken", value=w - w * take, unit="m"))
            rows.append(pl.make_row(**base, probe="step_taken", source="take_mixed", unknown=u, quantity="taken",
                                    value=w - w * take, unit="m"))
            rows.append(pl.make_row(**base, probe="step_taken", source="take_mixed", unknown=u, quantity="factor",
                                    value=take, unit="1"))
    return rows


def convert_window_terms(path, run=None, recording=NOT_RECORDED, settings_hash=NOT_RECORDED, commit=NOT_RECORDED):
    """An old window_terms.csv (the odometry's per-term window table) in the row form, producer odometry, probe
    window_terms, one solve per window and state, t0 = t1 = the window's time_s. The motions shift, stretch, curve and
    turn are quantities weight_<motion> and pull_<motion>; their directions along / sideways / vertical map to the
    unknowns along / side / up, for the turn to roll / pitch / yaw. Units: pull m (turn deg), weight 1/m2 (turn
    1/deg2), as dMapper-cmd --probe reads them."""
    path = Path(path)
    run = run or path.stem
    rows = [pl.run_info_row("odometry", run, settings_hash, commit, recording)]
    with open(path, newline="") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames is None or reader.fieldnames[:4] != WINDOW_HEADER_START:
            raise pl.RowFormError(f"{path}: not a window_terms.csv (columns {reader.fieldnames})")
        for r in reader:
            t = float(r["time_s"])
            base = dict(producer="odometry", run=run, settings_hash=settings_hash, commit=commit, stage="odometry",
                        window=int(r["window"]), state=r["state"], t0=t, t1=t, probe="window_terms", source=r["term"])
            for q, unit in (("in_total", "1"), ("cost", "1"), ("residuals", "residuals")):
                if r.get(q, "") != "":
                    rows.append(pl.make_row(**base, quantity=q, value=float(r[q]), unit=unit))
            for kind in ("weight", "pull"):
                for motion in WINDOW_MOTIONS:
                    names = pl.ROTATION if motion == "turn" else pl.TRANSLATION
                    for d, i in WINDOW_DIRECTIONS.items():
                        text = r.get(f"{kind}_{motion}_{d}", "")
                        if text == "" or not math.isfinite(float(text)):
                            continue
                        if kind == "pull":
                            unit = "deg" if motion == "turn" else "m"
                        else:
                            unit = "1/deg2" if motion == "turn" else "1/m2"
                        rows.append(pl.make_row(**base, unknown=names[i], quantity=f"{kind}_{motion}",
                                                value=float(text), unit=unit))
    return rows


def load_input(path, **convert_args):
    """Rows of one input: a probe_rows.csv, an old table, or a folder holding one."""
    path = Path(path)
    if path.is_dir():
        for pattern in ("probe_rows.csv", "revisit_terms.csv", "*window_terms.csv"):
            found = sorted(path.glob(pattern))
            if found:
                path = found[0]
                break
        else:
            raise FileNotFoundError(f"{path}: no probe_rows.csv, revisit_terms.csv or *window_terms.csv")
    with open(path, newline="") as f:
        header = next(csv.reader(f), [])
    if header == pl.COLUMNS:
        return pl.read_rows(path)
    if header == REVISIT_HEADER:
        return convert_revisit_terms(path, **convert_args)
    if header[:4] == WINDOW_HEADER_START:
        convert_args.pop("stage", None)
        return convert_window_terms(path, **convert_args)
    raise pl.RowFormError(f"{path}: neither probe rows nor an old window_terms.csv / revisit_terms.csv")


# ---------------------------------------------------------------------------------------------------------------
# Query results
# ---------------------------------------------------------------------------------------------------------------

Table = pl.Table


def _cell(v):
    if v is None:
        return ""
    if isinstance(v, float):
        if not math.isfinite(v):
            return pl.NOT_MEASURED
        return f"{v:.4g}"
    return str(v)


def format_table(table):
    out = [f"== {table.title}"]
    out += [f"   {n}" for n in table.notes]
    if table.columns:
        cells = [[_cell(r.get(c)) for c in table.columns] for r in table.rows]
        widths = [max([len(c)] + [len(row[i]) for row in cells]) for i, c in enumerate(table.columns)]
        out.append("  " + "  ".join(c.rjust(w) for c, w in zip(table.columns, widths)))
        out += ["  " + "  ".join(v.rjust(w) for v, w in zip(row, widths)) for row in cells]
        if not table.rows:
            out.append("  (no rows)")
    for s in table.sections:
        out.append("")
        out.append(format_table(s))
    return "\n".join(out)


def parse_range(text):
    if text is None:
        return None
    a, b = (float(x) for x in text.split(","))
    if b < a:
        raise argparse.ArgumentTypeError(f"range {text}: the end is before the start")
    return a, b


def run_query(name, argv, queries_dir=None):
    queries = find_queries(queries_dir)
    if name not in queries and name in cpp_probe_actions():
        raise UnknownName(f"{name!r} is a query of the per-term tool in C++ now: dMapper-cmd --probe {name} <rows or result> "
                          f"(the Python writes the rows: term_probes.py run ... --out probe_rows.csv)")
    check_names([name], queries, "query")
    module = queries[name]
    parser = argparse.ArgumentParser(prog=f"term_probes.py {name}", description=module.__doc__)
    if hasattr(module, "add_arguments"):
        module.add_arguments(parser)
    parser.add_argument("inputs", nargs="+", help="probe_rows.csv, an old table, or a folder holding one")
    parser.add_argument("--range", type=parse_range, default=None, help="t0,t1 [s]: the stretches [t0, t1) with t0 <= T1 and t1 > T0")
    parser.add_argument("--unknown", default=None, choices=pl.UNKNOWNS)
    options = parser.parse_args(argv)
    inputs = [load_input(p) for p in options.inputs]
    return module.query(inputs, options)


def run_snapshot_file(argv):
    """`term_probes.py run`: the probes on a solve snapshot file, written to one probe_rows.csv."""
    import solve_snapshot_file as ssf
    p = argparse.ArgumentParser(prog="term_probes.py run")
    p.add_argument("file")
    p.add_argument("--probes", required=True)
    p.add_argument("--out", required=True)
    p.add_argument("--range", default=None)
    p.add_argument("--stretch", type=float, default=pl.DEFAULT_STRETCH_S)
    p.add_argument("--recording", default="")
    a = p.parse_args(argv)
    names = [n for n in a.probes.split(",") if n]
    probes = find_probes()
    check_names(names, probes, "probe")
    t_range = parse_range(a.range) if a.range else None
    failures, rows, solves = [], [], 0
    for snap in ssf.read_snapshots(a.file, failures, a.recording):
        part = run_probes([snap], names, t_range=t_range, stretch_s=a.stretch, probes=probes)
        rows += part if not rows else [r for r in part if r["probe"] != "run_info"]
        solves += 1
    for window, state, text in failures:
        print(f"term_probes: window {window} ({state}) not computed: {text}", file=sys.stderr)
    pl.write_rows(a.out, rows)
    print(f"{solves} solves, {len(rows)} rows -> {a.out}")
    return 0


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] in ("-h", "--help"):
        print(__doc__)
        return 0
    cmd, rest = argv[0], argv[1:]
    try:
        if cmd == "probes":
            for n, m in sorted(find_probes().items()):
                print(f"{n:16s} reads {', '.join(getattr(m, 'READS', ['snapshot']))}"
                      f"{'  (many rows: give a range)' if getattr(m, 'MANY_ROWS', False) else ''}")
            return 0
        if cmd == "queries":
            for n, m in sorted(find_queries().items()):
                print(f"{n:12s} {(m.__doc__ or '').strip().splitlines()[0] if m.__doc__ else ''}")
            return 0
        if cmd == "convert":
            p = argparse.ArgumentParser(prog="term_probes.py convert")
            p.add_argument("file")
            p.add_argument("--out", required=True)
            p.add_argument("--run")
            p.add_argument("--stage")
            p.add_argument("--recording", default=NOT_RECORDED)
            p.add_argument("--settings-hash", default=NOT_RECORDED)
            p.add_argument("--commit", default=NOT_RECORDED)
            a = p.parse_args(rest)
            rows = load_input(a.file, run=a.run, stage=a.stage, recording=a.recording, settings_hash=a.settings_hash,
                              commit=a.commit)
            pl.write_rows(a.out, rows)
            print(f"{len(rows)} rows -> {a.out}")
            return 0
        if cmd == "run":
            return run_snapshot_file(rest)
        print(format_table(run_query(cmd, rest)))
        return 0
    except (UnknownName, QueryRefused, pl.RowFormError, FileNotFoundError) as e:
        print(f"term_probes: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
