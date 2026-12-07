"""The passage stage's port against the Python chain, part by part (change passage-fit-stage, design D8).

  python tools/passage_port_check.py stations <python stations folder> <replay output folder> [--python-log F] [--replay-log F]
  python tools/passage_port_check.py portions <python chain folder> <replay output folder>

stations: tools/passage_stations.py's output folder (stretches.csv, faces_<n>.csv, ties_<n>.csv, placement_<n>.csv,
trajectory/) against the tables `dMapper --replay-passages ... --passage-parts stations` wrote (passage_stretches.csv,
passage_faces_<n>.csv, passage_ties_<n>.csv, passage_placement_<n>.csv, passage_joins_<n>.csv,
passage_stations_nodes.csv). The rows of D8: the lists equal (stretches, faces, ties, the placement's grid and kinds,
the joins), the directions within 1e-9, the placement within 1e-6 m. The Python writes its faces, ties and placement
with 3 (or 2) decimals: a value there is compared within half a unit of its last printed place plus the tolerance, and
the placement at full precision through the node positions of its trajectory folder (as written: every digit). The
joins and the stretches' windows are in the Python's log (--python-log: its stations.log; default: <folder>.log beside
the folder) and the replay's (--replay-log, optional: the stretches' windows).

portions: the chain's folder (portions.csv, stretches.csv and trajectory/ of its stations/, rests.csv) against the
replay's passage_portions.csv (`--passage-parts portions`). portions.csv has 3 decimals, so the Python list is made
again at full precision with passage_chain.list_portions from the same files (checked against portions.csv first), and
compared with the C++ list: ranges within 1e-9 s, to_fit, reasons and stretches equal.

Prints one line per item (the largest difference and its limit, or what differs first) and exits 1 when an item does not
hold. An item whose input is missing (stations: the logs, the trajectory folder) is NOT CHECKED and also exits 1, unless
--allow-not-checked. Pure Python; numbers, no verdict.
"""
import argparse
import csv
import math
import re
import sys
from pathlib import Path

DIRECTION_TOL = 1e-9
PLACEMENT_TOL_M = 1e-6
RANGE_TOL_S = 1e-9


def read_csv(path):
    with open(path, newline="") as f:
        r = csv.reader(f)
        head = next(r, [])
        return head, [row for row in r if row]


def rows_of(path):
    head, rows = read_csv(path)
    return [dict(zip(head, row)) for row in rows]


def decimals(text):
    """the decimals a number was printed with (0 for an integer or nan)"""
    t = text.strip()
    if "." not in t or "e" in t.lower():
        return 0
    return len(t.split(".")[1])


def num(text):
    t = text.strip()
    return float("nan") if t in ("", "nan") else float(t)


def close(py_text, cpp_value, tol):
    """the Python's printed number against the C++'s full value: within half a unit of the last printed place plus tol.
    -> (holds, difference beyond the printing)"""
    p = num(py_text)
    if math.isnan(p) or math.isnan(cpp_value):
        return math.isnan(p) and math.isnan(cpp_value), 0.0
    half = 0.5 * 10.0 ** -decimals(py_text) if decimals(py_text) else 0.0
    beyond = max(0.0, abs(p - cpp_value) - half)
    return beyond <= tol + 1e-12, beyond


class Report:
    def __init__(self):
        self.lines, self.failed, self.unchecked = [], [], []

    def item(self, name, holds, text):
        self.lines.append(f"{name:<28} {'holds' if holds else 'DIFFERS'}  {text}")
        if not holds:
            self.failed.append(name)

    def not_checked(self, name, why):
        """an item that could not be compared (its input is missing): listed, and it fails the check unless allowed"""
        self.lines.append(f"{name:<28} NOT CHECKED  {why}")
        self.unchecked.append(name)

    def print(self, allow_not_checked=False):
        for x in self.lines:
            print(x)
        held = len(self.lines) - len(self.failed) - len(self.unchecked)
        print(f"{held} of {len(self.lines)} items hold" + (f"; differ: {', '.join(self.failed)}" if self.failed else "")
              + (f"; not checked: {', '.join(self.unchecked)}" + (" (allowed)" if allow_not_checked else "") if self.unchecked else ""))
        return 1 if self.failed or (self.unchecked and not allow_not_checked) else 0


# ---------------------------------------------------------------- stations

def compare_table(rep, name, py_rows, cpp_rows, numeric, exact, tol):
    """rows in order: the same count, `exact` columns equal, `numeric` within the printing plus tol"""
    if len(py_rows) != len(cpp_rows):
        rep.item(name, False, f"{len(py_rows)} rows in the Python, {len(cpp_rows)} in the C++")
        return
    worst, where = 0.0, None
    for k, (p, c) in enumerate(zip(py_rows, cpp_rows)):
        for col in exact:
            if p[col].strip() != c[col].strip():
                rep.item(name, False, f"row {k + 1}: {col} {p[col]!r} against {c[col]!r} (first difference)")
                return
        for col in numeric:
            ok, beyond = close(p[col], num(c[col]), tol)
            if not ok:
                rep.item(name, False, f"row {k + 1}: {col} {p[col]} against {c[col]}, {beyond:.3g} beyond the printing (limit {tol:g})")
                return
            if beyond > worst:
                worst, where = beyond, f"row {k + 1} {col}"
    rep.item(name, True, f"{len(py_rows)} rows; largest difference beyond the printing {worst:.3g}" + (f" ({where})" if where else "") + f", limit {tol:g}")


def trajectory_positions(folder):
    """the node positions of a trajectory folder written by tools/loop_fine_time.py write_trajectory (pose03, pose13, pose23)"""
    out = []
    with open(Path(folder) / "trajectory_lio_0.csv") as f:
        next(f)
        for line in f:
            v = line.split()
            if v:
                out.append((float(v[4]), float(v[8]), float(v[12])))
    return out


JOIN = re.compile(r"^\s*join view (\d+) to (\d+): shift ([+-]\d+\.\d+) m, (\d+) faces")
STRETCH = re.compile(r"^stretch (\d+): windows (\d+)-(\d+) ")


def log_lines(path, pattern):
    if path is None or not Path(path).is_file():
        return None
    return [m.groups() for m in (pattern.search(x) for x in Path(path).read_text(encoding="utf-8", errors="replace").splitlines()) if m]


def stretch_joins(path):
    """the join lines of a stations log, per stretch (in the order of the stretch lines)"""
    if path is None or not Path(path).is_file():
        return None
    out, cur = [], None
    for x in Path(path).read_text(encoding="utf-8", errors="replace").splitlines():
        if STRETCH.search(x):
            cur = []
            out.append(cur)
        m = JOIN.search(x)
        if m and cur is not None:
            cur.append(m.groups())
    return out


def check_stations(py, cpp, python_log=None, replay_log=None):
    py, cpp = Path(py), Path(cpp)
    rep = Report()
    ps, cs = rows_of(py / "stretches.csv"), rows_of(cpp / "passage_stretches.csv")
    if len(ps) != len(cs):
        rep.item("stretches", False, f"{len(ps)} in the Python, {len(cs)} in the C++")
        return rep
    worst_t, worst_d, bad = 0.0, 0.0, None
    for p, c in zip(ps, cs):
        if p["stretch"] != c["stretch"] or p["weak_windows"] != c["weak_windows"]:
            bad = f"stretch {p['stretch']}: weak windows {p['weak_windows']} against {c['weak_windows']}"
            break
        worst_t = max(worst_t, abs(num(p["t_first"]) - num(c["t_first"])), abs(num(p["t_last"]) - num(c["t_last"])))
        worst_d = max(worst_d, abs(num(p["direction_x"]) - num(c["direction_x"])), abs(num(p["direction_y"]) - num(c["direction_y"])))
    if bad:
        rep.item("stretches", False, bad)
    else:
        rep.item("stretches", worst_t <= 1e-9, f"{len(ps)} stretch(es), weak windows equal; times differ by {worst_t:.3g} s at most")
        rep.item("directions", worst_d <= DIRECTION_TOL, f"largest difference {worst_d:.3g} (limit {DIRECTION_TOL:g})")
    py_windows = log_lines(python_log, STRETCH)
    cpp_windows = log_lines(replay_log, STRETCH)
    if py_windows is not None and cpp_windows is not None:
        rep.item("stretches' windows", py_windows == cpp_windows, f"Python {py_windows}, C++ {cpp_windows}")
    else:
        rep.not_checked("stretches' windows", "no " + " and no ".join(
            x for x, v in (("Python log (--python-log)", py_windows), ("replay log (--replay-log)", cpp_windows)) if v is None))
    for p in ps:
        n = p["stretch"]
        compare_table(rep, f"faces {n}", rows_of(py / f"faces_{n}.csv"), rows_of(cpp / f"passage_faces_{n}.csv"),
                      ("t", "d", "across", "vertical", "mad"), ("kind", "n"), 1e-9)
        compare_table(rep, f"ties {n}", rows_of(py / f"ties_{n}.csv"), rows_of(cpp / f"passage_ties_{n}.csv"), ("ta", "tb", "shift", "sigma"), (), 1e-9)
        compare_table(rep, f"placement {n}", rows_of(py / f"placement_{n}.csv"), rows_of(cpp / f"passage_placement_{n}.csv"),
                      ("t", "x", "sigma", "odometry"), ("kind",), PLACEMENT_TOL_M)
    joins = stretch_joins(python_log)
    if joins is None:
        rep.not_checked("joins", f"no Python log ({python_log}): the joins are in its join lines")
    else:
        for k, p in enumerate(ps):
            n = p["stretch"]
            cj = rows_of(cpp / f"passage_joins_{n}.csv")
            pj = joins[k] if k < len(joins) else []
            if len(pj) != len(cj):
                rep.item(f"joins {n}", False, f"{len(pj)} in the Python's log, {len(cj)} in the C++")
                continue
            first = None
            worst = 0.0
            for i, ((b, a, shift, faces), c) in enumerate(zip(pj, cj)):
                if (b, a, faces) != (c["view"], c["to_view"], c["faces"]):
                    same_set = sorted((x[0], x[1], x[3]) for x in pj) == sorted((r["view"], r["to_view"], r["faces"]) for r in cj)
                    first = (f"join {i + 1}: view {b} to {a} ({faces} faces) against view {c['view']} to {c['to_view']} ({c['faces']} faces)"
                             + ("; the same joins in another order" if same_set else ""))
                    break
                ok, beyond = close(shift, num(c["shift"]), PLACEMENT_TOL_M)
                worst = max(worst, beyond)
                if not ok:
                    first = f"join {i + 1}: shift {shift} against {c['shift']}"
                    break
            rep.item(f"joins {n}", first is None, first or f"{len(pj)} joins in the same order; shifts {worst:.3g} beyond the printing")
    tp = py / "trajectory"
    if tp.is_dir():
        a = trajectory_positions(tp)
        b = [(num(r["x"]), num(r["y"]), num(r["z"])) for r in rows_of(cpp / "passage_stations_nodes.csv")]
        if len(a) != len(b):
            rep.item("node positions", False, f"{len(a)} nodes in the Python's trajectory, {len(b)} in the C++")
        else:
            worst, at = 0.0, 0
            for k, (u, v) in enumerate(zip(a, b)):
                d = max(abs(u[i] - v[i]) for i in range(3))
                if d > worst:
                    worst, at = d, k
            rep.item("node positions", worst <= PLACEMENT_TOL_M, f"{len(a)} nodes; largest difference {worst:.3g} m at node {at} (limit {PLACEMENT_TOL_M:g} m)")
    else:
        rep.not_checked("node positions", f"no trajectory folder {tp}")
    return rep


# ---------------------------------------------------------------- portions

def compare_portions(rep, py_list, cpp_rows):
    """py_list: dicts with range, to_fit, reason, stretches (passage_chain.list_portions); cpp_rows: passage_portions.csv rows"""
    if len(py_list) != len(cpp_rows):
        rep.item("portions", False, f"{len(py_list)} in the Python, {len(cpp_rows)} in the C++")
        return
    worst = 0.0
    for p, c in zip(py_list, cpp_rows):
        stretches = " ".join(str(n) for n in p["stretches"])
        to_fit = "yes" if p["to_fit"] else "no"
        if (str(p["n"]), stretches, to_fit, p["reason"]) != (c["portion"], c["stretches"], c["to_fit"], c["reason"]):
            rep.item("portions", False, f"portion {p['n']}: ({stretches}, {to_fit}, {p['reason']}) against ({c['stretches']}, {c['to_fit']}, {c['reason']})")
            return
        worst = max(worst, abs(p["range"][0] - num(c["range_t0"])), abs(p["range"][1] - num(c["range_t1"])))
    rep.item("portions", worst <= RANGE_TOL_S, f"{len(py_list)} portion(s), stretches, to_fit and reasons equal; ranges differ by {worst:.3g} s at most "
                                               f"(limit {RANGE_TOL_S:g} s)")


def python_portions(chain):
    """passage_chain.list_portions at full precision from the chain's files, as its portions step makes it"""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import cloud_from_trajectory as cft
    import passage_chain as pc
    chain = Path(chain)
    stretches = pc.read_stretches(chain / "stations")
    t, _, pos = cft.load(str(chain / "stations" / "trajectory"))
    row = rows_of(chain / "rests.csv")[0]
    pair = lambda a, b: (float(row[a]), float(row[b])) if row[a] else None  # noqa: E731
    rest, length = (pair("start_t0", "start_t1"), pair("end_t0", "end_t1")), float(row["length_s"])
    walk = (rest[0][1] + pc.FIT_AFTER_REST_S if rest[0] else pc.FIT_AFTER_REST_S,
            rest[1][0] - pc.FIT_BEFORE_REST_S if rest[1] else length - pc.FIT_BEFORE_REST_S)
    return pc.list_portions(stretches, pc.Line(t, pos), walk), pc.portions_rows


def check_portions(chain, cpp):
    rep = Report()
    py_list, rows_fn = python_portions(chain)
    printed = rows_of(Path(chain) / "portions.csv")
    again = [dict(zip(printed[0].keys() if printed else [], [str(x) for x in r])) for r in rows_fn(py_list)]
    rep.item("Python list made again", again == printed, f"{len(again)} portion(s); " + ("equal to portions.csv as printed" if again == printed else "not portions.csv"))
    compare_portions(rep, py_list, rows_of(Path(cpp) / "passage_portions.csv"))
    return rep


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="part", required=True)
    s = sub.add_parser("stations")
    s.add_argument("python")
    s.add_argument("replay")
    s.add_argument("--python-log")
    s.add_argument("--replay-log")
    s.add_argument("--allow-not-checked", action="store_true", help="exit 0 although an item could not be checked (its input missing)")
    p = sub.add_parser("portions")
    p.add_argument("chain")
    p.add_argument("replay")
    a = ap.parse_args(argv)
    if a.part == "stations":
        log = a.python_log or str(Path(a.python).with_suffix(".log"))
        return check_stations(a.python, a.replay, log, a.replay_log).print(a.allow_not_checked)
    return check_portions(a.chain, a.replay).print()


if __name__ == "__main__":
    sys.exit(main())
