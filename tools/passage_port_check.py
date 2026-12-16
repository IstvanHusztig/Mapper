"""The passage stage's port against the Python chain, part by part (change passage-fit-stage, design D8).

  python tools/passage_port_check.py stations <python stations folder> <replay output folder> [--python-log F] [--replay-log F]
  python tools/passage_port_check.py portions <python chain folder> <replay output folder>
  python tools/passage_port_check.py pairs <python tables folder> <replay output folder> [--portion N] [--list N]
  python tools/passage_port_check.py update <python state_L.I.bin> <replay passage_update_L.I.bin> [--list N]
  python tools/passage_port_check.py fit <python trajectory folder> <replay output folder> --limits floor_limits.csv
          [--stretches F] [--cost-cpp F --cost-python F...] [--list N]

stations: tools/passage_stations.py's output folder (stretches.csv, faces_<n>.csv, ties_<n>.csv, placement_<n>.csv,
trajectory/) against the tables `dMapper-cmd --replay-passages ... --passage-parts stations` wrote (passage_stretches.csv,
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

pairs: the fit's patches, pairs and held directions at the start, per level (design D8's row "Patches and pairs"): the
tables the replay writes with `--passage-parts fit` (passage_levels_p<n>.csv, passage_patches_p<n>_l<L>_<part>.csv,
passage_pairs_p<n>_l<L>_<part>.csv, passage_held_p<n>_l<L>.csv) against the same tables made by revisit_fit.py's own
functions from the same start. Patches by their block and voxel, pairs by their two patches: the sets equal, the values
within 1e-9 (positions, distances and normals absolute; the variances and weights relative). A patch or a pair that
only one side has is listed (up to --list) with its distance to the gate that decided it, as far as the tables tell:
for a patch the count, scatter and spread against their limits; for a pair its distance and in-plane offset against the
gate, the angle of its patches' normals, the time between them, a missing patch, or another counterpart in the same
block; else "the confirmation (not in the tables)".

update: one update of the fit from a state the Python fit exported while it ran (revisit_fit.py --export-update), against
the same update the replay ran from it (`--passage-state F --update L.I`, its passage_update_<L>.<I>.bin; design D8's row
"One update"). The start the C++ took from the file must equal the file's; its inputs (the IMU at the nodes, the
rests, the still moments, the stations) are compared with the Python's and their largest differences named; the pairs
by both patches' knot interval and voxel: the sets equal but for pairs listed (up to --list) with their distance to the
gate (|d| against the level's gate); each source's normal matrix and gradient within relative 1e-9 (the largest entry's
difference over the largest entry of the Python's), on the common pairs when the sets are equal; the solved step, the
cap's divisors and the factor; the applied step within 1e-6 m (rotations: within 1e-6 m at 1 m, 1e-6 rad).

fit: the whole fit (design D8, "The floor measured"): the replay's final trajectory against the Python reference's fit
from the same start, per node in the passage's direction of its stretch (the nearest stretch outside them): sideways and
height everywhere within 2 cm, the turn within 0.2 deg, along outside the blind stretch (the carried walk included)
within 2 cm, along inside it per stretch of 2 s within that stretch's limit of floor_limits.csv; and the Python fit's
cost per term and in total at the C++ result (--cost-cpp: the first update's cost before, of revisit_fit.py fit resumed
for one update from the state the replay wrote) at most the largest of the Python runs' (--cost-python, assembled the
same way) plus their spread. Without the cost files the cost is NOT CHECKED.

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


# ---------------------------------------------------------------- pairs

PAIR_VALUE_TOL = 1e-9
PATCH_KEY = ("block", "ix", "iy", "iz")


def vec(r, names):
    return [num(r[k]) for k in names]


def patch_margin(r, voxel, rule):
    """how far a patch lies from the limits that make it one: count, scatter, spread (negative: outside)"""
    m = [("count", num(r["cnt"]) - rule["min_points"] * (voxel / rule["voxel_m"]) ** 2),
         ("scatter", rule["planar_m"] - num(r["sn"])), ("spread", num(r["spread"]) - rule["support_share"] * voxel)]
    return min(m, key=lambda x: abs(x[1]))


RULE_LIMITS = dict(min_points=6, voxel_m=0.15, planar_m=0.025, support_share=0.15, normal_deg=25.0, tangent_share=0.75, min_gap_s=0.3,
                   clear_ratio=0.5)


def pair_margin(pr, pa, pb, gate, voxel, other_pairs_from_a):
    """the gate nearest to deciding a pair, from its row pr and its patches' rows pa, pb of the side that has it"""
    ca, cb = vec(pa, ("cx", "cy", "cz")), vec(pb, ("cx", "cy", "cz"))
    na, nb = vec(pa, ("nx", "ny", "nz")), vec(pb, ("nx", "ny", "nz"))
    gap = [cb[i] - ca[i] for i in range(3)]
    n = vec(pr, ("nx", "ny", "nz"))
    d = sum(n[i] * gap[i] for i in range(3))
    off = math.sqrt(sum((gap[i] - d * n[i]) ** 2 for i in range(3)))
    s = [na[i] + nb[i] for i in range(3)]
    ln = max(math.sqrt(sum(x * x for x in s)), 1e-12)
    s = [x / ln for x in s]
    d_raw = sum(s[i] * gap[i] for i in range(3))
    off_raw = math.sqrt(sum((gap[i] - d_raw * s[i]) ** 2 for i in range(3)))
    cosine = sum(na[i] * nb[i] for i in range(3))
    m = [("gate along the confirmed normal", gate - abs(d)), ("in-plane offset along the confirmed normal", RULE_LIMITS["tangent_share"] * voxel - off),
         ("gate along the pair's normal", gate - abs(d_raw)), ("in-plane offset along the pair's normal", RULE_LIMITS["tangent_share"] * voxel - off_raw),
         ("angle of the normals (cosine)", cosine - math.cos(math.radians(RULE_LIMITS["normal_deg"]))),
         ("time apart", num(pr["dt"]) - RULE_LIMITS["min_gap_s"])]
    near = min(m, key=lambda x: abs(x[1]) / (1.0 if "cosine" in x[0] else max(gate, 1e-9)))
    if other_pairs_from_a:
        return f"another counterpart in the same block on the other side ({len(other_pairs_from_a)}); nearest gate: {near[0]} {near[1]:+.3g}"
    return f"{near[0]} {near[1]:+.3g}"


def load_parts(folder, stem, columns):
    """a table written in parts as one float64 array (rows, columns in the given order); None when there is none. The
    tables of a recording's level hold millions of rows: numpy, not dicts (numpy is imported only here)"""
    import numpy as np
    files = sorted(Path(folder).glob(f"{stem}_*.csv"), key=lambda f: int(f.stem.rsplit("_", 1)[1]))
    if not files:
        return None
    out = []
    for f in files:
        with open(f) as fh:
            head = fh.readline().strip().split(",")
        idx = [head.index(c) for c in columns]
        a = np.loadtxt(f, delimiter=",", skiprows=1, ndmin=2)
        out.append(a[:, idx] if len(a) else np.zeros((0, len(columns))))
    return np.concatenate(out)


def voxel_key(a):
    """one int64 per (block, ix, iy, iz): 20 bits of block, 14 bits per voxel index (+-8192 voxels)"""
    import numpy as np
    k = a.astype(np.int64)
    return (((k[:, 0] << 14) + (k[:, 1] + 8192)) << 14 | (k[:, 2] + 8192)) << 14 | (k[:, 3] + 8192)


def match(ka, kb):
    """the rows of two sides with equal keys (each key a tuple of int64 arrays, at most once per side). -> (common
    indices of a, of b, rows only in a, rows only in b)"""
    import numpy as np
    n = len(ka[0])
    keys = [np.concatenate([x, y]) for x, y in zip(ka, kb)]
    side = np.r_[np.zeros(n, np.int8), np.ones(len(kb[0]), np.int8)]
    pos = np.r_[np.arange(n), np.arange(len(kb[0]))]
    o = np.lexsort([side] + list(reversed(keys)))
    same = np.ones(len(o) - 1, bool) if len(o) else np.zeros(0, bool)
    for k in keys:
        same &= k[o][1:] == k[o][:-1]
    pair = np.flatnonzero(same)
    ia, ib = pos[o][pair], pos[o][pair + 1]
    in_pair = np.zeros(len(o), bool)
    in_pair[pair] = in_pair[pair + 1] = True
    alone = o[~in_pair]
    return ia, ib, pos[alone[side[alone] == 0]], pos[alone[side[alone] == 1]]


PATCH_VALUES = ("cx", "cy", "cz", "nx", "ny", "nz", "sn", "spread", "cnt", "tm", "sx", "sy", "sz")
PAIR_VALUES = ("d", "dt", "nx", "ny", "nz", "var", "weight", "sep", "axis")


def check_pairs(py, cpp, portion=1, listed=10):
    import numpy as np
    py, cpp = Path(py), Path(cpp)
    rep = Report()
    tag = f"_p{portion}"
    pl, cl = rows_of(py / f"passage_levels{tag}.csv"), rows_of(cpp / f"passage_levels{tag}.csv")
    if len(pl) != len(cl):
        rep.item("levels", False, f"{len(pl)} levels in the Python, {len(cl)} in the C++")
        return rep
    for p, c in zip(pl, cl):
        lv = int(p["level"])
        voxel, gate = num(p["voxel"]), num(p["gate"])
        counts = ("groups", "patches", "raw", "confirmed", "regated", "pairs", "within_pass", "visit_vertical", "visit_along", "visit_sideways", "visit_no_axis")
        rep.item(f"level {lv} counts", all(p[k] == c[k] for k in counts),
                 "; ".join(f"{k} {p[k]}" + ("" if p[k] == c[k] else f" against {c[k]}") for k in counts)
                 + f"; seconds Python {p['seconds']}, C++ {c['seconds']}")
        stem = f"{tag}_l{lv}"
        pcol = PATCH_KEY + PATCH_VALUES
        qcol = ("a_block", "a_ix", "a_iy", "a_iz", "b_block", "b_ix", "b_iy", "b_iz") + PAIR_VALUES
        pp_, cp_ = load_parts(py, f"passage_patches{stem}", pcol), load_parts(cpp, f"passage_patches{stem}", pcol)
        pq, cq = load_parts(py, f"passage_pairs{stem}", qcol), load_parts(cpp, f"passage_pairs{stem}", qcol)
        if pp_ is None or cp_ is None or pq is None or cq is None:
            rep.not_checked(f"level {lv} patches and pairs", "a table is missing")
            continue
        # the patches
        kp, kc = voxel_key(pp_[:, :4]), voxel_key(cp_[:, :4])
        ia, ib, only_p, only_c = match((kp,), (kc,))
        worst = {}
        for name, cols in (("centroid m", (4, 5, 6)), ("normal", (7, 8, 9)), ("scatter m", (10,)), ("spread m", (11,)), ("count", (12,)),
                           ("time s", (13,)), ("sensor m", (14, 15, 16))):
            dd = np.abs(pp_[np.ix_(ia, cols)] - cp_[np.ix_(ib, cols)]).max() if len(ia) else 0.0
            worst[name] = float(dd)
        holds = not len(only_p) and not len(only_c) and all(v <= PAIR_VALUE_TOL for v in worst.values())
        rep.item(f"level {lv} patches", holds, f"{len(kp)} Python, {len(kc)} C++, {len(only_p)} only in the Python, {len(only_c)} only in the C++; "
                                                f"largest differences " + ", ".join(f"{n} {v:.3g}" for n, v in worst.items()))
        as_row = lambda a, i, cols: {k: repr(float(a[i, j])) for j, k in enumerate(cols)}  # noqa: E731
        for side, rows, keys in (("Python", pp_, only_p), ("C++", cp_, only_c)):
            for i in keys[:listed]:
                name, m = patch_margin(as_row(rows, i, pcol), voxel, RULE_LIMITS)
                rep.lines.append(f"    patch only in the {side}: block {int(rows[i, 0])} voxel {tuple(int(x) for x in rows[i, 1:4])}: {name} {m:+.3g} from its limit")
        # the pairs
        pka, pkb, cka, ckb = voxel_key(pq[:, 0:4]), voxel_key(pq[:, 4:8]), voxel_key(cq[:, 0:4]), voxel_key(cq[:, 4:8])
        ja, jb, only_p, only_c = match((pka, pkb), (cka, ckb))
        worst = {}
        for name, cols, rel in (("d m", (8,), False), ("dt s", (9,), False), ("normal", (10, 11, 12), False), ("variance (rel)", (13,), True),
                                ("weight (rel)", (14,), True)):
            if not len(ja):
                worst[name] = 0.0
                continue
            a, b = pq[np.ix_(ja, cols)], cq[np.ix_(jb, cols)]
            dd = np.abs(a - b) / (np.maximum(np.abs(a), 1e-300) if rel else 1.0)
            worst[name] = float(dd.max())
        cls_diff = int(np.sum(np.any(pq[ja][:, 15:17] != cq[jb][:, 15:17], axis=1))) if len(ja) else 0
        over = int(np.sum(np.abs(pq[ja, 14] - cq[jb, 14]) > PAIR_VALUE_TOL * np.abs(pq[ja, 14]))) if len(ja) else 0
        holds = not len(only_p) and not len(only_c) and cls_diff == 0 and all(v <= PAIR_VALUE_TOL for v in worst.values())
        rep.item(f"level {lv} pairs", holds, f"{len(pka)} Python, {len(cka)} C++, {len(only_p)} only in the Python, {len(only_c)} only in the C++, "
                                              f"{cls_diff} common pairs of another class, {over} with a weight beyond 1e-9 relative; largest differences on "
                                              "the common pairs " + ", ".join(f"{n} {v:.3g}" for n, v in worst.items()))
        prow = {"Python": (pp_, kp), "C++": (cp_, kc)}
        pairs_of = {"Python": (pq, pka, pkb), "C++": (cq, cka, ckb)}
        for side, other, keys in (("Python", "C++", only_p), ("C++", "Python", only_c)):
            rows, ka_, kb_ = pairs_of[side]
            patches, pk = prow[side]
            opatches, opk = prow[other]
            orows, oka, okb = pairs_of[other]
            index = {int(k): i for i, k in enumerate(pk)}
            oset = set(int(k) for k in opk)
            for i in keys[:listed]:
                a_key, b_key = int(ka_[i]), int(kb_[i])
                ka_t, kb_t = tuple(int(x) for x in rows[i, 0:4]), tuple(int(x) for x in rows[i, 4:8])
                if a_key not in oset or b_key not in oset:
                    missing = a_key if a_key not in oset else b_key
                    mrow = as_row(patches, index[missing], pcol)
                    name, m = patch_margin(mrow, voxel, RULE_LIMITS)
                    why = f"its patch {ka_t if missing == a_key else kb_t} is not one in the {other} ({name} {m:+.3g} from its limit)"
                else:
                    alt = np.flatnonzero((oka == a_key) & (orows[:, 4] == rows[i, 4]) & (okb != b_key))
                    why = pair_margin(as_row(rows, i, qcol), as_row(patches, index[a_key], pcol), as_row(patches, index[b_key], pcol), gate, voxel,
                                      list(alt))
                rep.lines.append(f"    pair only in the {side}: {ka_t} -> {kb_t}: {why}")
        # the held directions
        ph, ch = rows_of(py / f"passage_held{stem}.csv"), rows_of(cpp / f"passage_held{stem}.csv")
        if len(ph) != len(ch):
            rep.item(f"level {lv} held", False, f"{len(ph)} knots in the Python, {len(ch)} in the C++")
            continue
        cols = [c for c in ph[0] if c not in ("knot", "t")] if ph else []
        worst_h, at, kinds = 0.0, None, 0
        for a, b in zip(ph, ch):
            dd = max(abs(num(a[x]) - num(b[x])) for x in cols)
            if dd > worst_h:
                worst_h, at = dd, a["t"]
            rank = lambda r, k: round(sum(num(r[f"{k}{i}{i}"]) for i in range(3)))  # noqa: E731  the trace of a projector: its rank
            kinds += (rank(a, "r"), rank(a, "t")) != (rank(b, "r"), rank(b, "t"))
        rep.item(f"level {lv} held", worst_h <= PAIR_VALUE_TOL and kinds == 0,
                 f"{len(ph)} knots; {kinds} with another number of held motions; largest difference of the projectors {worst_h:.3g}" + (f" at {at} s" if at else ""))
    return rep


# ---------------------------------------------------------------- one update

UPDATE_SUM_TOL = 1e-9     # relative, each source's normal matrix and gradient
UPDATE_STEP_TOL_M = 1e-6  # the applied step
SOURCE_NAMES = ("pairs", "gyro", "accelerometer", "stations and ties", "other priors", "the start's prior")
LEVEL_GATES = (1.5, 1.0, 1.0, 0.3, 0.1)


def read_state(path):
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import revisit_fit
    return revisit_fit.read_state_file(path)


def source_matrix(st, i):
    import scipy.sparse as sp
    n = int(st["n_unknown"][0])
    return sp.csr_matrix((st[f"source{i}_data"], st[f"source{i}_indices"], st[f"source{i}_indptr"]), shape=(n, n))


def relative_gap(a, b):
    """the largest difference over the largest magnitude of a (0 where both are zero)"""
    import numpy as np
    scale = float(np.abs(a).max()) if np.size(a) else 0.0
    gap = float(np.abs(a - b).max()) if np.size(a) else 0.0
    return gap / scale if scale > 0 else gap


def check_update(py, cpp, listed=10):
    import numpy as np
    rep = Report()
    P, C = read_state(py), read_state(cpp)
    level, iteration = int(P["level"][0]), int(P["iteration"][0])
    if (int(C["level"][0]), int(C["iteration"][0])) != (level, iteration):
        rep.item("update", False, f"the Python's {level}.{iteration}, the C++'s {int(C['level'][0])}.{int(C['iteration'][0])}")
        return rep
    K = len(P["knot_ids"])
    # the state the update started from
    same = []
    for k in ("knot_ids", "theta", "u", "bias", "offset", "gauge", "factor_before", "last_dir"):
        a, b = P[k], C.get(k)
        same.append((k, b is not None and a.shape == b.shape and np.array_equal(a, b, equal_nan=a.dtype.kind == "f")))
    rep.item(f"{level}.{iteration} the start", all(v for _, v in same), "taken from the file bit for bit: " + ", ".join(
        f"{k} {'equal' if v else 'DIFFERS'}" for k, v in same))
    # the inputs: the C++'s own against the Python's
    worst = []
    for k, unit in (("gyro", "rad/s"), ("acc", "g"), ("bias0", "rad/s"), ("rw", "rad/s/sqrt(s)"), ("unit", "m/s2 per g"), ("rests", ""),
                    ("still", "s"), ("along_t", "s"), ("along_sigma", "m"), ("along_all_t", "s"), ("along_all_sigma", "m"), ("directions", "")):
        if k not in P or k not in C:
            worst.append(f"{k} missing in the {'Python' if k not in P else 'C++'}")
            continue
        a, b = P[k], C[k]
        if a.shape != b.shape:
            worst.append(f"{k} {a.shape} against {b.shape}")
            continue
        gap = np.where(np.isnan(a) & np.isnan(b), 0.0, np.abs(a - b))   # nan on both sides: the same
        d = float(np.max(gap)) if a.size else 0.0
        worst.append(f"{k} {d:.3g}" + (f" {unit}" if unit else ""))
    rep.lines.append(f"{f'{level}.{iteration} inputs':<28} (read)   the C++'s own against the Python's, largest difference: " + ", ".join(worst))
    # the pairs
    gate = LEVEL_GATES[level - 1]
    key = lambda a, b: [tuple(int(x) for x in r) for r in np.hstack([a, b])]  # noqa: E731
    pk, ck = key(P["pair_a"], P["pair_b"]), key(C["pair_a"], C["pair_b"])
    pi, ci = {k: i for i, k in enumerate(pk)}, {k: i for i, k in enumerate(ck)}
    only_p = [k for k in pk if k not in ci]
    only_c = [k for k in ck if k not in pi]
    common = [k for k in pk if k in ci]
    ia, ib = np.array([pi[k] for k in common], int), np.array([ci[k] for k in common], int)
    dd = float(np.abs(P["pair_d"][ia] - C["pair_d"][ib]).max()) if len(ia) else 0.0
    dw = relative_gap(P["pair_weight"][ia], C["pair_weight"][ib]) if len(ia) else 0.0
    rep.item(f"{level}.{iteration} pairs", not only_p and not only_c and dw <= UPDATE_SUM_TOL,
             f"{len(pk)} Python, {len(ck)} C++, {len(only_p)} only in the Python, {len(only_c)} only in the C++; on the common pairs d within {dd:.3g} m, "
             f"weights within {dw:.3g} relative")
    for side, keys, st, idx in (("Python", only_p, P, pi), ("C++", only_c, C, ci)):
        for k in keys[:listed]:
            d = float(st["pair_d"][idx[k]])
            rep.lines.append(f"    pair only in the {side}: {k[:4]} -> {k[4:]}: d {d:+.6f} m, {gate - abs(d):+.3g} m inside the gate of {gate:g} m")
    sets_equal = not only_p and not only_c
    # each source's normal matrix and gradient
    for i, name in enumerate(SOURCE_NAMES):
        A, B = source_matrix(P, i), source_matrix(C, i)
        gn = relative_gap(A.toarray() if A.shape[0] <= 20000 else A.data, B.toarray() if B.shape[0] <= 20000 else B.data) if A.nnz or B.nnz else 0.0
        gg = relative_gap(P[f"source{i}_gradient"], C[f"source{i}_gradient"])
        gc = abs(float(P[f"source{i}_cost"][0]) - float(C[f"source{i}_cost"][0])) / max(abs(float(P[f"source{i}_cost"][0])), 1e-300)
        note = "" if sets_equal or i != 0 else " (the pair sets differ: not on common pairs)"
        rep.item(f"{level}.{iteration} {name}", gn <= UPDATE_SUM_TOL and gg <= UPDATE_SUM_TOL,
                 f"matrix {gn:.3g}, gradient {gg:.3g}, cost {gc:.3g} relative (limit {UPDATE_SUM_TOL:g} on the matrix and the gradient){note}")
    # the step
    dP, dC = P["delta"][:6 * K].reshape(K, 6), C["delta"][:6 * K].reshape(K, 6)
    sP, sC = P["step"][:6 * K].reshape(K, 6), C["step"][:6 * K].reshape(K, 6)
    rest = slice(6 * K, None)
    rep.lines.append(f"{f'{level}.{iteration} solved step':<28} (read)   translation within {np.abs(dP[:, 3:] - dC[:, 3:]).max():.3g} m, rotation "
                     f"{np.abs(dP[:, :3] - dC[:, :3]).max():.3g} rad, bias and offset {np.abs(P['delta'][rest] - C['delta'][rest]).max(initial=0.0):.3g}; "
                     f"divisors within {np.abs(P['div'] - C['div']).max():.3g} (largest {P['div'].max():.6g} / {C['div'].max():.6g}); factor "
                     f"{float(P['factor'][0]):g} / {float(C['factor'][0]):g}")
    st_t, st_r = float(np.abs(sP[:, 3:] - sC[:, 3:]).max()), float(np.abs(sP[:, :3] - sC[:, :3]).max())
    st_o = float(np.abs(P["step"][rest] - C["step"][rest]).max(initial=0.0))
    rep.item(f"{level}.{iteration} applied step", st_t <= UPDATE_STEP_TOL_M and st_r <= UPDATE_STEP_TOL_M and float(P["factor"][0]) == float(C["factor"][0]),
             f"translation within {st_t:.3g} m, rotation {st_r:.3g} rad, bias and offset {st_o:.3g} (limit {UPDATE_STEP_TOL_M:g}); the largest applied "
             f"translation {np.abs(sP[:, 3:]).max():.4g} m")
    po, co = P["outside"], C["outside"]
    if po.size or co.size:
        rep.item(f"{level}.{iteration} outside probe", po.shape == co.shape and np.array_equal(po, co),
                 "within / outside the gate per axis: Python " + str(po.tolist()) + ", C++ " + str(co.tolist()))
    rep.lines.append(f"{f'{level}.{iteration} time':<28} (read)   Python {float(P['seconds'][0]):.1f} s, C++ {float(C['seconds'][0]):.1f} s (the update, "
                     "from the corrected trajectory to the applied step)")
    return rep


# ---------------------------------------------------------------- the whole fit (design D8, "The floor measured")

FIT_SIDEWAYS_M = 0.02
FIT_HEIGHT_M = 0.02
FIT_TURN_DEG = 0.2
FIT_ALONG_OUTSIDE_M = 0.02
COST_TERMS = ("pairs", "gyro", "accelerometer", "stations_and_ties", "other_priors", "the_starts_prior")


def result_poses(folder):
    """[(nanosecond stamp as text, rotation 3x3 as rows, position)] of a dMapper result or a Python trajectory folder
    (session_poses.mrp and its trajectory_lio_<n>.csv), in time order, world frame"""
    import trajectory_seams
    rows = []
    for name, m in trajectory_seams.chunk_poses(str(folder)):
        with open(Path(folder) / name) as f:
            f.readline()
            for line in f:
                v = line.split()
                if not v:
                    continue
                r = [[float(v[1 + 4 * i + j]) for j in range(3)] for i in range(3)]
                p = [float(v[4]), float(v[8]), float(v[12])]
                R = [[sum(m[i][k] * r[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
                P = [sum(m[i][k] * p[k] for k in range(3)) + m[i][3] for i in range(3)]
                # dMapper prints some stamps as a float a hair off the whole nanosecond (1001548909.9999998808)
                rows.append((int(round(float(v[0]))), R, P))
    rows.sort(key=lambda x: x[0])
    return rows


def turn_deg(ra, rb):
    """the angle of ra^T rb [deg]"""
    tr = sum(ra[k][i] * rb[k][i] for i in range(3) for k in range(3))
    return math.degrees(math.acos(max(-1.0, min(1.0, (tr - 1.0) / 2.0))))


def first_costs(path):
    """{term: cost before} and the total of the first update of a revisit_updates.csv (the Python fit resumed from a
    state for one update: its cost per term assembled at that state)"""
    row = rows_of(path)[0]
    got = {t: float(row[f"cost_{t}_before"]) for t in COST_TERMS}
    got["total"] = sum(got[t] for t in COST_TERMS)
    return got


def check_fit(python, cpp, limits, stretches=None, cost_cpp=None, cost_python=(), listed=10):
    """the C++ fit's final trajectory against the Python reference's from the same start (the replay's output folder, the
    Python's trajectory folder), positions split by the passage's direction per node; and the Python's cost per term at
    the C++ result against the Python runs' (each a revisit_updates.csv of a one-update resume)"""
    cpp = Path(cpp)
    rep = Report()
    pa, pc = result_poses(python), result_poses(cpp)
    if len(pa) != len(pc) or any(a[0] != c[0] for a, c in zip(pa, pc)):
        rep.item("nodes", False, f"{len(pa)} nodes in the Python, {len(pc)} in the C++, or other stamps")
        return rep
    nodes = rows_of(cpp / "passage_stations_nodes.csv")
    if len(nodes) != len(pc):
        rep.not_checked("nodes", f"passage_stations_nodes.csv has {len(nodes)} nodes, the trajectory {len(pc)}")
        return rep
    t = [float(n["t"]) for n in nodes]
    st = rows_of(stretches or cpp / "passage_stretches.csv")
    dirs = []
    for s in st:
        dx, dy = float(s["direction_x"]), float(s["direction_y"])
        h = math.hypot(dx, dy)
        dirs.append((float(s["t_first"]), float(s["t_last"]), (dx / h, dy / h)))
    lim = [r for r in rows_of(limits) if r["touches_blind_stretch"] == "1"]
    worst = dict(side=(0.0, None), up=(0.0, None), turn=(0.0, None), out=(0.0, None))
    per = {}
    missing = 0
    for k, (a, c) in enumerate(zip(pa, pc)):
        d = [c[2][i] - a[2][i] for i in range(3)]
        inside = [x for x in dirs if x[0] <= t[k] <= x[1]]
        ax = (inside or [min(dirs, key=lambda x: min(abs(t[k] - x[0]), abs(t[k] - x[1])))])[0][2]
        along = d[0] * ax[0] + d[1] * ax[1]
        side = -d[0] * ax[1] + d[1] * ax[0]
        for key, v in (("side", abs(side)), ("up", abs(d[2])), ("turn", turn_deg(a[1], c[1]))):
            if v > worst[key][0]:
                worst[key] = (v, t[k])
        if not inside:
            if abs(along) > worst["out"][0]:
                worst["out"] = (abs(along), t[k])
            continue
        row = next((r for r in lim if float(r["t0_s"]) <= t[k] < float(r["t1_s"])), None)
        if row is None:
            missing += 1
            continue
        key = row["t0_s"]
        per[key] = (max(per.get(key, (0.0, 0.0))[0], abs(along)), float(row["limit_along_m"]), float(row["t1_s"]))
    for key, name, limit, unit, f in (("side", "sideways", FIT_SIDEWAYS_M, "m", "{:.4f}"), ("up", "height", FIT_HEIGHT_M, "m", "{:.4f}"),
                                      ("turn", "turn", FIT_TURN_DEG, "deg", "{:.4f}"), ("out", "along outside the blind stretch", FIT_ALONG_OUTSIDE_M, "m", "{:.4f}")):
        v, at = worst[key]
        rep.item(name, v <= limit, f"largest {f.format(v)} {unit}" + (f" at {at:.1f} s" if at is not None else "") + f", limit {limit:g} {unit}")
    over = sorted(((v / L, a, v, L) for a, (v, L, _) in per.items() if v > L), reverse=True)
    top = sorted(((v / L, a, v, L) for a, (v, L, _) in per.items()), reverse=True)[:listed]
    rep.item("along inside, per 2 s", not over and not missing,
             f"{len(per)} stretches, {len(over)} above their limit" + (f", {missing} nodes without a limit row" if missing else "")
             + "; largest share of the limit: " + ", ".join(f"{a} s {v:.3f}/{L:.3f} m" for _, a, v, L in top))
    if cost_cpp is None:
        rep.not_checked("cost", "no --cost-cpp (the Python fit resumed for one update from the C++ state)")
        return rep
    if not cost_python:
        rep.not_checked("cost", "no --cost-python (the Python runs, each resumed the same way from its own final state)")
        return rep
    c = first_costs(cost_cpp)
    runs = [first_costs(p) for p in cost_python]
    for term in COST_TERMS + ("total",):
        vals = [r[term] for r in runs]
        limit = max(vals) + (max(vals) - min(vals))
        rep.item(f"cost {term}", c[term] <= limit, f"C++ {c[term]:.6g}, Python {min(vals):.6g} to {max(vals):.6g} ({len(vals)} runs), limit {limit:.6g}")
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
    q = sub.add_parser("pairs")
    q.add_argument("python")
    q.add_argument("replay")
    q.add_argument("--portion", type=int, default=1)
    q.add_argument("--list", type=int, default=10, help="the patches and pairs only one side has, listed per level and side at most")
    u = sub.add_parser("update")
    u.add_argument("python")
    u.add_argument("replay")
    u.add_argument("--list", type=int, default=10, help="the pairs only one side has, listed per side at most")
    w = sub.add_parser("fit")
    w.add_argument("python", help="the Python reference's trajectory folder (fit_p<n>/trajectory of the chain)")
    w.add_argument("replay", help="the replay's output folder (its trajectory, passage_stations_nodes.csv, passage_stretches.csv)")
    w.add_argument("--limits", required=True, help="floor_limits.csv: the limit along per 2 s inside the blind stretch")
    w.add_argument("--stretches", help="the stretches (default: the replay's passage_stretches.csv)")
    w.add_argument("--cost-cpp", help="revisit_updates.csv of the Python fit resumed for one update from the C++ final state")
    w.add_argument("--cost-python", nargs="*", default=[], help="revisit_updates.csv of each Python run resumed the same way from its final state")
    w.add_argument("--list", type=int, default=10, help="the stretches of 2 s listed with their share of the limit")
    w.add_argument("--allow-not-checked", action="store_true", help="exit 0 although the cost could not be checked")
    a = ap.parse_args(argv)
    if a.part == "fit":
        return check_fit(a.python, a.replay, a.limits, a.stretches, a.cost_cpp, a.cost_python, a.list).print(a.allow_not_checked)
    if a.part == "update":
        return check_update(a.python, a.replay, a.list).print()
    if a.part == "pairs":
        return check_pairs(a.python, a.replay, a.portion, a.list).print()
    if a.part == "stations":
        log = a.python_log or str(Path(a.python).with_suffix(".log"))
        return check_stations(a.python, a.replay, log, a.replay_log).print(a.allow_not_checked)
    return check_portions(a.chain, a.replay).print()


if __name__ == "__main__":
    sys.exit(main())
