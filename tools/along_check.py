"""Where each view lies along the direction the odometry holds least, for any trajectory of a recording (change
revisit-joint-fit, design D26, task 2.32; no dMapper run).

  python tools/along_check.py <loop_closure_capture.bin> <recording folder> --trajectory NAME=FOLDER [...]
         --range T0 T1 [--range ...] [--out FOLDER] [--axis X Y Z] [--set NAME=VALUE ...]

Per block of block_s seconds (the query) its returns are fixed by identity and placed with the trajectory; the
reference is every other return placed with the same trajectory that could meet the query anywhere within the search
(the query's extent widened by search_m along the axis), except the returns within exclude_s of the block (its own
scan support). The axis is the weak direction the odometry's window readings give (the capture's), averaged over the
block's weak windows only (present, not at rest, information ratio below weak_ratio, as passage_stations' blind
stretches), or one given; a block without a weak window has its axis NOT MEASURED.

The query's returns are weighted by how empty the block's own cells are where a return is slid along the axis, the
lesser of the two ways (a surface along the axis slides into itself and weighs nothing; a face across it weighs one;
the end of what the block saw weighs nothing, since unseen is not empty): its features. The block's own cells are made
of all its returns, the query of every stride-th. The curve is the weighted share of the query that lands in cells
the reference fills, for every shift within the search, less its mean over +-local_m (what matches nearly as well
after sliding is discounted); its peaks are refined with the two other translations and two rotations across the axis
profiled (a tilt or a sideways error is not forced into a shift along). Then:
- the query is split in halves by time, each measured alone: a change within the block;
- the reference is split into stretches of visit_s seconds of its time, each measured alone (without the profile
  across the axis): they must agree, so a stretch that shares the query's error cannot make a wrong answer look sure;
- the grid's origin is moved by half a cell.

Each block gets one row with exactly one status:
  no overlap                       nothing of the query, or of its features, meets the reference anywhere
  no feature                       the query holds nothing across the axis
  motion changes within the block  the halves are each resolved and differ
  several candidates               another shift fits nearly as well, or the reference's stretches disagree, or the
                                   grid moved by half a cell gives another answer (or none)
  search edge reached              the best shift lies at the end of the search
  resolved                         the correction and its interval (from the variants above, not a calibrated sigma)
An unresolved row carries its candidates and no correction; it is never counted as right. The correction is the shift
along the axis that brings the query onto the reference (positive: along the axis). Nothing names a floor, a wall, a
level or a passage direction. Agreement with the other views of this recording, not accuracy.

What it cannot say (design D27, from recording 9): a resolved correction is a disagreement between the block and its
reference, not the block's own error; on a trajectory whose visits disagree across the axis by more than the profile
(0.1 m, 1 degree: a trajectory not yet fitted in height) its resolved values are false; and where a passage repeats
it can take a repeat for the answer. A resolved zero is supported; a resolved shift away from zero needs a second
witness before anything is moved because of it.
"""
import argparse
import csv
import sys
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import loop_fine_time as ft  # noqa: E402
import revisit_fit as rf  # noqa: E402

STATUSES = ("resolved", "no overlap", "no feature", "several candidates", "search edge reached",
            "motion changes within the block")


@dataclass(frozen=True)
class Rule:
    block_s: float = 2.0
    exclude_s: float = 4.0          # the reference leaves out returns this close in time to the block
    search_m: float = 6.0           # shifts tried along the axis, either way
    margin_m: float = 0.6           # the reference's envelope across the axis, beyond the query's extent
    near_m: float = 0.8             # returns nearer than this to the sensor are the walker
    stride: int = 4                 # every stride-th cached return
    query_points: int = 15000       # the query is thinned to at most this many returns (a fixed choice)
    coarse_cell_m: float = 0.15
    coarse_step_m: float = 0.08
    fine_cell_m: float = 0.06
    fine_step_m: float = 0.02
    fine_reach_m: float = 0.12      # a candidate is refined within this
    nuisance_m: float = 0.10        # the two translations across the axis, profiled within this
    nuisance_step_m: float = 0.05
    nuisance_deg: float = 1.0       # rotations about the two axes across the axis: -this, 0, +this
    ref_min_returns: int = 2        # a cell of the reference holds at least this many returns
    slide_min_m: float = 0.3        # a return's weight: its query cells slid by these amounts
    slide_max_m: float = 1.05
    feature_min_weight: float = 0.3  # returns weighing more are refined
    feature_points: int = 3000      # at most this many of them
    min_feature: float = 40.0       # the query's total weight below this: no feature
    min_match: float = 0.2          # the best weighted share below this: no overlap
    local_m: float = 0.64           # a shift's contrast: its share less the mean share over +-this about it
    min_contrast: float = 0.02      # the best contrast below this: no feature
    candidate_share: float = 0.3    # a local peak with this share of the best contrast is a candidate
    candidate_apart_m: float = 0.4
    max_candidates: int = 3
    ambiguous_ratio: float = 0.7    # a second candidate refined to this share of the best's contrast: several
    edge_m: float = 0.16            # the best within this of the search's end: search edge reached
    split_tol_m: float = 0.3        # halves further apart: motion changes within the block
    visit_s: float = 30.0           # the reference is also measured in stretches of this length of its time
    visit_tol_m: float = 0.3        # stretches further apart: several candidates
    visit_min_returns: int = 2000   # a stretch with fewer returns in the envelope is not measured alone
    weak_ratio: float = 0.05        # the block's axis: windows with an information ratio below this (passage_stations' weak_ratio)


# ---- the block's frame ----------------------------------------------------------------------------------------------------
def frame(axis):
    """Axis a and two directions across it: b horizontal (across the axis and gravity), c = a x b."""
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    up = np.array([0.0, 0.0, 1.0])
    b = np.cross(up, a)
    if np.linalg.norm(b) < 0.2:
        b = np.cross(np.array([1.0, 0.0, 0.0]), a)
    b /= np.linalg.norm(b)
    return np.array([a, b, np.cross(a, b)])


def rot(axis_index, deg):
    c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
    i, j = [k for k in range(3) if k != axis_index]
    R = np.eye(3)
    R[i, i], R[i, j], R[j, i], R[j, j] = c, -s, s, c
    return R


class Grid:
    """Cells of size `cell` (one size, or one per axis of the block's frame) over a box, occupied where `points` put
    at least `least` returns; grown by one cell when `grow` (a tolerance of about one cell)."""

    def __init__(self, points, lo, hi, cell, least=1, grow=False, phase=0.0):
        self.cell = cell = np.broadcast_to(np.asarray(cell, float), (3,)).copy()
        self.lo = np.asarray(lo, float) - cell + phase
        self.dims = np.maximum(np.ceil((np.asarray(hi, float) - self.lo) / cell).astype(int) + 2, 1)
        k = self.index(points)
        ok = self.inside(k)
        flat = np.ravel_multi_index(tuple(k[ok].T), tuple(self.dims))
        occ = (np.bincount(flat, minlength=int(np.prod(self.dims))) >= least).reshape(tuple(self.dims))
        if grow:
            g = occ.copy()
            for ax in range(3):
                for d in (-1, 1):
                    g |= np.roll(occ, d, axis=ax)
            occ = g
        self.occ = occ

    def index(self, p):
        return np.floor((np.asarray(p, float) - self.lo) / self.cell).astype(np.int64)

    def inside(self, k):
        return np.all((k >= 0) & (k < self.dims), axis=1)

    def at(self, p):
        k = self.index(p)
        ok = self.inside(k)
        out = np.zeros(len(p), bool)
        out[ok] = self.occ[tuple(k[ok].T)]
        return out


# ---- one measurement --------------------------------------------------------------------------------------------------------
def weights(Q, rule, own=None):
    """Per query return: how empty the query's own cells are where it is slid along the axis, the lesser of the two
    ways (one minus the share of the slides that land in its cells). A surface along the axis weighs nothing, a face
    across it one; a return at the end of what the query saw (the cells go on one way) weighs nothing, since unseen is
    not empty. The cells are grown by one: thin sampling is no feature. own: the returns the query's cells are made of
    (all of the block's, denser than the thinned query; the query itself if not given)."""
    own = Q if own is None else own
    g = Grid(own, own.min(axis=0), own.max(axis=0), rule.fine_cell_m, grow=True)
    slides = np.arange(rule.slide_min_m, rule.slide_max_m + 1e-9, rule.fine_cell_m)
    ways = []
    for sign in (1.0, -1.0):
        hit = np.zeros(len(Q))
        for s in slides:
            hit += g.at(Q + [sign * s, 0.0, 0.0])
        ways.append(1.0 - hit / len(slides))
    return np.minimum(*ways)


def curve(Q, w, ref, shifts):
    tot = w.sum()
    return np.array([np.sum(w[ref.at(Q + [s, 0.0, 0.0])]) / tot for s in shifts])


def local_mean(c, step, reach):
    """The curve's mean over +-reach about every shift (its ends repeated)."""
    k = max(int(round(reach / step)), 1)
    pad = np.pad(c, k, mode="edge")
    return np.convolve(pad, np.ones(2 * k + 1) / (2 * k + 1), mode="valid")


def candidates(shifts, h, rule):
    """Local peaks of the contrast curve h with candidate_share of its best, candidate_apart_m apart, best first."""
    best = float(h.max())
    peaks = [i for i in range(len(h)) if (i == 0 or h[i] >= h[i - 1]) and (i == len(h) - 1 or h[i] > h[i + 1])]
    peaks = [i for i in peaks if h[i] >= rule.candidate_share * best]
    out = []
    for i in sorted(peaks, key=lambda i: -h[i]):
        if all(abs(shifts[i] - shifts[j]) >= rule.candidate_apart_m for j in out):
            out.append(i)
    return out[: rule.max_candidates]


def transform(F, center, nuis):
    R = rot(1, nuis["rot_b"]) @ rot(2, nuis["rot_c"])
    return (F - center) @ R.T + center + [0.0, nuis["b"], nuis["c"]]


def refine(F, wf, ref_fine, s0, center, rule):
    """The best fine shift near s0 with the two translations and two rotations across the axis profiled, and its
    contrast: the score less the mean score over +-local_m about it (same profile).
    -> (shift, contrast, score, nuisance dict)"""
    trans = np.arange(-rule.nuisance_m, rule.nuisance_m + 1e-9, rule.nuisance_step_m)
    angles = (-rule.nuisance_deg, 0.0, rule.nuisance_deg) if rule.nuisance_deg > 0 else (0.0,)
    tot = wf.sum()
    best = (-1.0, s0, dict(b=0.0, c=0.0, rot_b=0.0, rot_c=0.0))
    centre = s0
    for _ in range(6):   # the window follows a best at its end (the coarse peak is broad)
        fine = centre + np.arange(-rule.fine_reach_m, rule.fine_reach_m + 1e-9, rule.fine_step_m)
        for ab in angles:
            for ac in angles:
                for tb in trans:
                    for tc in trans:
                        nuis = dict(b=tb, c=tc, rot_b=ab, rot_c=ac)
                        H = transform(F, center, nuis)
                        for s in fine:
                            sc = np.sum(wf[ref_fine.at(H + [s, 0.0, 0.0])]) / tot
                            if sc > best[0]:
                                best = (sc, s, nuis)
        if abs(best[1] - centre) < rule.fine_reach_m - 0.5 * rule.fine_step_m:
            break
        centre = best[1]
    sc, s, nuis = best
    around = s + np.arange(-rule.local_m, rule.local_m + 1e-9, rule.coarse_step_m)
    back = curve(transform(F, center, nuis), wf, ref_fine, around).mean()
    return float(s), float(sc - back), float(sc), nuis


def measure_core(Q, R, center, rule=Rule(), phase=0.0, grids=None, own=None):
    """Q: the query's returns, R: the reference's, both in the block's frame (axis first). -> dict(status, correction,
    candidates [(shift, refined contrast)], best (the largest share), contrast (the coarse curve's best above its
    local mean), weight, nuisance). No halves or visits (measure_block adds them). grids: a dict that keeps the
    reference's cells for another query against the same reference (built on first use from that query's extent:
    give the whole query first). own: the returns the query's own cells are made of (weights)."""
    out = dict(status=None, correction=None, candidates=[], best=0.0, contrast=0.0, weight=0.0, nuisance={})
    if len(Q) == 0 or len(R) == 0:
        out["status"] = "no overlap"
        return out
    w = weights(Q, rule, own if own is not None and len(own) else None)
    out["weight"] = float(w.sum())
    if w.sum() < rule.min_feature:
        out["status"] = "no feature"
        return out
    grids = {} if grids is None else grids
    if "coarse" not in grids:
        grids["lo"] = Q.min(axis=0) - [rule.search_m, rule.margin_m, rule.margin_m]
        grids["hi"] = Q.max(axis=0) + [rule.search_m, rule.margin_m, rule.margin_m]
        # coarse along the axis only: across it a surface beside a feature must not cover the feature at every shift
        coarse = (rule.coarse_cell_m, rule.fine_cell_m, rule.fine_cell_m)
        grids["coarse"] = Grid(R, grids["lo"], grids["hi"], coarse, rule.ref_min_returns, grow=True, phase=phase)
    ref = grids["coarse"]
    shifts = np.arange(-rule.search_m, rule.search_m + 1e-9, rule.coarse_step_m)
    c = curve(Q, w, ref, shifts)
    out["best"] = float(c.max())
    if c.max() < rule.min_match:
        out["status"] = "no overlap"
        return out
    # what matches nearly as well after sliding (a surface along the axis, a broad pattern) is discounted
    h = c - local_mean(c, rule.coarse_step_m, rule.local_m)
    out["contrast"] = float(h.max())
    if h.max() < rule.min_contrast:
        out["status"] = "no feature"
        return out
    peaks = candidates(shifts, h, rule)
    keep = w >= rule.feature_min_weight
    F, wf = Q[keep], w[keep]
    if len(F) > rule.feature_points:
        pick = np.linspace(0, len(F) - 1, rule.feature_points).astype(int)
        F, wf = F[pick], wf[pick]
    if "fine" not in grids:
        grids["fine"] = Grid(R, grids["lo"], grids["hi"], rule.fine_cell_m, rule.ref_min_returns, grow=True, phase=phase)
    fine = grids["fine"]
    refined = sorted((refine(F, wf, fine, shifts[i], center, rule) for i in peaks), key=lambda r: -r[1])
    kept = []
    for r in refined:   # two coarse peaks refined onto one shift are one candidate
        if all(abs(r[0] - k[0]) >= rule.candidate_apart_m for k in kept):
            kept.append(r)
    out["candidates"] = [(round(r[0], 3), round(r[1], 3)) for r in kept]
    s, con, _, nuis = kept[0]
    out["nuisance"] = nuis
    if len(kept) > 1 and kept[1][1] >= rule.ambiguous_ratio * con:
        out["status"] = "several candidates"
        return out
    if abs(s) > rule.search_m - rule.edge_m:
        out["status"] = "search edge reached"
        return out
    out["status"] = "resolved"
    out["correction"] = s
    return out


def visits_of(t, rule):
    """The reference's stretches: its returns' times in pieces of visit_s seconds."""
    return np.floor(np.asarray(t, float) / rule.visit_s).astype(np.int64)


def measure_block(Pq, tq, Pr, tr, axis, center, rule=Rule(), Pown=None, town=None):
    """One block. Pq, tq: the query's placed returns and times; Pr, tr: every other return that may serve as reference
    (the exclusion in time and the envelope are applied here); axis: the direction measured; center: the sensor's mean
    place in the block (the rotations' pivot); Pown, town: all of the block's returns, for the query's own cells (the
    query if not given). All in world coordinates. -> the row (dict)"""
    E = frame(axis)
    o = np.asarray(center, float)
    Q = (np.asarray(Pq, float) - o) @ E.T
    tq = np.asarray(tq, float)
    own = Q if Pown is None else (np.asarray(Pown, float) - o) @ E.T
    town = tq if Pown is None else np.asarray(town, float)
    if len(Q) > rule.query_points:
        pick = np.linspace(0, len(Q) - 1, rule.query_points).astype(int)
        Q, tq = Q[pick], tq[pick]
    t0, t1 = (float(np.min(tq)), float(np.max(tq))) if len(tq) else (0.0, 0.0)
    R = (np.asarray(Pr, float) - o) @ E.T
    tr = np.asarray(tr, float)
    use = (tr < t0 - rule.exclude_s) | (tr > t1 + rule.exclude_s)
    if len(Q):
        lo = Q.min(axis=0) - [rule.search_m + rule.coarse_cell_m, rule.margin_m, rule.margin_m]
        hi = Q.max(axis=0) + [rule.search_m + rule.coarse_cell_m, rule.margin_m, rule.margin_m]
        use &= np.all((R >= lo) & (R <= hi), axis=1)
    R, tr = R[use], tr[use]
    grids = {}
    row = measure_core(Q, R, np.zeros(3), rule, grids=grids, own=own)
    row.update(n_query=len(Q), n_reference=len(R), halves=[], visits=[], phase=None, interval=None)
    if row["status"] in ("no overlap", "no feature"):
        row["correction"] = None
        return row
    # the halves of the block
    if len(Q):
        mid = 0.5 * (t0 + t1)
        for part, own_part in ((tq < mid, town < mid), (tq >= mid, town >= mid)):
            h = measure_core(Q[part], R, np.zeros(3), rule, grids=grids, own=own[own_part])
            row["halves"].append((h["status"], h["correction"]))
    # the reference's stretches, each alone (the profile across the axis left out: the full answer has it)
    lab = visits_of(tr, rule)
    plain = replace(rule, nuisance_m=0.0, nuisance_deg=0.0)
    for v in np.unique(lab):
        m = lab == v
        if m.sum() < rule.visit_min_returns:
            continue
        h = measure_core(Q, R[m], np.zeros(3), plain, own=own)
        row["visits"].append((round(float(tr[m].min()), 2), round(float(tr[m].max()), 2), h["status"], h["correction"]))
    # the grid's origin moved by half a cell
    ph = measure_core(Q, R, np.zeros(3), rule, phase=0.5 * rule.fine_cell_m, own=own)
    row["phase"] = (ph["status"], ph["correction"])
    halves = [c for s, c in row["halves"] if s == "resolved"]
    if len(halves) == 2 and abs(halves[0] - halves[1]) > rule.split_tol_m:
        row["status"], row["correction"] = "motion changes within the block", None
        return row
    seen = [c for _, _, s, c in row["visits"] if s == "resolved"]
    if row["status"] == "resolved" and seen and (max(seen) - min(seen) > rule.visit_tol_m
                                                 or any(abs(c - row["correction"]) > rule.visit_tol_m for c in seen)):
        row["status"], row["correction"] = "several candidates", None
        row["candidates"] = sorted({(round(c, 3), None) for c in seen}, key=lambda x: x[0])
        return row
    if row["status"] != "resolved":
        row["correction"] = None
        return row
    # the grid moved by half a cell must give the same answer: an answer that depends on the grid is not resolved
    if ph["status"] != "resolved" or abs(ph["correction"] - row["correction"]) > rule.visit_tol_m:
        alt = [(round(c, 3), None) for c in ([ph["correction"]] if ph["status"] == "resolved" else [])]
        row["candidates"] = [(round(row["correction"], 3), None)] + alt + [x for x in ph["candidates"] if ph["status"] != "resolved"]
        row["status"], row["correction"] = "several candidates", None
        return row
    est = [row["correction"]] + seen + [ph["correction"]]
    row["interval"] = (min(est) - rule.fine_step_m, max(est) + rule.fine_step_m)
    return row


# ---- a recording ------------------------------------------------------------------------------------------------------------
def load_returns(track, recording, rule=Rule(), span=None, stride=None):
    """Every stride-th cached return beyond near_m (of the windows that overlap span, and inside it, if given): (node,
    xyz in the node's frame, t). The same returns for every trajectory, so a block's returns are fixed by identity."""
    cache = Path(recording) / "cache"
    stride = rule.stride if stride is None else stride
    start = track.t[track.first[:-1]]
    end = np.r_[start[1:], track.t[-1]]
    node, xyz, tt = [], [], []
    for w in range(len(track.first) - 1):
        if span is not None and not (end[w] > span[0] and start[w] < span[1]):
            continue
        r = np.fromfile(cache / f"intermediate_points_{w}.cache", ft.CACHE_POINT)[::stride]
        ok = (r["node"] >= 0) & (r["node"] < track.first[w + 1] - track.first[w])
        if span is not None:
            ok &= (r["t"] >= span[0]) & (r["t"] < span[1])
        x = r["xyz"][ok].astype(float)
        ok2 = np.linalg.norm(x, axis=1) > rule.near_m
        node.append(track.first[w] + r["node"][ok][ok2].astype(np.int64))
        xyz.append(x[ok2])
        tt.append(r["t"][ok][ok2].astype(float))
    return np.concatenate(node), np.concatenate(xyz), np.concatenate(tt)


def block_axis(track, t0, t1, sign_ref, rule=Rule()):
    """The weak axis of the odometry's readings over the weak windows that overlap the block (present, not at rest,
    information ratio below rule.weak_ratio: the filter of passage_stations' blind stretches), signs aligned; None when
    the capture has no readings or the block no weak window (its axis not measured). A well-held or resting window's
    weak axis is arbitrary and is not averaged in (R16)."""
    rd = track.cap.readings if track.cap is not None else None
    if rd is None:
        return None
    start = track.t[track.first[:-1]]
    end = np.r_[start[1:], track.t[-1]]
    weak = rd["present"] & ~rd["rest"] & (np.nan_to_num(rd["ratio"], nan=1.0) < rule.weak_ratio)
    ws = [w for w in range(len(start)) if end[w] > t0 and start[w] < t1 and weak[w] and np.all(np.isfinite(rd["weak"][w]))]
    if not ws:
        return None
    v = np.array([rd["weak"][w] for w in ws], float)
    v *= np.sign(v @ v[0])[:, None] + (v @ v[0] == 0)[:, None]
    a = v.sum(axis=0)
    a /= np.linalg.norm(a)
    return a * (1.0 if a @ sign_ref >= 0 else -1.0)


def fmt_row(name, t0, t1, r):
    corr = "" if r["correction"] is None else f"{r['correction']:+.2f}"
    iv = "" if r["interval"] is None else f"{r['interval'][0]:+.2f} .. {r['interval'][1]:+.2f}"
    cand = " ".join(f"{s:+.2f}" + ("" if sc is None else f"({sc:.2f})") for s, sc in r["candidates"])
    halves = " ".join("-" if c is None else f"{c:+.2f}" for _, c in r["halves"])
    visits = " ".join(f"{a:.0f}-{b:.0f}s:" + ("-" if c is None else f"{c:+.2f}") for a, b, _, c in r["visits"])
    return (f"{name:>12s} {t0:6.1f}-{t1:6.1f} s  {r['status']:<32s} {corr:>6s}  [{iv:^15s}]  cand {cand:<28s} "
            f"halves {halves:<12s} visits {visits}  (q {r['n_query']}, w {r['weight']:.0f}, ref {r['n_reference']})")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("capture")
    ap.add_argument("recording")
    ap.add_argument("--trajectory", action="append", required=True, metavar="NAME=FOLDER")
    ap.add_argument("--range", type=float, nargs=2, action="append", required=True, metavar=("T0", "T1"))
    ap.add_argument("--axis", type=float, nargs=3)
    ap.add_argument("--out")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE")
    a = ap.parse_args(argv)
    base = Rule()
    rule = replace(base, **{k: type(getattr(base, k))(float(v)) for k, v in (x.split("=") for x in a.set)})
    tracks = [(n, rf.load_track(a.capture, f)) for n, f in (x.split("=", 1) for x in a.trajectory)]
    node, xyz, t = load_returns(tracks[0][1], a.recording, rule)
    print(f"{len(t)} returns (every {rule.stride}th, beyond {rule.near_m} m); rule: "
          + ", ".join(f"{k}={getattr(rule, k)}" for k in rule.__dataclass_fields__))
    blocks = [(b, min(b + rule.block_s, t1)) for t0, t1 in a.range for b in np.arange(t0, t1 - 1e-9, rule.block_s)]
    # all of each block's returns, for the query's own cells (the weights); the query itself is the strided returns
    own = {b: load_returns(tracks[0][1], a.recording, rule, span=b, stride=1) for b in blocks}
    rows = []
    for name, tr in tracks:
        X, S = rf.place(tr.pose, node, xyz)
        sign_ref = rf.extent_axis(tr, [(float(tr.t[0]), float(tr.t[-1]))])
        for b0, b1 in blocks:
            q = (t >= b0) & (t < b1)
            axis = np.asarray(a.axis, float) if a.axis else block_axis(tr, b0, b1, sign_ref, rule)
            if axis is None:
                why = ("no readings in the capture: give --axis" if tr.cap is None or tr.cap.readings is None else
                       f"no weak window in the block (information ratio below {rule.weak_ratio:g}): give --axis")
                print(f"{name:>12s} {b0:6.1f}-{b1:6.1f} s  axis NOT MEASURED ({why})")
                continue
            on, ox, ot = own[(b0, b1)]
            r = measure_block(X[q], t[q], X[~q], t[~q], axis, S[q].mean(axis=0) if q.any() else X.mean(axis=0), rule,
                              rf.place(tr.pose, on, ox)[0], ot)
            print(fmt_row(name, b0, b1, r), flush=True)
            rows.append((name, b0, b1, axis, r))
    if a.out:
        out = Path(a.out)
        out.mkdir(parents=True, exist_ok=True)
        with open(out / "along_check.csv", "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["trajectory", "t0", "t1", "axis_x", "axis_y", "axis_z", "status", "correction", "lo", "hi",
                        "candidates", "halves", "visits", "phase", "best", "contrast", "weight", "n_query", "n_reference"])
            for name, b0, b1, axis, r in rows:
                w.writerow([name, f"{b0:.2f}", f"{b1:.2f}", *[f"{v:+.4f}" for v in axis], r["status"],
                            "" if r["correction"] is None else f"{r['correction']:+.3f}",
                            "" if r["interval"] is None else f"{r['interval'][0]:+.3f}",
                            "" if r["interval"] is None else f"{r['interval'][1]:+.3f}",
                            " ".join(f"{s:+.3f}" for s, _ in r["candidates"]),
                            " ".join("" if c is None else f"{c:+.3f}" for _, c in r["halves"]),
                            " ".join(f"{p:.1f}-{q2:.1f}:{'' if c is None else f'{c:+.3f}'}" for p, q2, _, c in r["visits"]),
                            "" if r["phase"] is None or r["phase"][1] is None else f"{r['phase'][1]:+.3f}",
                            f"{r['best']:.3f}", f"{r['contrast']:.3f}", f"{r['weight']:.1f}", r["n_query"], r["n_reference"]])
        print(f"written: {out / 'along_check.csv'}")


if __name__ == "__main__":
    main()
