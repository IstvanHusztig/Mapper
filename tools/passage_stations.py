"""Passage stations, prototype (change passage-stations-and-standing-hold, design D7; no dMapper run).

  python tools/passage_stations.py <loop_closure_capture.bin> <recording folder> [--out FOLDER]
         [--leave-out T0 T1] [--stretch N] [--trajectory] [--start FOLDER]

From a run's loop closure capture (windows as the odometry left them, their readings) and the recording's cache (the
windows' points): the blind stretches (D2), the faces across each stretch's direction from the points and the nodes'
ROTATIONS only (D3), the ties between times that see the same faces, with every competing shift (D4), and the
placement of the stretch along its direction (D5). Prints each step; --out writes faces.csv, ties.csv, placement.csv
(per stretch), stretches.csv (one row per stretch: its number, first and last time, the direction the placement
applied at full precision, its weak windows, its placement file; the header only when there is no stretch; with
--stretch N the rows of that stretch only) and, with --trajectory, a trajectory folder with the nodes moved along the
direction (for cloud_from_trajectory.py).
--leave-out drops every tie that touches a time in [T0, T1] and reports where the placement puts that time.

Positions of the run enter in two places only, both said in the output: the increments of windows that are not weak
(held by the scans), and the gauge (the stretch starts where the odometry had it).
--start FOLDER (change passage-fit-stage, design D2): the nodes' poses are those of a trajectory folder (one row per node,
read as `revisit_fit.py --trajectory` reads it, `load_track`) instead of the capture's: the rays are turned with its
rotations, the increments and the gauge are its positions, and --trajectory moves its nodes. The windows, their readings
and the points stay the capture's and the recording's. Without it every output is the one before the option.
"""
import argparse
import csv
import sys
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import gait  # noqa: E402
import loop_fine_time as ft  # noqa: E402
import loop_graph as lg  # noqa: E402


@dataclass(frozen=True)
class Rule:
    # D2 blind stretches
    weak_ratio: float = 0.05          # the readings rule's limit
    axis_tolerance_deg: float = 20.0
    join_gap_s: float = 10.0          # windows that are not weak inside a stretch (a look along the passage, a door)
    min_stretch_s: float = 5.0        # of weak windows
    min_weak_share: float = 0.5       # of the stretch's windows
    margin_s: float = 5.0
    # D3 faces
    normal_cos: float = 0.8660254     # a face's normal within 30 degrees of the direction
    near_slice_s: float = 0.1
    near_max_m: float = 8.0
    near_voxel_m: float = 0.05
    min_face_m: float = 1.2           # nearer than this is the carrier
    min_patches: int = 12
    far_slice_s: float = 0.5
    far_min_m: float = 6.0
    min_rays: int = 8
    contrast: float = 3.0             # a far face's bin against the bins 0.5-1.5 m on either side
    bin_m: float = 0.1
    half_m: float = 0.15
    min_extent_m: float = 0.3
    # D4 ties
    epoch_s: float = 0.5
    match_m: float = 0.10
    group_gap_s: float = 1.0          # epochs this close are one view (a group), linked by continuity
    min_faces: int = 2                # faces that must agree between two groups
    apart_m: float = 0.3              # a competing shift differs by more than this
    blocking: float = 0.6             # a face this share of the passage's width and height may hide what is behind it
    # D26 (revisit-joint-fit): it hides only in the sightline. Its own returns' places in its plane (lateral, height
    # about the sensor; cells of sight_cell_m, grown by one cell for the sensors' lateral scatter), less the cells rays
    # were seen passing, must hold this share of the seen face's sightlines where they cross its plane
    sight_cell_m: float = 0.15
    sight_share: float = 0.5
    bridge_report_s: float = 3.0      # a placement this long between two stations is reported as bridged
    walker_mps: float = 2.5
    # D9 (after task 2.13): a join is not made when the placement with the joins made so far puts its shift more than
    # this many sigma away; it is reported as a candidate (a veto can lose a join, never make one)
    place_veto_sigma: float = 5.0
    # round 2: what the rays down the middle of the passage say about a face
    middle_share: float = 0.3         # the middle: this share of the passage's width and height either side of the sensor
    middle_slope: float = 0.05        # ... widened by this per metre of distance (the direction's and the heading's error)
    closed_cover: float = 0.6         # a closed wall covers this share of the middle with its own returns
    min_stop: int = 20                # rays that end at a face, to call it closing or seen through
    stop_share: float = 0.9           # of the middle rays that reach a face, this share ends at it: it stops them
    through_share: float = 0.5        # this share goes on beyond it: it is seen through
    end_beyond_share: float = 0.05    # a far end: the furthest face of its side, at most this share of its middle rays beyond
    group_sigma_m: float = 0.03       # a tie inside a group
    tie_sigma_m: float = 0.05         # a tie between groups, at least
    # D5 placement
    grid_s: float = 0.1
    rest_sigma_m: float = 0.002       # per grid step
    held_sigma_m: float = 0.02
    standing_sigma_m: float = 0.03
    walk_acc_mps2: float = 1.0
    open_speed_relative_sigma: float = 0.2


PATCH = replace(ft.Rule(), across=0.8660254, neighbour_reach_m=0.3)


# ---- D2 ------------------------------------------------------------------------------------------------------------------
def horizontal(v):
    h = np.array([v[0], v[1], 0.0])
    return h / np.linalg.norm(h)


def blind_stretches(rd, start, end, rule=Rule()):
    """[dict(first, last, direction)]: windows first..last, weak ones with axes within the tolerance of the running mean,
    joined over windows that are not weak for at most join_gap_s; at least min_stretch_s long."""
    W = rd["W"]
    ok = rd["present"] & ~rd["rest"] & np.isfinite(rd["ratio"]) & np.isfinite(rd["weak"]).all(axis=1)
    weak = ok & (np.nan_to_num(rd["ratio"], nan=1.0) < rule.weak_ratio)
    cos_tol = np.cos(np.radians(rule.axis_tolerance_deg))
    out, k = [], 0
    while k < W:
        if not weak[k]:
            k += 1
            continue
        first = last = k
        total = np.array(rd["weak"][k], float)
        j = k + 1
        while j < W:
            if weak[j]:
                a = np.array(rd["weak"][j], float)
                mean = total / np.linalg.norm(total)
                if abs(a @ mean) < cos_tol:
                    break
                total += a * np.sign(a @ mean)
                last = j
            elif start[j] - end[last] > rule.join_gap_s:
                break
            j += 1
        n_weak = int(weak[first:last + 1].sum())
        weak_s = float(np.sum((end - start)[first:last + 1][weak[first:last + 1]]))
        if weak_s >= rule.min_stretch_s and n_weak >= rule.min_weak_share * (last - first + 1):
            out.append(dict(first=first, last=last, direction=horizontal(total), weak=n_weak))
        k = last + 1
    return out


# ---- D3 ------------------------------------------------------------------------------------------------------------------
def _peaks(s, lat, up, min_count, rule, contrast_from=None):
    """Faces among signed distances s (>= 0, one side): local maxima of the 0.3 m sum of the 0.1 m bins. contrast_from: all
    distances of that side (the background); None: no contrast test (patches are already across the direction)."""
    out = []
    if len(s) < min_count:
        return out
    full = s if contrast_from is None else contrast_from
    nb = int(np.floor(max(full.max(), s.max()) / rule.bin_m)) + 22
    counts = np.bincount(np.floor(s / rule.bin_m).astype(int), minlength=nb).astype(float)
    back = counts if contrast_from is None else np.bincount(np.floor(full / rule.bin_m).astype(int), minlength=nb).astype(float)
    smooth = np.convolve(counts, np.ones(3), mode="same")
    peaks = [j for j in range(1, nb - 1) if smooth[j] >= min_count and smooth[j] >= smooth[j - 1] and smooth[j] > smooth[j + 1]]
    for j in sorted(peaks, key=lambda j: -smooth[j]):
        c = (j + 0.5) * rule.bin_m
        if contrast_from is not None:
            side = np.r_[back[max(0, j - 15):max(0, j - 5)], back[j + 6:j + 16]]
            if smooth[j] < rule.contrast * max(side.mean() * 3 if len(side) else 0.0, 1.0):
                continue
        sel = np.abs(s - c) <= rule.half_m
        if sel.sum() < min_count:
            continue
        ea = np.percentile(lat[sel], 90) - np.percentile(lat[sel], 10)
        eu = np.percentile(up[sel], 90) - np.percentile(up[sel], 10)
        if ea < rule.min_extent_m or eu < rule.min_extent_m:
            continue
        med = float(np.median(s[sel]))
        if any(abs(o["s"] - med) < 2 * rule.half_m for o in out):
            continue
        out.append(dict(s=med, mad=float(np.median(np.abs(s[sel] - med))), n=int(sel.sum()), across=float(ea), vertical=float(eu),
                        sel=sel))
    return out


def _thin(q, most=300):
    return q if len(q) <= most else q[:: int(np.ceil(len(q) / most))]


def outline(hit, x, d, side, c, rule):
    """What a face at distance c on `side` looks like from the sensor, in the plane across d (lateral, height; sensor at
    0, 0): `hit`, the places of its own returns, and `through`, where the rays that end more than apart_m beyond it
    crossed its plane. -> (hit (n, 2), through (m, 2))"""
    lat = np.array([-d[1], d[0], 0.0])
    a = side * (x @ d)
    far = a > c + rule.apart_m
    k = (c / a[far])[:, None]
    q = x[far] * k
    return (_thin(np.column_stack([hit @ lat, hit[:, 2]]).astype(np.float32)),
            _thin(np.column_stack([q @ lat, q[:, 2]]).astype(np.float32)))


def middle_stats(x, d, side, c, hit, section, rule):
    """The rays down the middle of the passage (the sensor's line, middle_share of the section either side, widened with
    distance) on `side`: how many end at the face at distance c (within apart_m), how many crossed its plane in the
    middle and went beyond it, and the share
    of the middle's cells at the face that its own returns `hit` cover (0.1 m cells, larger beyond 5 m)."""
    if section is None:
        return 0, 0, 0.0
    lat = np.array([-d[1], d[0], 0.0])
    a = side * (x @ d)
    hw = rule.middle_share * section[0] + rule.middle_slope * c
    hh = rule.middle_share * section[1] + rule.middle_slope * c
    box = (np.abs(x @ lat) < hw) & (np.abs(x[:, 2]) < hh)
    stop = int(np.sum(box & (np.abs(a - c) <= rule.apart_m)))
    # a ray that ends beyond the face went through its plane: count it where it crossed (round 3; a ray ending far off
    # to the side may have crossed the plane in the middle)
    far = a > c + rule.apart_m
    q = x[far] * (c / a[far])[:, None]
    beyond = int(np.sum((np.abs(q @ lat) < hw) & (np.abs(q[:, 2]) < hh)))
    cell = rule.bin_m * max(1.0, c / 5.0)
    hx, hz = hit @ lat, hit[:, 2]
    m = (np.abs(hx) < hw) & (np.abs(hz) < hh)
    covered = {(int((u + hw) / cell), int((w + hh) / cell)) for u, w in zip(hx[m], hz[m])}
    total = max(1, int(np.ceil(2 * hw / cell)) * int(np.ceil(2 * hh / cell)))
    return stop, beyond, len(covered) / total


def near_faces(x, d, rule=Rule(), section=None):
    """Faces within near_max_m of one slice of rotated rays x: local planes (5 cm voxels, neighbours) whose normal lies
    within 30 degrees of d, gathered by their distance along d. -> [dict(d signed, n, across, vertical, kind)]"""
    lat = np.array([-d[1], d[0], 0.0])
    every = x
    x = x[np.linalg.norm(x, axis=1) <= rule.near_max_m]
    if len(x) < 4 * rule.min_patches:
        return []
    idx, _ = ft.patches(x, d, rule.near_voxel_m, PATCH)
    if len(idx) < rule.min_patches:
        return []
    p = x[idx]
    a = p @ d
    out = []
    for side in (1.0, -1.0):
        m = side * a >= rule.min_face_m
        for f in _peaks(side * a[m], p[m] @ lat, p[m][:, 2], rule.min_patches, rule):
            q = p[m][f["sel"]]
            hit, through = outline(q, every, d, side, f["s"], rule)
            stop, beyond, cover = middle_stats(every, d, side, f["s"], q, section, rule)
            out.append(dict(d=side * f["s"], mad=f["mad"], n=f["n"], across=f["across"], vertical=f["vertical"], kind="near",
                            hit=hit, through=through, stop=stop, beyond=beyond, cover=cover))
    return out


def far_faces(x, d, rule=Rule(), section=None):
    """Faces beyond far_min_m of one slice: a bin of rays that stands out of the bins on either side (all rays of that
    side are the background, none cut off), whose rays lie on a plane with its normal within 30 degrees of d."""
    lat = np.array([-d[1], d[0], 0.0])
    a = x @ d
    out = []
    for side in (1.0, -1.0):
        m = side * a > 0.0
        s_all = side * a[m]
        far = s_all >= rule.far_min_m
        xs = x[m][far]
        for f in _peaks(s_all[far], xs @ lat, xs[:, 2], rule.min_rays, rule, contrast_from=s_all):
            q = xs[f["sel"]]
            q = q - q.mean(axis=0)
            vals, vecs = np.linalg.eigh(q.T @ q)
            if abs(vecs[:, 0] @ d) < rule.normal_cos:
                continue
            hit, through = outline(xs[f["sel"]], x, d, side, f["s"], rule)
            stop, beyond, cover = middle_stats(x, d, side, f["s"], xs[f["sel"]], section, rule)
            out.append(dict(d=side * f["s"], mad=f["mad"], n=f["n"], across=f["across"], vertical=f["vertical"], kind="far",
                            normal=vecs[:, 0] * np.sign(vecs[:, 0] @ d), hit=hit, through=through, stop=stop, beyond=beyond,
                            cover=cover))
    return out


def find_faces(points, times, d, rule=Rule(), section=None):
    """All face observations of rotated rays `points` at `times`: near slices and far slices. -> [dict(t, d, ...)]"""
    out = []
    for length, finder in ((rule.near_slice_s, near_faces), (rule.far_slice_s, far_faces)):
        key = np.floor(times / length).astype(np.int64)
        order = np.argsort(key, kind="stable")
        bounds = np.flatnonzero(np.diff(key[order])) + 1
        for chunk in np.split(order, bounds):
            if len(chunk) < rule.min_rays:
                continue
            for f in finder(points[chunk], d, rule, section):
                f["t"] = (key[chunk[0]] + 0.5) * length
                out.append(f)
    out.sort(key=lambda f: (f["t"], f["d"]))
    return out


# ---- D4 ------------------------------------------------------------------------------------------------------------------
def epochs_of(faces, rule=Rule()):
    """Per epoch of epoch_s: the faces in view at its middle. Observations of one face are linked through the epoch (its
    distance may change by what a walker moves); a linked face with observations over 0.2 s or more is read off a line at
    the epoch's middle, another at its median. A near face seen in one slice only is dropped."""
    out = []
    by = {}
    for f in faces:
        by.setdefault(int(np.floor(f["t"] / rule.epoch_s)), []).append(f)
    for e in sorted(by):
        mid = (e + 0.5) * rule.epoch_s
        tracks = []
        for f in sorted(by[e], key=lambda f: f["t"]):
            for tr in tracks:
                last = tr[-1]
                if abs(f["d"] - last["d"]) <= rule.walker_mps * abs(f["t"] - last["t"]) + 0.12 and np.sign(f["d"]) == np.sign(last["d"]):
                    tr.append(f)
                    break
            else:
                tracks.append([f])
        fs = []
        for tr in tracks:
            tt = np.array([f["t"] for f in tr])
            dd = np.array([f["d"] for f in tr])
            far = any(f["kind"] == "far" for f in tr)
            if not far and len(tr) < 2:
                continue
            if np.ptp(tt) >= 0.2:
                slope, icpt = np.polyfit(tt - mid, dd, 1)
                dist, speed = float(icpt), float(-slope)
            else:
                dist, speed = float(np.median(dd)), float("nan")
            if any(abs(dist - g["d"]) < rule.match_m for g in fs):
                continue
            fs.append(dict(d=dist, speed=speed, n=int(sum(f["n"] for f in tr)), obs=len(tr), far=far,
                           across=max(f["across"] for f in tr), vertical=max(f["vertical"] for f in tr),
                           hit=np.concatenate([f["hit"] for f in tr]) if "hit" in tr[0] else np.zeros((0, 2), np.float32),
                           through=np.concatenate([f["through"] for f in tr]) if "through" in tr[0] else np.zeros((0, 2), np.float32),
                           stop=sum(f.get("stop", 0) for f in tr), beyond=sum(f.get("beyond", 0) for f in tr),
                           cover=max(f.get("cover", 0.0) for f in tr), side=int(-np.sign(dist))))
        if fs:
            out.append(dict(t=mid, faces=sorted(fs, key=lambda g: g["d"])))
    return out


def match(da, db, shift, tol):
    """Faces of A (distances da) against faces of B (db) if the sensor moved by `shift` from A to B along the direction:
    a face at da lies at da - shift from B. One to one, nearest first. -> [(i, j, residual)]"""
    pairs = sorted(((abs(da[i] - shift - db[j]), i, j) for i in range(len(da)) for j in range(len(db))), key=lambda p: p[0])
    used_a, used_b, out = set(), set(), []
    for r, i, j in pairs:
        if r > tol:
            break
        if i in used_a or j in used_b:
            continue
        used_a.add(i)
        used_b.add(j)
        out.append((i, j, da[i] - shift - db[j]))
    return out


def tie(a, b, rule=Rule(), min_faces=None, reach=None):
    """The shift between two epochs and what competes with it (used inside a group, where continuity bounds the shift).
    -> dict(shift, faces, rms, runner_shift, runner_faces, accepted) or None"""
    min_faces = rule.min_faces if min_faces is None else min_faces
    da = np.array([f["d"] for f in a["faces"]])
    db = np.array([f["d"] for f in b["faces"]])
    reach = rule.walker_mps * abs(b["t"] - a["t"]) + 0.5 if reach is None else reach
    scored = []
    # the candidate shifts on a 1 cm grid (the method, not a printed value: each is scored on the faces' full values)
    for s0 in sorted({round(float(x - y), 2) for x in da for y in db if abs(x - y) <= reach}):
        m = match(da, db, s0, rule.match_m)
        if not m:
            continue
        s2 = s0 + float(np.mean([r for _, _, r in m]))  # the shift that centres its matches
        m = match(da, db, s2, rule.match_m)
        if m:
            scored.append((len(m), -float(np.sqrt(np.mean([r * r for _, _, r in m]))), s2, m))
    if not scored:
        return None
    scored.sort(key=lambda x: (-x[0], -x[1]))
    n, neg_rms, shift, pairs = scored[0]
    runner = next((x for x in scored[1:] if abs(x[2] - shift) > rule.apart_m), None)
    return dict(ta=a["t"], tb=b["t"], shift=shift, faces=n, rms=-neg_rms, runner_shift=None if runner is None else runner[2],
                runner_faces=0 if runner is None else runner[0], accepted=n >= min_faces and (runner is None or runner[0] < n),
                pairs=[(i, j) for i, j, _ in pairs])


def continuous(a, b, t, rule=Rule()):
    """Two epochs that follow one another show the same view: two or more faces agree; or one far face does (far faces are
    few); or one near face does and the shift is what its own approach speed in both epochs says (within 0.15 m)."""
    if t is None or not t["accepted"]:
        return False
    if any(not same_face_possible(a["faces"][i], b["faces"][j], rule) for i, j in t["pairs"]):
        return False  # round 3: the middle's rays stop at one and pass through the other
    if t["faces"] >= 2:
        return True
    i, j = t["pairs"][0]
    fa, fb = a["faces"][i], b["faces"][j]
    if fa["far"] and fb["far"]:
        return True
    if not (np.isfinite(fa["speed"]) and np.isfinite(fb["speed"])):
        return False
    return abs(t["shift"] - 0.5 * (fa["speed"] + fb["speed"]) * (b["t"] - a["t"])) <= 0.15


def groups_of(epochs, section, rule=Rule()):
    """Epochs that follow one another within group_gap_s and are tied by the faces they keep in view (one face is
    enough: continuity bounds the shift) form a group: one view of the passage. -> [dict(epochs, offsets (each epoch's
    sensor place in the group's frame), faces, t)]; a group face: dict(p, blocking, seen (sensor places), n)."""
    groups = []
    for e in epochs:
        g = groups[-1] if groups else None
        t = tie(g["epochs"][-1], e, rule, min_faces=1) if g is not None and e["t"] - g["epochs"][-1]["t"] <= rule.group_gap_s else None
        if g is not None and continuous(g["epochs"][-1], e, t, rule):
            g["epochs"].append(e)
            g["offsets"].append(g["offsets"][-1] + t["shift"])
        else:
            groups.append(dict(epochs=[e], offsets=[0.0]))
    for g in groups:
        raw = sorted(((off + f["d"], off, f) for e, off in zip(g["epochs"], g["offsets"]) for f in e["faces"]), key=lambda r: r[0])
        faces = []
        for pos, off, f in raw:
            if faces and pos - faces[-1]["ps"][-1] <= rule.match_m:
                faces[-1]["ps"].append(pos)
                faces[-1]["seen"].append(off)
                faces[-1]["fs"].append(f)
            else:
                faces.append(dict(ps=[pos], seen=[off], fs=[f]))
        need = 2 if len(g["epochs"]) >= 3 else 1
        g["faces"] = [dict(p=float(np.median(c["ps"])), seen=list(c["seen"]), n=len(c["ps"]),
                           blocking=bool(max(f["across"] for f in c["fs"]) >= rule.blocking * section[0]
                                         and max(f["vertical"] for f in c["fs"]) >= rule.blocking * section[1]),
                           stop=sum(f.get("stop", 0) for f in c["fs"]), beyond=sum(f.get("beyond", 0) for f in c["fs"]),
                           cover=max(f.get("cover", 0.0) for f in c["fs"]), far=any(f.get("far", False) for f in c["fs"]),
                           **outlines(c["fs"]))
                      for c in faces if len(c["ps"]) >= need]
        # a face hides what is behind it only if nothing was seen beyond it from here (a door frame has a wall's outline)
        for f in g["faces"]:
            ahead = f["p"] > max(f["seen"])
            beyond = [h for h in g["faces"] if (h["p"] > f["p"] + rule.apart_m if ahead else h["p"] < f["p"] - rule.apart_m)]
            f["blocking"] = f["blocking"] and not beyond
        face_flags(g["faces"], rule)
        g["t"] = (g["epochs"][0]["t"], g["epochs"][-1]["t"])
    return [g for g in groups if g["faces"]]


def outlines(fs, most=600):
    """The outlines of the observations of one face, together (lateral, height about each observing sensor): {} if any
    observation has none (then the face hides by its place alone, as before D26)."""
    if not fs or any("hit" not in f for f in fs):
        return {}
    return dict(hit=_thin(np.concatenate([f["hit"] for f in fs]), most),
                through=_thin(np.concatenate([f["through"] for f in fs]), most))


def _cells(q, c):
    k = np.floor(np.asarray(q, float) / c).astype(np.int64)
    return k[:, 0] * 100003 + k[:, 1]


def filled_cells(f, rule=Rule()):
    """The cells of a face's plane its own returns fill (grown by one cell), less the cells rays were seen passing.
    Kept on the face; dropped when its outline changes."""
    if "filled" not in f:
        c = rule.sight_cell_m
        k = np.floor(np.asarray(f["hit"], float) / c).astype(np.int64)
        grown = np.concatenate([(k[:, 0] + i) * 100003 + (k[:, 1] + j) for i in (-1, 0, 1) for j in (-1, 0, 1)])
        f["filled"] = np.setdiff1d(np.unique(grown), _cells(f["through"], c)) if len(f["through"]) else np.unique(grown)
    return f["filled"]


def sight_share_of(f, g, df, dg, rule=Rule()):
    """The share of face g's sightlines (its own returns, lateral and height about the sensor, scaled to f's plane)
    that fall into face f's filled cells, and the number of outline samples it is taken on (outlines are thinned:
    samples, not rays). -> (share, samples), or (None, 0) when an outline is missing"""
    if f.get("hit") is None or g.get("hit") is None or len(f["hit"]) == 0 or len(g["hit"]) == 0 or dg <= 0:
        return None, 0
    q = np.asarray(g["hit"], float) * (df / dg)
    inside = np.isin(_cells(q, rule.sight_cell_m), filled_cells(f, rule))
    return float(inside.mean()), int(len(q))


def in_sightline(f, g, df, dg, rule=Rule()):
    """Does face f, df from a sensor, stand in that sensor's sightlines to face g, dg from it? None: an outline is
    missing."""
    share, _ = sight_share_of(f, g, df, dg, rule)
    return None if share is None else bool(share >= rule.sight_share)


def face_flags(faces, rule=Rule()):
    """side, end and closes of each face of one view or one map, from its statistics (round 3: recomputed after every
    merge, never carried over). A far end: the furthest face of its side, middle rays end at it (the line of sight was
    open up to it) and almost none cross it."""
    for f in faces:
        f["side"] = int(np.sign(np.mean(f["seen"]) - f["p"]))
    for f in faces:
        further = [h for h in faces if h["side"] == f["side"] and -f["side"] * (h["p"] - f["p"]) > rule.apart_m]
        total = f.get("stop", 0) + f.get("beyond", 0)
        f["end"] = bool(f.get("far", False) and not further and f.get("stop", 0) >= rule.min_stop
                        and f.get("beyond", 0) <= rule.end_beyond_share * total)
        f["closes"] = closes(f, rule) or f["end"]
    return faces


def stops(f, rule=Rule()):
    """The rays down the middle that reach the face end at it."""
    return f.get("stop", 0) >= rule.min_stop and f["stop"] >= rule.stop_share * (f["stop"] + f.get("beyond", 0))


def seen_through(f, rule=Rule()):
    return f.get("beyond", 0) >= rule.min_stop and f["beyond"] >= rule.through_share * (f.get("stop", 0) + f["beyond"])


def closes(f, rule=Rule()):
    """A wall across the whole passage: it stops the middle's rays and its own returns cover the middle."""
    return stops(f, rule) and f.get("cover", 0.0) >= rule.closed_cover


def same_face_possible(fa, fb, rule=Rule()):
    """Two faces matched by distance can be one face only if the middle's rays do not stop at one and pass through
    the other, and a wall that closes the passage is seen from the same side (it has only one side in the passage)."""
    if (stops(fa, rule) and seen_through(fb, rule)) or (stops(fb, rule) and seen_through(fa, rule)):
        return False
    if (fa.get("closes") or fb.get("closes")) and fa.get("side", 0) * fb.get("side", 0) < 0:
        return False
    return True


def score_shift(A, B, shift, rule=Rule(), why=None):
    """B's faces moved by `shift` into A's frame. -> (matches, contradictions, rms, pairs). A contradiction: a matched
    pair that cannot be one face, or a blocking or closing face of one that lies between a sensor place of the other and
    a face that sensor saw, in that sensor's sightline to it (it would have hidden it; D26: a face beside the passage
    hides nothing); matched faces are tested too (round 3). why: a list that gets one entry per contradiction."""
    pa = np.array([f["p"] for f in A])
    pb = np.array([f["p"] for f in B]) + shift
    m = match(pa, pb, 0.0, rule.match_m)
    ma, mb = {i for i, _, _ in m}, {j for _, j, _ in m}
    bad = 0
    for i, j, _ in m:
        if not same_face_possible(A[i], B[j], rule):
            bad += 1
            if why is not None:
                why.append(dict(kind="one face stops the rays the other lets through", a=float(pa[i]), b=float(pb[j])))
    for X, px, mx, Y, py, off, xname in ((A, pa, ma, B, pb, shift, "a"), (B, pb, mb, A, pa, 0.0, "b")):
        for i, f in enumerate(X):
            if not (f["blocking"] or f.get("closes")):
                continue
            hidden = None
            for j, g in enumerate(Y):
                for sensor in g["seen"]:
                    s = sensor + off
                    lo, hi = sorted((s, py[j]))
                    if lo + rule.apart_m < px[i] < hi - rule.apart_m:
                        share, samples = sight_share_of(f, g, abs(px[i] - s), abs(py[j] - s), rule)
                        if share is None or share >= rule.sight_share:
                            hidden = dict(kind="hides" if share is not None else "hides (no outline: by place)", hider=float(px[i]),
                                          hider_of=xname, hidden=float(py[j]), sensor=float(s), share=share, samples=samples)
                            break
                if hidden:
                    break
            if hidden:
                bad += 1
                if why is not None:
                    why.append(hidden)
    rms = float(np.sqrt(np.mean([r * r for _, _, r in m]))) if m else 0.0
    return len(m), bad, rms, m


def agreeing_spans(pa, pb, tol, min_faces):
    """Task 2.13: the shifts of B into A on which min_faces or more faces agree, also where they agree only between the
    distances of single pairs (two faces 0.18 m apart against two 0.00 m apart agree near +0.09 m, and at neither
    pair's own distance). The shifts are cut where a pair comes within tol or leaves it, and where two pairs' order
    changes (the one-to-one matching nearest first can change there); consecutive pieces with the same matched pairs
    are one stretch. -> [the middle of each stretch]"""
    pa, pb = np.asarray(pa, float), np.asarray(pb, float)
    if len(pa) < min_faces or len(pb) < min_faces:
        return []
    c = np.sort((pa[:, None] - pb[None, :]).ravel())
    cuts = [c - tol, c + tol]
    k = np.searchsorted(c, c + 2 * tol, side="left")  # the pairs whose order can change with c[i]'s: c[i+1 .. k-1]
    for i in np.nonzero(k > np.arange(len(c)) + 1)[0]:
        cuts.append((c[i] + c[i + 1:k[i]]) / 2)
    cuts = np.unique(np.concatenate(cuts))
    mids = (cuts[:-1] + cuts[1:]) / 2
    active = np.searchsorted(c, mids + tol, side="right") - np.searchsorted(c, mids - tol, side="left")
    out, run = [], None  # run: (pairs, first shift, last shift)
    for x in mids[active >= min_faces]:
        m = match(pa, pb, x, tol)
        pairs = frozenset((i, j) for i, j, _ in m) if len(m) >= min_faces else None
        if run is not None and (pairs != run[0] or not _consecutive(cuts, run[2], x)):
            out.append((run[1] + run[2]) / 2)
            run = None
        if pairs is not None:
            run = (pairs, x if run is None else run[1], x)
    if run is not None:
        out.append((run[1] + run[2]) / 2)
    return out


def _consecutive(cuts, x0, x1):
    """Two middles of pieces next to one another: no piece between them."""
    return np.searchsorted(cuts, x1) - np.searchsorted(cuts, x0) <= 1


def shift_tries(A, B, rule=Rule()):
    """The shifts of B into A that are scored: every pair's distance (the matches then centred) and the middle of
    every stretch on which min_faces faces agree (task 2.13; kept as it is when centring would lose a match).
    -> [(shift, centre)]: centre True when the shift is to be centred on its matches"""
    pa = [f["p"] for f in A]
    pb = [f["p"] for f in B]
    tries = [(s0, True) for s0 in sorted({round(x - y, 2) for x in pa for y in pb})]   # a 1 cm grid of shifts: the method
    return tries + [(s, None) for s in agreeing_spans(pa, pb, rule.match_m, rule.min_faces)]


def scored_shifts(A, B, rule=Rule(), why=False):
    """Every tried shift with its matches, contradictions and rms. -> [dict(shift, matches, bad, rms, m, why)]"""
    out = []
    for s0, centre in shift_tries(A, B, rule):
        n0, bad0, rms0, m0 = score_shift(A, B, s0, rule)
        if n0 == 0:
            continue
        s2 = s0 + float(np.mean([r for _, _, r in m0]))
        w = [] if why else None
        n, bad, rms, m = score_shift(A, B, s2, rule, w)
        if centre is None and n < n0:  # a stretch's middle that centring moves off it
            w = [] if why else None
            s2, (n, bad, rms, m) = s0, score_shift(A, B, s0, rule, w)
        if n:
            out.append(dict(shift=s2, matches=n, bad=bad, rms=rms, m=m, why=w))
    return out


def best_shift(A, B, rule=Rule(), possible=None):
    """-> (best, runner): dict(shift, matches, bad, score, rms) of the best shift of B into A and of the best that
    differs from it by more than apart_m (None if there is none)."""
    scored = []
    for x in scored_shifts(A, B, rule):
        n, bad, rms, m, s2 = x["matches"], x["bad"], x["rms"], x["m"], x["shift"]
        if n:
            ends = [(i, j) for i, j, _ in m if A[i].get("closes") and B[j].get("closes")]
            scored.append(dict(shift=s2, matches=n, bad=bad, score=n - bad, rms=rms, ends=len(ends)))
    scored = [x for x in scored if x["bad"] == 0]  # a shift that hides a face someone saw is impossible
    if possible is not None:
        scored = [x for x in scored if possible(x["shift"])]  # nor one a walker cannot have made in the time
    if not scored:
        return None, None
    scored.sort(key=lambda x: (-x["score"], x["rms"]))
    best = scored[0]
    return best, next((x for x in scored[1:] if abs(x["shift"] - best["shift"]) > rule.apart_m), None)


def build_map(groups, rule=Rule(), report=None, predict=None):
    """Groups are joined into one map of faces, the surest join first: a join needs min_faces agreeing faces, no
    contradiction, and no other possible shift that brings min_faces faces into agreement. -> (component of each group, the place of each
    group's frame in its component, the joins made, the pairs left ambiguous, the components' faces). report: a dict
    that gets "contradicted", the joins a contradiction refused between the final maps (contradicted_joins), and
    "vetoed". predict (D9, after task 2.13; place_predictor): a join is not made when the placement with the joins
    made so far puts its shift more than place_veto_sigma sigma away; the pair is vetoed until one of its two maps
    changes, and every join carries its place (predicted, sigma)."""
    comp = list(range(len(groups)))
    origin = [0.0] * len(groups)
    faces = {k: [dict(f) for f in g["faces"]] for k, g in enumerate(groups)}
    joins, vetoed = [], []
    while True:
        cands, refused = [], {}
        ids = sorted(faces)
        for x in range(len(ids)):
            for y in range(x + 1, len(ids)):
                a, b = ids[x], ids[y]
                possible = reach_test(groups, comp, origin, a, b, rule)
                best, runner = best_shift(faces[a], faces[b], rule, possible)
                if best is None:
                    continue
                lead = best["score"] - (runner["score"] if runner else 0)
                # unique: no other possible shift brings min_faces faces into agreement (a row of like doors does)
                if best["matches"] >= rule.min_faces and best["bad"] == 0 and (runner is None or runner["matches"] < rule.min_faces):
                    cands.append((lead, best["matches"], -best["rms"], a, b, best, runner))
                elif best["matches"] >= rule.min_faces:
                    refused[(a, b)] = (best, runner)
                else:
                    # one wall that closes the passage, seen from the same side in both: taken only if it is the one
                    # possible pairing of closing walls (round 3: the same answer whichever view comes first)
                    single = single_wall_shifts(faces[a], faces[b], rule, possible)
                    if len(single) == 1:
                        cands.append((0.5, 1, -single[0]["rms"], a, b, dict(single[0], single=True), None))
                    elif len(single) > 1:
                        refused[(a, b)] = (single[0], single[1])
        cands.sort(key=lambda c: (-c[0], -c[1], -c[2]))
        views = lambda c: frozenset(k for k in range(len(groups)) if comp[k] == c)
        barred = {(v["views_a"], v["views_b"]) for v in vetoed}
        chosen = None
        for cand in cands:
            a, b, best = cand[3], cand[4], cand[5]
            if (views(a), views(b)) in barred:
                continue
            place = None
            if predict is not None:
                pred, sigma = predict(comp, origin, joins, a, b)
                place = dict(predicted=pred, sigma=sigma)
                if abs(best["shift"] - pred) > rule.place_veto_sigma * sigma:
                    vetoed.append(dict(a=a, b=b, views_a=views(a), views_b=views(b), shift=best["shift"], matches=cand[1],
                                       rms=best["rms"], single=best.get("single", False), **place))
                    continue
            chosen = (cand, place)
            break
        if chosen is None:
            break
        (lead, n, _, a, b, best, runner), place = chosen
        joins.append(dict(a=a, b=b, shift=best["shift"], matches=n, rms=best["rms"], runner=runner, single=best.get("single", False),
                          **(place or {})))
        for k in range(len(groups)):
            if comp[k] == b:
                comp[k] = a
                origin[k] += best["shift"]
        merged = [dict(f) for f in faces[a]]
        for f in faces.pop(b):
            g = dict(f, p=f["p"] + best["shift"], seen=[q + best["shift"] for q in f["seen"]])
            near = [h for h in merged if abs(h["p"] - g["p"]) <= rule.match_m]
            if near:
                h = near[0]
                h["p"] = (h["p"] * h["n"] + g["p"] * g["n"]) / (h["n"] + g["n"])
                h["n"] += g["n"]
                h["seen"] = h["seen"] + g["seen"]
                h["blocking"] = h["blocking"] or g["blocking"]
                for key in ("stop", "beyond"):
                    h[key] = h.get(key, 0) + g.get(key, 0)
                h["cover"] = max(h.get("cover", 0.0), g.get("cover", 0.0))
                h["far"] = bool(h.get("far") or g.get("far"))
                h.pop("filled", None)
                if "hit" in h and "hit" in g:
                    h.update(outlines([h, g]))
                else:
                    h.pop("hit", None)
                    h.pop("through", None)
            else:
                merged.append(g)
        faces[a] = face_flags(merged, rule)
    if report is not None:
        report["contradicted"] = contradicted_joins(groups, comp, origin, faces, rule)
        report["vetoed"] = vetoed
    return comp, origin, joins, refused, faces


def reach_test(groups, comp, origin, a, b, rule=Rule()):
    """The shifts of map b into map a that a walker can have made between every pair of their views' times."""
    def possible(shift):
        for ga in range(len(groups)):
            for gb in range(len(groups)):
                if comp[ga] == a and comp[gb] == b:
                    dx = origin[gb] + shift - origin[ga]
                    dt = abs(groups[gb]["t"][0] - groups[ga]["t"][0])
                    if abs(dx) > rule.walker_mps * dt + 0.5:
                        return False
        return True
    return possible


def contradicted_joins(groups, comp, origin, faces, rule=Rule()):
    """For every pair of the final maps: the best shift within reach that min_faces faces agree on but a contradiction
    refused, with the contradictions (D26: the stations say which joins they refused and why)."""
    out = []
    ids = sorted(faces)
    for x in range(len(ids)):
        for y in range(x + 1, len(ids)):
            a, b = ids[x], ids[y]
            possible = reach_test(groups, comp, origin, a, b, rule)
            best = None
            for q in scored_shifts(faces[a], faces[b], rule, why=True):
                n, bad, rms, s2, why = q["matches"], q["bad"], q["rms"], q["shift"], q["why"]
                if n >= rule.min_faces and bad > 0 and possible(s2) and (best is None or (n, -rms) > (best["matches"], -best["rms"])):
                    best = dict(a=a, b=b, shift=s2, matches=n, rms=rms, bad=bad, why=why)
            if best is not None:
                out.append(best)
    return out


def candidate_report(groups, comp, origin, faces, joins, refused, vetoed, rule=Rule(), predict=None):
    """D9 (after task 2.13): every pair of the final maps left ambiguous, or vetoed by the place, with its competing
    shifts: every shift within reach on which min_faces faces agree (one per apart_m: the one with the fewest
    contradictions, then the most faces), and every pairing of single closing walls; each with its faces, rms,
    contradictions (with share and sample count) and, with predict, the place in metres and sigma.
    -> [dict(a, b, why, predicted, sigma, shifts=[dict(shift, matches, rms, bad, single, why)])]"""
    views = lambda c: frozenset(k for k in range(len(groups)) if comp[k] == c)
    pairs = {(a, b): "ambiguous" for a, b in refused}
    for v in vetoed:
        if v["a"] in faces and v["b"] in faces and (views(v["a"]), views(v["b"])) == (v["views_a"], v["views_b"]):
            pairs.setdefault((v["a"], v["b"]), "vetoed by the place")
    out = []
    for (a, b), why in sorted(pairs.items()):
        possible = reach_test(groups, comp, origin, a, b, rule)
        qs = sorted((q for q in scored_shifts(faces[a], faces[b], rule, why=True)
                     if q["matches"] >= rule.min_faces and possible(q["shift"])),
                    key=lambda q: (q["bad"], -q["matches"], q["rms"]))
        shifts = []
        for q in qs:
            if all(abs(q["shift"] - s["shift"]) > rule.apart_m for s in shifts):
                shifts.append(dict(shift=q["shift"], matches=q["matches"], rms=q["rms"], bad=q["bad"], single=False, why=q["why"]))
        for q in single_wall_shifts(faces[a], faces[b], rule, possible):
            if all(abs(q["shift"] - s["shift"]) > rule.apart_m for s in shifts):
                w = []
                n, bad, rms, _ = score_shift(faces[a], faces[b], q["shift"], rule, w)
                shifts.append(dict(shift=q["shift"], matches=n, rms=rms, bad=bad, single=True, why=w))
        pred, sigma = predict(comp, origin, joins, a, b) if predict is not None else (None, None)
        out.append(dict(a=a, b=b, why=why, predicted=pred, sigma=sigma, shifts=sorted(shifts, key=lambda s: s["shift"])))
    return out


def reason_text(w):
    """One contradiction of score_shift as a line."""
    if "hider" not in w:
        return f"{w['kind']} ({w['a']:+.2f} / {w['b']:+.2f} m)"
    share = "" if w.get("share") is None else f", share {w['share']:.2f} of {w['samples']} samples"
    return (f"a face at {w['hider']:+.2f} m (map side {w['hider_of']}) {w['kind']} the face at {w['hidden']:+.2f} m seen "
            f"from {w['sensor']:+.2f} m{share}")


def single_wall_shifts(A, B, rule=Rule(), possible=None):
    """Every shift that puts one of B's closing walls on one of A's, seen from the same side, within a walker's reach
    and without a contradiction; shifts within apart_m of one another count once. The set is the same whichever of A
    and B comes first (the shifts change sign). -> [dict(shift, matches, bad, rms)]"""
    out = []
    for fa in A:
        for fb in B:
            if not (fa.get("closes") and fb.get("closes")) or fa["side"] != fb["side"]:
                continue
            shift = fa["p"] - fb["p"]
            if possible is not None and not possible(shift):
                continue
            n, bad, rms, _ = score_shift(A, B, shift, rule)
            if bad == 0 and all(abs(shift - o["shift"]) > rule.apart_m for o in out):
                out.append(dict(shift=shift, matches=n, bad=bad, rms=rms, score=n))
    return out


def station_ties(groups, comp, origin, joins, rule=Rule()):
    """The ties the placement gets: consecutive epochs of every component, in time order. -> [(ta, tb, shift, sigma)]"""
    rms = max([j["rms"] for j in joins], default=0.0)
    out = []
    for c in sorted(set(comp)):
        ep = sorted((e["t"], origin[k] + off, k) for k, g in enumerate(groups) if comp[k] == c for e, off in zip(g["epochs"], g["offsets"]))
        for (ta, xa, ka), (tb, xb, kb) in zip(ep[:-1], ep[1:]):
            out.append((ta, tb, xb - xa, rule.group_sigma_m if ka == kb else max(rule.tie_sigma_m, rms)))
    return out


# ---- D5 ------------------------------------------------------------------------------------------------------------------
def place(grid, kind, held_step, ties, x0, rule=Rule(), open_spans=()):
    """The sensor's place x along the direction at the grid times. kind per grid step k -> k+1: 'rest', 'held' (its
    increment held_step[k] is the odometry's), 'standing', 'walk'. ties: [(ta, tb, shift, sigma)]. x0: the place of
    grid[0] (the gauge). open_spans: [(k0, k1, travel, sigma)] measured totals of walks with no tie after them.
    -> (x, sigma of x, the ties' residuals)"""
    A, w, rhs, tie_rows = place_system(grid, kind, held_step, ties, x0, rule, open_spans)
    Aw = A * w[:, None]
    N = Aw.T @ Aw
    x = np.linalg.solve(N, Aw.T @ (rhs * w))
    cov = np.linalg.inv(N)
    res = A @ x - rhs
    return x, np.sqrt(np.maximum(np.diag(cov), 0.0)), res[tie_rows]


def place_system(grid, kind, held_step, ties, x0, rule=Rule(), open_spans=()):
    """The placement's equations. -> (A, weights, right-hand side, the ties' rows)"""
    n = len(grid)
    rows, rhs, wts = [], [], []

    def add(cols, vals, b, sigma):
        rows.append((cols, vals))
        rhs.append(b)
        wts.append(1.0 / sigma)

    add([0], [1.0], x0, 1e-3)
    dt = rule.grid_s
    for k in range(n - 1):
        if kind[k] == "rest":
            add([k, k + 1], [-1.0, 1.0], 0.0, rule.rest_sigma_m)
        elif kind[k] == "held":
            add([k, k + 1], [-1.0, 1.0], held_step[k], rule.held_sigma_m)
        elif kind[k] == "standing":
            add([k, k + 1], [-1.0, 1.0], 0.0, rule.standing_sigma_m)
    for k in range(1, n - 1):
        if kind[k - 1] == "walk" or kind[k] == "walk":
            add([k - 1, k, k + 1], [1.0, -2.0, 1.0], 0.0, rule.walk_acc_mps2 * dt * dt)

    def at(t):
        u = np.clip((t - grid[0]) / dt, 0.0, n - 1.000001)
        k = int(u)
        return [k, k + 1], [1.0 - (u - k), u - k]

    tie_rows = []
    for ta, tb, shift, sigma in ties:
        ca, va = at(ta)
        cb, vb = at(tb)
        tie_rows.append(len(rows))
        add(ca + cb, [-v for v in va] + vb, shift, sigma)
    for k0, k1, travel, sigma in open_spans:
        add([k0, k1], [-1.0, 1.0], travel, sigma)
    A = np.zeros((len(rows), n))
    for r, (cols, vals) in enumerate(rows):
        for c, v in zip(cols, vals):
            A[r, c] += v
    return A, np.array(wts), np.array(rhs), tie_rows


def place_predictor(groups, grid, kind, held_step, x0, rule=Rule()):
    """D9 (after task 2.13): the shift between two maps that the placement with the joins made so far predicts.
    Each map's offset from the placement (x at its epochs less their map places), epochs averaged per view and views
    equally; the sigma from the placement's covariance of that contrast. The walk after the main map (open_spans) is
    not used. -> predict(comp, origin, joins, a, b) -> (shift of b into a, sigma)"""
    dt = rule.grid_s
    n = len(grid)

    def weights(comp, origin, c):
        w = np.zeros(n)
        const = 0.0
        views = [k for k in range(len(groups)) if comp[k] == c]
        for k in views:
            g = groups[k]
            for e, off in zip(g["epochs"], g["offsets"]):
                u = np.clip((e["t"] - grid[0]) / dt, 0.0, n - 1.000001)
                i = int(u)
                share = 1.0 / len(g["epochs"]) / len(views)
                w[i] += (1.0 - (u - i)) * share
                w[i + 1] += (u - i) * share
                const -= (origin[k] + off) * share
        return w, const

    def predict(comp, origin, joins, a, b):
        A, w, rhs, _ = place_system(grid, kind, held_step, station_ties(groups, comp, origin, joins, rule), x0, rule)
        Aw = A * w[:, None]
        N = Aw.T @ Aw
        x = np.linalg.solve(N, Aw.T @ (rhs * w))
        wa, ca = weights(comp, origin, a)
        wb, cb = weights(comp, origin, b)
        wd = wb - wa
        return float(wd @ x + cb - ca), float(np.sqrt(max(float(wd @ np.linalg.solve(N, wd)), 0.0)))

    return predict


# ---- the run ---------------------------------------------------------------------------------------------------------------
class Run:
    def __init__(self, capture, recording, start=None):
        if start is None:
            self.cap = lg.read_capture(capture)
        else:   # the start's poses in place of the odometry's (load_track checks the node count and the time stamps)
            import dataclasses
            import revisit_fit as rf
            track = rf.load_track(capture, start)
            self.cap = dataclasses.replace(track.cap, node_pose=track.pose)
        c = self.cap
        if c.readings is None:
            raise SystemExit("the capture has no window readings")
        self.first = c.win_first_node
        self.W = len(self.first) - 1
        self.t = c.node_t
        self.R = c.node_pose[:, :3, :3]
        self.pos = c.node_pose[:, :3, 3]
        self.start = self.t[self.first[:-1]]
        self.end = np.r_[self.start[1:], self.t[-1]]
        self.recording = Path(recording)
        self.cache = self.recording / "cache"

    def rays(self, w):
        r = np.fromfile(self.cache / f"intermediate_points_{w}.cache", ft.CACHE_POINT)
        n_nodes = self.first[w + 1] - self.first[w]
        ok = (r["node"] >= 0) & (r["node"] < n_nodes)
        node = self.first[w] + r["node"][ok].astype(np.int64)
        return np.einsum("nij,nj->ni", self.R[node], r["xyz"][ok].astype(float)), r["t"][ok].astype(float)

    def stretch_rays(self, s, rule):
        t0, t1 = self.start[s["first"]] - rule.margin_s, self.end[s["last"]] + rule.margin_s
        ws = [w for w in range(self.W) if self.end[w] > t0 and self.start[w] < t1]
        vs, ts = zip(*(self.rays(w) for w in ws))
        return np.concatenate(vs), np.concatenate(ts), ws


def refine_direction(faces, d):
    """The mean normal of the far faces (horizontal part), if there are any: the faces themselves say what 'across' is."""
    n = [f["normal"] for f in faces if f["kind"] == "far" and f["n"] >= 15]
    if len(n) < 5:
        return d, 0
    return horizontal(np.mean(n, axis=0)), len(n)


def grid_kinds(run, s, grid, rd, standing_at, rule):
    """Per grid step: rest / held / standing / walk, and the odometry's increment along the direction for 'held'."""
    d = s["direction"]
    along = (run.pos - run.pos[0]) @ d
    a = np.interp(grid, run.t, along)
    mid = 0.5 * (grid[:-1] + grid[1:])
    w = np.clip(np.searchsorted(run.start, mid, side="right") - 1, 0, run.W - 1)
    weak = rd["present"][w] & ~rd["rest"][w] & (np.nan_to_num(rd["ratio"][w], nan=1.0) < rule.weak_ratio)
    # held: only outside the stretch (its margins). A window that is not weak inside a blind stretch was matched against
    # the stretch's own map, which is what is being corrected: its increment is not used
    outside = (w < s["first"]) | (w > s["last"])
    kind = np.where(rd["rest"][w], "rest", np.where(~weak & rd["present"][w] & outside, "held", np.where(standing_at(mid), "standing", "walk")))
    return kind, np.diff(a), a


def run_stretch(run, s, rule, standing_at, leave_out=None, log=print, speeds=False, cache=None):
    rd = run.cap.readings
    t0, t1 = run.start[s["first"]] - rule.margin_s, run.end[s["last"]] + rule.margin_s
    ws = [w for w in range(run.W) if run.end[w] > t0 and run.start[w] < t1]
    if cache is not None and Path(cache).exists():
        import pickle
        with open(cache, "rb") as f:
            faces, direction, used, turned, section = pickle.load(f)
        s = dict(s, direction=direction)
    else:
        v, t, ws = run.stretch_rays(s, rule)
        faces = find_faces(v, t, s["direction"], rule)
        d2, used = refine_direction(faces, s["direction"])
        turned = float(np.degrees(np.arccos(np.clip(abs(d2 @ s["direction"]), 0, 1))))
        if used:
            s = dict(s, direction=d2 * np.sign(d2 @ s["direction"]))
        near = v[np.linalg.norm(v, axis=1) <= 3.0]
        lat = np.array([-s["direction"][1], s["direction"][0], 0.0])
        section = (float(np.percentile(near @ lat, 95) - np.percentile(near @ lat, 5)),
                   float(np.percentile(near[:, 2], 95) - np.percentile(near[:, 2], 5)))
        faces = find_faces(v, t, s["direction"], rule, section)
        if cache is not None:
            import pickle
            with open(cache, "wb") as f:
                pickle.dump((faces, s["direction"], used, turned, section), f)
    log(f"  direction {s['direction'][0]:+.4f} {s['direction'][1]:+.4f} (turned {turned:.2f} deg from the weak axis by {used} far faces); "
        f"{len(faces)} face observations ({sum(f['kind'] == 'near' for f in faces)} near, {sum(f['kind'] == 'far' for f in faces)} far)")
    epochs = epochs_of(faces, rule)
    if leave_out:
        epochs = [e for e in epochs if not (leave_out[0] <= e["t"] <= leave_out[1])]
    groups = groups_of(epochs, section, rule)
    grid = np.arange(run.start[ws[0]], run.end[ws[-1]], rule.grid_s)
    kind, held_step, along = grid_kinds(run, s, grid, rd, standing_at, rule)
    mid = 0.5 * (grid[:-1] + grid[1:])
    for g in groups:
        if len(g["epochs"]) > 1:
            kind[(mid >= g["t"][0]) & (mid <= g["t"][1]) & (kind == "held")] = "walk"
    predict = place_predictor(groups, grid, kind, held_step, along[0], rule)
    report = {}
    comp, origin, joins, refused, maps = build_map(groups, rule, report, predict)
    candidates = candidate_report(groups, comp, origin, maps, joins, refused, report["vetoed"], rule, predict)
    log(f"  passage section {section[0]:.2f} x {section[1]:.2f} m; {len(epochs)} epochs with faces in {len(groups)} views; "
        f"{len(joins)} joins, {len(set(comp))} map(s), {len(refused)} pair(s) left ambiguous")
    for k, g in enumerate(groups):
        log(f"    view {k}: {g['t'][0]:6.2f}-{g['t'][1]:6.2f} s, map {comp[k]}, at {origin[k]:+8.2f} m; faces "
            + " ".join(f"{f['p']:+.2f}{'B' if f['blocking'] else ''}{'C' if f.get('closes') else ''}"
                       f"{'s' if stops(f, rule) else 't' if seen_through(f, rule) else ''}" for f in g["faces"]))
    zt = lambda x, p, sg: f"{(x - p) / sg:+.2f}" if sg and sg > 0 else "-"
    for j in joins:
        r = j["runner"]
        log(f"    join view {j['b']} to {j['a']}: shift {j['shift']:+.2f} m, {j['matches']} faces{' (one closing wall)' if j['single'] else ''}, rms {j['rms']:.3f} m; next best "
            + ("none" if r is None else f"{r['shift']:+.2f} m ({r['matches']} faces, {r['bad']} hidden)")
            + (f"; place {j['predicted']:+.2f} m, sigma {j['sigma']:.2f} m, z {zt(j['shift'], j['predicted'], j['sigma'])}" if "predicted" in j else ""))
    for (ga, gb), (best, r) in refused.items():
        log(f"    ambiguous {ga}-{gb}: {best['shift']:+.2f} m ({best['matches']} faces, {best['bad']} hidden) against "
            + ("none" if r is None else f"{r['shift']:+.2f} m ({r['matches']} faces, {r['bad']} hidden)"))
    for v in report["vetoed"]:
        log(f"    vetoed by the place: view {v['b']} to {v['a']} at {v['shift']:+.2f} m ({v['matches']} faces"
            f"{', one closing wall' if v['single'] else ''}); place {v['predicted']:+.2f} m, sigma {v['sigma']:.2f} m, "
            f"z {zt(v['shift'], v['predicted'], v['sigma'])}")
    span_of = lambda m: (f"{min(groups[k]['t'][0] for k in range(len(groups)) if comp[k] == m):.2f}-"
                         f"{max(groups[k]['t'][1] for k in range(len(groups)) if comp[k] == m):.2f} s")
    for c in candidates:
        log(f"    candidate ({c['why']}): map {c['b']} ({span_of(c['b'])}) to map {c['a']} ({span_of(c['a'])})"
            + (f"; place {c['predicted']:+.2f} m, sigma {c['sigma']:.2f} m" if c["predicted"] is not None else ""))
        for q in c["shifts"]:
            log(f"      {q['shift']:+.2f} m: {q['matches']} faces{' (one closing wall)' if q['single'] else ''}, rms {q['rms']:.3f} m, "
                f"{q['bad']} contradictions" + (f", z {zt(q['shift'], c['predicted'], c['sigma'])}" if c["predicted"] is not None else "")
                + "".join(f"; {reason_text(w)}" for w in (q["why"] or [])))
    views_of = {c: [k for k in range(len(groups)) if comp[k] == c] for c in set(comp)}
    for c in report["contradicted"]:
        span = lambda m: f"{min(groups[k]['t'][0] for k in views_of[m]):.2f}-{max(groups[k]['t'][1] for k in views_of[m]):.2f} s"
        reasons = "; ".join(
            f"a face at {w['hider']:+.2f} m (map {c['a'] if w['hider_of'] == 'a' else c['b']}) {w['kind']} the face at "
            f"{w['hidden']:+.2f} m seen from {w['sensor']:+.2f} m"
            + ("" if w.get("share") is None else f" (share {w['share']:.2f} of {w['samples']} samples)")
            if "hider" in w else f"{w['kind']} ({w['a']:+.2f} / {w['b']:+.2f} m)"
            for w in c["why"])
        log(f"    refused map {c['b']} ({span(c['b'])}) to map {c['a']} ({span(c['a'])}): shift {c['shift']:+.2f} m, "
            f"{c['matches']} faces, rms {c['rms']:.3f} m; {reasons}")
    use = station_ties(groups, comp, origin, joins, rule)
    if speeds:
        # a near face in view for 0.2 s or more of an epoch: its approach speed is the sensor's speed along the direction
        for e in epochs:
            v = [f["speed"] for f in e["faces"] if np.isfinite(f["speed"]) and f["obs"] >= 3]
            if v:
                use.append((e["t"] - 0.2, e["t"] + 0.2, float(np.median(v)) * 0.4, 0.08))
    x, sig, res = place(grid, kind, held_step, use, along[0], rule)
    ties, dropped = [], []
    sizes = {c: sum(1 for k in range(len(groups)) if comp[k] == c) for c in set(comp)}
    if not sizes or max(sizes.values()) < 2:
        # fewer than two views tied: nothing places the stretch (design D5)
        log("  no stations: no two views of this stretch are tied; left as the odometry had it")
        return dict(bridged=[], s=s, faces=faces, epochs=epochs, ties=ties, used=[], grid=grid, kind=kind, x=along.copy(), sigma=np.full(len(grid), np.nan),
                    along=along, residuals=np.zeros(0), dropped=dropped, groups=groups, comp=comp, origin=origin, joins=joins, refused=refused,
                    maps=maps, vetoed=report["vetoed"], candidates=candidates)
    # the pinned span, and walks after it. After task 2.12 (D5): a single view pins nothing; only a map of two or more
    # joined views is a main map, carries a walk, and gives the carry's speed (from the spans between its views)
    joined = {c for c, n in sizes.items() if n >= 2}
    open_spans = []
    if use:
        sizes = {c: sum(len(g["epochs"]) for k, g in enumerate(groups) if comp[k] == c) for c in joined}
        main = max(sizes, key=sizes.get)
        times = [e["t"] for k, g in enumerate(groups) if comp[k] == main for e in g["epochs"]]
        t_first, t_last = min(times), max(times)
        walk = kind == "walk"
        inside = (grid[:-1] >= t_first) & (grid[1:] <= t_last) & walk
        if inside.sum() > 10:
            speed = float(np.sum(np.abs(np.diff(x))[inside]) / (inside.sum() * rule.grid_s))
            after = np.flatnonzero((grid[:-1] >= t_last) & walk)
            if len(after) > 20:
                # the sign comes from the sensor's x axis against the passage (code review R17: right only where the
                # sensor's x points along the walk); its mean projection is logged, near 1 in magnitude when it holds
                projection = float(np.mean((run.R[np.searchsorted(run.t, grid[after])] @ np.array([1.0, 0.0, 0.0])) @ s["direction"]))
                heading = np.sign(projection)
                travel = heading * speed * len(after) * rule.grid_s
                open_spans.append((int(after[0]), int(after[-1]) + 1, travel, rule.open_speed_relative_sigma * abs(travel)))
                log(f"  not pinned after {t_last:.1f} s: {len(after) * rule.grid_s:.1f} s of walking carried at the pinned walks' {speed:.2f} m/s "
                    f"({'+' if heading > 0 else '-'} by the sensor's axis, mean projection {projection:+.2f}): {travel:+.1f} m, "
                    f"sigma {open_spans[-1][3]:.1f} m")
                x, sig, res = place(grid, kind, held_step, use, along[0], rule, open_spans)
    # where no station spans a step (outside every joined map's first to last epoch and outside the carry), the
    # stretch keeps the odometry's increment: the placement's own increments are used only where stations span them
    spans = []
    for c in joined:
        times = [e["t"] for k, g in enumerate(groups) if comp[k] == c for e in g["epochs"]]
        spans.append((min(times), max(times)))
    spans += [(grid[k0], grid[k1]) for k0, k1, _, _ in open_spans]
    x, free = keep_unspanned(grid, kind, x, along, spans)
    for a, b in free:
        if b - a >= 1.0:
            log(f"  not moved {a:.2f}-{b:.2f} s: {b - a:.1f} s of walking that no station spans keep the odometry's travel")
    bridged = bridged_spans(groups, comp, grid, sig, rule)
    for b in bridged:
        log(f"  bridged {b['t0']:.2f}-{b['t1']:.2f} s ({b['t1'] - b['t0']:.1f} s without a station): largest sigma {b['sigma']:.2f} m"
            + (f" at {b['t_sigma']:.2f} s; views not joined inside: {', '.join(b['unjoined'])}" if b["unjoined"] else f" at {b['t_sigma']:.2f} s"))
    return dict(bridged=bridged,s=s, faces=faces, epochs=epochs, ties=ties, used=use, grid=grid, kind=kind, x=x, sigma=sig, along=along, residuals=res,
                dropped=dropped, groups=groups, comp=comp, origin=origin, joins=joins, refused=refused, maps=maps, vetoed=report["vetoed"], candidates=candidates)


def keep_unspanned(grid, kind, x, along, spans):
    """D5 after task 2.12: a step of the grid that no station spans (outside every span (t0, t1) of a joined map's
    first to last epoch, and of the walk carried after the main map) keeps the odometry's increment; a spanned step
    keeps the placement's. Unchanged when every walking step is spanned. -> (x, [(t0, t1) of the walks no station
    spans])"""
    spanned = np.zeros(len(grid) - 1, bool)
    for t0, t1 in spans:
        spanned |= (grid[:-1] >= t0 - 1e-9) & (grid[1:] <= t1 + 1e-9)
    free = ~spanned & (np.asarray(kind) == "walk")
    if not free.any():
        return x, []
    x = x[0] + np.concatenate([[0.0], np.where(spanned, np.diff(x), np.diff(along))]).cumsum()
    edges = np.flatnonzero(np.diff(np.concatenate([[0], free.astype(np.int8), [0]])))
    return x, [(float(grid[a]), float(grid[b])) for a, b in zip(edges[::2], edges[1::2])]


def bridged_spans(groups, comp, grid, sigma, rule=Rule()):
    """D26: the spans between two consecutive station epochs of the main map (the map with the most epochs) longer than
    bridge_report_s, with the placement's largest sigma inside and the views inside that no join reached.
    -> [dict(t0, t1, sigma, t_sigma, unjoined)]"""
    sizes = {c: sum(len(g["epochs"]) for k, g in enumerate(groups) if comp[k] == c) for c in set(comp)}
    if not sizes:
        return []
    main = max(sizes, key=sizes.get)
    times = sorted(e["t"] for k, g in enumerate(groups) if comp[k] == main for e in g["epochs"])
    out = []
    for t0, t1 in zip(times[:-1], times[1:]):
        if t1 - t0 <= rule.bridge_report_s:
            continue
        inside = (grid > t0) & (grid < t1) & np.isfinite(sigma)
        k = np.flatnonzero(inside)
        top = k[np.argmax(sigma[k])] if len(k) else None
        unjoined = [f"view {j} ({g['t'][0]:.2f}-{g['t'][1]:.2f} s)" for j, g in enumerate(groups)
                    if comp[j] != main and g["t"][1] > t0 and g["t"][0] < t1]
        out.append(dict(t0=t0, t1=t1, sigma=float(sigma[top]) if top is not None else float("nan"),
                        t_sigma=float(grid[top]) if top is not None else float("nan"), unjoined=unjoined))
    return out


def standing_reader(recording):
    rows = gait.detect(gait.load_imu(recording), 0.1)
    tt = np.array([r["t"] for r in rows])
    st = np.array([r["state"] == "standing" for r in rows])

    def at(t):
        k = np.clip(np.searchsorted(tt, t), 0, len(tt) - 1)
        return st[k]

    return at


STRETCH_COLUMNS = ["stretch", "t_first", "t_last", "direction_x", "direction_y", "weak_windows", "placement_file"]


def stretch_row(i, run, s, d):
    """One row of stretches.csv: the stretch's number, its first and last time (the first window's start, the last
    window's end), the direction `d` the placement applied (x, y, repr: every digit), the number of its weak windows and
    the name of its placement file. Numbers are written with repr so that reading them back gives the same floats."""
    return [i, repr(float(run.start[s["first"]])), repr(float(run.end[s["last"]])), repr(float(d[0])), repr(float(d[1])),
            int(s["weak"]), f"placement_{i}.csv"]


def write_placement(path, t, x, sigma, along, kind):
    """placement_<n>.csv: per grid time the place along, its sigma, the odometry's place and the kind. The numbers with
    every digit (%.17g: read back as the same floats; change passage-fit-three-flaws, design D4): the fit reads the times
    and sigmas, and printed with 2 and 3 decimals they moved station views across the sigma limit."""
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t", "x", "sigma", "odometry", "kind"])
        w.writerows([[f"{t[k]:.17g}", f"{x[k]:.17g}", f"{sigma[k]:.17g}", f"{along[k]:.17g}", kind[min(k, len(kind) - 1)]] for k in range(len(t))])


def write_stretches(out, rows):
    """stretches.csv in the folder `out`: the header and one row per stretch (header only: no stretch). Written under a
    temporary name and renamed, so a crash leaves no half file."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    tmp = out / "stretches.csv.partial"
    with open(tmp, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(STRETCH_COLUMNS)
        w.writerows(rows)
    tmp.replace(out / "stretches.csv")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("capture")
    ap.add_argument("recording")
    ap.add_argument("--out")
    ap.add_argument("--leave-out", type=float, nargs=2)
    ap.add_argument("--stretch", type=int)
    ap.add_argument("--trajectory", action="store_true")
    ap.add_argument("--speeds", action="store_true", help="also use the approach speed of near faces in view")
    ap.add_argument("--at", type=float, nargs="*", default=[], help="times at which the placement is printed")
    ap.add_argument("--cache", help="keep the faces of each stretch in <cache>.<n> and read them from there")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="another value for a constant of the rule")
    ap.add_argument("--start", help="the nodes' poses from this trajectory folder (as revisit_fit.py --trajectory reads it) "
                                    "instead of the capture's")
    a = ap.parse_args(argv)
    rule = replace(Rule(), **{k: type(getattr(Rule(), k))(float(v)) for k, v in (x.split("=") for x in a.set)})
    if a.start is None:
        run = Run(a.capture, a.recording)
    else:
        run = Run(a.capture, a.recording, a.start)
        print(f"start: the nodes' poses of {a.start} (not the capture's)")
    rd = run.cap.readings
    stretches = blind_stretches(rd, run.start, run.end, rule)
    print(f"{a.capture}: {run.W} windows; {len(stretches)} blind stretch(es)")
    standing_at = standing_reader(a.recording)
    P = run.cap.node_pose.copy()
    rows = []
    for i, s in enumerate(stretches):
        print(f"stretch {i}: windows {s['first']}-{s['last']} ({run.start[s['first']]:.1f}-{run.end[s['last']]:.1f} s, {s['weak']} weak), "
              f"weak axis {s['direction'][0]:+.4f} {s['direction'][1]:+.4f}")
        if a.stretch is not None and a.stretch != i:
            continue
        r = run_stretch(run, s, rule, standing_at, a.leave_out, speeds=a.speeds, cache=None if a.cache is None else f"{a.cache}.{i}")
        g, x = r["grid"], r["x"]
        moved = x - r["along"]
        print(f"  placement: travel along the direction from {x[0]:.2f} to {x[-1]:.2f} m (the odometry: {r['along'][0]:.2f} to {r['along'][-1]:.2f}); "
              f"largest move {np.abs(moved).max():.2f} m; ties used {len(r['used'])}, largest residual "
              f"{(np.abs(r['residuals']).max() if len(r['residuals']) else 0):.3f} m")
        for t in a.at:
            k = int(np.clip(round((t - g[0]) / rule.grid_s), 0, len(g) - 1))
            print(f"    at {t:6.1f} s: x {x[k]:8.2f} m, sigma {r['sigma'][k]:.2f} m (the odometry {r['along'][k]:8.2f})")
        d = r["s"]["direction"]
        shift = np.interp(run.t, g, moved, left=0.0, right=moved[-1])
        P[:, :3, 3] += np.outer(shift, d)
        rows.append(stretch_row(i, run, s, d))   # the direction just applied above
        if a.out:
            out = Path(a.out)
            out.mkdir(parents=True, exist_ok=True)
            with open(out / f"faces_{i}.csv", "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["t", "d", "kind", "n", "across", "vertical", "mad"])
                w.writerows([[f"{q['t']:.2f}", f"{q['d']:.3f}", q["kind"], q["n"], f"{q['across']:.2f}", f"{q['vertical']:.2f}", f"{q['mad']:.3f}"]
                             for q in r["faces"]])
            with open(out / f"ties_{i}.csv", "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["ta", "tb", "shift", "sigma"])
                w.writerows([[f"{q[0]:.2f}", f"{q[1]:.2f}", f"{q[2]:.3f}", f"{q[3]:.3f}"] for q in r["used"]])
            write_placement(out / f"placement_{i}.csv", g, x, r["sigma"], r["along"], r["kind"])
    if a.out:
        write_stretches(a.out, rows)   # with --stretch N: the rows of the stretch placed only
    if a.out and a.trajectory:
        class _D:
            cap = run.cap
        ft.write_trajectory(_D, P, Path(a.out) / "trajectory")
        print(f"trajectory: {Path(a.out) / 'trajectory'}")


if __name__ == "__main__":
    main()
