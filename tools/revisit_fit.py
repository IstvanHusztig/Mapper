"""Agreement between visits of a place, for any trajectory of a recording (change revisit-joint-fit; no dMapper run).

  python tools/revisit_fit.py check <loop_closure_capture.bin> <recording folder> --range T0 T1 [--range T0 T1 ...]
         [--trajectory FOLDER] [--hold T0 T1 ...] [--out FOLDER] [--set NAME=VALUE ...] [--no-gyro]

check: the points of the time ranges are placed with the trajectory (the capture's nodes, or a trajectory folder
written by the trajectory tools, one row per node), gathered into small oriented patches (the points of one voxel in
one knot interval, kept if they lie on a plane), and patches of the same place seen at different times are compared:
the distance along the normal from the earlier to the later one, for views of the same pass (0.3 to 5 s apart) and of
another visit (12 s or more apart), by direction (vertical, along the travel, sideways). --hold: the patches of those
times are measured against everything else. Also: how far the trajectory's rotations depart from the integrated gyro.

The numbers are agreement between views of this recording, not accuracy. A class without enough patches is
NOT MEASURED. Nothing names a floor, a wall or a passage direction: classes come from gravity and the travel.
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
    knot_s: float = 0.2           # a block: the points of one voxel in one knot interval are one patch
    voxel_m: float = 0.15         # the finest voxel (the cache holds about 54k points per second: 0.1 m is too thin)
    min_points: int = 6
    planar_m: float = 0.025       # scatter along the normal at most the larger of this ...
    planar_share: float = 0.12    # ... and this share of the voxel
    support_share: float = 0.15   # in-plane spread (second axis) at least this share of the voxel
    min_gap_s: float = 0.3        # a patch is never compared with one closer in time
    same_pass_s: float = 5.0      # same pass: at most this far apart
    visit_gap_s: float = 12.0     # another visit: at least this far apart (the fine-time rule's separation)
    normal_deg: float = 25.0      # normals of a pair agree within
    tangent_share: float = 0.75   # a pair's offset in the plane, at most this share of the voxel
    reach_m: float = 1.5          # check: how far along the normal the other patch is looked for
    class_deg: float = 35.0       # a direction class: the normal within this angle of the axis
    region_s: float = 2.0         # the report's rows: by the time of the earlier (or held) view, in steps of this
    min_pairs: int = 20           # fewer patches in a class: NOT MEASURED
    min_info: float = 5.0         # displacement vector: an axis held by less than this many facing patches: NOT MEASURED
    gyro_span_s: float = 0.5      # rotations against the gyro are compared over spans of this length


AXES = ("vertical", "along", "sideways")
SEPARATIONS = ("same pass", "another visit")


# ---- rotations -------------------------------------------------------------------------------------------------------------
def rot_exp(v):
    """Rotation vectors (n, 3) -> matrices (n, 3, 3)."""
    v = np.atleast_2d(np.asarray(v, float))
    th = np.linalg.norm(v, axis=1)
    k = np.divide(v, th[:, None], out=np.zeros_like(v), where=th[:, None] > 1e-12)
    K = np.zeros((len(v), 3, 3))
    K[:, 0, 1], K[:, 0, 2], K[:, 1, 0], K[:, 1, 2], K[:, 2, 0], K[:, 2, 1] = -k[:, 2], k[:, 1], k[:, 2], -k[:, 0], -k[:, 1], k[:, 0]
    s, c = np.sin(th)[:, None, None], np.cos(th)[:, None, None]
    return np.eye(3) + s * K + (1 - c) * (K @ K)


def rot_log(R):
    """Matrices (n, 3, 3) -> rotation vectors (n, 3) (angles below pi)."""
    R = np.asarray(R, float).reshape(-1, 3, 3)
    w = np.column_stack([R[:, 2, 1] - R[:, 1, 2], R[:, 0, 2] - R[:, 2, 0], R[:, 1, 0] - R[:, 0, 1]])
    s = 0.5 * np.linalg.norm(w, axis=1)
    c = 0.5 * (np.trace(R, axis1=1, axis2=2) - 1.0)
    th = np.arctan2(s, c)
    f = np.divide(th, 2.0 * s, out=np.full_like(th, 0.5), where=s > 1e-9)
    return w * f[:, None]


# ---- inputs ----------------------------------------------------------------------------------------------------------------
@dataclass
class Track:
    t: np.ndarray       # (N,) node times [s]
    pose: np.ndarray    # (N, 4, 4)
    unix: np.ndarray    # (N,) unix stamps of the nodes [ns]
    first: np.ndarray   # (W + 1,) first node of each window


def load_track(capture, trajectory=None):
    cap = lg.read_capture(capture)
    pose = cap.node_pose.copy()
    if trajectory is not None:
        rows = np.loadtxt(Path(trajectory) / "trajectory_lio_0.csv", skiprows=1, usecols=range(1, 13))
        if len(rows) != len(pose):
            raise SystemExit(f"{trajectory}: {len(rows)} rows, the capture has {len(pose)} nodes (a trajectory folder of the trajectory tools is needed)")
        pose[:, :3, :4] = rows.reshape(-1, 3, 4)
    unix = np.asarray(cap.node_unix_ns, float)
    unix = unix * 1e9 if unix.max() < 1e12 else unix
    return Track(t=cap.node_t, pose=pose, unix=unix, first=cap.win_first_node)


def load_points(track, recording, ranges):
    """The cached points of the time ranges. -> (node (n,) global, xyz (n, 3) in the node's frame, t (n,))"""
    cache = Path(recording) / "cache"
    start = track.t[track.first[:-1]]
    end = np.r_[start[1:], track.t[-1]]
    node, xyz, tt = [], [], []
    for w in range(len(start)):
        if not any(end[w] > a and start[w] < b for a, b in ranges):
            continue
        r = np.fromfile(cache / f"intermediate_points_{w}.cache", ft.CACHE_POINT)
        n_nodes = track.first[w + 1] - track.first[w]
        ok = (r["node"] >= 0) & (r["node"] < n_nodes) & np.any([(r["t"] >= a) & (r["t"] < b) for a, b in ranges], axis=0)
        node.append(track.first[w] + r["node"][ok].astype(np.int64))
        xyz.append(r["xyz"][ok].astype(float))
        tt.append(r["t"][ok].astype(float))
    if not node:
        raise SystemExit("no points in the time ranges")
    return np.concatenate(node), np.concatenate(xyz), np.concatenate(tt)


def place(pose, node, xyz):
    """-> (world points (n, 3), the sensor's place for each point (n, 3))"""
    return np.einsum("nij,nj->ni", pose[node, :3, :3], xyz) + pose[node, :3, 3], pose[node, :3, 3]


# ---- patches ---------------------------------------------------------------------------------------------------------------
def form_patches(X, S, t, rule=Rule(), voxel=None):
    """The points of one voxel in one knot interval are a group; a group on a plane is a patch. -> dict of arrays per
    group: c (centroid), n (normal toward the sensor), sn (scatter along the normal), spread, cnt, block, tm (mean
    time), iv (voxel index), ok (a patch), and the moments about the voxel's centre (m1, m2) for pooling."""
    voxel = rule.voxel_m if voxel is None else voxel
    block = np.floor(t / rule.knot_s).astype(np.int64)
    iv = np.floor(X / voxel).astype(np.int64)
    lo = iv.min(axis=0)
    iv0 = iv - lo
    dims = iv0.max(axis=0) + 1
    nv = int(dims[0]) * int(dims[1]) * int(dims[2])
    vkey = (iv0[:, 0] * dims[1] + iv0[:, 1]) * dims[2] + iv0[:, 2]
    b0 = int(block.min())
    uk, inv, cnt = np.unique((block - b0) * nv + vkey, return_inverse=True, return_counts=True)
    G = len(uk)
    q = X - (iv + 0.5) * voxel

    def total(w):
        return np.bincount(inv, weights=w, minlength=G)

    m1 = np.column_stack([total(q[:, i]) for i in range(3)])
    m2 = np.column_stack([total(q[:, i] * q[:, j]) for i, j in ((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2))])
    tm = total(t) / cnt
    sensor = np.column_stack([total(S[:, i]) for i in range(3)]) / cnt[:, None]
    gv = uk % nv
    giv = np.column_stack([gv // (dims[1] * dims[2]), (gv // dims[2]) % dims[1], gv % dims[2]]) + lo
    mean, normal, sn, spread = plane_of(cnt, m1, m2)
    c = (giv + 0.5) * voxel + mean
    normal = normal * np.where(np.sum((sensor - c) * normal, axis=1) < 0, -1.0, 1.0)[:, None]
    ok = (cnt >= rule.min_points) & (sn <= max(rule.planar_m, rule.planar_share * voxel)) & (spread >= rule.support_share * voxel)
    return dict(c=c, n=normal, sn=sn, spread=spread, cnt=cnt, block=uk // nv + b0, tm=tm, iv=giv, ok=ok, m1=m1, m2=m2, voxel=voxel)


def plane_of(cnt, m1, m2):
    """From moments about a common origin: mean, the direction of least scatter, the scatter along it, the spread along
    the second axis."""
    mean = m1 / cnt[:, None]
    C = np.zeros((len(cnt), 3, 3))
    for k, (i, j) in enumerate(((0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2))):
        C[:, i, j] = C[:, j, i] = m2[:, k] / cnt - mean[:, i] * mean[:, j]
    vals, vecs = np.linalg.eigh(C)
    return mean, vecs[:, :, 0], np.sqrt(np.maximum(vals[:, 0], 0.0)), np.sqrt(np.maximum(vals[:, 1], 0.0))


def find_pairs(P, rule=Rule(), reach=None, held=None):
    """For each patch (the subject's reference), the patches of other times at the same place: looked for along its
    normal within `reach`, with the normal within normal_deg and the in-plane offset within the voxel. Per patch and
    other block the nearest one; per patch and separation class the median over the other blocks.
    Without `held`: the earlier patch against later ones, d = how far the later lies along the earlier's normal.
    With `held` (per group, bool): held patches against all others, d = how far the held lies along the normal.
    -> dict(a (group index), sep (0 same pass, 1 another visit), d, blocks)"""
    reach = rule.reach_m if reach is None else reach
    voxel = P["voxel"]
    idx = np.flatnonzero(P["ok"])
    if len(idx) == 0:
        return dict(a=np.zeros(0, int), sep=np.zeros(0, int), d=np.zeros(0), blocks=np.zeros(0, int))
    c, n, tm, blk, iv = P["c"][idx], P["n"][idx], P["tm"][idx], P["block"][idx], P["iv"][idx]
    lo = iv.min(axis=0)
    dims = iv.max(axis=0) - lo + 1
    vk = ((iv[:, 0] - lo[0]) * dims[1] + (iv[:, 1] - lo[1])) * dims[2] + (iv[:, 2] - lo[2])
    order = np.argsort(vk, kind="stable")
    uv, start, count = np.unique(vk[order], return_index=True, return_counts=True)
    src = np.arange(len(idx)) if held is None else np.flatnonzero(held[idx])
    A, B = [], []
    K = int(np.ceil(reach / voxel))
    for k in range(-K, K + 1):
        tgt = np.floor((c[src] + k * voxel * n[src]) / voxel).astype(np.int64) - lo
        inb = np.all((tgt >= 0) & (tgt < dims), axis=1)
        tk = (tgt[inb, 0] * dims[1] + tgt[inb, 1]) * dims[2] + tgt[inb, 2]
        j = np.minimum(np.searchsorted(uv, tk), len(uv) - 1)
        hit = uv[j] == tk
        a, s0, m = src[inb][hit], start[j[hit]], count[j[hit]]
        tot = int(m.sum())
        if tot == 0:
            continue
        rep = np.repeat(np.arange(len(a)), m)
        A.append(a[rep])
        B.append(order[s0[rep] + np.arange(tot) - np.repeat(np.cumsum(m) - m, m)])
    if not A:
        return dict(a=np.zeros(0, int), sep=np.zeros(0, int), d=np.zeros(0), blocks=np.zeros(0, int))
    a, b = np.concatenate(A), np.concatenate(B)
    _, first = np.unique(a * len(idx) + b, return_index=True)
    a, b = a[first], b[first]
    dt = tm[b] - tm[a]
    if held is None:
        keep = dt >= rule.min_gap_s
        sign = 1.0
    else:
        keep = (np.abs(dt) >= rule.min_gap_s) & ~held[idx][b]
        sign = -1.0
    a, b, dt = a[keep], b[keep], np.abs(dt[keep])
    nb = n[a] + n[b]
    cosine = np.sum(n[a] * n[b], axis=1)
    nb = nb / np.maximum(np.linalg.norm(nb, axis=1), 1e-12)[:, None]
    delta = c[b] - c[a]
    d = np.sum(nb * delta, axis=1)
    tang = np.linalg.norm(delta - d[:, None] * nb, axis=1)
    keep = (cosine >= np.cos(np.radians(rule.normal_deg))) & (tang <= rule.tangent_share * voxel) & (np.abs(d) <= reach)
    a, b, dt, d = a[keep], b[keep], dt[keep], sign * d[keep]
    sep = np.where(dt <= rule.same_pass_s, 0, np.where(dt >= rule.visit_gap_s, 1, -1))
    keep = sep >= 0
    a, b, d, sep = a[keep], b[keep], d[keep], sep[keep]
    if len(a) == 0:
        return dict(a=np.zeros(0, int), sep=np.zeros(0, int), d=np.zeros(0), blocks=np.zeros(0, int))
    # per (a, other block): the nearest
    o = np.lexsort((np.abs(d), blk[b], a))
    a, b, d, sep = a[o], b[o], d[o], sep[o]
    head = np.r_[True, (a[1:] != a[:-1]) | (blk[b][1:] != blk[b][:-1])]
    a, d, sep = a[head], d[head], sep[head]
    # per (a, separation): the median over the other blocks
    o = np.lexsort((d, sep, a))
    a, d, sep = a[o], d[o], sep[o]
    head = np.flatnonzero(np.r_[True, (a[1:] != a[:-1]) | (sep[1:] != sep[:-1])])
    size = np.diff(np.r_[head, len(a)])
    return dict(a=idx[a[head]], sep=sep[head], d=d[head + size // 2], blocks=size)


# ---- the travel, the places ----------------------------------------------------------------------------------------------
def travel_of(track, times):
    """The horizontal direction of travel and the path length at `times`, from the positions smoothed over 1 s; where
    the sensor moves less than 0.15 m/s the last direction is kept."""
    step = 0.1
    g = np.arange(track.t[0], track.t[-1] + step, step)
    p = np.column_stack([np.interp(g, track.t, track.pose[:, i, 3]) for i in range(3)])
    k = np.ones(11) / 11.0
    ps = np.column_stack([np.convolve(np.pad(p[:, i], 5, mode="edge"), k, mode="valid") for i in range(3)])
    v = np.gradient(ps, step, axis=0)
    v[:, 2] = 0.0
    speed = np.linalg.norm(v, axis=1)
    moving = speed >= 0.15
    last = np.maximum.accumulate(np.where(moving, np.arange(len(g)), -1))
    nxt = np.flatnonzero(moving)
    last = np.where(last < 0, nxt[0] if len(nxt) else 0, last)
    direction = v[last] / np.maximum(speed[last], 1e-9)[:, None]
    if not len(nxt):
        direction[:] = (1.0, 0.0, 0.0)
    path = np.r_[0.0, np.cumsum(np.where(moving[1:], speed[1:] * step, 0.0))]
    j = np.clip(np.rint((np.asarray(times) - g[0]) / step).astype(int), 0, len(g) - 1)
    return direction[j], path[j]


def axis_of(normal, travel, rule=Rule()):
    """Per patch: the axis its normal is within class_deg of (0 vertical, 1 along the travel, 2 sideways, -1 none), and
    the sign of the normal along that axis."""
    side = np.cross(np.array([0.0, 0.0, 1.0]), travel)
    comp = np.column_stack([normal[:, 2], np.sum(normal * travel, axis=1), np.sum(normal * side, axis=1)])
    k = np.argmax(np.abs(comp), axis=1)
    val = comp[np.arange(len(k)), k]
    return np.where(np.abs(val) >= np.cos(np.radians(rule.class_deg)), k, -1), np.sign(val)


def displacement(normals, d, axes, rule=Rule()):
    """The one displacement that explains the distances d along the normals, robustly, in the axes that patches face:
    an axis is held if the patches within class_deg of it sum to at least min_info (in squared cosines); the others
    are nan and take no part. -> (components along `axes` (3 unit rows), their sigmas)"""
    comp, sigma = np.full(3, np.nan), np.full(3, np.nan)
    proj = normals @ axes.T
    facing = np.abs(proj) >= np.cos(np.radians(rule.class_deg))
    held = np.sum(np.where(facing, proj * proj, 0.0), axis=0) >= rule.min_info
    if not held.any() or len(d) < 3:
        return comp, sigma
    A = proj[:, held]
    w = np.ones(len(d))
    for _ in range(8):
        s = np.linalg.solve((A * w[:, None]).T @ A, (A * w[:, None]).T @ d)
        r = A @ s - d
        scale = max(1.4826 * np.median(np.abs(r)), 0.005)
        w = np.where(np.abs(r) <= 2.0 * scale, 1.0, 2.0 * scale / np.maximum(np.abs(r), 1e-12))
    comp[held] = s
    sigma[held] = scale * np.sqrt(np.diag(np.linalg.inv(A.T @ A)))
    return comp, sigma


# ---- the report ------------------------------------------------------------------------------------------------------------
def agreement(P, pairs, track, rule=Rule()):
    """Rows per time step of the earlier (or held) view, separation and axis: n, the median of the signed distance (the
    later, or the held, along +axis), the median and the 90th percentile of its size; and per step and separation the
    displacement vector. The step's label carries the path length there (this trajectory's). Time steps, not places:
    the trajectories that are compared put the same view at different places.
    -> (rows, vectors); a row: dict(place, sep, axis, n, signed, size, p90); n < min_pairs: nan values."""
    a, sep, d = pairs["a"], pairs["sep"], pairs["d"]
    travel, path = travel_of(track, P["tm"][a])
    axis, sgn = axis_of(P["n"][a], travel, rule)
    ckey = np.floor(P["tm"][a] / rule.region_s).astype(np.int64)
    rows, vectors = [], []
    for ck in [None] + sorted(set(ckey.tolist())):
        mc = np.ones(len(a), bool) if ck is None else ckey == ck
        label = "all" if ck is None else f"{ck * rule.region_s:g} s, {np.median(path[mc]):.0f} m"
        for s in (0, 1):
            ms = mc & (sep == s)
            for ax in range(3):
                m = ms & (axis == ax)
                v = d[m] * sgn[m]
                if m.sum() < rule.min_pairs:
                    rows.append(dict(place=label, sep=s, axis=ax, n=int(m.sum()), signed=np.nan, size=np.nan, p90=np.nan))
                else:
                    rows.append(dict(place=label, sep=s, axis=ax, n=int(m.sum()), signed=float(np.median(v)),
                                     size=float(np.median(np.abs(v))), p90=float(np.percentile(np.abs(v), 90))))
            if ms.sum() >= rule.min_pairs:
                tr = travel[ms].mean(axis=0)
                tr = tr / max(np.linalg.norm(tr), 1e-9)
                axes = np.array([[0.0, 0.0, 1.0], tr, np.cross([0.0, 0.0, 1.0], tr)])
                comp, sig = displacement(P["n"][a][ms], d[ms], axes, rule)
            else:
                comp, sig = np.full(3, np.nan), np.full(3, np.nan)
            vectors.append(dict(place=label, sep=s, n=int(ms.sum()), comp=comp, sigma=sig))
    return rows, vectors


def thickness(P, track, rule=Rule()):
    """Per voxel seen in two visits (its blocks at least visit_gap_s apart, one of them a patch): the scatter along the
    normal of all its points together, by the axis of that normal. -> rows dict(axis, n, median, p90), and the median
    scatter of single patches."""
    key = P["iv"][:, 0] * 1000003 * 1000003 + P["iv"][:, 1] * 1000003 + P["iv"][:, 2]
    uk, inv = np.unique(key, return_inverse=True)
    V = len(uk)
    cnt = np.bincount(inv, weights=P["cnt"], minlength=V)
    m1 = np.column_stack([np.bincount(inv, weights=P["m1"][:, i], minlength=V) for i in range(3)])
    m2 = np.column_stack([np.bincount(inv, weights=P["m2"][:, i], minlength=V) for i in range(6)])
    tmin = np.full(V, np.inf)
    tmax = np.full(V, -np.inf)
    np.minimum.at(tmin, inv, P["tm"])
    np.maximum.at(tmax, inv, P["tm"])
    anyok = np.bincount(inv, weights=P["ok"], minlength=V) > 0
    two = anyok & (tmax - tmin >= rule.visit_gap_s) & (cnt >= 2 * rule.min_points)
    _, normal, sn, _ = plane_of(cnt[two], m1[two], m2[two])
    t_first = tmin[two]
    travel, _ = travel_of(track, t_first)
    axis, _ = axis_of(normal, travel, rule)
    rows = []
    for ax in range(3):
        m = axis == ax
        rows.append(dict(axis=ax, n=int(m.sum()), median=float(np.median(sn[m])) if m.sum() >= rule.min_pairs else np.nan,
                         p90=float(np.percentile(sn[m], 90)) if m.sum() >= rule.min_pairs else np.nan))
    single = float(np.median(P["sn"][P["ok"]])) if P["ok"].any() else np.nan
    return rows, single


def rotation_against_gyro(track, imu, ranges, rule=Rule()):
    """Over spans of gyro_span_s inside the ranges: the angle between the trajectory's rotation and the integrated gyro
    (gyro sample k covers the interval that ends at node k), as measured and after a constant rate is removed.
    -> dict(n, raw (median, p90, max) [deg], rate (the constant) [deg/s], left (median, p90, max) [deg])"""
    k = np.clip(np.searchsorted(imu["unix_ns"], track.unix), 0, len(imu["unix_ns"]) - 1)
    k = np.where((k > 0) & (np.abs(imu["unix_ns"][np.maximum(k - 1, 0)] - track.unix) < np.abs(imu["unix_ns"][k] - track.unix)), k - 1, k)
    if np.max(np.abs(imu["unix_ns"][k] - track.unix)) > 2.5e6:
        raise SystemExit("the nodes' stamps are not IMU samples of this recording (more than 2.5 ms apart)")
    R = track.pose[:, :3, :3]
    step = rot_exp(imu["gyro"][k[1:]] * np.diff(track.t)[:, None])  # node j-1 -> j
    out = []
    for a, b in ranges:
        t0 = a
        while t0 + rule.gyro_span_s <= b:
            i, j = np.searchsorted(track.t, [t0, t0 + rule.gyro_span_s])
            if j > i and j < len(track.t):
                G = np.eye(3)
                for s in range(i, j):
                    G = G @ step[s]
                out.append(np.r_[rot_log((G.T @ (R[i].T @ R[j]))[None])[0], track.t[j] - track.t[i]])
            t0 += rule.gyro_span_s
    e = np.array(out)
    if len(e) == 0:
        return dict(n=0)
    ang = np.degrees(np.linalg.norm(e[:, :3], axis=1))
    rate = np.sum(e[:, :3], axis=0) / np.sum(e[:, 3])
    left = np.degrees(np.linalg.norm(e[:, :3] - rate * e[:, 3:4], axis=1))
    q = lambda x: (float(np.median(x)), float(np.percentile(x, 90)), float(np.max(x)))
    return dict(n=len(e), raw=q(ang), rate=np.degrees(rate), left=q(left))


def held_mask(P, holds, rule=Rule()):
    mid = (P["block"] + 0.5) * rule.knot_s
    return np.any([(mid >= a) & (mid < b) for a, b in holds], axis=0) if holds else np.zeros(len(mid), bool)


def fmt(v, unit=100.0, width=7):
    return f"{'NOT MEAS':>{width}s}" if not np.isfinite(v) else f"{v * unit:+{width}.1f}"


def size(v, unit=100.0):
    return "NOT MEAS" if not np.isfinite(v) else f"{v * unit:.1f}"


def print_report(title, rows, vectors, rule, log=print):
    log(title)
    log("  seen at, path   separation     axis        n   signed [cm]  size [cm]  p90 [cm]")
    for r in rows:
        if r["place"] != "all" and r["sep"] == 0:
            continue  # per place only the other visit; the pooled lines show the same pass
        log(f"  {r['place']:>12s}   {SEPARATIONS[r['sep']]:13s}  {AXES[r['axis']]:9s} {r['n']:6d}   {fmt(r['signed'], width=9)}  {fmt(r['size'], width=9)} {fmt(r['p90'], width=9)}")
    log("  displacement of the later (or held) view, one vector per step [cm]: vertical, along the travel, sideways (sigma)")
    for v in vectors:
        if v["place"] != "all" and v["sep"] == 0:
            continue
        log(f"  {v['place']:>12s}   {SEPARATIONS[v['sep']]:13s} n {v['n']:6d}: "
            + "  ".join(f"{AXES[i]} {fmt(v['comp'][i])} ({size(v['sigma'][i])})" for i in range(3)))


def check(track, node, xyz, t, rule=Rule(), holds=(), imu=None, ranges=(), log=print):
    X, S = place(track.pose, node, xyz)
    P = form_patches(X, S, t, rule)
    log(f"{len(t)} points, {len(P['cnt'])} groups (voxel {rule.voxel_m} m, block {rule.knot_s} s), {int(P['ok'].sum())} patches "
        f"({P['cnt'][P['ok']].sum() / len(t) * 100:.0f} % of the points); agreement between views, not accuracy")
    out = dict(P=P)
    pairs = find_pairs(P, rule)
    out["rows"], out["vectors"] = agreement(P, pairs, track, rule)
    print_report("the later view against the earlier (distance along the normal, signed along +axis: up, the travel, left of it)",
                 out["rows"], out["vectors"], rule, log)
    th, single = thickness(P, track, rule)
    out["thickness"] = th
    log(f"thickness of voxels seen in two visits (scatter along the normal of all points; a single patch: {single * 100:.1f} cm): "
        + "; ".join(f"{AXES[r['axis']]} n {r['n']} median {size(r['median'])} p90 {size(r['p90'])} cm" for r in th))
    if holds:
        held = held_mask(P, holds, rule)
        hp = find_pairs(P, rule, held=held)
        out["held_rows"], out["held_vectors"] = agreement(P, hp, track, rule)
        log(f"withheld {', '.join(f'{a:g}-{b:g} s' for a, b in holds)}: {int((held & P['ok']).sum())} patches, {len(np.unique(hp['a']))} with a counterpart")
        print_report("the withheld views against all others", out["held_rows"], out["held_vectors"], rule, log)
        for s in (0, 1):
            m = hp["sep"] == s
            if m.sum() >= rule.min_pairs:
                log(f"  withheld, {SEPARATIONS[s]}, all directions: n {int(m.sum())}, median size {np.median(np.abs(hp['d'][m])) * 100:.1f} cm, "
                    f"p90 {np.percentile(np.abs(hp['d'][m]), 90) * 100:.1f} cm")
            else:
                log(f"  withheld, {SEPARATIONS[s]}, all directions: n {int(m.sum())}: NOT MEASURED")
    if imu is not None:
        g = rotation_against_gyro(track, imu, ranges, rule)
        out["gyro"] = g
        if g["n"]:
            log(f"rotations against the integrated gyro over {rule.gyro_span_s} s spans (n {g['n']}): median {g['raw'][0]:.2f}, p90 {g['raw'][1]:.2f}, "
                f"max {g['raw'][2]:.2f} deg; a constant rate of {g['rate'][0]:+.3f} {g['rate'][1]:+.3f} {g['rate'][2]:+.3f} deg/s removed: "
                f"median {g['left'][0]:.2f}, p90 {g['left'][1]:.2f}, max {g['left'][2]:.2f} deg")
    return out


def write_rows(path, out):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["subject", "place", "separation", "axis", "n", "signed_m", "size_m", "p90_m"])
        for subject, key in (("later", "rows"), ("withheld", "held_rows")):
            for r in out.get(key, []):
                w.writerow([subject, r["place"], SEPARATIONS[r["sep"]], AXES[r["axis"]], r["n"]] + [f"{r[k]:.4f}" for k in ("signed", "size", "p90")])


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("command", choices=["check"])
    ap.add_argument("capture")
    ap.add_argument("recording")
    ap.add_argument("--range", type=float, nargs=2, action="append", required=True, metavar=("T0", "T1"))
    ap.add_argument("--trajectory")
    ap.add_argument("--hold", type=float, nargs=2, action="append", default=[], metavar=("T0", "T1"))
    ap.add_argument("--out")
    ap.add_argument("--no-gyro", action="store_true")
    ap.add_argument("--set", action="append", default=[], metavar="NAME=VALUE", help="another value for a constant of the rule")
    a = ap.parse_args(argv)
    rule = replace(Rule(), **{k: type(getattr(Rule(), k))(float(v)) for k, v in (x.split("=") for x in a.set)})
    track = load_track(a.capture, a.trajectory)
    ranges = [tuple(r) for r in a.range]
    node, xyz, t = load_points(track, a.recording, ranges)
    print(f"{a.capture}; trajectory: {a.trajectory or 'the capture (the run)'}; ranges " + ", ".join(f"{x:g}-{y:g} s" for x, y in ranges))
    out = check(track, node, xyz, t, rule, [tuple(h) for h in a.hold], None if a.no_gyro else gait.load_imu(a.recording), ranges)
    if a.out:
        Path(a.out).mkdir(parents=True, exist_ok=True)
        write_rows(Path(a.out) / "revisit_check.csv", out)


if __name__ == "__main__":
    main()
