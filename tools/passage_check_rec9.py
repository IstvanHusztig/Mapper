"""Recording 9's check of a passage chain result (change passage-chain-tool, design D3): the measures that assume one
straight passage and recording 9's places, moved from the passage experiments (rec9/wall_shape.py, along_moments.py,
four_places.py, stairs_sections.py, report_card.py, fixed_places.py) into one tool, paths as arguments. Valid for
recording 9 only; the general measures are tools/passage_chain.py's. Its limits are the ones accepted on recording 9
(passage-bridge-placed-first D4).

Every measure reads the cloud in one corridor frame from a trajectory (origin: the sensor at 5 s; axis: the walked
line's main direction, the far end positive; way out / way back split at the farthest point along). Each subcommand
refuses a trajectory whose walked line leaves one straight axis beyond STRAIGHT_LIMIT_M (0.5 m: the 90th percentile of
the walked line's sideways median per 0.5 m along, against the straight line fitted to those medians), the measures' own
assumption, unless --force.

  python tools/passage_check_rec9.py axis <trajectory> ...
  python tools/passage_check_rec9.py wall-shape <reference trajectory> <out prefix> <name>=<cloud.laz> ...
  python tools/passage_check_rec9.py along-moments <reference trajectory> <out prefix> <name>=<cloud.laz> ... [--plant t0 t1 m]
  python tools/passage_check_rec9.py four-places <out.png> <name>=<cloud.laz>,<trajectory> ...
  python tools/passage_check_rec9.py stairs-sections <out.png> <name>=<cloud.laz>,<trajectory> ...
  python tools/passage_check_rec9.py report-card <stations placement_0.csv> <out.txt> <name>=<trajectory>,<cloud.laz> ...
  python tools/passage_check_rec9.py fixed-places freeze <frozen.npz> <reference.laz> <reference trajectory>
  python tools/passage_check_rec9.py fixed-places measure <frozen.npz> <name>=<trajectory> ... [--csv out.csv]

(a trajectory is a result or replay folder, or an odometry snapshot, as tools/cloud_from_trajectory.py reads it)

wall-shape     the walls' outline in plan, as a 2D contour would show it, against a straight line (the corridor is
               straight: a straight map gives flat lines). Per cloud, pass and wall, per 0.5 m along: the mode (1 cm) of
               the returns 1.0-2.0 m above the sensor's start height, 0.2-2.0 m from the walked line, kept where at least
               25 % of the bin's returns lie within 3 cm of it. Reported: the centre line against the best straight line
               (rms, largest, per 4 m), each wall's direction per 6 m piece and its spread, the width per 4 m, and the
               return against the walk per wall (median, p90). Writes <prefix>.png.
along-moments  the yardstick along the passage per moment of the walk, from the small relief of the surfaces: the
               returns of 4 s (step 1 s) against all moments at least 8 s away; a moment AGREES (best shift within 4 cm of
               zero, correlation at least 0.35, no shift 10 cm away reaching 0.6 of it), is OFF (best shift elsewhere,
               zero below 0.6 of it), or is UNJUDGED with the reason. Agreement of one moment with the rest, not
               placement. Writes <prefix>.csv and <prefix>.png. --plant moves the returns of t0-t1 s by m along (a planted
               fault).
four-places    the side-wall recess at 26.5-30.5 m (1.05-1.4 m up, 0.15-1.05 m from the line) and the three stair flights
               near 3, 20.2 and 31.8 m (within 0.28 m of the line), per cloud, way out / way back; prints the recess's
               back surface along per pass and the far stair's tread spread.
stairs-sections the three stair flights, every point: a side view over the walkable width and a top view of the riser faces.
report-card    the trajectory and its cloud against what no stage of the chain optimises: the end pose against the raw
               rest scans' registration, the travel against the range changes to far surfaces, the walk against the
               step detection (the stations' placement grid), the wall angle per 10 s slice, the floor's slope on each
               flat, the stairs' two passes (the limits in REPORT_CARD below).
fixed-places   the returns of the recess's back wall and of each stair's tread levels frozen once from a reference cloud
               and its trajectory, then placed with any trajectory of that recording and read in the frozen frame: the
               gap between the passes (agreement, not placement) and each pass's move against the first trajectory."""
import argparse
import csv
import sys
from pathlib import Path

import laspy
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import cloud_from_trajectory as cft  # noqa: E402

STRAIGHT_LIMIT_M = 0.5


# ---------------------------------------------------------------- the corridor frame and its straight axis

def frame_of(traj):
    """origin (the sensor at 5 s), axis D (the walked line's main direction, the far end positive), left L, the turn
    (time of the farthest point along), and the walked line's sideways median per 0.5 m along (mx, my)"""
    t, _, P = traj
    o = P[np.searchsorted(t, 5.0)].copy()
    xy = P[:, :2] - o[:2]
    D = np.linalg.svd(xy - xy.mean(0), full_matrices=False)[2][0]
    if (xy @ D)[np.argmax(np.abs(xy @ D))] < 0:
        D = -D
    L = np.array([-D[1], D[0]])
    a_t, c_t = xy @ D, xy @ L
    turn = float(t[np.argmax(a_t)])
    edges = np.arange(np.floor(a_t.min()), np.ceil(a_t.max()) + 0.5, 0.5)
    k = np.digitize(a_t, edges) - 1
    mids = np.array([(0.5 * (edges[i] + edges[i + 1]), np.median(c_t[k == i])) for i in range(len(edges) - 1) if np.any(k == i)])
    return dict(o=o, D=D, L=L, turn=turn, mx=mids[:, 0], my=mids[:, 1])


def to_frame(X, fr):
    d = X - fr["o"]
    a = d[:, 0] * fr["D"][0] + d[:, 1] * fr["D"][1]
    c = d[:, 0] * fr["L"][0] + d[:, 1] * fr["L"][1]
    return a, c - np.interp(a, fr["mx"], fr["my"]), d[:, 2]


def walk_departure(traj):
    """how far the walked line leaves one straight axis: its sideways median per 0.5 m along (mx, my) against the
    straight line fitted to those medians (least squares), the 90th percentile and the largest of the residuals (p90_m,
    max_m), the largest single node from that line (node_max_m), and the line's length along. Measured from the walked
    line itself, not from the sensor's place at 5 s: a start rest beside the line is not a departure (R15)"""
    fr = frame_of(traj)
    xy = traj[2][:, :2] - fr["o"][:2]
    along, side = xy @ fr["D"], xy @ fr["L"]
    b, a0 = np.polyfit(fr["mx"], fr["my"], 1) if len(fr["mx"]) >= 2 else (0.0, float(fr["my"][0]))
    res = np.abs(fr["my"] - (a0 + b * fr["mx"]))
    return dict(length_m=float(along.max() - along.min()), p90_m=float(np.percentile(res, 90)), max_m=float(res.max()),
                node_max_m=float(np.abs(side - (a0 + b * along)).max()))


def require_straight(traj_or_path, force, what):
    traj = cft.load(str(traj_or_path)) if isinstance(traj_or_path, (str, Path)) else traj_or_path
    dep = walk_departure(traj)
    txt = (f"{what}: the walked line leaves its straight axis by p90 {dep['p90_m']:.2f} m (largest {dep['max_m']:.2f} m) "
           f"over {dep['length_m']:.1f} m")
    if dep["p90_m"] > STRAIGHT_LIMIT_M:
        if not force:
            raise SystemExit(txt + f", beyond {STRAIGHT_LIMIT_M:g} m: the straight-axis measures do not hold there "
                             "(--force to measure anyway)")
        print(txt + f", beyond {STRAIGHT_LIMIT_M:g} m: measured because forced; the numbers do not hold", flush=True)
    return traj


def axis_main(trajs):
    for p in trajs:
        dep = walk_departure(cft.load(str(p)))
        ok = dep["p90_m"] <= STRAIGHT_LIMIT_M
        print(f"{p}: {dep['length_m']:.1f} m along; sideways median per 0.5 m p90 {dep['p90_m']:.2f} m, largest {dep['max_m']:.2f} m; "
              f"single nodes up to {dep['node_max_m']:.2f} m: {'within' if ok else 'BEYOND'} {STRAIGHT_LIMIT_M:g} m")


# ---------------------------------------------------------------- fixed places (rec9 fixed_places.py)

RECESS = dict(a=(26.5, 30.5), z=(1.05, 1.4), c=(0.15, 1.05))
STAIRS = (3.0, 20.2, 31.8)
STAIR_HALF = 1.5
CENTRAL = 0.28


def levels_of(z, step=0.01, min_gap=0.1, top=4):
    """tread heights: the peaks of a height histogram, at least min_gap apart"""
    edges = np.arange(z.min(), z.max() + step, step)
    h, _ = np.histogram(z, edges)
    out = []
    for i in np.argsort(-h):
        zc = 0.5 * (edges[i] + edges[i + 1])
        if all(abs(zc - x) >= min_gap for x in out):
            out.append(zc)
        if len(out) == top:
            break
    return sorted(out)


def freeze(out, laz, traj_folder, force=False):
    traj = require_straight(traj_folder, force, "fixed-places freeze")
    fr = frame_of(traj)
    keep = []
    with laspy.open(laz) as r:
        for b in r.chunk_iterator(2_000_000):
            X = np.column_stack([np.asarray(b.x), np.asarray(b.y), np.asarray(b.z)])
            tp = np.asarray(b.gps_time) * 1e-9
            a, c, z = to_frame(X, fr)
            rec = (a > RECESS["a"][0]) & (a < RECESS["a"][1]) & (z > RECESS["z"][0]) & (z < RECESS["z"][1]) & (c > RECESS["c"][0]) & (c < RECESS["c"][1])
            st = (np.abs(c) < CENTRAL) & (z > -0.3) & (z < 0.55) & np.any([np.abs(a - x0) < STAIR_HALF for x0 in STAIRS], axis=0)
            m = rec | st
            keep.append((X[m], tp[m]))
    X = np.concatenate([k[0] for k in keep])
    tp = np.concatenate([k[1] for k in keep])
    a, c, z = to_frame(X, fr)
    back = tp >= fr["turn"]
    place = np.full(len(X), "", dtype="<U24")
    for p, m in (("out", ~back), ("back", back)):
        e = m & (a > RECESS["a"][0]) & (a < RECESS["a"][1]) & (z > RECESS["z"][0]) & (z < RECESS["z"][1]) & (c > RECESS["c"][0]) & (c < RECESS["c"][1])
        deep = e & (c > np.percentile(c[e], 90) - 0.05)
        place[deep] = "recess back wall"
    lv_all = {}
    for x0 in STAIRS:
        e = (np.abs(c) < CENTRAL) & (np.abs(a - x0) < STAIR_HALF) & (z > -0.3) & (z < 0.55)
        lv = levels_of(z[e])
        lv_all[x0] = lv
        for h in lv:
            place[e & (np.abs(z - h) < 0.03)] = f"stair {x0:g} tread {h:+.2f}"
    m = place != ""
    np.savez_compressed(out, X=X[m], t=tp[m], back=back[m], place=place[m], ref=np.array(str(traj_folder)),
                        **{f"frame_{k}": np.asarray(v) for k, v in fr.items()})
    names, counts = np.unique(place[m], return_counts=True)
    print(f"frozen {int(m.sum())} returns from {laz} (frame and passes from {traj_folder}, turn at {fr['turn']:.1f} s):")
    for n, k in zip(names, counts):
        print(f"  {n}: {k} (out {int((place[m] == n)[~back[m]].sum())}, back {int((place[m] == n)[back[m]].sum())})")


def measure(frozen, cases, csv_out=None):
    """-> the rows (also printed, and written to csv_out)"""
    z = np.load(frozen)
    fr = {k[6:]: z[k] for k in z.files if k.startswith("frame_")}
    X0, tp, back, place = z["X"], z["t"], z["back"], z["place"]
    ref = cft.load(str(z["ref"]))
    rows, first = [], None
    for name, folder in cases:
        target = cft.load(folder)
        if len(target[0]) != len(ref[0]) or np.max(np.abs(target[0] - ref[0])) > 1e-6:
            raise SystemExit(f"{folder}: other node times than the reference trajectory")
        X = cft.carry(X0, tp, ref, target)
        a, c, h = to_frame(X, fr)
        if first is None:
            first = (a, c, h)
        print(f"== {name}")
        for pl in sorted(set(place)):
            got = {}
            for p, m in (("out", ~back), ("back", back)):
                e = (place == pl) & m
                if e.sum() < 20:
                    continue
                r = dict(trajectory=name, place=pl, pass_=p, n=int(e.sum()), along_p10=np.percentile(a[e], 10), along_p90=np.percentile(a[e], 90),
                         along_median=np.median(a[e]), side_median=np.median(c[e]), up_median=np.median(h[e]),
                         moved_along=np.median(a[e] - first[0][e]), moved_side=np.median(c[e] - first[1][e]), moved_up=np.median(h[e] - first[2][e]))
                got[p] = r
                rows.append(r)
            txt = []
            for p, r in got.items():
                if pl.startswith("recess"):
                    txt.append(f"{p} along {r['along_p10']:.2f}-{r['along_p90']:.2f} (mid {0.5 * (r['along_p10'] + r['along_p90']):.3f}), side {r['side_median']:.3f}")
                else:
                    txt.append(f"{p} along median {r['along_median']:.3f}, spread {r['along_p90'] - r['along_p10']:.2f}")
                if name != cases[0][0]:
                    txt[-1] += f" [moved {r['moved_along'] * 100:+.1f} / {r['moved_side'] * 100:+.1f} / {r['moved_up'] * 100:+.1f} cm]"
            if len(got) == 2:
                o_, b_ = got["out"], got["back"]
                if pl.startswith("recess"):
                    gap = f"gap back-out: along mid {(0.5 * (b_['along_p10'] + b_['along_p90']) - 0.5 * (o_['along_p10'] + o_['along_p90'])) * 100:+.1f} cm, side {(b_['side_median'] - o_['side_median']) * 100:+.1f} cm"
                else:
                    gap = f"gap back-out: along median {(b_['along_median'] - o_['along_median']) * 100:+.1f} cm"
                txt.append(gap)
            print(f"  {pl}: " + "; ".join(txt))
    if csv_out:
        with open(csv_out, "w", newline="") as f:
            w = csv.writer(f)
            keys = list(rows[0])
            w.writerow([k.rstrip("_") for k in keys])
            for r in rows:
                w.writerow([f"{r[k]:.4f}" if isinstance(r[k], float) else r[k] for k in keys])
        print("written", csv_out)
    print("moved [along / sideways / up]: the median move of the same returns against the first trajectory")
    return rows


# ---------------------------------------------------------------- the walls in plan (rec9 wall_shape.py)

WS_BIN = 0.5
WS_A0, WS_A1 = 1.0, 40.0


def wall_points(laz, fr):
    out = []
    with laspy.open(laz) as r:
        for b in r.chunk_iterator(3_000_000):
            x, y, z = np.asarray(b.x) - fr["o"][0], np.asarray(b.y) - fr["o"][1], np.asarray(b.z) - fr["o"][2]
            a = x * fr["D"][0] + y * fr["D"][1]
            c = x * fr["L"][0] + y * fr["L"][1]
            m = (a > WS_A0 - 1) & (a < WS_A1 + 1) & (np.abs(c) < 3.5) & (z > 1.0) & (z < 2.0)
            out.append(np.column_stack([a[m], c[m], np.asarray(b.gps_time)[m] * 1e-9]))
    return np.concatenate(out)


def wall_lines(P, fr, sel):
    """per 0.5 m along: left and right wall's place across (nan where not found)"""
    a, c = P[sel, 0], P[sel, 1]
    path = np.interp(a, fr["mx"], fr["my"])  # the walked line's place across, to tell the sides
    edges = np.arange(WS_A0, WS_A1 + 1e-9, WS_BIN)
    k = np.digitize(a, edges) - 1
    left = np.full(len(edges) - 1, np.nan)
    right = np.full(len(edges) - 1, np.nan)
    for i in range(len(edges) - 1):
        m = k == i
        for side, out in ((1, left), (-1, right)):
            s = side * (c[m] - path[m])
            q = (s > 0.2) & (s < 2.0)
            if q.sum() < 200:
                continue
            v = c[m][q]
            h, e = np.histogram(v, bins=np.arange(v.min(), v.max() + 0.02, 0.01))
            j = np.argmax(h)
            mode = 0.5 * (e[j] + e[j + 1])
            if np.mean(np.abs(v - mode) < 0.03) >= 0.25:
                out[i] = mode
    return 0.5 * (edges[:-1] + edges[1:]), left, right


def robust_line(x, y):
    m = np.isfinite(y)
    k, b = np.polyfit(x[m], y[m], 1)
    for _ in range(5):
        r = y - (k * x + b)
        s = 1.4826 * np.nanmedian(np.abs(r[m] - np.nanmedian(r[m]))) + 1e-4
        w = m & (np.abs(r) < 3 * s)
        k, b = np.polyfit(x[w], y[w], 1)
    return k, b


def piece_directions(x, y, k_ref, length=6.0):
    out = []
    for x0 in np.arange(WS_A0, WS_A1 - length + 1e-9, length / 2):
        m = (x >= x0) & (x < x0 + length) & np.isfinite(y)
        if m.sum() < 8:
            out.append((x0, np.nan))
            continue
        k, _ = robust_line(x[m], y[m])
        out.append((x0, np.degrees(np.arctan(k) - np.arctan(k_ref))))
    return out


def wall_shape(ref, prefix, specs, force=False):
    """-> {cloud name: {pass name: dict(rms_cm, largest_cm, width_cm (median))}} (also printed; <prefix>.png)"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fr = frame_of(require_straight(ref, force, "wall-shape"))
    fig, axs = plt.subplots(len(specs), 1, figsize=(15, 3.0 * len(specs) + 0.6), sharex=True, squeeze=False)
    result = {}
    for ax, (name, laz) in zip(axs[:, 0], specs):
        P = wall_points(laz, fr)
        back = P[:, 2] >= fr["turn"]
        print(f"== {name}")
        lines = {}
        result[name] = {}
        for p, pname in ((~back, "walk to the far end"), (back, "return")):
            x, left, right = wall_lines(P, fr, p)
            lines[pname] = (x, left, right)
            centre = 0.5 * (left + right)
            k, b = robust_line(x, centre)
            res = (centre - (k * x + b)) * 100
            prof = " ".join(f"{x0:.0f}:{np.nanmedian(res[(x >= x0) & (x < x0 + 4)]):+.1f}" for x0 in np.arange(WS_A0, WS_A1, 4) if np.any(np.isfinite(res[(x >= x0) & (x < x0 + 4)])))
            print(f"  {pname}: both walls found in {int(np.isfinite(centre).sum())} of {len(x)} bins; centre line against a straight line: rms {np.sqrt(np.nanmean(res ** 2)):.1f} cm, "
                  f"largest {np.nanmax(np.abs(res)):.1f} cm at {x[np.nanargmax(np.abs(res))]:.1f} m")
            print(f"     centre line minus the straight line per 4 m [cm]: {prof}")
            for wname, w in (("left wall", left), ("right wall", right)):
                d = piece_directions(x, w, k)
                dv = np.array([v for _, v in d])
                print(f"     {wname} direction per 6 m piece [deg]: " + " ".join(f"{x0:.0f}:{v:+.2f}" for x0, v in d if np.isfinite(v))
                      + f" | spread (max-min) {np.nanmax(dv) - np.nanmin(dv):.2f}, rms {np.sqrt(np.nanmean((dv - np.nanmean(dv)) ** 2)):.2f}")
            width = (left - right) * 100
            print("     width per 4 m [cm]: " + " ".join(f"{x0:.0f}:{np.nanmedian(width[(x >= x0) & (x < x0 + 4)]):.0f}" for x0 in np.arange(WS_A0, WS_A1, 4) if np.any(np.isfinite(width[(x >= x0) & (x < x0 + 4)]))))
            result[name][pname] = dict(rms_cm=float(np.sqrt(np.nanmean(res ** 2))), largest_cm=float(np.nanmax(np.abs(res))), width_cm=float(np.nanmedian(width)))
            col = "#1f5fa8" if pname.startswith("walk") else "#d1701f"
            ax.plot(x, (left - (k * x + b)) * 100, ".", color=col, ms=4, label=f"{pname}")
            ax.plot(x, (right - (k * x + b)) * 100, ".", color=col, ms=4)
            ax.plot(x, res, "-", color=col, lw=1.2, alpha=0.8)
        xo, lo, ro = lines["walk to the far end"]
        _, lb, rb = lines["return"]
        for wname, d in (("left wall", (lb - lo) * 100), ("right wall", (rb - ro) * 100)):
            print(f"  return minus walk, {wname} across [cm]: median {np.nanmedian(d):+.1f}, median |d| {np.nanmedian(np.abs(d)):.1f}, p90 |d| {np.nanpercentile(np.abs(d), 90):.1f}, "
                  f"largest {np.nanmax(np.abs(d)):.1f} at {xo[np.nanargmax(np.abs(d))]:.1f} m")
        ax.axhline(0, color="0.4", lw=0.8)
        ax.set_ylim(-110, 110)
        ax.set_ylabel("across [cm]")
        ax.set_title(f"{name}: both walls (dots) and the centre line (line), minus the best straight line", fontsize=10, loc="left")
        ax.grid(alpha=0.3)
        ax.legend(loc="upper right", fontsize=8, ncol=2)
    axs[-1, 0].set_xlabel("distance from the start along the passage [m]  (across is enlarged about 20 times against along)")
    fig.suptitle("The corridor's walls in plan against a straight line (the corridor is straight: a straight map gives flat lines)", fontsize=12)
    fig.tight_layout()
    fig.savefig(str(prefix) + ".png", dpi=100)
    plt.close(fig)
    print("written", str(prefix) + ".png")
    return result


# ---------------------------------------------------------------- the yardstick along per moment (rec9 along_moments.py)

CELL_A, CELL_U = 0.02, 0.03
BIN_A, BIN_U = 0.25, 0.30
KEEP, SOFT, SHARE = 0.12, 0.02, 0.10
HIGH_PASS = 0.40
SLICE_S, BLOCK_SLICES, AWAY_S = 1.0, 2, 8.0
HALF_SPAN, REACH = 3.0, 1.5
LEVEL_S = 2.0
MIN_CELLS, MIN_CORR, MAX_SECOND, AT_ZERO = 8, 0.2, 0.6, 0.04
FIRM_CORR = 0.35  # to say AGREES; set after a known case: a recess doubled by 1.1 m read 0.28 at zero (typical 0.5)
SURFACES = ("left wall", "right wall", "ceiling", "floor")


def relief_points(laz, fr):
    """the returns within 2.5 m of the walked line: along, across (from the walked line), up, time [s]
    (rec9 along_witness.py `read`)"""
    out = []
    with laspy.open(laz) as r:
        for b in r.chunk_iterator(3_000_000):
            X = np.column_stack([np.asarray(b.x), np.asarray(b.y), np.asarray(b.z)])
            a, c, z = to_frame(X, fr)
            m = (np.abs(c) < 2.5) & (z > -4) & (z < 5)
            out.append(np.column_stack([a[m], c[m], z[m], np.asarray(b.gps_time)[m] * 1e-9]).astype(np.float64))
    return np.concatenate(out)


def surface_points(P, name):
    """in-plane coordinate, coordinate growing outward of the passage, selection"""
    a, c, z = P[:, 0], P[:, 1], P[:, 2]
    if name == "left wall":
        return z, c, c > 0.2
    if name == "right wall":
        return z, -c, c < -0.2
    if name == "ceiling":
        return c, z, (np.abs(c) < 0.45) & (z > 1.8)
    return c, -z, (np.abs(c) < 0.45) & (z < 0.8)


def relief_of(a, u, n):
    """relief per return (nan where its bin has no level)"""
    out = np.full(len(a), np.nan)
    if len(a) < 100:
        return out
    ia = np.floor(a / BIN_A).astype(np.int64)
    iu = np.floor(u / BIN_U).astype(np.int64)
    key = (ia - ia.min()) * 100000 + (iu - iu.min())
    order = np.argsort(key, kind="stable")
    ks, ns = key[order], n[order]
    starts = np.flatnonzero(np.r_[True, ks[1:] != ks[:-1]])
    ends = np.r_[starts[1:], len(ks)]
    rows = {}
    for s0, s1 in zip(starts, ends):
        if s1 - s0 < 30:
            continue
        v = ns[s0:s1]
        h, e = np.histogram(v, bins=np.arange(v.min(), v.max() + 0.02, 0.01))
        if len(h) == 0:
            continue
        k = np.argmax(h)
        mode = 0.5 * (e[k] + e[k + 1])
        if np.mean(np.abs(v - mode) < 0.02) >= 0.30:
            rows.setdefault(int(iu[order[s0]]), {})[int(ia[order[s0]])] = mode
    lev = {}
    for j, d in rows.items():
        for i in d:
            near = [d[i + o] for o in range(-2, 3) if i + o in d]
            if len(near) >= 3:
                lev[(i, j)] = float(np.median(near))
    if not lev:
        return out
    L = np.array([lev.get((i, j), np.nan) for i, j in zip(ia.tolist(), iu.tolist())])
    r = L - n
    r[np.abs(r) >= KEEP] = np.nan
    return r


def cells_of(P, turn=None):
    """per return with relief: flat cell index, sign (+1 stands out, -1 lies in, 0), time; and the grid's shape.
    The level a return is read against comes from the returns of its own LEVEL_S seconds only, so a moment that is
    placed wrongly along carries its relief with it (a level shared by the whole walk is attached to the map and makes
    any two moments look alike at zero shift)."""
    a_all, t_all = P[:, 0], P[:, 3]
    a0 = np.floor(a_all.min())
    na = int(np.ceil((a_all.max() - a0) / CELL_A)) + 1
    chunk = np.floor((t_all - t_all.min()) / LEVEL_S).astype(np.int64)
    col0, parts = 0, []
    for surf in SURFACES:
        u, n, sel = surface_points(P, surf)
        if sel.sum() < 100:
            continue
        u0 = np.floor(np.percentile(u[sel], 0.5) / CELL_U) * CELL_U
        nu = int(np.ceil((np.percentile(u[sel], 99.5) - u0) / CELL_U)) + 1
        idx = np.flatnonzero(sel)
        idx = idx[np.argsort(chunk[idx], kind="stable")]
        cuts = np.flatnonzero(np.r_[True, np.diff(chunk[idx]) != 0, True])
        for c0, c1 in zip(cuts[:-1], cuts[1:]):
            m = idx[c0:c1]
            r = relief_of(a_all[m], u[m], n[m])
            ok = np.isfinite(r)
            if not ok.any():
                continue
            i = np.floor((a_all[m][ok] - a0) / CELL_A).astype(np.int64)
            j = np.floor((u[m][ok] - u0) / CELL_U).astype(np.int64)
            inside = (j >= 0) & (j < nu) & (i >= 0) & (i < na)
            sign = (r[ok] > SOFT).astype(np.int8) - (r[ok] < -SOFT).astype(np.int8)
            parts.append((i[inside], col0 + j[inside], sign[inside], t_all[m][ok][inside]))
        col0 += nu
    i = np.concatenate([p[0] for p in parts])
    j = np.concatenate([p[1] for p in parts])
    return i * col0 + j, np.concatenate([p[2] for p in parts]), np.concatenate([p[3] for p in parts]), (na, col0), a0


def image(s, n):
    """share standing out minus share lying in, less the noise, then high-passed along (nan where unseen)"""
    img = np.full(s.shape, np.nan)
    seen = n >= 2
    share = np.zeros(s.shape)
    share[seen] = s[seen] / n[seen]
    v = np.sign(share) * np.maximum(np.abs(share) - SHARE, 0)
    k = int(round(HIGH_PASS / CELL_A)) | 1
    h = k // 2
    cv = np.cumsum(np.vstack([np.zeros((1, s.shape[1])), np.where(seen, v, 0.0)]), axis=0)
    cn = np.cumsum(np.vstack([np.zeros((1, s.shape[1])), seen.astype(float)]), axis=0)
    idx = np.arange(s.shape[0])
    lo, hi = np.clip(idx - h, 0, s.shape[0]), np.clip(idx + h + 1, 0, s.shape[0])
    mean = (cv[hi] - cv[lo]) / np.maximum(cn[hi] - cn[lo], 1)
    out = v - mean
    out[np.abs(out) < 0.02] = 0.0
    img[seen] = out[seen]
    return img


def best_shift(A, B, i0, i1):
    """A (the moment) rows i0:i1 against B (the others) shifted; returns (d_m, corr, second, cells_a, cells_b, why)"""
    K = int(round(REACH / CELL_A))
    a = A[i0:i1]
    cs = np.full(2 * K + 1, np.nan)
    ca = cb = 0
    for q, k in enumerate(range(-K, K + 1)):
        if i0 - k < 0 or i1 - k > B.shape[0]:
            continue
        b = B[i0 - k:i1 - k]  # the others' thing at x appears in the moment at x + k cells
        m = np.isfinite(a) & np.isfinite(b)
        na_, nb_ = int(np.sum(a[m] != 0)), int(np.sum(b[m] != 0))
        ca, cb = max(ca, na_), max(cb, nb_)
        if na_ < MIN_CELLS or nb_ < MIN_CELLS:
            continue
        x, y = a[m] - a[m].mean(), b[m] - b[m].mean()
        den = np.sqrt(np.sum(x * x) * np.sum(y * y))
        if den > 0:
            cs[q] = np.sum(x * y) / den
    if np.all(np.isnan(cs)):
        return None, None, None, ca, cb, "too little relief"
    q = int(np.nanargmax(cs))
    c1 = float(cs[q])
    shift = (np.arange(len(cs)) - K) * CELL_A
    far = np.abs(shift - shift[q]) > 0.10
    c2 = float(np.nanmax(np.where(far, cs, np.nan))) if np.any(far & np.isfinite(cs)) else float("nan")
    d = float(shift[q])
    if c1 < MIN_CORR:
        return d, c1, c2, ca, cb, "no shift matches"
    if abs(d) <= AT_ZERO:
        if np.isfinite(c2) and c2 >= MAX_SECOND * c1:
            return d, c1, c2, ca, cb, "ambiguous"
        return (d, c1, c2, ca, cb, "agrees") if c1 >= FIRM_CORR else (d, c1, c2, ca, cb, "weak match at zero")
    zero = np.abs(shift) <= AT_ZERO
    if not np.any(zero & np.isfinite(cs)):
        return d, c1, c2, ca, cb, "the rest does not see this place"  # nothing to compare with where the moment stands
    c0 = float(np.nanmax(np.where(zero, cs, np.nan)))
    return (d, c1, c2, ca, cb, "ambiguous") if c0 >= MAX_SECOND * c1 else (d, c1, c2, ca, cb, "off")


def moments(P, turn):
    """P (n, 4): along, across (from the walked line), up, time. One row per moment of the walk."""
    cell, sign, t, shape, a0 = cells_of(P, turn)
    size = shape[0] * shape[1]
    k = np.floor((t - t.min()) / SLICE_S).astype(int)
    nk = int(k.max()) + 1
    order = np.argsort(k, kind="stable")
    cell, sign, k = cell[order], sign[order], k[order]
    bounds = np.searchsorted(k, np.arange(nk + 1))
    tot_s = np.bincount(cell, weights=sign, minlength=size)
    tot_n = np.bincount(cell, minlength=size).astype(float)

    def acc(k0, k1):
        s0, s1 = bounds[max(k0, 0)], bounds[min(k1, nk)]
        c = cell[s0:s1]
        return np.bincount(c, weights=sign[s0:s1], minlength=size), np.bincount(c, minlength=size).astype(float), c

    away = int(round(AWAY_S / SLICE_S))
    rows = []
    for k0 in range(0, nk - BLOCK_SLICES + 1):
        bs, bn, c = acc(k0, k0 + BLOCK_SLICES)
        row = dict(t0=t.min() + k0 * SLICE_S, t1=t.min() + (k0 + BLOCK_SLICES) * SLICE_S, verdict="unjudged", d_m=None, corr=None, second=None,
                   cells=0, cells_others=0, along_m=None, why="too little relief")
        if len(c) >= 200:
            ia = c // shape[1]
            mid = int(np.median(ia))
            half = int(round(HALF_SPAN / CELL_A))
            i0 = max(int(np.percentile(ia, 5)), mid - half, 0)
            i1 = min(int(np.percentile(ia, 95)) + 1, mid + half, shape[0])
            es, en, _ = acc(k0 - away, k0 + BLOCK_SLICES + away)
            A = image(bs.reshape(shape), bn.reshape(shape))
            B = image((tot_s - es).reshape(shape), (tot_n - en).reshape(shape))
            d, c1, c2, ca, cb, why = best_shift(A, B, i0, i1)
            row.update(d_m=d, corr=c1, second=c2, cells=ca, cells_others=cb, along_m=a0 + mid * CELL_A, why=why)
            if why in ("agrees", "off"):
                row["verdict"], row["why"] = why, ""
        rows.append(row)
    return rows


def stretches(rows, limit=0.05):
    """runs of consecutive judged moments off by more than the limit: (t0, t1, median d, n)"""
    out, cur = [], []
    for r in rows:
        if r["verdict"] == "off":
            cur.append(r)
        else:
            if cur:
                out.append((cur[0]["t0"], cur[-1]["t1"], float(np.median([x["d_m"] for x in cur])), len(cur)))
            cur = []
    if cur:
        out.append((cur[0]["t0"], cur[-1]["t1"], float(np.median([x["d_m"] for x in cur])), len(cur)))
    return out


def summary_line(name, rows):
    n = len(rows)
    ok = sum(r["verdict"] == "agrees" for r in rows)
    off = [r for r in rows if r["verdict"] == "off"]
    why = {}
    for r in rows:
        if r["verdict"] == "unjudged":
            why[r["why"]] = why.get(r["why"], 0) + 1
    return (f"{name}: of {n} moments {ok} agree with the rest within 4 cm ({ok / n * 100:.0f} %), {len(off)} are off ({len(off) / n * 100:.0f} %"
            + (f", up to {max(abs(r['d_m']) for r in off) * 100:.0f} cm" if off else "") + f"), {n - ok - len(off)} unjudged ({(n - ok - len(off)) / n * 100:.0f} %); unjudged: "
            + ", ".join(f"{k} {v}" for k, v in sorted(why.items())))


def along_moments(ref, prefix, specs, plant=None, force=False):
    """-> {cloud name: rows} (summaries printed; <prefix>.csv and <prefix>.png)"""
    fr = frame_of(require_straight(ref, force, "along-moments"))
    allrows, names = {}, []
    for nm, laz in specs:
        P = relief_points(laz, fr)
        if plant:
            m = (P[:, 3] >= plant[0]) & (P[:, 3] < plant[1])
            P[m, 0] += plant[2]
        rows = moments(P, float(fr["turn"]))
        allrows[nm] = rows
        names.append(nm)
        print(summary_line(nm, rows), flush=True)
        st = stretches(rows)
        print("   off (time: d, moments): " + ("; ".join(f"{a:.0f}-{b:.0f} s: {d * 100:+.0f} cm ({n})" for a, b, d, n in st) if st else "none"), flush=True)
    with open(str(prefix) + ".csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["cloud", "t0", "t1", "along_m", "verdict", "d_m", "corr", "second", "cells", "cells_others", "why"])
        for nm in names:
            for r in allrows[nm]:
                fm = lambda v, p: "" if v is None or (isinstance(v, float) and np.isnan(v)) else f"{v:.{p}f}"  # noqa: E731
                w.writerow([nm, f"{r['t0']:.1f}", f"{r['t1']:.1f}", fm(r["along_m"], 2), r["verdict"], fm(r["d_m"], 2), fm(r["corr"], 2), fm(r["second"], 2),
                            r["cells"], r["cells_others"], r["why"]])
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(len(names), 1, figsize=(15, 2.2 * len(names) + 0.8), sharex=True, squeeze=False)
    for ax, nm in zip(axs[:, 0], names):
        rows = allrows[nm]
        for r in rows:
            if r["verdict"] == "unjudged":
                ax.axvspan(r["t0"] + 0.5, r["t1"] - 0.5, color="0.90", lw=0)
        ax.axhspan(-4, 4, color="#dfeedd", zorder=0)
        for v, col in (("agrees", "#1f5fa8"), ("off", "#c0392b")):
            j = [r for r in rows if r["verdict"] == v]
            ax.plot([0.5 * (r["t0"] + r["t1"]) for r in j], [r["d_m"] * 100 for r in j], "o", color=col, ms=3.5 if v == "agrees" else 5)
        ax.axhline(0, color="0.3", lw=0.8)
        ax.axvline(float(fr["turn"]), color="0.5", lw=0.8, ls="--")
        ax.set_ylim(-125, 125)
        ax.set_ylabel("off along [cm]")
        ax.set_title(summary_line(nm, rows).split("; unjudged")[0], fontsize=9.5, loc="left")
        ax.grid(alpha=0.3)
    axs[-1, 0].set_xlabel("time of the walk [s] (blue: agrees; red: off; grey: unjudged; dashed: the turn)")
    fig.suptitle("Each 4 s of the walk against the rest of the recording: how far along it draws the passage's small relief off", fontsize=12)
    fig.tight_layout()
    fig.savefig(str(prefix) + ".png", dpi=100)
    plt.close(fig)
    print("written", str(prefix) + ".csv", str(prefix) + ".png")
    return allrows


# ---------------------------------------------------------------- the four places (rec9 four_places.py)

def places_points(laz, fr):
    """every third return: along, across (from the walked line), up; way back or not"""
    out = []
    with laspy.open(laz) as r:
        for b in r.chunk_iterator(2_000_000):
            X = np.column_stack([np.asarray(b.x)[::3], np.asarray(b.y)[::3], np.asarray(b.z)[::3]])
            a, c, z = to_frame(X, fr)
            out.append(np.column_stack([a, c, z, np.asarray(b.gps_time)[::3] * 1e-9]))
    a, c, z, tp = np.concatenate(out).T
    return a, c, z, tp >= fr["turn"]


def four_places(out, cases, force=False):
    """cases: (name, cloud, trajectory). -> {name: [number texts]} (printed; the picture to `out`)"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(len(cases), 4, figsize=(22, 4.2 * len(cases)), squeeze=False)
    result = {}
    for row, (name, laz, traj) in enumerate(cases):
        fr = frame_of(require_straight(traj, force, f"four-places {name}"))
        a, c, z, back = places_points(Path(laz), fr)
        central = np.abs(c) < 0.28
        nums = []
        for col, x0 in enumerate((28.5, 3.0, 20.2, 31.8)):
            ax = axs[row, col]
            for sel_b, colour, label in ((~back, "#165ca3", "way out"), (back, "#cf4d20", "way back")):
                if x0 == 28.5:
                    e = sel_b & (a > 26.5) & (a < 30.5) & (z > 1.05) & (z < 1.4) & (c > 0.15) & (c < 1.05)
                    u = c
                else:
                    e = sel_b & central & (np.abs(a - x0) < 1.5) & (z > -0.3) & (z < 0.55)
                    u = z
                i = np.flatnonzero(e)
                i = i[:: max(1, len(i) // 20000)]
                ax.scatter(a[i], u[i], s=0.8, alpha=0.25, color=colour, linewidths=0, label=label)
            ax.grid(alpha=0.25)
            ax.set_title(f"{name}: " + ("side-wall recess, from the top" if x0 == 28.5 else f"stairs near {x0:.0f} m, from the side"), fontsize=10)
            ax.set_xlabel("along the passage (m)")
            ax.set_ylabel("right of the walked line (m)" if x0 == 28.5 else "height (m)")
        # numbers: the recess (its back surface: the farthest 0.05 m band from the line) per pass, the far stair's tread spread
        for p, m in (("out", ~back), ("back", back)):
            e = m & (a > 26.5) & (a < 30.5) & (z > 1.05) & (z < 1.4) & (c > 0.15) & (c < 1.05)
            if e.sum() > 50:
                cc = c[e]
                deep = e.copy()
                deep[e] = cc > np.percentile(cc, 90) - 0.05
                nums.append(f"recess {p} {np.percentile(a[deep], 10):.2f}-{np.percentile(a[deep], 90):.2f} m")
            for h in (0.06, 0.24):
                e = m & central & (np.abs(a - 31.8) < 1.6) & (np.abs(z - h) < 0.03)
                if e.sum() > 30:
                    nums.append(f"far tread {h:.2f} {p}: median {np.median(a[e]):.2f}, spread {np.percentile(a[e], 90) - np.percentile(a[e], 10):.2f} m")
        print(name + ": " + "; ".join(nums), flush=True)
        result[name] = nums
        axs[row, 0].legend(loc="lower left", markerscale=12, fontsize=9)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    plt.close(fig)
    print("written", out)
    return result


# ---------------------------------------------------------------- the stairs in section (rec9 stairs_sections.py)

STAIR_TREADS = ((3.1, (-0.14, 0.01, 0.19, 0.38)), (20.3, (0.39, 0.19, 0.01, -0.17)), (31.85, (-0.14, 0.04, 0.22, 0.41)))
STAIR_VIEW_HALF = 1.6


def stairs_points(laz, fr):
    out = []
    with laspy.open(laz) as r:
        for b in r.chunk_iterator(2_000_000):
            x, y, z = np.asarray(b.x) - fr["o"][0], np.asarray(b.y) - fr["o"][1], np.asarray(b.z) - fr["o"][2]
            a = x * fr["D"][0] + y * fr["D"][1]
            keep = (z > -0.45) & (z < 0.7) & np.any([np.abs(a - s[0]) < STAIR_VIEW_HALF for s in STAIR_TREADS], axis=0)
            c = x[keep] * fr["L"][0] + y[keep] * fr["L"][1]
            out.append(np.column_stack([a[keep], c, z[keep], np.asarray(b.gps_time)[keep] * 1e-9]))
    a, c, z, tp = np.concatenate(out).T
    return a, c - np.interp(a, fr["mx"], fr["my"]), z, tp


def stairs_sections(out, cases, force=False):
    """cases: (name, cloud, trajectory). -> {(name, stair, pass): points seen} (printed; the picture to `out`)"""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(2 * len(cases), 3, figsize=(24, 9.5 * len(cases)), squeeze=False)
    result = {}
    for row, (name, laz, traj) in enumerate(cases):
        tr = require_straight(traj, force, f"stairs-sections {name}")
        fr = frame_of(tr)
        a, c, z, tp = stairs_points(Path(laz), fr)
        t0 = tr[0][0]
        back = tp >= fr["turn"]
        for col, (x0, treads) in enumerate(STAIR_TREADS):
            near = np.abs(a - x0) < STAIR_VIEW_HALF
            riser = np.all([np.abs(z - h) > 0.035 for h in treads], axis=0) & (z > min(treads) + 0.035) & (z < max(treads) - 0.035)
            for kind, ax in (("side", axs[2 * row, col]), ("top", axs[2 * row + 1, col])):
                for m, colour, label in ((~back, "#165ca3", "way out"), (back, "#cf4d20", "way back")):
                    e = m & near & ((np.abs(c) < 0.45) if kind == "side" else (riser & (np.abs(c) < 1.1)))
                    i = np.flatnonzero(e)
                    i = i[:: max(1, len(i) // 60000)]
                    ax.scatter(a[i], z[i] if kind == "side" else c[i], s=0.6, alpha=0.2, color=colour, linewidths=0, label=label)
                    if kind == "side":
                        seen = tp[m & near & (np.abs(c) < 0.45)] - t0
                        result[(name, x0, label)] = len(seen)
                        if len(seen):
                            print(f"{name}: stair {x0:.1f} m {label}: points captured {np.percentile(seen, 1):.1f}-{np.percentile(seen, 99):.1f} s (script time), {len(seen)} points", flush=True)
                ax.grid(alpha=0.25)
                ax.set_xlabel("along the passage (m)")
                ax.set_ylabel("height (m)" if kind == "side" else "across (m), riser faces only")
                ax.set_title(f"{name}: stairs near {x0:.0f} m, " + ("from the side, |across| < 0.45 m" if kind == "side" else "riser faces from the top"), fontsize=10)
        axs[2 * row, 0].legend(markerscale=12, loc="lower right")
    fig.tight_layout()
    fig.savefig(out, dpi=95)
    plt.close(fig)
    print("written", out)
    return result


# ---------------------------------------------------------------- the report card (rec9 report_card.py)

REPORT_CARD_TITLE = "Recording 9's report card (revisit-joint-fit task 2.33): a trajectory and its cloud against what no stage of the chain optimises."
TURN_S = 136.8
END_REF = (0.129, 33.2)
TRAVEL = [((34.75, 43.75), 5.41, 0.3), ((43.75, 59.75), 5.65, 0.5), ((34.75, 137.25), 37.7, 1.0)]
FLATS = [(5.0, 18.0), (23.0, 29.5), (34.5, 37.5)]
CARD_STAIRS = [3.0, 20.3, 31.8]
PASS_D = np.array([0.0650, 0.9979])  # recording 9's stretch direction (stations log; rec9 pass_yaw.py)


def best_yaw(x, y):
    """the wall direction [deg] within 10 deg of PASS_D that stacks the returns most sharply across (rec9 pass_yaw.py)"""
    base = np.degrees(np.arctan2(PASS_D[1], PASS_D[0]))
    best = (-1.0, None)
    for coarse in (np.arange(-10, 10.001, 0.1), None):
        grid = coarse if coarse is not None else np.arange(best[1] - 0.15, best[1] + 0.151, 0.01)
        for a in grid:
            th = np.radians(base + a)
            u = -np.sin(th) * x + np.cos(th) * y  # across the candidate direction
            h = np.bincount(np.floor((u - u.min()) / 0.03).astype(np.int64))
            s = float(np.sum((h / len(u)) ** 2))
            if s > best[0]:
                best = (s, float(a))
    return base + best[1], best[0]


def mark(ok):
    return "pass" if ok else "FAIL"


def card_load(traj, laz):
    t, R, p = traj
    o = p[np.searchsorted(t, 5.0)].copy()
    xy = p[:, :2] - o[:2]
    D = np.linalg.svd(xy - xy.mean(0), full_matrices=False)[2][0]
    if (xy @ D)[np.argmax(np.abs(xy @ D))] < 0:
        D = -D
    L = np.array([-D[1], D[0]])
    xs, ys, zs, ts = [], [], [], []
    with laspy.open(laz) as r:
        for b in r.chunk_iterator(4_000_000):
            xs.append(np.asarray(b.x)[::3]); ys.append(np.asarray(b.y)[::3]); zs.append(np.asarray(b.z)[::3])  # noqa: E702
            ts.append(np.asarray(b.gps_time)[::3] * 1e-9)
    x, y, z, tp = map(np.concatenate, (xs, ys, zs, ts))
    a = (x - o[0]) * D[0] + (y - o[1]) * D[1]
    c = (x - o[0]) * L[0] + (y - o[1]) * L[1]
    k = np.clip(np.searchsorted(t, tp), 0, len(t) - 1)
    sa = (p[k, :2] - o[:2]) @ D
    sc = (p[k, :2] - o[:2]) @ L
    return dict(t=t, R=R, p=p, o=o, D=D, L=L, x=x, y=y, z=z - o[2], tp=tp, a=a, c=c - sc, sa=sa, sz=p[k, 2] - o[2])


def along(v, times):
    i = np.clip(np.searchsorted(v["t"], times), 0, len(v["t"]) - 1)
    return (v["p"][i, :2] - v["o"][:2]) @ v["D"]


def blocks(mask):
    e = np.flatnonzero(np.diff(np.concatenate([[0], mask.astype(np.int8), [0]])))
    return list(zip(e[::2], e[1::2]))


def card(name, v, grid, kind, st_x):
    rows = []
    # end pose
    t, R, p = v["t"], v["R"], v["p"]
    if t[0] > 5.0 or t[-1] < 225.0:
        rows.append(("end pose", f"NOT MEASURED (the trajectory covers {t[0]:.1f}-{t[-1]:.1f} s, not 5-225 s)", "-"))
    else:
        a, b = np.searchsorted(t, 5.0), np.searchsorted(t, 225.0)
        Rr = R[a].T @ R[b]
        d = float(np.linalg.norm(p[b] - p[a]))
        rot = float(np.degrees(np.arccos(np.clip((np.trace(Rr) - 1) / 2, -1, 1))))
        rows.append(("end pose", f"{d:.3f} m, {rot:.2f} deg", mark(abs(d - END_REF[0]) <= 0.05 and abs(rot - END_REF[1]) <= 0.5)))
    # travel
    for (t0, t1), ref, tol in TRAVEL:
        if t0 < t[0] or t1 > t[-1]:
            rows.append((f"travel {t0:g}-{t1:g} s (ref {ref:+.2f})", f"NOT MEASURED (the trajectory covers {t[0]:.1f}-{t[-1]:.1f} s)", "-"))
            continue
        dv = float(np.diff(along(v, np.array([t0, t1])))[0])
        rows.append((f"travel {t0:g}-{t1:g} s (ref {ref:+.2f})", f"{dv:+.2f} m", mark(abs(dv - ref) <= tol)))
    # walk
    ag = along(v, grid)
    still = np.isin(kind, ["standing", "rest"])
    worst_still, n_still = 0.0, 0
    for s, e in blocks(still):
        if (e - s) * 0.1 >= 1.0:
            mv = abs(ag[min(e, len(ag) - 1)] - ag[s])
            worst_still = max(worst_still, mv)
            n_still += mv > 0.7
    walk = kind == "walk"
    back, fast = [], 0
    for i in range(len(grid) - 20):
        if walk[i:i + 20].all() and not (TURN_S - 3.0 < grid[i + 20] and grid[i] < TURN_S + 3.0):
            dv = ag[i + 20] - ag[i]
            sgn = 1.0 if grid[i] < TURN_S else -1.0
            if sgn * dv < -0.3:
                back.append((grid[i], dv))
    for i in range(len(grid) - 10):
        if walk[i:i + 10].all() and abs(ag[i + 10] - ag[i]) > 2.0:
            fast += 1
    first_back = f"; first at {back[0][0]:.1f} s ({back[0][1]:+.2f} m)" if back else ""
    rows.append(("walk: travel while standing", f"{n_still} blocks > 0.7 m, largest {worst_still:.2f} m", mark(n_still == 0)))
    rows.append(("walk: backwards while walking", f"{len(back)} spans of 2 s > 0.3 m{first_back}", mark(len(back) == 0)))
    rows.append(("walk: faster than 2 m/s", f"{fast} spans of 1 s", mark(fast == 0)))
    # walls
    near = ((v["a"] - v["sa"]) ** 2 + v["c"] ** 2 <= 36.0) & (v["z"] - v["sz"] > -1.2) & (v["z"] - v["sz"] < 0.3)
    yaws = []
    for s0 in np.arange(35.0, 195.0, 10.0):
        sel = near & (v["tp"] >= s0) & (v["tp"] < s0 + 10.0)
        if sel.sum() > 2000:
            yaws.append(best_yaw(v["x"][sel], v["y"][sel])[0])
    if yaws:
        spread = float(np.max(yaws) - np.min(yaws))
        rows.append(("walls: angle spread over 10 s slices", f"{spread:.2f} deg ({len(yaws)} slices)", mark(spread <= 1.0)))
    else:
        rows.append(("walls: angle spread over 10 s slices", "NOT MEASURED (no slice with enough wall returns)", "-"))
    # floor
    central = np.abs(v["c"]) < 0.28
    floor = central & (v["z"] < v["sz"] - 0.8) & (v["z"] > v["sz"] - 2.2) & (np.abs(v["a"] - v["sa"]) <= 1.2)
    for lo, hi in FLATS:
        for pname, sel_t in (("out", grid < TURN_S), ("back", grid >= TURN_S)):
            ts = grid[sel_t & (st_x >= lo) & (st_x <= hi)]
            if len(ts) < 10:
                rows.append((f"floor {lo:g}-{hi:g} m {pname}", "NOT MEASURED", "-"))
                continue
            inside = np.zeros(len(v["tp"]), bool)
            for s, e in blocks(np.isin(np.round(grid, 2), np.round(ts, 2))):
                inside |= (v["tp"] >= grid[s]) & (v["tp"] < grid[min(e, len(grid) - 1)])
            m = floor & inside
            if m.sum() < 500:
                rows.append((f"floor {lo:g}-{hi:g} m {pname}", "NOT MEASURED", "-"))
                continue
            edges = np.arange(v["a"][m].min(), v["a"][m].max() + 0.25, 0.25)
            k = np.digitize(v["a"][m], edges)
            bx, bz = [], []
            for i in np.unique(k):
                q = k == i
                if q.sum() >= 20:
                    bx.append(np.median(v["a"][m][q])); bz.append(np.median(v["z"][m][q]))  # noqa: E702
            if len(bx) < 4:
                rows.append((f"floor {lo:g}-{hi:g} m {pname}", f"NOT MEASURED ({len(bx)} bins of 0.25 m with 20 returns, 4 needed)", "-"))
                continue
            slope = float(np.degrees(np.arctan(np.polyfit(bx, bz, 1)[0])))
            rows.append((f"floor {lo:g}-{hi:g} m {pname}", f"slope {slope:+.2f} deg", mark(abs(slope) <= 0.3)))
    # stairs
    band = central & (v["z"] > -0.45) & (v["z"] < 0.85)
    for xs_ in CARD_STAIRS:
        i = np.flatnonzero((grid < TURN_S) & (st_x >= xs_))
        if not len(i):
            rows.append((f"stairs near {xs_:g} m", "NOT MEASURED (the placement never reaches it on the way out)", "-"))
            continue
        a0 = float(along(v, np.array([grid[i[0]]]))[0])
        prof = []
        bins = np.arange(a0 - 2.0, a0 + 2.0, 0.05)
        for m in (band & (v["tp"] < TURN_S), band & (v["tp"] >= TURN_S)):
            idx = np.digitize(v["a"][m], bins)
            zz = v["z"][m]
            prof.append(np.array([np.median(zz[idx == j]) if (idx == j).sum() >= 10 else np.nan for j in range(1, len(bins))]))
        po, pb = prof
        best = (np.inf, 0.0)
        for s in range(-30, 31):
            if s >= 0:
                dd = np.abs(po[:len(po) - s] - pb[s:]) if s else np.abs(po - pb)
            else:
                dd = np.abs(po[-s:] - pb[:s])
            if np.isfinite(dd).sum() >= 20:
                best = min(best, (float(np.nanmean(dd)), s * 0.05))
        both = np.isfinite(po) & np.isfinite(pb)
        if not np.isfinite(best[0]) or not both.any():
            rows.append((f"stairs near {xs_:g} m", f"NOT MEASURED ({both.sum()} bins of 5 cm seen on both passes, 20 needed to shift)", "-"))
            continue
        d0 = float(np.mean(np.abs(po - pb)[both]))
        rows.append((f"stairs near {xs_:g} m", f"best shift {best[1]:+.2f} m, difference unshifted {d0:.3f} m",
                     mark(abs(best[1]) <= 0.10 and d0 <= 0.03)))
    return rows


def report_card(placement, out, cases, force=False):
    """cases: (name, trajectory, cloud). placement: the stations' placement_0.csv (t, kind, x).
    -> {name: rows} (printed; written to `out`)"""
    with open(placement, newline="") as f:
        pl = list(csv.DictReader(f))
    grid = np.array([float(r["t"]) for r in pl])
    kind = np.array([r["kind"] for r in pl])
    st_x = np.array([float(r["x"]) for r in pl])
    cards = {}
    for name, traj, laz in cases:
        v = card_load(require_straight(traj, force, f"report-card {name}"), Path(laz))
        cards[name] = card(name, v, grid, kind, st_x)
        print(f"{name}: done", flush=True)
    names = list(cards)
    checks = [r[0] for r in cards[names[0]]]
    lines = [REPORT_CARD_TITLE, ""]
    w = max(len(c) for c in checks)
    for n in names:
        fails = sum(1 for r in cards[n] if r[2] == "FAIL")
        unmeasured = sum(1 for r in cards[n] if r[2] == "-")
        lines.append(f"== {n}: {fails} of {len(cards[n])} fail, {unmeasured} not measured")
        for c, val, ok in cards[n]:
            lines.append(f"  {c:<{w}}  {ok:4s}  {val}")
    Path(out).write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    return cards


# ---------------------------------------------------------------- the command line

def named(specs, parts):
    """'name=a' or 'name=a,b' -> (name, a) or (name, a, b)"""
    out = []
    for s in specs:
        if "=" not in s:
            raise SystemExit(f"{s}: expected <name>=<path>" + (",<path>" if parts == 2 else ""))
        n, rest = s.split("=", 1)
        bits = rest.split(",", 1) if parts == 2 else [rest]
        if len(bits) != parts:
            raise SystemExit(f"{s}: expected <name>=<path>,<path>")
        out.append((n, *bits))
    return out


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("axis", help="the walked line's departure from its straight axis")
    p.add_argument("trajectory", nargs="+")
    for name in ("wall-shape", "along-moments"):
        p = sub.add_parser(name)
        p.add_argument("reference")
        p.add_argument("prefix")
        p.add_argument("clouds", nargs="+", metavar="name=cloud.laz")
        p.add_argument("--force", action="store_true")
        if name == "along-moments":
            p.add_argument("--plant", type=float, nargs=3, metavar=("T0", "T1", "SHIFT_M"))
    for name in ("four-places", "stairs-sections"):
        p = sub.add_parser(name)
        p.add_argument("out")
        p.add_argument("cases", nargs="+", metavar="name=cloud.laz,trajectory")
        p.add_argument("--force", action="store_true")
    p = sub.add_parser("report-card")
    p.add_argument("placement", help="the stations' placement_0.csv (the step detection's grid)")
    p.add_argument("out")
    p.add_argument("cases", nargs="+", metavar="name=trajectory,cloud.laz")
    p.add_argument("--force", action="store_true")
    p = sub.add_parser("fixed-places")
    fsub = p.add_subparsers(dest="what", required=True)
    q = fsub.add_parser("freeze")
    q.add_argument("frozen")
    q.add_argument("laz")
    q.add_argument("trajectory")
    q.add_argument("--force", action="store_true")
    q = fsub.add_parser("measure")
    q.add_argument("frozen")
    q.add_argument("cases", nargs="+", metavar="name=trajectory")
    q.add_argument("--csv")
    a = ap.parse_args(argv)
    if a.cmd == "axis":
        axis_main(a.trajectory)
    elif a.cmd == "wall-shape":
        wall_shape(a.reference, a.prefix, named(a.clouds, 1), a.force)
    elif a.cmd == "along-moments":
        along_moments(a.reference, a.prefix, named(a.clouds, 1), tuple(a.plant) if a.plant else None, a.force)
    elif a.cmd == "four-places":
        four_places(a.out, named(a.cases, 2), a.force)
    elif a.cmd == "stairs-sections":
        stairs_sections(a.out, named(a.cases, 2), a.force)
    elif a.cmd == "report-card":
        report_card(a.placement, a.out, named(a.cases, 2), a.force)
    elif a.what == "freeze":
        freeze(a.frozen, a.laz, a.trajectory, a.force)
    else:
        measure(a.frozen, named(a.cases, 1), a.csv)


if __name__ == "__main__":
    main()
