"""Every surface's reflectivity pattern as a measurement of a scan's place: the prototype of change surface-pattern-hold
(design D2-D4, gates P1-P6 of D12). Python on a saved result; no dMapper run.

  python tools/surface_pattern.py measure <result> --from T0 --to T1 --out answers.npz
         [--value raw|normalized] [--cell 0.10] [--search 0.8] [--plants 2] [--seed 1] [--every 0.4]
      Every --every seconds a scan of --scan seconds (0.4) is measured against the --reference seconds (2.9) before it,
      both placed by the result's own trajectory. The scan is moved by a planted shift (up to --plant m per axis, 0.6)
      and searched for over a box of +-search m: three sets per scan, "true" (the shift inside the box), "outside"
      (1.2 m off along one axis: outside the box) and "shuffled" (the scan's values shuffled). Each answer's whole
      score surface (common cells n and correlation rho per shift) is saved, so the constants of D3-D4 are chosen
      without a new search. Seconds from the result's first node. Scans slower than 0.15 m in 0.4 s are left out.
  python tools/surface_pattern.py judge <answers.npz>... [--floor-sigma 0.015] [--e0 X] [--csv table.csv]
      Reads every answer with the constants given, in the three forms of D4 (full, curvature only, spread only), and
      prints the gates P1-P4 per file and form and the reports of P6.
  python tools/surface_pattern.py export <result> --from T0 --to T1 --every S --out <folder>
      Scans with this tool's answers, for the C++ port's check (tests/surface_pattern_test.cpp).
  python tools/surface_pattern.py chain <result> --from T0 --to T1 [--speed-scale 1.0] [--value raw|normalized]
      Gate P5: scans placed one after the other by the pattern alone, each against the chain's own last eight; the
      chain's guess is its own last velocity (the first one the result's, times --speed-scale), the scan's shape and
      turn the result's. Prints the chain's length and its end against the result's.

The picture (D2): every point within --max-range (10 m) of its node, in cells of --cell on the world's lattice, cut
12.8 m around the scan's middle; a cell's value is the mean reflectivity of its points minus the mean of the occupied
cells in the 7 x 7 x 7 around it. The correlation over the cells both pictures have (Pearson, as the floor version's).
Reading (D3): V = median over the box of n rho^2 / 0.455; L = n / (2 V) * -ln(1 - max(rho, 0)^2). (D4): the place is the
best shift moved by a quadratic through its 26 neighbours; the covariance is the quadratic's inverse curvature (at most
cell^2 / 12 per axis) plus the spread of exp(L) over the box plus floor^2; the information is its inverse minus the
box's, times q = E / (E + E0) (E: the mean of exp(L) over the box) and the share of exp(L) not in the three outer
layers; directions weaker than sigma 1 m are zero.

Needs numpy, scipy and laspy."""
import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np
from scipy import ndimage

LOCAL_MEAN_CELLS = 7
CUT_M = 12.8
EDGE_LAYERS = 3
WEAKEST_SIGMA_M = 1.0
CHI2_1_MEDIAN = 0.455
SLOWEST_M = 0.15
NEAR_M = 1.7            # points nearer to the scanner are left out: the Mid-360S reports them about five times too dark, and
                        # the edge of that zone (1.55-1.65 m) moves along with the scanner (measured 2026-12-22)
FINE_LOW = 0.30         # places scoring at least this of the best are looked at between the cells too
RIVAL_LOW, RIVAL_HIGH = 0.60, 0.85  # a place scoring under LOW of the best is no rival, from HIGH on a full one


# ---- the picture and the search (D2, D3) -----------------------------------------------------------------------------
def picture(points, values, low, size, cell):
    """Dense picture of size^3 cells starting at lattice index `low`: per cell the mean value minus the mean of the
    occupied cells in the 7^3 around it; NaN where no point fell."""
    idx = np.floor(points / cell).astype(np.int64) - low
    keep = np.all((idx >= 0) & (idx < size), axis=1)
    idx, v = idx[keep], np.asarray(values, float)[keep]
    flat = np.ravel_multi_index(idx.T, (size,) * 3)
    count = np.bincount(flat, minlength=size ** 3).astype(float)
    total = np.bincount(flat, weights=v, minlength=size ** 3)
    occupied = count > 0
    mean = np.zeros(size ** 3)
    mean[occupied] = total[occupied] / count[occupied]
    mean, mask = mean.reshape((size,) * 3), occupied.reshape((size,) * 3).astype(float)
    around = ndimage.uniform_filter(mean, LOCAL_MEAN_CELLS, mode="constant")
    cells_around = ndimage.uniform_filter(mask, LOCAL_MEAN_CELLS, mode="constant")
    out = np.full((size,) * 3, np.nan)
    m = mask > 0
    out[m] = mean[m] - around[m] / cells_around[m]
    return out


def box_shifts(search_cells):
    r = np.arange(-search_cells, search_cells + 1)
    return np.stack(np.meshgrid(r, r, r, indexing="ij"), axis=-1).reshape(-1, 3)


def lattice(middle, cell):
    size = int(round(CUT_M / cell))
    return np.floor(middle / cell).astype(np.int64) - size // 2, size


def search(scan_xyz, scan_v, ref_xyz, ref_v, middle, cell=0.10, search_m=0.8):
    """n and rho for every shift of the box (the scan's cells moved by the shift, against the reference's)."""
    low, size = lattice(middle, cell)
    a = picture(scan_xyz, scan_v, low, size, cell)
    b = picture(ref_xyz, ref_v, low, size, cell)
    n, rho = correlate(a, b, size, box_shifts(int(round(search_m / cell))))
    return n, rho, int(np.sum(~np.isnan(a)))


def refine(scan_xyz, scan_v, ref_xyz, ref_v, middle, n, rho, cell=0.10, search_m=0.8):
    """n and rho at the places between the cells (8 x shifts; row h = 4 hx + 2 hy + hz: the scan moved by half a cell
    along the axes of h first, then by the shift; row 0 the search's own), for the places that could be rivals
    (FINE_LOW of the best on whole cells); 0 and NaN elsewhere. A pattern that repeats by no whole number of cells fits
    worse at the one place than at the other only because of where the cells lie."""
    low, size = lattice(middle, cell)
    shifts = box_shifts(int(round(search_m / cell)))
    L, _ = likelihood(n, rho)
    wanted = np.sqrt(L / max(L.max(), 1e-6)) >= FINE_LOW
    nf, rf = np.zeros((8, len(shifts)), np.int32), np.full((8, len(shifts)), np.nan, np.float32)
    nf[0], rf[0] = n, rho
    b = picture(ref_xyz, ref_v, low, size, cell)
    for h in range(1, 8):
        half = np.array([h >> 2 & 1, h >> 1 & 1, h & 1]) * cell / 2
        nf[h, wanted], rf[h, wanted] = correlate(picture(scan_xyz + half, scan_v, low, size, cell), b, size, shifts[wanted])
    return nf, rf


def best_between(nf, rf, V, search_cells, best):
    """L per whole shift as the best of the places within half a cell of it. A place between the cells within 1.5 cells of
    the best shift is that peak's own flank: it counts for the best shift and its neighbours only, never for a rival's."""
    shifts = box_shifts(search_cells)
    near = np.max(np.abs(shifts - shifts[best]), axis=1) <= 1
    side = 2 * search_cells + 1
    r = np.clip(np.nan_to_num(rf.astype(float), nan=0.0), 0.0, 0.999999)
    fine = (nf / (2.0 * V) * -np.log1p(-r * r)).reshape(8, side, side, side)
    out = fine[0].copy()
    for h in range(1, 8):
        for back in range(8):              # the same half steps seen from the shift above: the axes of `back` one cell on
            if back & ~h:
                continue
            half = np.array([h >> 2 & 1, h >> 1 & 1, h & 1])
            flank = np.max(np.abs(2 * (shifts - shifts[best]) + half), axis=1).reshape(fine[h].shape) <= 3
            f = fine[h]
            for a in range(3):
                if back >> (2 - a) & 1:
                    f = np.concatenate([np.zeros_like(np.take(f, [0], a)), np.take(f, range(side - 1), a)], a)
                    flank = np.concatenate([np.zeros_like(np.take(flank, [0], a)), np.take(flank, range(side - 1), a)], a)
            out = np.maximum(out, np.where(flank & ~near.reshape(f.shape), 0.0, f))
    return out.ravel()


def correlate(a, b, size, shifts):
    ai = np.argwhere(~np.isnan(a))
    av = a[~np.isnan(a)]
    n = np.zeros(len(shifts), np.int32)
    rho = np.full(len(shifts), np.nan, np.float32)
    bflat = b.ravel()
    for k0 in range(0, len(shifts), 289):
        s = shifts[k0:k0 + 289]
        j = ai[None, :, :] + s[:, None, :]
        inside = np.all((j >= 0) & (j < size), axis=2)
        jf = np.ravel_multi_index(np.clip(j, 0, size - 1).transpose(2, 0, 1), (size,) * 3)
        bv = np.where(inside, bflat[jf], np.nan)
        both = ~np.isnan(bv)
        cnt = both.sum(axis=1)
        x = np.where(both, av[None, :], 0.0)
        y = np.where(both, bv, 0.0)
        with np.errstate(invalid="ignore", divide="ignore"):
            sx, sy = x.sum(1), y.sum(1)
            vx = (x * x).sum(1) - sx * sx / cnt
            vy = (y * y).sum(1) - sy * sy / cnt
            r = ((x * y).sum(1) - sx * sy / cnt) / np.sqrt(vx * vy)
        ok = (cnt >= 3) & (vx > 0) & (vy > 0)
        n[k0:k0 + 289] = cnt
        rho[k0:k0 + 289] = np.where(ok, r, np.nan)
    return n, rho


# ---- reading the surface (D3, D4) ------------------------------------------------------------------------------------
def likelihood(n, rho):
    """L per shift and V (D3); a shift without a correlation has L = 0."""
    r = np.nan_to_num(np.asarray(rho, float), nan=0.0)
    nn = np.asarray(n, float)
    V = np.median(nn * r * r) / CHI2_1_MEDIAN
    V = max(V, 1.0)  # a cell is at most one independent value (the median can fall below 1 on a smooth surface)
    rp = np.clip(r, 0.0, 0.999999)
    return nn / (2.0 * V) * -np.log1p(-rp * rp), V


def _quadratic(L, shifts, best, cell):
    """Offset (m) and covariance (m^2) of a quadratic through L at the best shift and its neighbours in the box."""
    sel = np.all(np.abs(shifts - shifts[best]) <= 1, axis=1)
    d = (shifts[sel] - shifts[best]) * cell
    if len(d) < 10:
        return np.zeros(3), None
    x, y, z = d.T
    A = np.column_stack([np.ones_like(x), x, y, z, x * x, y * y, z * z, x * y, x * z, y * z])
    c = np.linalg.lstsq(A, L[sel], rcond=None)[0]
    H = np.array([[2 * c[4], c[7], c[8]], [c[7], 2 * c[5], c[9]], [c[8], c[9], 2 * c[6]]])
    g = c[1:4]
    w = np.linalg.eigvalsh(-H)
    if np.min(w) <= 0:
        return np.zeros(3), None
    off = np.clip(-np.linalg.solve(H, g), -cell / 2, cell / 2)
    return off, np.linalg.inv(-H)


def rival_spread(L, shifts, best, cell):
    """How far the places lie that fit almost as well as the best one (3 x 3, m^2, about the best place): a pattern that
    repeats, or a surface without one, fits at more than one place. The best one's own neighbours are left out (their part
    is the curvature's); the places are compared by the square root of L, which is rho with the common cells counted."""
    ratio = np.sqrt(np.clip(L, 0.0, None) / max(float(L[best]), 1e-6))
    step = np.clip((ratio - RIVAL_LOW) / (RIVAL_HIGH - RIVAL_LOW), 0.0, 1.0)
    w = step * step * (3.0 - 2.0 * step)
    d = shifts - shifts[best]
    w[np.max(np.abs(d), axis=1) <= 1] = 0.0
    d = d * cell
    return d.T @ (d * w[:, None]) / (1.0 + w.sum())


def _clip_eig(C, high=None, low=None):
    w, U = np.linalg.eigh(C)
    if high is not None:
        w = np.minimum(w, high)
    if low is not None:
        w = np.maximum(w, low)
    return (U * w) @ U.T


def read(n, rho, cell, search_m, floor_sigma, log_e0, fine=None):
    """The place (m, the shift to apply to the scan), and per form (rivals, full, curvature, spread) the information (3 x 3,
    1/m^2), with q, log E, V, the peak and the edge share. fine: refine's answer, by which the rivals are compared."""
    sc = int(round(search_m / cell))
    shifts = box_shifts(sc)
    L, V = likelihood(n, rho)
    best = int(np.argmax(L))
    between = L if fine is None else best_between(*fine, V, sc, best)
    off, cov_w = _quadratic(L, shifts, best, cell)
    cell_var = cell * cell / 12.0
    cov_w = cell_var * np.eye(3) if cov_w is None else _clip_eig(cov_w, high=cell_var)
    place = shifts[best] * cell + off
    w = np.exp(L - L.max())
    w /= w.sum()
    pos = shifts * cell
    m = w @ pos
    cov_b = (pos - m).T @ ((pos - m) * w[:, None])
    layer = sc - np.max(np.abs(shifts), axis=1)
    edge_share = float(w @ np.minimum(layer / EDGE_LAYERS, 1.0))
    log_e = float(L.max() + np.log(np.exp(L - L.max()).sum()) - np.log(len(L)))
    q = 1.0 / (1.0 + math.exp(min(log_e0 - log_e, 700.0)))
    floor = floor_sigma * floor_sigma * np.eye(3)
    box_var = cell * cell * ((2 * sc + 1) ** 2 - 1) / 12.0
    info = {}
    for form, cov in (("rivals", cov_w + rival_spread(between, shifts, best, cell) + floor), ("full", cov_w + cov_b + floor), ("curvature", cov_w + floor), ("spread", cov_b + floor)):
        I = np.linalg.inv(cov) - np.eye(3) / box_var
        I = _clip_eig(I, low=0.0) * q * edge_share
        wI, U = np.linalg.eigh(I)
        wI[wI < 1.0 / WEAKEST_SIGMA_M ** 2] = 0.0
        info[form] = (U * wI) @ U.T
    peak = float(np.nanmax(rho)) if np.any(~np.isnan(rho)) else float("nan")
    return dict(place=place, info=info, q=q, log_e=log_e, V=V, peak=peak, edge_share=edge_share,
                common=int(n[best]), half_width=half_width(rho, shifts, best, cell))


def half_width(rho, shifts, best, cell):
    """Per axis, how far from the best shift the correlation falls to half its peak (m; the box's edge if never)."""
    r0 = rho[best]
    out = []
    for a in range(3):
        reach = []
        for sgn in (1, -1):
            k = 1
            while True:
                s = shifts[best].copy()
                s[a] += sgn * k
                j = np.where(np.all(shifts == s, axis=1))[0]
                if len(j) == 0:
                    reach.append(k)
                    break
                if not (rho[j[0]] > r0 / 2):
                    reach.append(k)
                    break
                k += 1
        out.append(min(reach) * cell)
    return out


def sigma_along(I, u):
    """The claimed sigma (m) along unit u from information I, beside a guess known to 1 m: where nothing is claimed it is
    1 m, so a direction a hair off a free one keeps what is known about it."""
    return float(math.sqrt(u @ np.linalg.inv(I + np.eye(3) / WEAKEST_SIGMA_M ** 2) @ u))


# ---- a saved result ------------------------------------------------------------------------------------------------
class Result:
    def __init__(self, folder, value, start=None, end=None):
        """The result's trajectory and points; with start and end only the points of these seconds from the first node."""
        import laspy
        import map_quality_lib
        self.t, self.rot, self.pos = map_quality_lib.trajectory(str(folder))
        xs, ts, vs = [], [], []
        with laspy.open(str(Path(folder) / "scan_lio_merged.laz")) as rd:
            names = list(rd.header.point_format.dimension_names)
            field = "raw_intensity" if value == "raw" else "intensity"
            if field not in names:
                raise ValueError(f"{folder}: no field {field} in the merged cloud (fields: {', '.join(names)})")
            for block in rd.chunk_iterator(2_000_000):
                t = np.asarray(block.gps_time) * 1e-9
                k = np.ones(len(t), bool) if start is None else (t >= self.t[0] + start) & (t < self.t[0] + end)
                if not k.any():
                    continue
                xs.append(np.column_stack([np.asarray(block.x), np.asarray(block.y), np.asarray(block.z)])[k])
                ts.append(t[k])
                vs.append(np.asarray(block[field], float)[k])
        self.xyz, self.ts, self.v = np.concatenate(xs), np.concatenate(ts), np.concatenate(vs)
        o = np.argsort(self.ts, kind="stable")
        self.xyz, self.ts, self.v = self.xyz[o], self.ts[o], self.v[o]
        self.t0 = self.t[0]

    def node(self, ts):
        return np.clip(np.searchsorted(self.t, ts, side="right") - 1, 0, len(self.t) - 1)

    def between(self, a, b, max_range, min_range=0.0):
        """Points with time in [a, b) seconds from the first node, min_range to max_range from their node."""
        i, j = np.searchsorted(self.ts, [self.t0 + a, self.t0 + b])
        x, t, v = self.xyz[i:j], self.ts[i:j], self.v[i:j]
        d = np.linalg.norm(x - self.pos[self.node(t)], axis=1)
        keep = (d <= max_range) & (d >= min_range)
        return x[keep], t[keep], v[keep]

    def position(self, s):
        return self.pos[self.node(np.array([self.t0 + s]))[0]]


def axes(travel):
    """Travel (level), sideways (level), up."""
    u = np.array([travel[0], travel[1], 0.0])
    u /= np.linalg.norm(u)
    return np.stack([u, np.array([-u[1], u[0], 0.0]), np.array([0.0, 0.0, 1.0])])


def measure(args):
    res = Result(args.result, args.value, args.start - args.reference - 1.0, args.end + 1.0)
    rng = np.random.default_rng(args.seed)
    rows = {k: [] for k in ("set", "time_s", "planted", "axes", "n", "rho", "scan_cells")}
    t_start = time.time()
    s = args.start
    while s + args.scan <= args.end:
        travel = res.position(s + args.scan) - res.position(s)
        if np.linalg.norm(travel[:2]) < SLOWEST_M * args.scan / 0.4:
            s += args.every
            continue
        sx, _, sv = res.between(s, s + args.scan, args.max_range, args.min_range)
        rx, _, rv = res.between(s - args.reference, s, args.max_range, args.min_range)
        middle = res.position(s + args.scan / 2)
        for kind in ("true", "outside", "shuffled"):
            for _ in range(args.plants):
                if kind == "outside":
                    d = rng.uniform(-args.plant, args.plant, 3)
                    a = rng.integers(3)
                    d[a] = 1.2 * rng.choice([-1.0, 1.0])
                else:
                    d = rng.uniform(-args.plant, args.plant, 3)
                v = rng.permutation(sv) if kind == "shuffled" else sv
                n, rho, cells = search(sx + d, v, rx, rv, middle, args.cell, args.search)
                rows["set"].append(kind)
                rows["time_s"].append(s)
                rows["planted"].append(d)
                rows["axes"].append(axes(travel))
                rows["n"].append(n)
                rows["rho"].append(rho)
                rows["scan_cells"].append(cells)
        done = len(rows["set"])
        print(f"{s:7.1f} s: {done} answers, {time.time() - t_start:6.0f} s", file=sys.stderr, flush=True)
        s += args.every
    np.savez_compressed(args.out, set=np.array(rows["set"]), time_s=np.array(rows["time_s"]),
                        planted=np.array(rows["planted"]), axes=np.array(rows["axes"]), n=np.array(rows["n"]),
                        rho=np.array(rows["rho"]), scan_cells=np.array(rows["scan_cells"]),
                        cell=args.cell, search=args.search, value=args.value, result=str(args.result),
                        seconds=time.time() - t_start)
    print(f"{len(rows['set'])} answers in {time.time() - t_start:.0f} s -> {args.out}")


def export(args):
    """Scans with this tool's answers for the C++ port's check (tests/surface_pattern_test.cpp): one file of doubles per
    scan: points of the scan and of the reference (counts), the middle, the place, the information, then x y z value."""
    res = Result(args.result, args.value, args.start - args.reference - 1.0, args.end + 1.0)
    rng = np.random.default_rng(args.seed)
    Path(args.out).mkdir(parents=True, exist_ok=True)
    for k, s in enumerate(np.arange(args.start, args.end - args.scan, args.every)):
        sx, _, sv = res.between(s, s + args.scan, args.max_range, args.min_range)
        rx, _, rv = res.between(s - args.reference, s, args.max_range, args.min_range)
        middle = res.position(s + args.scan / 2)
        sx = sx + rng.uniform(-args.plant, args.plant, 3)
        n, rho, _ = search(sx, sv, rx, rv, middle)
        r = read(n, rho, 0.10, 0.8, args.floor_sigma, math.log(args.e0), refine(sx, sv, rx, rv, middle, n, rho))
        np.concatenate([[len(sx), len(rx)], middle, r["place"], r["info"]["rivals"].ravel(),
                        np.column_stack([sx, sv]).ravel(), np.column_stack([rx, rv]).ravel()]).tofile(Path(args.out) / f"{Path(args.result).name}_{k:03d}.scan")


# ---- judging (P1-P4, P6) -------------------------------------------------------------------------------------------
def judge_file(path, floor_sigma, log_e0):
    z = np.load(path, allow_pickle=False)
    cell, sm = float(z["cell"]), float(z["search"])
    out = []
    for k in range(len(z["set"])):
        r = read(z["n"][k], z["rho"][k], cell, sm, floor_sigma, log_e0)
        err = r["place"] + z["planted"][k]          # the true shift to apply is minus the planted one
        A = z["axes"][k]
        row = dict(set=str(z["set"][k]), time_s=float(z["time_s"][k]), q=r["q"], log_e=r["log_e"], V=r["V"],
                   peak=r["peak"], common=r["common"], edge=r["edge_share"], half_width=r["half_width"],
                   scan_cells=int(z["scan_cells"][k]), err=A @ err)
        for form, I in r["info"].items():
            row[form] = [sigma_along(I, A[i]) for i in range(3)]
            row[form + "_trace"] = float(np.trace(I))
        out.append(row)
    return out, z


def gates(rows, form):
    true = [r for r in rows if r["set"] == "true"]
    held = [r for r in true if r["q"] >= 0.5]
    lines = []
    for i, name in enumerate(("along", "sideways", "up")):
        e = np.array([r["err"][i] for r in held])
        sg = np.array([r[form][i] for r in held])
        fin = sg < 0.99 * WEAKEST_SIGMA_M
        if fin.sum() == 0:
            lines.append(f"    P1 {name:8s}: no answer with a claim")
            continue
        z2 = (e[fin] / sg[fin]) ** 2
        tail = np.mean(np.abs(e[fin]) > 3 * sg[fin])
        ok = 0.25 <= np.median(z2) <= 0.80 and tail <= 0.03
        lines.append(f"    P1 {name:8s}: median (e/s)^2 {np.median(z2):.2f}, beyond 3 s {100 * tail:.1f} % "
                     f"({fin.sum()} answers) {'pass' if ok else 'FAIL'}")
    tr_true = sum(r[form + "_trace"] for r in true)
    for kind in ("shuffled", "outside"):
        tr = sum(r[form + "_trace"] for r in rows if r["set"] == kind)
        share = tr / tr_true if tr_true > 0 else float("nan")
        lines.append(f"    P2 {kind:8s}: {100 * share:.2f} % of the true pictures' information "
                     f"{'pass' if share <= 0.01 else 'FAIL'}")
    s_along = np.array([r[form][0] for r in true])
    lines.append(f"    P3 claimed sigma along <= 3 cm: {100 * np.mean(s_along <= 0.03):.0f} % of {len(true)} answers")
    e = np.array([r["err"][0] for r in held])
    if len(e) > 1:
        se = e.std(ddof=1) / math.sqrt(len(e))
        ok = abs(e.mean()) < 0.01 and abs(e.mean()) <= 2 * se
        lines.append(f"    P4 mean signed error along {100 * e.mean():+.2f} cm (standard error {100 * se:.2f}) "
                     f"{'pass' if ok else 'FAIL'}")
    return lines


def judge(args):
    log_e0 = math.log(args.e0) if args.e0 else None
    for path in args.answers:
        rows, z = judge_file(path, args.floor_sigma, log_e0 if log_e0 is not None else 0.0)
        if log_e0 is None:
            sh = np.array([r["log_e"] for r in rows if r["set"] == "shuffled"])
            tr = np.array([r["log_e"] for r in rows if r["set"] == "true"])
            print(f"{path}: no --e0 given; log10 E, shuffled: median {np.median(sh) / math.log(10):.1f}, 99 % "
                  f"{np.percentile(sh, 99) / math.log(10):.1f}, largest {sh.max() / math.log(10):.1f}; true: median "
                  f"{np.median(tr) / math.log(10):.1f}, 10 % {np.percentile(tr, 10) / math.log(10):.1f}")
            continue
        true = [r for r in rows if r["set"] == "true"]
        print(f"{path} ({z['value']}, cell {float(z['cell']):.2f} m, {len(true)} true answers, "
              f"{float(z['seconds']):.0f} s measuring)")
        held = [r for r in true if r["q"] >= 0.5]
        print(f"  q >= 0.5 in {len(held)} of {len(true)}; error |e| median along / sideways / up "
              + " / ".join(f"{100 * np.median([abs(r['err'][i]) for r in held]):.1f}" for i in range(3)) + " cm"
              if held else "  no answer with q >= 0.5")
        for form in ("rivals", "full", "curvature", "spread"):
            print(f"  form {form}:")
            for line in gates(rows, form):
                print(line)
        hw = np.array([r["half_width"] for r in true])
        print(f"  P6 peak half-width median along x / y / z {' / '.join(f'{100 * np.median(hw[:, i]):.0f}' for i in range(3))} cm; "
              f"scan cells median {np.median([r['scan_cells'] for r in true]):.0f} (x {len(z['n'][0])} shifts)")
        if args.csv:
            import csv
            with open(args.csv, "a", newline="") as f:
                w = csv.writer(f)
                if f.tell() == 0:
                    w.writerow(["file", "set", "time_s", "q", "log_e", "V", "peak", "common", "edge", "err_along",
                                "err_side", "err_up", "full_along", "full_side", "full_up"])
                for r in rows:
                    w.writerow([path, r["set"], r["time_s"], r["q"], r["log_e"], r["V"], r["peak"], r["common"],
                                r["edge"], *r["err"], *r["full"]])


# ---- the chain (P5) ------------------------------------------------------------------------------------------------
def chain(args):
    res = Result(args.result, args.value, args.start - args.reference - 1.0, args.end + 1.0)
    log_e0 = math.log(args.e0)
    placed = []                      # (points, values) of the chain's scans, in the chain's places
    s = args.start
    a, b = res.position(s), res.position(s + args.scan)
    pos, vel = a.copy(), (b - a) / args.scan * args.speed_scale
    path = [pos.copy()]
    claimed = []
    # the first reference: the result's own placement of the seconds before the start
    rx, _, rv = res.between(s - args.reference, s, args.max_range, args.min_range)
    placed.append((rx, rv))
    while s + args.scan <= args.end:
        sx, st, sv = res.between(s, s + args.scan, args.max_range, args.min_range)
        own_middle = res.position(s + args.scan / 2)
        guess = pos + vel * args.scan / 2
        shape = sx - own_middle + guess  # the result's shape and turn, placed at the chain's guess
        ref = placed[-args.keep:]
        refx = np.concatenate([p[0] for p in ref])
        refv = np.concatenate([p[1] for p in ref])
        n, rho, _ = search(shape, sv, refx, refv, guess, args.cell, args.search)
        r = read(n, rho, args.cell, args.search, args.floor_sigma, log_e0)
        # weighed against the guess, whose sigma per axis is --guess-sigma: along what the pattern does not know, the guess
        I = r["info"]["rivals"]
        step = np.linalg.solve(I + np.eye(3) / args.guess_sigma ** 2, I @ r["place"])
        claimed.append(sigma_along(I, axes(vel)[0]))
        middle = guess + step
        placed.append((shape + step, sv))
        new_pos = middle + vel * args.scan / 2
        vel = (new_pos - pos) / args.scan
        pos = new_pos
        path.append(pos.copy())
        s += args.scan
    path = np.array(path)
    length = np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1))
    saved = np.array([res.position(args.start + k * args.scan) for k in range(len(path))])
    saved_len = np.sum(np.linalg.norm(np.diff(saved, axis=0), axis=1))
    claimed = np.array(claimed)
    print(f"scans with a claim along travel of 5 cm or better {100 * np.mean(claimed <= 0.05):.0f} %, over 15 cm or none "
          f"{100 * np.mean(claimed > 0.15):.0f} %")
    print(f"chain {args.start:.0f}-{args.end:.0f} s, speed x {args.speed_scale:.2f}: length {length:.2f} m "
          f"(result {saved_len:.2f} m), end {np.linalg.norm(path[-1] - saved[-1]):.2f} m from the result's")
    np.savetxt(args.out, path, delimiter=",", header="x,y,z", comments="") if args.out else None


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    for name in ("measure", "chain", "export"):
        q = sub.add_parser(name)
        q.add_argument("result", type=Path)
        q.add_argument("--from", dest="start", type=float, required=True)
        q.add_argument("--to", dest="end", type=float, required=True)
        q.add_argument("--value", choices=("raw", "normalized"), default="raw")
        q.add_argument("--cell", type=float, default=0.10)
        q.add_argument("--search", type=float, default=0.8)
        q.add_argument("--scan", type=float, default=0.4)
        q.add_argument("--reference", type=float, default=2.9)
        q.add_argument("--max-range", type=float, default=10.0)
        q.add_argument("--min-range", type=float, default=NEAR_M)
    m = sub.choices["measure"]
    m.add_argument("--out", type=Path, required=True)
    m.add_argument("--every", type=float, default=0.4)
    m.add_argument("--plant", type=float, default=0.6)
    m.add_argument("--plants", type=int, default=2)
    m.add_argument("--seed", type=int, default=1)
    x = sub.choices["export"]
    x.add_argument("--out", type=Path, required=True)
    x.add_argument("--every", type=float, default=20.0)
    x.add_argument("--plant", type=float, default=0.3)
    x.add_argument("--seed", type=int, default=1)
    x.add_argument("--floor-sigma", type=float, default=0.015)
    x.add_argument("--e0", type=float, default=1e17)
    c = sub.choices["chain"]
    c.add_argument("--speed-scale", type=float, default=1.0)
    c.add_argument("--keep", type=int, default=8)
    c.add_argument("--guess-sigma", type=float, default=0.10)
    c.add_argument("--floor-sigma", type=float, default=0.015)
    c.add_argument("--e0", type=float, required=True)
    c.add_argument("--out", type=Path)
    j = sub.add_parser("judge")
    j.add_argument("answers", nargs="+", type=Path)
    j.add_argument("--floor-sigma", type=float, default=0.015)
    j.add_argument("--e0", type=float)
    j.add_argument("--csv", type=Path)
    a = p.parse_args(argv)
    {"measure": measure, "judge": judge, "chain": chain, "export": export}[a.cmd](a)


if __name__ == "__main__":
    main()
