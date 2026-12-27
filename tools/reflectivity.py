"""Normalized reflectivity of a finished dMapper result: the reference of change `reflectivity-normalization` (level A).

It reads a result folder (scan_lio_merged.laz with `intensity` and `gps_time` in ns, trajectory_lio_*.csv with
session_poses.mrp, and the written dMapper_params_*.toml for the lever arm) and writes a copy of the merged cloud to
another folder, with the angle of incidence taken out of `intensity` and the raw value kept beside it:

  D1  the sensor's origin per point: the node at or before the point's time, its pose applied to the lever arm
      (lidar_imu_lever_arm_*); the beam is the point minus that origin, the range its length;
  D2  the normals: the cloud thinned to a voxel grid (centroid per voxel, 2 cm), a PCA over the voxels within the radius
      (10 cm, the voxel itself included, distance <= radius); a voxel with fewer than 10 such voxels or a flatness
      (smallest eigenvalue over their sum) above 0.05 has no stable normal; each point takes its voxel's normal,
      oriented towards the sensor;
  D3  normalized = raw / max(cos(incidence), cos(max incidence)) / (range / range_ref)^k (k = 0, off, by default; the
      factor divides, so correcting a raw value that falls with range needs k < 0), scaled
      so that its median equals the raw median over the reliable points with incidence under the near-normal limit
      (30 deg); written rounded and clipped to 0-65535; the factor is printed;
  D4  marks: 0 reliable, 1 near (range < min range), 2 grazing (incidence > max incidence), 3 no stable normal,
      4 retroreflected or saturated (raw >= saturation value); the first that applies in this order wins (a point
      without a normal has no incidence, so 2 and 3 never meet); a marked point keeps its raw value;
  D6  the copy's fields: `intensity` = normalized, extra bytes `raw_intensity` (uint16), `range_m` (float32),
      `incidence_deg` (float32, NaN without a normal), `mark` (uint8). Positions, times and every other field as read.

    python tools/reflectivity.py <result folder> <output folder> [options]

The output folder must not be the result folder or inside it; the result folder is only read. A missing cloud,
trajectory, settings file (unless --lever-arm is given) or point times stops the tool before anything is written (exit 2).

The readings of design D8 (for task 2.1), each optional:
  --range-reading  the median raw and normalized value per range bin (1 m) over the reliable points with incidence under
                   the near-normal limit; a flat raw line means no range factor is needed;
  --views-reading  per small voxel (5 cm) seen in two passes more than 20 s apart (reliable points only), the difference
                   of the two passes' medians, raw and normalized, absolute and relative to the voxel's level.

The measured response (change `reflectivity-fitted-response`, design D9; the fit itself is `reflectivity_response.py`):
  --response fitted   instead of the cosine and the scale, the value is divided by the factors of range and of angle
                      measured on the result itself: the same piece of surface (a 5 cm voxel of one chunk) seen from
                      several places. Only a raw value at or above the saturation value is kept; a near or grazing point
                      is corrected too, and one without a normal for its range alone. The table goes to
                      `reflectivity_response.csv` in the output folder. With too few surfaces seen from two ranges the
                      response is not used: the log says so, and the cosine's values are written.
  Two sources:
    - a result whose chunk clouds (scan_lio_<n>.laz) already carry raw_intensity, range_m, incidence_deg and mark
      (a run with normalize_reflectivity): these are read, nothing is computed again, and the output folder becomes a
      whole result folder dMapper opens (the converter of older results): every chunk cloud and the merged cloud with
      the new `intensity`, every other file copied, the saved overview left out (dMapper builds it at the first
      opening). --no-merged leaves the merged cloud out; --response-only writes the table alone.
    - any other result: the merged cloud as above, the points' chunk taken from their time.

It is a reference and a reading, not a statement about the map. It changes nothing in dMapper's output."""
import argparse
import itertools
import math
import os
import shutil
import sys
import time
import tomllib
from pathlib import Path

import laspy
import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parent))
import reflectivity_response as response_model  # noqa: E402
import trajectory_seams  # noqa: E402
from map_quality_lib import trajectory  # noqa: E402

MARK_NAMES = {0: "reliable", 1: "near", 2: "grazing", 3: "no stable normal", 4: "retroreflected or saturated"}
KEY_BITS = 21
KEY_HALF = 1 << (KEY_BITS - 1)
EXTRA_FIELDS = (("raw_intensity", np.uint16), ("range_m", np.float32), ("incidence_deg", np.float32), ("mark", np.uint8))


class Refused(Exception):
    """the result cannot be processed; the message names what is missing"""


# ---- the result folder -----------------------------------------------------------------------------------------------
def check_result(folder, lever_arm=None):
    """(cloud path, params path or None); raises Refused naming what is missing"""
    f = Path(folder)
    if not f.is_dir():
        raise Refused(f"no result folder {f}")
    missing = []
    cloud = f / "scan_lio_merged.laz"
    if not cloud.is_file():
        missing.append("the merged cloud scan_lio_merged.laz")
    if not (f / "session_poses.mrp").is_file() or not list(f.glob("trajectory_lio_*.csv")):
        missing.append("the trajectory (trajectory_lio_*.csv with session_poses.mrp)")
    params = sorted(f.glob("dMapper_params_*.toml"))
    if not params and lever_arm is None:
        missing.append("the settings file dMapper_params_*.toml (for the lever arm; or give --lever-arm)")
    if len(params) > 1 and lever_arm is None:
        missing.append(f"one settings file (found {len(params)}: {', '.join(p.name for p in params)}; give --lever-arm)")
    if missing:
        raise Refused(f"{f}: missing " + "; ".join(missing))
    return cloud, (params[0] if params else None)


def read_lever_arm(params_file):
    """lidar_imu_lever_arm_{x,y,z}_m of a written settings file, wherever its table is"""
    try:
        with open(params_file, "rb") as fh:
            doc = tomllib.load(fh)
    except (OSError, tomllib.TOMLDecodeError) as e:
        raise Refused(f"{params_file}: unreadable settings file ({e})")
    found = {}

    def walk(d):
        for k, v in d.items():
            if isinstance(v, dict):
                walk(v)
            elif k.startswith("lidar_imu_lever_arm_"):
                found[k] = float(v)
    walk(doc)
    keys = [f"lidar_imu_lever_arm_{a}_m" for a in "xyz"]
    if not all(k in found for k in keys):
        raise Refused(f"{params_file}: no {', '.join(k for k in keys if k not in found)}")
    return np.array([found[k] for k in keys])


def read_setting(params_file, key):
    """one key of a written settings file, wherever its table is; None when it is not there"""
    try:
        with open(params_file, "rb") as fh:
            doc = tomllib.load(fh)
    except (OSError, tomllib.TOMLDecodeError) as e:
        raise Refused(f"{params_file}: unreadable settings file ({e})")
    stack = [doc]
    while stack:
        for k, v in stack.pop().items():
            if isinstance(v, dict):
                stack.append(v)
            elif k == key:
                return v
    return None


def chunk_clouds(folder):
    """[(chunk cloud, 4x4 pose)] of session_poses.mrp, in its order; [] without the file"""
    if not (Path(folder) / "session_poses.mrp").is_file():
        return []
    return [(Path(folder) / fn.replace("trajectory_lio_", "scan_lio_").replace(".csv", ".laz"), np.array(m, float))
            for fn, m in trajectory_seams.chunk_poses(str(folder))]


def has_fields(cloud):
    with laspy.open(cloud) as rd:
        return all(name in set(rd.header.point_format.dimension_names) for name, _ in EXTRA_FIELDS)


def field_chunks(folder):
    """the chunk clouds with their poses when every one is there and carries the extra fields; otherwise []"""
    chunks = chunk_clouds(folder)
    if not chunks or not all(c.is_file() for c, _ in chunks):
        return []
    with_fields = [has_fields(c) for c, _ in chunks]
    if any(with_fields) and not all(with_fields):
        raise Refused(f"{folder}: only some chunk clouds carry the extra fields")
    return chunks if all(with_fields) else []


def chunk_start_times(folder):
    """the first node's time [s] of every chunk, in the chunks' order"""
    return np.array([float(np.loadtxt(Path(folder) / fn, skiprows=1, usecols=0, max_rows=1)) * 1e-9
                     for fn, _ in trajectory_seams.chunk_poses(str(folder))])


def load_trajectory(folder):
    T, R, P = trajectory(str(folder))
    T, R, P = np.asarray(T, float), np.asarray(R, float), np.asarray(P, float)
    if len(T) == 0:
        raise Refused(f"{folder}: the trajectory has no nodes")
    return T, R, P


def chunks(cloud, n):
    with laspy.open(cloud) as rd:
        for block in rd.chunk_iterator(n):
            yield block


# ---- D1 --------------------------------------------------------------------------------------------------------------
def sensor_origins(t, T, R, P, lever):
    """per point time t [s]: the node at or before it (the first node for earlier points), its pose applied to the lever arm;
    returns (origins (n, 3), number of points before the first node or more than one node spacing after the last)"""
    i = np.searchsorted(T, t, "right") - 1
    spacing = float(np.median(np.diff(T))) if len(T) > 1 else 0.0
    outside = int(np.count_nonzero(i < 0) + np.count_nonzero(t > T[-1] + spacing))
    i = np.clip(i, 0, len(T) - 1)
    return np.einsum("nij,j->ni", R[i], lever) + P[i], outside


# ---- D2 --------------------------------------------------------------------------------------------------------------
def voxel_keys(xyz, size):
    """int64 key of the voxel (grid origin 0, edge `size`) of each point"""
    q = np.floor(xyz / size).astype(np.int64) + KEY_HALF
    if q.size and (q.min() < 0 or q.max() >= 1 << KEY_BITS):
        raise Refused(f"coordinates beyond the voxel key's range (+-{KEY_HALF * size:.0f} m at {size} m)")
    return (q[:, 0] << (2 * KEY_BITS)) | (q[:, 1] << KEY_BITS) | q[:, 2]


class VoxelGrid:
    """centroids of the thinned cloud, accumulated chunk by chunk"""

    def __init__(self, size):
        self.size = size
        self.parts = []

    def add(self, xyz):
        if not len(xyz):
            return
        k, inv = np.unique(voxel_keys(xyz, self.size), return_inverse=True)
        s = np.column_stack([np.bincount(inv, xyz[:, a], len(k)) for a in range(3)])
        self.parts.append((k, s, np.bincount(inv, minlength=len(k)).astype(np.float64)))

    def finish(self):
        k = np.concatenate([p[0] for p in self.parts])
        s = np.concatenate([p[1] for p in self.parts])
        c = np.concatenate([p[2] for p in self.parts])
        self.parts = []
        self.keys, inv = np.unique(k, return_inverse=True)
        n = np.bincount(inv, c, len(self.keys))
        self.centroids = np.column_stack([np.bincount(inv, s[:, a], len(self.keys)) for a in range(3)]) / n[:, None]
        return self

    def index(self, xyz):
        """the voxel of each point (all points must have been added)"""
        k = voxel_keys(xyz, self.size)
        i = np.searchsorted(self.keys, k)
        if np.any(i >= len(self.keys)) or np.any(self.keys[np.minimum(i, len(self.keys) - 1)] != k):
            raise RuntimeError("a point outside the voxel grid it was built from")
        return i


def voxel_normals(C, radius, min_neighbours, flatness_max, block=100_000):
    """unit normals (m, 3), stable (m,) bool, flatness (m,), neighbour counts (m,) of voxel centroids C (m, 3)"""
    m = len(C)
    N = np.full((m, 3), np.nan)
    flat = np.full(m, np.nan)
    count = np.zeros(m, np.int64)
    if m == 0:
        return N, np.zeros(0, bool), flat, count
    tree = cKDTree(C)
    pairs = [(0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2)]
    for b0 in range(0, m, block):
        b1 = min(m, b0 + block)
        lists = tree.query_ball_point(C[b0:b1], radius, workers=-1, return_sorted=False)
        n = np.fromiter(map(len, lists), np.int64, b1 - b0)
        idx = np.fromiter(itertools.chain.from_iterable(lists), np.int64, int(n.sum()))
        owner = np.repeat(np.arange(b0, b1), n)
        d = C[idx] - C[owner]                      # relative to the voxel itself: no cancellation
        starts = np.r_[0, np.cumsum(n)[:-1]]
        mean = np.add.reduceat(d, starts, axis=0) / n[:, None]
        cov = np.empty((b1 - b0, 3, 3))
        for a, c in pairs:
            v = np.add.reduceat(d[:, a] * d[:, c], starts) / n - mean[:, a] * mean[:, c]
            cov[:, a, c] = cov[:, c, a] = v
        w, vec = np.linalg.eigh(cov)
        tr = w.sum(axis=1)
        with np.errstate(invalid="ignore", divide="ignore"):
            flat[b0:b1] = np.where(tr > 0, np.maximum(w[:, 0], 0.0) / tr, np.nan)
        N[b0:b1] = vec[:, :, 0]
        count[b0:b1] = n
    with np.errstate(invalid="ignore"):
        stable = (count >= min_neighbours) & (flat <= flatness_max)
    N[~stable] = np.nan
    return N, stable, flat, count


# ---- D3, D4 ----------------------------------------------------------------------------------------------------------
def point_terms(xyz, origins, normals, raw, p):
    """per point: range [m], incidence [deg] (NaN without a normal), mark, normalized value before the global scale"""
    beam = xyz - origins
    rng = np.linalg.norm(beam, axis=1)
    has_normal = np.all(np.isfinite(normals), axis=1)
    with np.errstate(invalid="ignore", divide="ignore"):
        cos = np.abs(np.einsum("ni,ni->n", normals, beam)) / rng
    cos = np.where(has_normal & (rng > 0), np.clip(cos, 0.0, 1.0), np.nan)
    inc = np.degrees(np.arccos(cos))
    raw = raw.astype(np.float64)
    mark = np.zeros(len(raw), np.uint8)             # set in reverse order of precedence: the first that applies wins
    mark[raw >= p.saturation_value] = 4
    mark[~has_normal] = 3
    with np.errstate(invalid="ignore"):
        mark[has_normal & (inc > p.max_incidence_deg)] = 2
    mark[rng < p.min_range_m] = 1
    cos_floor = math.cos(math.radians(p.max_incidence_deg))
    with np.errstate(invalid="ignore", divide="ignore"):
        unscaled = raw / np.maximum(np.nan_to_num(cos, nan=1.0), cos_floor)
        if p.range_k != 0.0:
            unscaled = unscaled / (np.maximum(rng, 1e-9) / p.range_ref_m) ** p.range_k
    unscaled = np.where(mark == 0, unscaled, raw)
    return rng, inc, mark, unscaled


def written_values(raw, mark, unscaled, factor):
    """the value written to `intensity`: the scaled normalized one for reliable points, the raw one otherwise"""
    v = np.where(mark == 0, np.rint(unscaled * factor), raw.astype(np.float64))
    return np.clip(v, 0, 65535).astype(np.uint16)


# ---- the readings of D8 ----------------------------------------------------------------------------------------------
def segment_medians(group, value):
    """median of `value` per run of equal `group` (group sorted); returns (groups, medians, counts)"""
    o = np.lexsort((value, group))
    g, v = group[o], value[o].astype(np.float64)
    starts = np.flatnonzero(np.r_[True, g[1:] != g[:-1]])
    n = np.diff(np.r_[starts, len(g)])
    lo = v[starts + (n - 1) // 2]
    hi = v[starts + n // 2]
    return g[starts], (lo + hi) / 2.0, n


def range_reading(bins, raw, norm, bin_m):
    lines = [f"range reading: reliable points with incidence under the near-normal limit, {bin_m:g} m bins",
             f"{'range_m':>12} {'points':>10} {'raw_median':>11} {'normalized_median':>18}"]
    if not len(bins):
        return lines + ["NOT MEASURED: no such points"]
    g, mr, n = segment_medians(bins, raw)
    _, mn, _ = segment_medians(bins, norm)
    for b, c, a, z in zip(g, n, mr, mn):
        lines.append(f"{b * bin_m:5.1f}-{(b + 1) * bin_m:<5.1f} {c:>10d} {a:>11.1f} {z:>18.1f}")
    return lines


def views_reading(keys, t, raw, norm, gap_s, min_points):
    """per voxel: the passes are runs of its points' times split at gaps > gap_s; the first and the last pass with at least
    min_points points are compared"""
    lines = [f"views reading: voxels seen in two passes more than {gap_s:g} s apart (reliable points, at least "
             f"{min_points} per pass; first and last pass)"]
    if not len(keys):
        return lines + ["NOT MEASURED: no reliable points"]
    o = np.lexsort((t, keys))
    k, tt, r, z = keys[o], t[o], raw[o].astype(np.float64), norm[o].astype(np.float64)
    new_voxel = np.r_[True, k[1:] != k[:-1]]
    new_pass = new_voxel | np.r_[False, np.diff(tt) > gap_s]
    pass_id = np.cumsum(new_pass) - 1
    pg, rmed, cnt = segment_medians(pass_id, r)
    _, zmed, _ = segment_medians(pass_id, z)
    first_of_pass = np.flatnonzero(new_pass)
    pvox = k[first_of_pass][pg]
    keep = cnt >= min_points
    pvox, rmed, zmed = pvox[keep], rmed[keep], zmed[keep]
    if not len(pvox):
        return lines + ["NOT MEASURED: no voxel with a pass of enough points"]
    vs = np.flatnonzero(np.r_[True, pvox[1:] != pvox[:-1]])
    ve = np.r_[vs[1:], len(pvox)] - 1
    two = ve > vs
    a, b = vs[two], ve[two]
    lines.append(f"voxels with two such passes: {len(a)}")
    if not len(a):
        return lines + ["NOT MEASURED: no voxel seen in two passes"]
    for name, med in (("raw", rmed), ("normalized", zmed)):
        d = np.abs(med[a] - med[b])
        level = (med[a] + med[b]) / 2.0
        rel = np.divide(d, level, out=np.full(len(d), np.nan), where=level > 0)
        lines.append(f"{name:>11}: |difference| median {np.median(d):.2f} p90 {np.percentile(d, 90):.2f}; relative to the "
                     f"voxel's level median {np.nanmedian(rel) * 100:.1f} % p90 {np.nanpercentile(rel, 90) * 100:.1f} %")
    return lines


# ---- the run ---------------------------------------------------------------------------------------------------------
def out_header(src):
    h = laspy.LasHeader(version=src.version, point_format=src.point_format.id)
    h.scales, h.offsets = src.scales, src.offsets
    h.system_identifier = src.system_identifier
    h.generating_software = "dMapper tools/reflectivity.py"
    h.global_encoding = src.global_encoding
    h.file_source_id = src.file_source_id
    h.add_extra_dims([laspy.ExtraBytesParams(name, dt) for name, dt in EXTRA_FIELDS])
    return h


def run(result, out_folder, p, say=print):
    t_start = time.perf_counter()
    lever = None if p.lever_arm is None else np.asarray(p.lever_arm, float)
    cloud, params_file = check_result(result, lever)
    result_dir, out_dir = Path(result).resolve(), Path(out_folder).resolve()
    if out_dir == result_dir or result_dir in out_dir.parents:
        raise Refused(f"the output folder {out_dir} is the result folder or inside it: choose another")
    out_file = out_dir / "scan_lio_merged.laz"
    if out_file.exists():
        raise Refused(f"{out_file} exists: choose a new output folder")
    fitted = p.response == "fitted"
    if fitted and p.range_k != 0.0:
        raise Refused("--response fitted measures the range itself: it does not go with --range-k")
    if p.response_only:
        raise Refused("--response-only needs a result whose chunk clouds carry the extra fields")
    if lever is None:
        lever = read_lever_arm(params_file)
    T, R, P = load_trajectory(result)
    starts = chunk_start_times(result) if fitted else None
    with laspy.open(cloud) as rd:
        dims = set(rd.header.point_format.dimension_names)
        total = rd.header.point_count
    if "gps_time" not in dims:
        raise Refused(f"{cloud}: no point times (gps_time)")
    has_raw = "raw_intensity" in dims  # a result of a run with normalize_reflectivity: its intensity is corrected already
    if total == 0:
        raise Refused(f"{cloud}: no points")

    say(f"result {result_dir}\noutput {out_file}")
    say(f"parameters: min_range_m {p.min_range_m:g}, max_incidence_deg {p.max_incidence_deg:g}, normal_radius_m "
        f"{p.normal_radius_m:g}, normal_voxel_m {p.normal_voxel_m:g}, min_neighbours {p.min_neighbours}, flatness_max "
        f"{p.flatness_max:g}, saturation_value {p.saturation_value:g}, range_k {p.range_k:g}, range_ref_m {p.range_ref_m:g}, "
        f"near_normal_deg {p.near_normal_deg:g}, lever_arm_m ({lever[0]:g}, {lever[1]:g}, {lever[2]:g})"
        + ("" if params_file is None or p.lever_arm is not None else f" from {params_file.name}"))
    say(f"points {total}, trajectory nodes {len(T)}")

    # pass 1: the thinned grid; refuse a cloud without point times before anything is written
    t0 = time.perf_counter()
    grid = VoxelGrid(p.normal_voxel_m)
    times_seen = False
    for block in chunks(cloud, p.chunk_points):
        grid.add(np.column_stack([np.asarray(block.x), np.asarray(block.y), np.asarray(block.z)]))
        times_seen = times_seen or bool(np.any(np.asarray(block.gps_time) != 0))
    if not times_seen:
        raise Refused(f"{cloud}: no point times (gps_time is 0 for every point)")
    grid.finish()
    N, stable, _, _ = voxel_normals(grid.centroids, p.normal_radius_m, p.min_neighbours, p.flatness_max)
    say(f"normals: {len(N)} voxels of {p.normal_voxel_m:g} m, {np.count_nonzero(stable)} "
        f"({100.0 * np.count_nonzero(stable) / max(len(N), 1):.1f} %) with a stable normal; {time.perf_counter() - t0:.1f} s")

    def terms(block):
        xyz = np.column_stack([np.asarray(block.x), np.asarray(block.y), np.asarray(block.z)])
        t = np.asarray(block.gps_time, np.float64) * 1e-9
        raw = np.asarray(block["raw_intensity"] if has_raw else block.intensity)
        origins, outside = sensor_origins(t, T, R, P, lever)
        return (xyz, t, raw, outside) + point_terms(xyz, origins, N[grid.index(xyz)], raw, p)

    # pass 2: the scale factor
    t0 = time.perf_counter()
    nn_raw, nn_norm, outside = [], [], 0
    samples = response_model.Samples(total, p.saturation_value) if fitted else None
    for block in chunks(cloud, p.chunk_points):
        xyz, t, raw, out_n, rng, inc, mark, unscaled = terms(block)
        outside += out_n
        if fitted:
            samples.add(np.clip(np.searchsorted(starts, t, "right") - 1, 0, None), xyz, raw, rng, inc)
        sel = (mark == 0) & (inc < p.near_normal_deg)
        nn_raw.append(raw[sel].astype(np.float64))
        nn_norm.append(unscaled[sel])
    nn_raw, nn_norm = np.concatenate(nn_raw), np.concatenate(nn_norm)
    if len(nn_raw) and np.median(nn_norm) > 0:
        factor = float(np.median(nn_raw) / np.median(nn_norm))
        say(f"scale factor {factor:.6f} (raw median {np.median(nn_raw):g} over {len(nn_raw)} reliable points under "
            f"{p.near_normal_deg:g} deg); {time.perf_counter() - t0:.1f} s")
    else:
        factor = 1.0
        say(f"scale factor 1 (NOT MEASURED: no reliable point under {p.near_normal_deg:g} deg)")
    if outside:
        say(f"points before the first node or more than one node spacing after the last (placed with the first or last node): {outside}")

    response = None
    if fitted:
        t0 = time.perf_counter()
        response = response_model.fit(samples)
        del samples
        say("\n".join(response.summary()) + f"; {time.perf_counter() - t0:.1f} s")
        fitted = not response.use_cosine

    # pass 3: the copy, the marks' shares and the readings
    t0 = time.perf_counter()
    out_dir.mkdir(parents=True, exist_ok=True)
    if response is not None:
        write_table(response, out_dir, say)
    marks = np.zeros(5, np.int64)
    rr, vr = [], []
    with laspy.open(cloud) as rd:
        hdr = out_header(rd.header)
        names = list(rd.header.point_format.dimension_names)
    with laspy.open(out_file, mode="w", header=hdr) as wr:
        for block in chunks(cloud, p.chunk_points):
            xyz, t, raw, _, rng, inc, mark, unscaled = terms(block)
            norm = response.corrected(raw, rng, inc, p.saturation_value) if fitted else written_values(raw, mark, unscaled, factor)
            rec = laspy.ScaleAwarePointRecord.zeros(len(raw), header=hdr)
            for name in names:
                rec[name] = block[name]
            rec["intensity"] = norm
            rec["raw_intensity"] = raw.astype(np.uint16)
            rec["range_m"] = rng.astype(np.float32)
            rec["incidence_deg"] = inc.astype(np.float32)
            rec["mark"] = mark
            wr.write_points(rec)
            marks += np.bincount(mark, minlength=5)[:5]
            rel = mark == 0
            if p.range_reading:
                s = rel & (inc < p.near_normal_deg)
                rr.append((np.floor(rng[s] / p.range_bin_m).astype(np.int64), raw[s].astype(np.uint16), norm[s]))
            if p.views_reading:
                vr.append((voxel_keys(xyz[rel], p.views_voxel_m), t[rel], raw[rel].astype(np.uint16), norm[rel]))
    say(f"written {out_file}; {time.perf_counter() - t0:.1f} s")
    say("marks: " + ", ".join(f"{k} {MARK_NAMES[k]} {marks[k]} ({100.0 * marks[k] / total:.2f} %)" for k in range(5)))
    if p.range_reading:
        say("\n".join(range_reading(*[np.concatenate(c) for c in zip(*rr)], p.range_bin_m)))
    if p.views_reading:
        say("\n".join(views_reading(*[np.concatenate(c) for c in zip(*vr)], p.views_gap_s, p.views_min_points)))
    say(f"total {time.perf_counter() - t_start:.1f} s")
    return {"factor": factor, "marks": marks, "out": out_file, "response": response}


def write_table(response, out_dir, say):
    table = out_dir / "reflectivity_response.csv"
    table.write_text("\n".join(response.csv_lines()) + "\n", encoding="utf-8")
    say(f"written {table}")


def measured_response(chunks, saturation, say):
    """the response of a result's chunk clouds, from their own fields; the pieces in the map's frame"""
    total = 0
    for cloud, _ in chunks:
        with laspy.open(cloud) as rd:
            total += rd.header.point_count
    samples = response_model.Samples(total, saturation)
    for n, (cloud, pose) in enumerate(chunks):
        las = laspy.read(cloud)
        xyz = np.column_stack([np.asarray(las.x), np.asarray(las.y), np.asarray(las.z)]) @ pose[:3, :3].T + pose[:3, 3]
        samples.add(n, xyz, np.asarray(las["raw_intensity"]), np.asarray(las["range_m"]), np.asarray(las["incidence_deg"]))
    say(f"points {total} in {len(chunks)} chunk clouds")
    return response_model.fit(samples)


def convert(result, out_folder, p, say=print):
    """the converter: a result with the extra fields written again with the measured response (see the top)"""
    t_start = time.perf_counter()
    result_dir, out_dir = Path(result).resolve(), Path(out_folder).resolve()
    if out_dir == result_dir or result_dir in out_dir.parents:
        raise Refused(f"the output folder {out_dir} is the result folder or inside it: choose another")
    if out_dir.exists() and any(out_dir.iterdir()):
        raise Refused(f"{out_dir} exists and is not empty: choose a new output folder")
    chunks = field_chunks(result_dir)
    params = sorted(result_dir.glob("dMapper_params_*.toml"))
    saturation = read_setting(params[0], "reflectivity_saturation_value") if len(params) == 1 else None
    source = f"from {params[0].name}" if saturation is not None else "from --saturation-value"
    saturation = float(p.saturation_value if saturation is None else saturation)
    say(f"result {result_dir}\noutput {out_dir}\nsaturation value {saturation:g} {source}")
    response = measured_response(chunks, saturation, say)
    say("\n".join(response.summary()) + f"; {time.perf_counter() - t_start:.1f} s")
    out_dir.mkdir(parents=True, exist_ok=True)
    write_table(response, out_dir, say)
    if response.use_cosine or p.response_only:
        say("no cloud written" + (": the result's own values are the cosine's" if response.use_cosine else " (--response-only)"))
        return {"response": response, "out": out_dir, "written": 0}

    def corrected(points):
        return response.corrected(np.asarray(points["raw_intensity"]), np.asarray(points["range_m"]),
                                  np.asarray(points["incidence_deg"]), saturation)
    merged = result_dir / "scan_lio_merged.laz"
    left_out = []
    for f in result_dir.iterdir():
        if f.name == "overview" or f.name == "reflectivity_response.csv":
            left_out.append(f.name)
        elif f.is_dir():
            shutil.copytree(f, out_dir / f.name)
        elif not (f.name.startswith("scan_lio_") and f.suffix == ".laz"):
            shutil.copy2(f, out_dir / f.name)
    written = 0
    for cloud, _ in chunks:
        las = laspy.read(cloud)
        las.intensity = corrected(las)
        las.write(out_dir / cloud.name)
        written += len(las.intensity)
    say(f"written {len(chunks)} chunk clouds, {written} points; {time.perf_counter() - t_start:.1f} s")
    if p.no_merged or not merged.is_file():
        left_out.append(merged.name)
    elif not has_fields(merged):
        left_out.append(f"{merged.name} (it does not carry the extra fields)")
    else:
        with laspy.open(merged) as rd, laspy.open(out_dir / merged.name, mode="w", header=rd.header) as wr:
            for block in rd.chunk_iterator(p.chunk_points):
                block["intensity"] = corrected(block)
                wr.write_points(block)
        say(f"written {merged.name}; {time.perf_counter() - t_start:.1f} s")
    say(f"not in the copy: {', '.join(left_out) if left_out else 'nothing'}")
    say(f"total {time.perf_counter() - t_start:.1f} s")
    return {"response": response, "out": out_dir, "written": written}


def parser():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("result", help="dMapper result folder (scan_lio_merged.laz, trajectory_lio_*.csv, dMapper_params_*.toml)")
    ap.add_argument("out", help="folder for the copy (scan_lio_merged.laz); not the result folder")
    ap.add_argument("--min-range-m", type=float, default=1.0, help="nearer points are marked 1 (default 1.0)")
    ap.add_argument("--max-incidence-deg", type=float, default=75.0, help="more grazing points are marked 2 (default 75)")
    ap.add_argument("--normal-radius-m", type=float, default=0.10, help="PCA neighbour radius (default 0.10)")
    ap.add_argument("--normal-voxel-m", type=float, default=0.02, help="thinning grid of the normals (default 0.02)")
    ap.add_argument("--min-neighbours", type=int, default=10, help="voxels within the radius, itself included (default 10)")
    ap.add_argument("--flatness-max", type=float, default=0.05, help="smallest eigenvalue over their sum (default 0.05)")
    ap.add_argument("--saturation-value", type=float, default=151, help="raw values at or above are marked 4 (default 151)")
    ap.add_argument("--range-k", type=float, default=0.0,
                    help="range factor exponent: the normalized value divides by (range / range_ref)^k, so correcting "
                         "a raw value that falls with range needs k < 0; 0 = off (default 0)")
    ap.add_argument("--range-ref-m", type=float, default=10.0, help="range factor reference range (default 10)")
    ap.add_argument("--near-normal-deg", type=float, default=30.0,
                    help="incidence limit of the points the scale and the range reading use (default 30)")
    ap.add_argument("--lever-arm", type=float, nargs=3, metavar=("X", "Y", "Z"),
                    help="lever arm [m] instead of the result's settings file")
    ap.add_argument("--response", choices=("cosine", "fitted"), default="cosine",
                    help="cosine: the angle by the cosine, as dMapper's default; fitted: range and angle by the factors "
                         "measured on the result itself (default cosine)")
    ap.add_argument("--no-merged", action="store_true", help="with a result that has the extra fields: leave the merged cloud out")
    ap.add_argument("--response-only", action="store_true",
                    help="with a result that has the extra fields: measure and write the table, no cloud")
    ap.add_argument("--chunk-points", type=int, default=2_000_000, help="points read at a time (default 2000000)")
    ap.add_argument("--range-reading", action="store_true", help="D8 reading 1: medians per range bin")
    ap.add_argument("--range-bin-m", type=float, default=1.0, help="range bin (default 1.0)")
    ap.add_argument("--views-reading", action="store_true", help="D8 reading 2: two passes per voxel")
    ap.add_argument("--views-voxel-m", type=float, default=0.05, help="voxel of the views reading (default 0.05)")
    ap.add_argument("--views-gap-s", type=float, default=20.0, help="time gap that separates passes (default 20)")
    ap.add_argument("--views-min-points", type=int, default=3, help="points per pass at least (default 3)")
    return ap


def printable(stream):
    """a folder name the console's or a log file's encoding lacks (a letter like o with a double acute) is written
    escaped instead of stopping the tool"""
    if hasattr(stream, "reconfigure"):
        stream.reconfigure(errors="backslashreplace")
    return stream


def main(argv=None):
    a = parser().parse_args(argv)
    printable(sys.stdout), printable(sys.stderr)
    try:
        if a.response == "fitted" and Path(a.result).is_dir() and field_chunks(a.result):
            return 1 if convert(a.result, a.out, a)["response"].use_cosine else 0
        run(a.result, a.out, a)
    except Refused as e:
        print(f"refused: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
