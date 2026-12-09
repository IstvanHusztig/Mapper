#!/usr/bin/env python3
"""Map-free blind-passage detector: the reference for the recorder's live warning (OpenSpec change
`blind-passage-reference`).

A passage is blind for the scanner when no surface faces along it. Per window of the recording's own time (1 s by
default) this tool uses only what a recorder has live, the points of that window in the mounted frame:
  * points between --min-range and --max-range from the sensor, thinned to one centroid per --voxel cube;
  * for each centroid the PCA of the centroids within --radius: a surface piece when it has at least
    --min-neighbours and its smallest eigenvalue / sum is at most --flatness-max; its normal is the smallest
    eigenvector; every piece counts once;
  * the normal scatter S = sum n n^T; ratio = smallest / largest eigenvalue; weak axis = the smallest eigenvector
    (in a tube the normals lie in the cross-section, so it is the tube's axis; no walking direction needed);
  * a window with fewer than --min-pieces pieces has no reading.
Events (on the ratio, or with --reading l_min on the smallest eigenvalue: about the number of pieces facing the weak
axis, which does not shrink as more of a tube comes into range, as the ratio does): a blind stretch starts when the
reading stays below --ratio-on for --persist seconds of read windows, and ends
when it stays at or above --ratio-off (> ratio-on) for --persist seconds. Unread windows neither start, end nor
interrupt a run. The event time is the first window of the persisting run; the decision time is when a live recorder
knows it (the end of the window that completes the persistence). With --limit S a warning is shown for at most S
seconds from its decision time: it then ends with the note "limit", and no new stretch starts until the reading has
stayed at or above --ratio-off for --persist seconds (the warning is feedback for the surveyor; one that the place
cannot clear goes away by itself).

  blind_passage.py windows <recording folder> <windows.csv> [parameters]
  blind_passage.py events <windows.csv> <events.csv> [--ratio-on R] [--ratio-off R] [--persist S] [--limit S]
  blind_passage.py compare <windows.csv> <events.csv> <loop closure capture> <passage_stretches.csv>
  blind_passage.py check <reference folder> <recording folder> <name>

`compare` reads dMapper's view of the same recording: its blind stretches (the passage stage's
`passage_stretches.csv`) and the windows' readings and trajectory in a loop closure capture (format 2 or later). It
refuses when the capture's times do not match the recording's (first and last node within --time-tolerance of the
windows' span).
"""
import argparse
import csv
import glob
import hashlib
import json
import sys
from dataclasses import asdict, dataclass, fields
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


@dataclass(frozen=True)
class Definition:
    window: float = 1.0
    min_range: float = 0.5
    max_range: float = 20.0
    voxel: float = 0.10
    radius: float = 0.30
    min_neighbours: int = 8
    flatness_max: float = 0.05
    min_pieces: int = 50


@dataclass(frozen=True)
class EventRule:
    ratio_on: float = 0.05
    ratio_off: float = 0.10
    persist: float = 3.0
    reading: str = "ratio"  # the reading the thresholds act on: "ratio" or "l_min" (pieces facing the weak axis)
    limit: float = 0.0      # seconds a warning stays shown at most (0: no limit); then silent until the reading is back


WINDOW_COLUMNS = ["window", "t_begin", "t_end", "points", "voxels", "pieces", "ratio", "l_min", "l_mid", "l_max",
                  "weak_x", "weak_y", "weak_z", "no_reading"]
EVENT_COLUMNS = ["event", "t", "t_decision", "ratio", "weak_x", "weak_y", "weak_z", "duration", "note"]


# ----------------------------------------------------------------------------------------------------------- windows

def surface_pieces(points, d: Definition):
    """Unit normals (K, 3) of the flat pieces of one window's points (N, 3), and the voxel count."""
    p = points[np.linalg.norm(points, axis=1) >= d.min_range]
    p = p[np.linalg.norm(p, axis=1) <= d.max_range]
    if len(p) == 0:
        return np.zeros((0, 3)), 0
    key = np.floor(p / d.voxel).astype(np.int64)
    _, inv, cnt = np.unique(key, axis=0, return_inverse=True, return_counts=True)
    inv = inv.reshape(-1)
    c = np.zeros((len(cnt), 3))
    for k in range(3):
        c[:, k] = np.bincount(inv, weights=p[:, k], minlength=len(cnt))
    c /= cnt[:, None]
    tree = cKDTree(c)
    pairs = tree.query_pairs(d.radius, output_type="ndarray")
    i = np.r_[pairs[:, 0], pairs[:, 1], np.arange(len(c))]
    j = np.r_[pairs[:, 1], pairs[:, 0], np.arange(len(c))]
    dv = c[j] - c[i]
    n = np.bincount(i, minlength=len(c)).astype(float)
    s = np.stack([np.bincount(i, weights=dv[:, k], minlength=len(c)) for k in range(3)], axis=1)
    ss = np.zeros((len(c), 3, 3))
    for a in range(3):
        for b in range(a, 3):
            ss[:, a, b] = np.bincount(i, weights=dv[:, a] * dv[:, b], minlength=len(c))
            ss[:, b, a] = ss[:, a, b]
    keep = n >= d.min_neighbours
    if not np.any(keep):
        return np.zeros((0, 3)), len(c)
    m = s[keep] / n[keep, None]
    cov = ss[keep] / n[keep, None, None] - m[:, :, None] * m[:, None, :]
    w, v = np.linalg.eigh(cov)
    total = w.sum(axis=1)
    flat = (total > 0) & (w[:, 0] <= d.flatness_max * total)
    return v[flat, :, 0], len(c)


def window_reading(normals, d: Definition):
    """(ratio, eigenvalues ascending, weak axis) of the normal scatter, or None below min_pieces."""
    if len(normals) < d.min_pieces:
        return None
    S = normals.T @ normals
    w, v = np.linalg.eigh(S)
    axis = v[:, 0]
    k = int(np.argmax(np.abs(axis)))
    if axis[k] < 0:  # sign fixed for a stable table: the largest component positive
        axis = -axis
    return float(w[0] / w[2]) if w[2] > 0 else 0.0, w, axis


def recording_laz(folder):
    files = sorted(glob.glob(str(Path(folder) / "lidar*.laz")) + glob.glob(str(Path(folder) / "lidar*.las")))
    if not files:
        raise SystemExit(f"{folder}: no lidar*.laz / lidar*.las")
    return files


def iter_points(files, chunk=2_000_000):
    import laspy
    for f in files:
        with laspy.open(f) as r:
            for pts in r.chunk_iterator(chunk):
                yield np.asarray(pts.gps_time, dtype=float), np.column_stack(
                    [np.asarray(pts.x), np.asarray(pts.y), np.asarray(pts.z)])


def windows_rows(chunks, d: Definition):
    """One row per window from (times, points) chunks in time order (a recording's points)."""
    rows = []
    buf_t, buf_p, current = [], [], None

    def flush(idx, t_list, p_list):
        pts = np.concatenate(p_list) if p_list else np.zeros((0, 3))
        normals, voxels = surface_pieces(pts, d)
        r = window_reading(normals, d)
        row = {"window": idx, "t_begin": idx * d.window, "t_end": (idx + 1) * d.window, "points": len(pts),
               "voxels": voxels, "pieces": len(normals)}
        if r is None:
            row.update({c: "" for c in WINDOW_COLUMNS[6:13]})
            row["no_reading"] = "too few points" if voxels < d.min_pieces else "too few pieces"
        else:
            ratio, w, a = r
            row.update({"ratio": ratio, "l_min": w[0], "l_mid": w[1], "l_max": w[2],
                        "weak_x": a[0], "weak_y": a[1], "weak_z": a[2], "no_reading": ""})
        rows.append(row)

    for t, p in chunks:
        order = np.argsort(t, kind="stable")
        t, p = t[order], p[order]
        idx = np.floor(t / d.window).astype(np.int64)
        for w in np.unique(idx):
            sel = idx == w
            if current is not None and w != current:
                if w < current:
                    raise SystemExit(f"points out of time order (window {w} after {current})")
                flush(current, buf_t, buf_p)
                for gap in range(current + 1, w):
                    flush(gap, [], [])
                buf_t, buf_p = [], []
            current = w
            buf_t.append(t[sel])
            buf_p.append(p[sel])
    if current is not None:
        flush(current, buf_t, buf_p)
    return rows


def fmt(v):
    return f"{v:.9g}" if isinstance(v, float) else str(v)


def write_csv(path, columns, rows, header_lines=()):
    with open(path, "w", newline="") as f:
        for line in header_lines:
            f.write(f"# {line}\n")
        w = csv.writer(f)
        w.writerow(columns)
        for r in rows:
            w.writerow([fmt(r[c]) for c in columns])


def read_csv(path):
    with open(path, newline="") as f:
        lines = [l for l in f if not l.startswith("#")]
    return list(csv.DictReader(lines))


def file_identity(files):
    out = []
    for f in files:
        h = hashlib.sha256()
        with open(f, "rb") as fh:
            for block in iter(lambda: fh.read(1 << 22), b""):
                h.update(block)
        out.append({"file": Path(f).name, "bytes": Path(f).stat().st_size, "sha256": h.hexdigest()})
    return out


# ------------------------------------------------------------------------------------------------------------ events

def axis_mean(axes):
    """Mean of sign-free axes: the largest eigenvector of sum a a^T."""
    A = np.asarray(axes, dtype=float)
    w, v = np.linalg.eigh(A.T @ A)
    a = v[:, 2]
    k = int(np.argmax(np.abs(a)))
    return -a if a[k] < 0 else a


def events_from_windows(rows, rule: EventRule):
    """blind_start / blind_end events from window rows (dicts with t_begin, t_end, ratio ('' when unread), weak_*)."""
    if not rule.ratio_off > rule.ratio_on:
        raise ValueError("ratio_off must be above ratio_on")
    if rule.reading not in ("ratio", "l_min"):
        raise ValueError("reading must be ratio or l_min")
    if rule.limit < 0:
        raise ValueError("limit must be zero (none) or positive")
    out = []
    blind = False   # a stretch is open: the warning is shown
    muted = False   # the limit ended the stretch and the reading has not come back yet: no new stretch
    run = []        # read windows of the current candidate run (start or end)
    stretch = []    # read windows of the open stretch
    start_t = shown_t = None
    for r in rows:
        if r["ratio"] in ("", None):
            continue
        ratio = float(r[rule.reading])
        axis = [float(r["weak_x"]), float(r["weak_y"]), float(r["weak_z"])]
        win = (float(r["t_begin"]), float(r["t_end"]), ratio, axis)
        if blind:
            stretch.append(win)
        qualifies = ratio >= rule.ratio_off if (blind or muted) else ratio < rule.ratio_on
        if qualifies:
            run.append(win)
        else:
            run = []
        if run and sum(x[1] - x[0] for x in run) + 1e-9 >= rule.persist:
            if muted:
                muted = False   # the reading is back: the rule is armed again, without an event
            elif not blind:
                a = axis_mean([x[3] for x in run])
                start_t, shown_t = run[0][0], run[-1][1]
                out.append({"event": "blind_start", "t": start_t, "t_decision": shown_t,
                            "ratio": float(np.mean([x[2] for x in run])), "weak_x": a[0], "weak_y": a[1],
                            "weak_z": a[2], "duration": "", "note": ""})
                stretch = list(run)
                blind = True
            else:
                inside = [x for x in stretch if x[0] < run[0][0]]
                a = axis_mean([x[3] for x in inside]) if inside else np.full(3, np.nan)
                out.append({"event": "blind_end", "t": run[0][0], "t_decision": run[-1][1],
                            "ratio": float(np.mean([x[2] for x in inside])) if inside else float("nan"),
                            "weak_x": a[0], "weak_y": a[1], "weak_z": a[2], "duration": run[0][0] - start_t,
                            "note": ""})
                blind = False
                stretch = []
            run = []
            continue
        if blind and rule.limit > 0 and win[1] - shown_t + 1e-9 >= rule.limit:
            # the warning has been shown for the limit: it ends here, and nothing starts until the reading is back
            a = axis_mean([x[3] for x in stretch])
            out.append({"event": "blind_end", "t": win[1], "t_decision": win[1],
                        "ratio": float(np.mean([x[2] for x in stretch])), "weak_x": a[0], "weak_y": a[1],
                        "weak_z": a[2], "duration": win[1] - start_t, "note": "limit"})
            blind, muted = False, True
            stretch = []
    if blind and stretch:
        a = axis_mean([x[3] for x in stretch])
        end = stretch[-1][1]
        out.append({"event": "blind_end", "t": end, "t_decision": end,
                    "ratio": float(np.mean([x[2] for x in stretch])), "weak_x": a[0], "weak_y": a[1],
                    "weak_z": a[2], "duration": end - start_t, "note": "recording end"})
    return out


def stretches_of(events):
    """[(t_start, t_end)] from an event list."""
    out, start = [], None
    for e in events:
        if e["event"] == "blind_start":
            start = float(e["t"])
        elif e["event"] == "blind_end" and start is not None:
            out.append((start, float(e["t"])))
            start = None
    return out


# ----------------------------------------------------------------------------------------------------------- compare

def overlap(a, b):
    return max(0.0, min(a[1], b[1]) - max(a[0], b[0]))


def compare(rows, events, capture, dm_stretches, tolerance=2.0):
    """Agreement of the tool with dMapper: per dMapper stretch coverage, delays; false alarm; axis angles."""
    read = [r for r in rows if r["ratio"] not in ("", None)]
    t0, t1 = float(rows[0]["t_begin"]), float(rows[-1]["t_end"])
    n0, n1 = float(capture.node_t[0]), float(capture.node_t[-1])
    if n0 < t0 - tolerance or n1 > t1 + tolerance or abs(n1 - t1) > tolerance + 1.0 or abs(n0 - t0) > tolerance:
        raise ValueError(f"the capture's times {n0:.2f}-{n1:.2f} s do not match the recording's windows "
                         f"{t0:.2f}-{t1:.2f} s (tolerance {tolerance} s): another recording?")
    mine = stretches_of(events)
    out = {"recording_s": t1 - t0, "windows": len(rows), "read": len(read), "tool_stretches": mine, "dmapper": []}
    for s in dm_stretches:
        cov = sum(overlap(s, m) for m in mine)
        first = [m for m in mine if overlap(s, m) > 0]
        out["dmapper"].append({"t_first": s[0], "t_last": s[1], "duration": s[1] - s[0],
                               "covered": cov / (s[1] - s[0]) if s[1] > s[0] else float("nan"),
                               "start_delay": (first[0][0] - s[0]) if first else None,
                               "end_delay": (first[-1][1] - s[1]) if first else None})
    false = sum((m[1] - m[0]) - sum(overlap(m, s) for s in dm_stretches) for m in mine)
    out["false_blind_s"] = false
    out["false_stretches"] = sum(1 for m in mine if all(overlap(m, s) == 0 for s in dm_stretches))
    # axis angle inside dMapper's stretches: the tool's axis rotated to the world by the trajectory at the window's
    # middle, against the readings' weak axis of the dMapper window containing that time (sign-free angle)
    rd = capture.readings
    if rd is None:
        out["axis_angles_deg"] = None
        return out
    node_t = np.asarray(capture.node_t)
    rt = np.asarray(rd["t"]) + node_t[0]
    angles = []
    for r in read:
        tm = 0.5 * (float(r["t_begin"]) + float(r["t_end"]))
        if not any(s[0] <= tm <= s[1] for s in dm_stretches):
            continue
        k = int(np.clip(np.searchsorted(node_t, tm), 0, len(node_t) - 1))
        R = np.asarray(capture.node_pose[k])[:3, :3]
        a = R @ np.array([float(r["weak_x"]), float(r["weak_y"]), float(r["weak_z"])])
        wi = int(np.clip(np.searchsorted(rt, tm, side="right") - 1, 0, len(rt) - 1))
        if not rd["present"][wi]:
            continue
        b = np.asarray(rd["weak"][wi], dtype=float)
        c = abs(float(a @ b) / (np.linalg.norm(a) * np.linalg.norm(b)))
        angles.append(float(np.degrees(np.arccos(min(1.0, c)))))
    out["axis_angles_deg"] = angles
    return out


def read_stretches(path):
    return [(float(r["t_first"]), float(r["t_last"])) for r in read_csv(path)]


def print_compare(res):
    print(f"recording {res['recording_s']:.1f} s, windows {res['windows']}, read {res['read']}")
    print(f"tool stretches: " + (", ".join(f"{a:.1f}-{b:.1f}" for a, b in res["tool_stretches"]) or "none"))
    for s in res["dmapper"]:
        sd = "-" if s["start_delay"] is None else f"{s['start_delay']:+.1f}"
        ed = "-" if s["end_delay"] is None else f"{s['end_delay']:+.1f}"
        print(f"dMapper stretch {s['t_first']:.1f}-{s['t_last']:.1f} s ({s['duration']:.1f} s): covered "
              f"{100 * s['covered']:.0f} %, start delay {sd} s, end delay {ed} s")
    print(f"tool blind time outside dMapper's stretches: {res['false_blind_s']:.1f} s in "
          f"{res['false_stretches']} stretch(es) wholly outside")
    a = res["axis_angles_deg"]
    if a is None:
        print("axis angle: NOT MEASURED (the capture has no readings)")
    elif not a:
        print("axis angle: no read window inside dMapper's stretches")
    else:
        print(f"axis angle to dMapper's weak axis inside its stretches: median {np.median(a):.1f} deg, "
              f"p90 {np.percentile(a, 90):.1f} deg ({len(a)} windows)")


# -------------------------------------------------------------------------------------------------------------- main

def add_definition_args(p):
    for f in fields(Definition):
        p.add_argument("--" + f.name.replace("_", "-"), type=type(f.default), default=f.default)


def add_rule_args(p):
    for f in fields(EventRule):
        p.add_argument("--" + f.name.replace("_", "-"), type=type(f.default), default=f.default)


def definition_of(args):
    return Definition(**{f.name: getattr(args, f.name) for f in fields(Definition)})


def rule_of(args):
    return EventRule(**{f.name: getattr(args, f.name) for f in fields(EventRule)})


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    pw = sub.add_parser("windows")
    pw.add_argument("recording")
    pw.add_argument("out")
    add_definition_args(pw)
    pe = sub.add_parser("events")
    pe.add_argument("windows")
    pe.add_argument("out")
    add_rule_args(pe)
    pc = sub.add_parser("compare")
    pc.add_argument("windows")
    pc.add_argument("events")
    pc.add_argument("capture")
    pc.add_argument("stretches")
    pc.add_argument("--time-tolerance", type=float, default=2.0)
    pc.add_argument("--json")
    pk = sub.add_parser("check")
    pk.add_argument("reference")
    pk.add_argument("recording")
    pk.add_argument("name")
    a = ap.parse_args(argv)

    if a.cmd == "windows":
        d = definition_of(a)
        print("definition: " + ", ".join(f"{k}={v}" for k, v in asdict(d).items()))
        files = recording_laz(a.recording)
        rows = windows_rows(iter_points(files), d)
        write_csv(a.out, WINDOW_COLUMNS, rows, ["definition " + json.dumps(asdict(d))])
        read = sum(1 for r in rows if r["no_reading"] == "")
        print(f"{len(rows)} windows, {read} read, written {a.out}")
        return 0
    if a.cmd == "events":
        rule = rule_of(a)
        ev = events_from_windows(read_csv(a.windows), rule)
        write_csv(a.out, EVENT_COLUMNS, ev, ["rule " + json.dumps(asdict(rule))])
        print(f"{len(ev)} events, stretches: " + (", ".join(f"{x:.1f}-{y:.1f}" for x, y in stretches_of(ev)) or "none"))
        return 0
    if a.cmd == "compare":
        sys.path.insert(0, str(Path(__file__).resolve().parent))
        import loop_graph as lg
        try:
            res = compare(read_csv(a.windows), read_csv(a.events), lg.read_capture(a.capture),
                          read_stretches(a.stretches), a.time_tolerance)
        except ValueError as e:
            print(f"refused: {e}")
            return 1
        print_compare(res)
        if a.json:
            Path(a.json).write_text(json.dumps(res, indent=1))
        return 0
    if a.cmd == "check":
        ref = Path(a.reference)
        meta = json.loads((ref / "definition.json").read_text())
        d, rule = Definition(**meta["definition"]), EventRule(**meta["rule"])
        rows = windows_rows(iter_points(recording_laz(a.recording)), d)
        ev = events_from_windows([{k: fmt(v) for k, v in r.items()} for r in rows], rule)
        tmp_w = [[fmt(r[c]) for c in WINDOW_COLUMNS] for r in rows]
        tmp_e = [[fmt(r[c]) for c in EVENT_COLUMNS] for r in ev]
        ref_w = [[r[c] for c in WINDOW_COLUMNS] for r in read_csv(ref / f"windows_{a.name}.csv")]
        ref_e = [[r[c] for c in EVENT_COLUMNS] for r in read_csv(ref / f"events_{a.name}.csv")]
        bad_w = sum(1 for x, y in zip(tmp_w, ref_w) if x != y) + abs(len(tmp_w) - len(ref_w))
        bad_e = sum(1 for x, y in zip(tmp_e, ref_e) if x != y) + abs(len(tmp_e) - len(ref_e))
        print(f"{a.name}: windows {len(tmp_w)} ({bad_w} differ), events {len(tmp_e)} ({bad_e} differ)")
        return 0 if bad_w == 0 and bad_e == 0 else 1
    return 2


if __name__ == "__main__":
    sys.exit(main())
