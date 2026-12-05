"""One command for a new scan: the chain accepted on recording 9 (revisit-joint-fit task 2.34c point 18, `fit_d29`;
change passage-chain-tool), then its general measures, for any recording folder. Each step writes into the work folder
and is skipped when its output is already there (delete the output to redo a step); every step's log is kept.
An output is written under a temporary name (`.partial`) and renamed when its step succeeded, so a crash leaves nothing
that looks done; dMapper writes its own folder, and there the snapshot or capture it writes last is the output. Each
step's stamp (`stamps/<step>.json`: its inputs' sizes and times, the settings' content, its arguments) is written after
it; before the first step every kept output is checked against its stamp, and one made from other inputs or arguments,
or without a stamp, stops the chain naming what to delete; a step to be redone stops it when a later step's output is
kept (R14). The stations' face cache lies in their output folder, keyed by the capture (R13).

  python tools/passage_chain.py <recording folder> <work folder> [--exe <dMapper.exe>] [--sensor-settings <toml>]
                                [--settings <toml>] [--settings-lc <toml>] [--level5-whole 12] [--level5 30]
                                [--local-cap-s 1] [--fit-set NAME=VALUE ...]
                                [--steps rests,imu,odometry,capture,stations,fit,cloud,measure] [--force-memory]
                                [--portions [--portion-set NAME=VALUE ...]]

The repo is this file's folder's parent; dMapper is `--exe`, else the repo's out/build/x64-Release/bin/dMapper.exe (as
the verification kit finds it, tools/kit_lib.py). The chain refuses to start, naming what is missing, without the
recording, the executable (when a step needs it) or one of the repo tools it calls.

Settings (design D2): the two settings files are derived into the work folder from a sensor settings file
(`--sensor-settings`, default settings/livox-vertical.toml) with the fixed list CHANGES below, printed in the log:
`odometry.toml` for the odometry run, `capture.toml` for the capture run. From settings/livox-vertical.toml they equal
recording 9's `settings_bias_off_g.toml` and `settings_bias_off_lc_g.toml` in every setting (tests/test_passage_chain.py).
`--settings` / `--settings-lc` take another file instead, for experiments; the log says so.

Before the steps the clocks are checked (R18): the chain's times are seconds from the first IMU sample, read as the
recorder's clock; it refuses a recording whose first IMU stamp and first point time differ, or start from zero, by more
than 0.1 s [1.4 ms and 10 us].

Steps (recording 9's times in brackets):
 1. rests      the start and the end rest read from the IMU: the longest run of still seconds that begins within the
               first 3 s, and the one that ends within the last 3 s (still: gyro scatter below 2 deg/s on every axis and
               force scatter below 2.5 % of 1 g over 1 s; each rest at least 4 s) [0-12 s, 223-232 s]. With one rest
               only, its gyro bias is used for the whole recording, constant (a drift is not followed: weaker); with
               none the chain stops (the field procedure asks for a short rest at both ends).
 2. imu        a corrected copy of the recording: the gyro minus its bias, the mean of each rest, linear between the
               rests' middles; the point files hard-linked, every other column byte for byte.
 3. odometry   dMapper with the running gyro-bias estimate off and the acceleration offset held (`odometry.toml`).
 4. capture    dMapper from that run's odometry snapshot with the loop closure on, for its capture (`capture.toml`).
 5. stations   tools/passage_stations.py on the capture: a blind stretch placed along the passage by faces across it.
 6. fit        tools/revisit_fit.py over the walk between the rests (from 2 s after the start rest to 1.5 s before the
               end rest) [14-222 s]: 4 updates at every level taken whole (`fit_coarse`), 12 more at the finest
               level taken whole (`fit_settle`, `--level5-whole`), then 30 there with a reversing update shortened
               (`fit`, `--level5`): 46 at the finest level in all, the schedule `fit_d29` was made with; the coarse
               shape tie off, free space not used. In the two fine stages each knot's update is capped on its own
               (`local_cap_s`, `--local-cap-s`, default 1 s; 0 = one divisor for the whole update): with one divisor a
               knot anywhere braked every other and left a moment of recording 9 0.4 m short (2026-12-01); the coarse
               levels keep one divisor, which holds back their wrong-way pulls (per knot there the recess ended worse).
               In every stage the start along the passage is believed only as well as the stations state it
               (`stay_from_stations`): inside a bridge the stations place only its ends, and a start held at 0.3 m
               there kept a moment of recording 9 1.1-1.4 m off through every coarse stage (change
               passage-bridge-placed-first, 2026-12-02).
               About 2 h for 3.5 min of walk and up to 7.5 GB of memory: refused below 10 GB free (`--force-memory`).
 7. cloud      the ends outside the fitted times carried rigidly with the first and the last fitted node
               (`fit/trajectory_whole`, design D4), the cloud of the whole recording (`scan_fit.laz`), and the stations'
               own cloud (`scan_stations.laz`) for comparison.
 8. measure    the general measures (design D3), valid on any recording: the odometry's run health; the fit's motion
               reading per level and stage; the stations' report (joins, bridges, views not joined); the fit's report
               (updates, the last update, knots not held along, the share of the walk not judged per axis); the walked
               line's departure from one straight axis, as a number; `summary.md`. The measures that assume one
               straight passage or recording 9's places are tools/passage_check_rec9.py (recording 9 only); the
               summary names them as not valid where the walked line leaves its straight axis beyond 0.5 m.

Known limits (revisit-joint-fit design D34): a stretch without relief is not held along; the length came out 0.6 %
short on recording 9; recording 9's yardstick leaves about a third of a walk unjudged. The ends are carried rigidly;
anchored joins are stage D's (R25).

--portions (change passage-fit-portions, design D1, D7, D8; group 1: the listing only): after the stations a step
`portions` reads their `stretches.csv` and the stations' trajectory (the start of any fit) and lists the portions, before
any fit: stretches of one place are grouped (the walked lines within `same_place_m` in plan and `same_place_height_m` in
height over at least `same_place_share` of the shorter one's path: path length, not time), ranges whose stretches share
a time are joined, each portion gets one range (its first stretch to its last, widened by the margin: `portion_margin_s`
20 s, lengthened until the walk covered `portion_margin_min_m` 5 m, at most `portion_margin_max_s` 60 s, cut at the walk
between the rests); where only the margins of two neighbours overlap, the sound walk between them is cut in its middle
when it is at least twice `end_handle_s` (10 s: 20 s), else the two are one portion. A portion is fitted only when its range
passes a place twice (at least `same_place_share` of its stretches' path has another part of the range's walk at least
`visit_gap_s` away in time and at least `same_place_path_m` (10 m) away along the walked path, within the same distances: a pause is not a second visit); otherwise "one pass: not fitted". `portions.csv` and the log give
each portion's range, stretches, margins, whether it is fitted and its estimated memory (0.036 GB per second times
1.3). The fit per portion is not built yet: with --portions the chain stops after the list and says so. The constants
are `PortionRule`'s; --portion-set NAME=VALUE changes one (logged). Without --portions nothing of this runs."""
import argparse
import csv
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import time
import tomllib
from dataclasses import dataclass, fields, replace
from pathlib import Path

import numpy as np

TOOLS = Path(__file__).resolve().parent
REPO = TOOLS.parent
sys.path.insert(0, str(TOOLS))
import kit_lib  # noqa: E402
import passage_check_rec9 as rec9  # noqa: E402  (the walked line's straight axis: one definition for both tools)

EXE = kit_lib.BIN / "dMapper.exe"
SENSOR_SETTINGS = REPO / "settings" / "livox-vertical.toml"
STEPS = ("rests", "imu", "odometry", "capture", "stations", "fit", "cloud", "measure")
STEPS_PORTIONS = ("rests", "imu", "odometry", "capture", "stations", "portions")   # --portions: the list only (group 1)
NEEDED_TOOLS = ("passage_stations.py", "revisit_fit.py", "cloud_from_trajectory.py", "run_health.py")

REST_GYRO_DEG_S = 2.0      # as revisit_fit.Rule.rest_gyro_scatter_deg_s
REST_FORCE_SHARE = 0.025   # as revisit_fit.Rule.rest_force_share
REST_MIN_S = 4.0
REST_EDGE_S = 3.0
FIT_AFTER_REST_S, FIT_BEFORE_REST_S = 2.0, 1.5
FREE_MEMORY_GB = 10.0
CLOCK_LIMIT_S = 0.1     # R18: the IMU's and the points' clocks start together near zero

# design D2: the changes to the sensor settings file, per run (section, setting, value, runs, why)
BOTH = ("odometry", "capture")
CHANGES = (
    ("gyro_bias_estimation", "use_gyro_bias_estimation", False, BOTH, "the gyro bias is taken out of the IMU copy from the rests"),
    ("imu_translation", "imu_acceleration_offset_rw_mps2_sqrt_s", 0.0001, BOTH, "the acceleration offset held"),
    ("loop_closure", "use_loop_closure", False, ("odometry",), "the odometry run only writes the snapshot"),
    ("loop_closure", "loop_closure_fine_time_placement", False, ("capture",), "the stations place the blind stretches"),
    ("lidar_odometry_debug_info", "save_odometry_snapshot", True, BOTH, "the capture run starts from the snapshot"),
    ("lidar_odometry_debug_info", "capture_loop_closure", True, BOTH, "the stations and the fit read the capture"),
    ("lidar_odometry_debug_info", "log_window_diagnostics", True, BOTH, "the run health reads them"),
    ("lidar_odometry_debug_info", "log_window_verdict", True, BOTH, "the run health reads them"),
)
SETTINGS_FILES = {"odometry": "odometry.toml", "capture": "capture.toml"}


# ---------------------------------------------------------------- the settings (design D2)

def toml_value(v):
    if isinstance(v, bool):
        return "true" if v else "false"
    return repr(v)


def derive_settings(sensor_toml, role):
    """the sensor settings file's text with the changes of `role` ("odometry" or "capture") applied, each with a
    comment line naming the chain; the result is checked against the sensor file setting by setting"""
    if role not in SETTINGS_FILES:
        raise ValueError(f"unknown run {role!r}")
    sensor_toml = Path(sensor_toml)
    text = sensor_toml.read_text(encoding="utf-8")
    lines = text.splitlines()
    changes = [c for c in CHANGES if role in c[3]]
    head = re.compile(r"^\s*\[([^\]]+)\]\s*(#.*)?$")
    for section, key, value, _, why in changes:
        new = [f"# passage chain ({role} run): {why}", f"{key} = {toml_value(value)}"]
        start = next((i for i, x in enumerate(lines) if (m := head.match(x)) and m.group(1).strip() == section), None)
        if start is None:
            lines += ["", f"[{section}]"] + new
            continue
        end = next((i for i in range(start + 1, len(lines)) if head.match(lines[i])), len(lines))
        at = next((i for i in range(start + 1, end) if re.match(rf"^\s*{re.escape(key)}\s*=", lines[i])), None)
        if at is not None:
            lines[at:at + 1] = new
        else:
            last = max([i for i in range(start, end) if lines[i].strip()] or [start])
            lines[last + 1:last + 1] = new
    out = (f"# derived by tools/passage_chain.py from {sensor_toml.as_posix()} for the chain's {role} run\n"
           + "\n".join(lines) + "\n")
    want = flat_settings(tomllib.loads(text))
    for section, key, value, _, _ in changes:
        want[(section, key)] = value
    got = flat_settings(tomllib.loads(out))
    if got != want:
        bad = sorted(k for k in set(got) | set(want) if got.get(k, "<missing>") != want.get(k, "<missing>"))
        raise ValueError(f"derived {role} settings differ from the intended ones in {bad}")
    return out


def flat_settings(d):
    """{(section, setting): value}"""
    out = {}
    for s, v in d.items():
        if isinstance(v, dict):
            for k, x in v.items():
                out[(s, k)] = x
        else:
            out[("", s)] = v
    return out


def changes_text():
    return "; ".join(f"[{s}] {k} = {toml_value(v)} ({' and '.join(r)} run{'s' if len(r) > 1 else ''})" for s, k, v, r, _ in CHANGES)


# ---------------------------------------------------------------- the IMU and its rests

def read_imu(path):
    """header, rows (as text fields), gyro (n, 3) [rad/s], acc (n, 3) [g], t (n,) [s from the first sample]"""
    lines = Path(path).read_text().splitlines()
    head = lines[0].split()
    rows = [x.split() for x in lines[1:] if x.strip()]
    col = {name: i for i, name in enumerate(head)}
    g = np.array([[float(r[col["gyroX"]]), float(r[col["gyroY"]]), float(r[col["gyroZ"]])] for r in rows])
    a = np.array([[float(r[col["accX"]]), float(r[col["accY"]]), float(r[col["accZ"]])] for r in rows])
    t = np.array([int(r[col["timestamp"]]) for r in rows]) * 1e-9
    return lines[0], rows, col, g, a, t


def still_seconds(g, a, t, block_s=1.0):
    """per block of 1 s: (start, end, still)"""
    edges = np.arange(t[0], t[-1] + block_s, block_s)
    k = np.searchsorted(t, edges)
    out = []
    size = np.linalg.norm(a, axis=1)
    for i in range(len(edges) - 1):
        s0, s1 = k[i], k[i + 1]
        if s1 - s0 < 10:
            out.append((edges[i], edges[i + 1], False))
            continue
        quiet = np.degrees(g[s0:s1].std(axis=0)).max() < REST_GYRO_DEG_S and size[s0:s1].std() < REST_FORCE_SHARE * np.median(size[s0:s1])
        out.append((edges[i], edges[i + 1], bool(quiet)))
    return out


def find_rests(g, a, t):
    """(start rest (t0, t1), end rest (t0, t1)) or raise ValueError with the reason"""
    blocks = still_seconds(g, a, t)
    runs, cur = [], None
    for b0, b1, q in blocks:
        if q:
            cur = [cur[0], b1] if cur else [b0, b1]
        elif cur:
            runs.append(tuple(cur))
            cur = None
    if cur:
        runs.append(tuple(cur))
    start = [r for r in runs if r[0] <= t[0] + REST_EDGE_S and r[1] - r[0] >= REST_MIN_S]
    end = [r for r in runs if r[1] >= t[-1] - REST_EDGE_S and r[1] - r[0] >= REST_MIN_S]
    s = max(start, key=lambda r: r[1] - r[0]) if start else None
    e = max(end, key=lambda r: r[1] - r[0]) if end else None
    if s is None and e is None:
        raise ValueError(f"no rest of at least {REST_MIN_S:g} s at the start or at the end (runs of still seconds: "
                         + ", ".join(f"{a_:.0f}-{b_:.0f} s" for a_, b_ in runs[:6]) + ")")
    if s is not None and e is not None and s[1] >= e[0]:
        raise ValueError("the start and the end rest overlap: no walk between them")
    return s, e


def corrected_gyro(g, t, rests):
    """the gyro minus its bias: the mean of each rest, linear between the rests' middles; with one rest (the other is
    None) that rest's mean, constant (a bias that drifts during the walk is then not followed)"""
    mids, means = [], []
    for r in rests:
        if r is None:
            continue
        m = (t >= r[0]) & (t <= r[1])
        means.append(g[m].mean(0))
        mids.append(0.5 * (r[0] + r[1]))
    if len(means) == 1:
        return g - means[0], means
    w = np.clip((t - mids[0]) / (mids[1] - mids[0]), 0.0, 1.0)[:, None]
    return g - (means[0] * (1 - w) + means[1] * w), means


# ---------------------------------------------------------------- the ends carried (design D4)

def carry_ends(t, fit_pose, start_pose, t0, t1):
    """The nodes before t0 and from t1 on keep the start trajectory's shape and are carried rigidly with the first and
    the last fitted node (that node's correction, as one rigid motion). t (n,), poses (n, 4, 4). -> (poses, lines)"""
    P = fit_pose.copy()
    inside = np.flatnonzero((t >= t0) & (t < t1))
    lines = []
    for edge, sel in ((inside[0], t < t0), (inside[-1], t >= t1)):
        dR = fit_pose[edge, :3, :3] @ start_pose[edge, :3, :3].T
        k = np.flatnonzero(sel)
        P[k, :3, :3] = dR @ start_pose[k, :3, :3]
        P[k, :3, 3] = fit_pose[edge, :3, 3] + (start_pose[k, :3, 3] - start_pose[edge, :3, 3]) @ dR.T
        turn = np.degrees(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1)))
        lines.append(f"{len(k)} nodes {'before' if sel[0] else 'after'} the fitted times carried with the node at {t[edge]:.1f} s "
                     f"(moved {np.linalg.norm(fit_pose[edge, :3, 3] - start_pose[edge, :3, 3]):.2f} m, turned {turn:.2f} deg)")
    return P, lines


# ---------------------------------------------------------------- the general measures' readers (design D3)

def read_rows(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def levels_text(folder):
    """the fit's motion reading per level of one stage (revisit_levels.csv)"""
    f = Path(folder) / "revisit_levels.csv"
    if not f.exists():
        return [f"{Path(folder).name}: NOT MEASURED ({f.name} missing)"]
    out = []
    num = lambda r, k, p: f"{float(r[k]):.{p}f}" if r.get(k) not in (None, "") else "NOT MEASURED"  # noqa: E731
    for r in read_rows(f):
        out.append(f"{Path(folder).name} level {r['level']}: {r['iterations']} updates, settled {r['settled']}, last step "
                   f"{float(r['last_step_m']) * 100:.1f} cm / {float(r['last_step_deg']):.3f} deg; stretches at rest "
                   f"{r['stretches_at_rest']}, back and forth {r['stretches_back_and_forth']}, still moving {r['stretches_still_moving']}; "
                   f"reading: speed {num(r, 'reading_speed_mps', 2)} m/s at {num(r, 'reading_speed_t', 1)} s, centre "
                   f"{num(r, 'reading_centre_mps2', 3)} m/s2 at {num(r, 'reading_centre_t', 1)} s, midway {num(r, 'reading_midway_mps2', 3)} "
                   f"m/s2 at {num(r, 'reading_midway_t', 1)} s")
    return out


def stations_text(log):
    """the stations' report from their log: joins, bridges with their largest sigma, views not joined, the placement"""
    if not Path(log).exists():
        return ["NOT MEASURED (stations.log missing)"]
    lines = Path(log).read_text(encoding="utf-8").splitlines()
    joins = sum(1 for x in lines if x.strip().startswith("join view"))
    bridges = [x for x in lines if x.strip().startswith("bridged")]
    sig = [float(m.group(1)) for x in bridges if (m := re.search(r"largest sigma ([0-9.]+) m", x))]
    loose = sum(len(re.findall(r"view \d+ \(", x.split("views not joined inside:", 1)[1])) for x in bridges if "views not joined inside:" in x)
    out = [f"{joins} joins; {len(bridges)} stretches bridged without a station"
           + (f", largest sigma {max(sig):.2f} m" if sig else "") + f"; {loose} views not joined inside a bridge"]
    out += [x.strip() for x in lines if x.strip().startswith("placement:")]
    return out


def fit_text(fit_log, check_csv):
    """the fit's report: the knots held by the prior (not held by the points) per axis, and the share of the walk's 2 s
    slices the fit could not judge per axis (another visit, NOT MEASURED)"""
    out = []
    if Path(fit_log).exists():
        for x in Path(fit_log).read_text(encoding="utf-8").splitlines():
            if re.match(r"^\s+(vertical|along|sideways)\s*: sigma median", x):
                out.append(x.strip())
    else:
        out.append("NOT MEASURED (fit.log missing)")
    if Path(check_csv).exists():
        rows = [r for r in read_rows(check_csv)
                if r["subject"] == "later" and r["place"] != "all" and r["separation"] == "another visit"]
        for ax in ("vertical", "along", "sideways"):
            a = [r for r in rows if r["axis"] == ax]
            nm = [r for r in a if r["signed_m"] in ("", "nan") or not np.isfinite(float(r["signed_m"]))]
            out.append(f"{ax}: {len(nm)} of {len(a)} slices of 2 s not judged against another visit"
                       + (f" ({len(nm) / len(a) * 100:.0f} %)" if a else ""))
    else:
        out.append("share of the walk not judged: NOT MEASURED (revisit_check.csv missing)")
    return out


def updates_count(folder):
    f = Path(folder) / "revisit_updates.csv"
    return len(read_rows(f)) if f.exists() else None


def departure_text(dep, limit=None):
    limit = rec9.STRAIGHT_LIMIT_M if limit is None else limit
    held = dep["p90_m"] <= limit
    return (f"The walked line: {dep['length_m']:.1f} m along its main direction; its sideways median per 0.5 m leaves that "
            f"straight axis by p90 {dep['p90_m']:.2f} m (largest {dep['max_m']:.2f} m; single nodes up to {dep['node_max_m']:.2f} m). "
            + (f"Within {limit:g} m: the straight-axis measures of tools/passage_check_rec9.py (the walls in plan, the yardstick "
               "along) can be read here; they are valid for recording 9 only." if held else
               f"**Beyond {limit:g} m: the passage is not straight; the straight-axis measures (the walls in plan, the yardstick "
               "along, tools/passage_check_rec9.py) are not valid here.**"))


# ---------------------------------------------------------------- the portions (passage-fit-portions D1, D7, D8)

@dataclass(frozen=True)
class PortionRule:
    """the constants of the listing, named as in the design"""
    portion_margin_s: float = 20.0       # D1: the walk widened on either side of the stretches
    portion_margin_min_m: float = 5.0    # ... lengthened until the walk has covered this much there (0: not lengthened)
    portion_margin_max_s: float = 60.0   # ... and at most this long
    end_handle_s: float = 10.0           # D3 handle: two neighbours whose margins overlap are cut in the middle of the sound walk
    #                                      between them when each half is at least this long (the walk is twice this), else one portion
    same_place_path_m: float = 10.0      # another part of the walk counts as a visit only this far away along the walked path (a pause is none)
    same_place_m: float = 3.0            # D1: walked lines within this in plan ...
    same_place_height_m: float = 1.5     # ... and this in height ...
    same_place_share: float = 0.2        # ... over at least this share of the shorter one's path (also: "passes a place twice")
    visit_gap_s: float = 12.0            # D1: another visit is at least this far in time (the fit's own, revisit_fit.Rule.visit_gap_s)
    memory_gb_per_s: float = 0.036       # D8: recording 9, 7.5 GB for 207.5 s
    memory_factor: float = 1.3
    path_step_m: float = 0.25            # the walked line is read at this step of path (a distance is off by half of it at most)


PORTION_COLUMNS = ["portion", "range_t0", "range_t1", "span_t0", "span_t1", "margin_before_s", "margin_after_s", "stretches",
                   "to_fit", "reason", "pass_share", "memory_gb", "note"]


def read_stretches(folder):
    """[dict(n, t0, t1, direction (x, y), weak, placement)] from the stations' stretches.csv, in the file's order.
    ValueError: the file is missing or is not the stations' (so the stations were made before it, or failed)."""
    f = Path(folder) / "stretches.csv"
    if not f.is_file():
        raise ValueError(f"{f} is missing")
    with open(f, newline="") as fh:
        from_file = next(csv.reader(fh), [])
    rows = read_rows(f)
    if from_file != ["stretch", "t_first", "t_last", "direction_x", "direction_y", "weak_windows", "placement_file"]:
        raise ValueError(f"{f} has the columns {from_file}, not the stations'")
    return [dict(n=int(r["stretch"]), t0=float(r["t_first"]), t1=float(r["t_last"]),
                 direction=(float(r["direction_x"]), float(r["direction_y"])), weak=int(r["weak_windows"]),
                 placement=r["placement_file"]) for r in rows]


class Line:
    """the walked line: node times t (n,) strictly increasing, positions pos (n, 3); the arc length at each node"""

    def __init__(self, t, pos):
        self.t, self.pos = np.asarray(t, float), np.asarray(pos, float)
        self.arc = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(self.pos, axis=0), axis=1))]

    def at(self, times):
        times = np.asarray(times, float)
        return np.stack([np.interp(times, self.t, self.pos[:, k]) for k in range(3)], axis=-1)

    def arc_at(self, times):
        return np.interp(np.asarray(times, float), self.t, self.arc)

    def length(self, t0, t1):
        return float(self.arc_at(t1) - self.arc_at(t0))

    def nodes(self, t0, t1):
        """(times, positions) of the nodes in [t0, t1] and the line at t0 and t1 themselves"""
        k = (self.t > t0) & (self.t < t1)
        times = np.r_[t0, self.t[k], t1]
        return times, self.at(times)

    def samples(self, t0, t1, step):
        """(times, positions) at equal steps of path from t0 to t1, ends included: a pause adds none (path, not time)"""
        a0, a1 = float(self.arc_at(t0)), float(self.arc_at(t1))
        n = max(int(np.ceil((a1 - a0) / step)), 1)
        s = np.linspace(a0, a1, n + 1)
        # the time at which the walk first reaches each arc length (arc is not decreasing; a pause is a flat part)
        i = np.clip(np.searchsorted(self.arc, s, side="left"), 1, len(self.t) - 1)
        lo, hi = self.arc[i - 1], self.arc[i]
        w = np.where(hi > lo, (s - lo) / np.where(hi > lo, hi - lo, 1.0), 1.0)
        times = np.clip(self.t[i - 1] + w * (self.t[i] - self.t[i - 1]), t0, t1)
        times[0], times[-1] = t0, t1
        return times, self.at(times)

    def dense(self, t0, t1, step):
        """the nodes and the path samples of [t0, t1] together: the points another part of the walk is looked for among"""
        tn, pn = self.nodes(t0, t1)
        ts, ps = self.samples(t0, t1, step)
        return np.r_[tn, ts], np.concatenate([pn, ps])


def near_places(ta, pa, tb, pb, rule, min_dt=0.0, line=None):
    """per point of A (times ta, positions pa): is there a point of B within `same_place_m` in plan and
    `same_place_height_m` in height, at least `min_dt` away in time and, with `line`, at least `same_place_path_m` away along its
    walked path (so that a pause or a slow walk is not another visit)?"""
    sa = sb = None
    if line is not None and rule.same_place_path_m > 0:
        sa, sb = line.arc_at(ta), line.arc_at(tb)
    out = np.zeros(len(ta), bool)
    for i in range(0, len(ta), 400):
        sl = slice(i, i + 400)
        plan = np.hypot(pa[sl, None, 0] - pb[None, :, 0], pa[sl, None, 1] - pb[None, :, 1])
        high = np.abs(pa[sl, None, 2] - pb[None, :, 2])
        ok = (plan <= rule.same_place_m) & (high <= rule.same_place_height_m) & (np.abs(ta[sl, None] - tb[None, :]) >= min_dt)
        if sa is not None:
            ok &= np.abs(sa[sl, None] - sb[None, :]) >= rule.same_place_path_m
        out[sl] = ok.any(axis=1)
    return out


def same_place(line, a, b, rule):
    """(together, share, note): two stretches a, b (dicts with t0, t1) belong together when at least `same_place_share` of
    the shorter one's path has the other's walked line within the distances (the share is over path length, not time)"""
    la, lb = line.length(a["t0"], a["t1"]), line.length(b["t0"], b["t1"])
    short, long_ = (a, b) if la <= lb else (b, a)
    ts, ps = line.samples(short["t0"], short["t1"], rule.path_step_m)
    tl, pl = line.dense(long_["t0"], long_["t1"], rule.path_step_m)
    share = float(near_places(ts, ps, tl, pl, rule, line=line).mean())
    return share >= rule.same_place_share, share


def margin_s(line, edge, side, rule, walk):
    """the margin at the time `edge` on `side` (-1 before, +1 after): `portion_margin_s`, lengthened until the walk has covered
    `portion_margin_min_m` there, at most `portion_margin_max_s`; never beyond the walk (t0, t1) -> (seconds, why)"""
    m = rule.portion_margin_s
    if rule.portion_margin_min_m > 0:
        target = line.arc_at(edge) + side * rule.portion_margin_min_m
        if side < 0:
            i = int(np.searchsorted(line.arc, target, side="right")) - 1
            need = edge - line.t[i] if i >= 0 else np.inf
        else:
            i = int(np.searchsorted(line.arc, target, side="left"))
            need = line.t[i] - edge if i < len(line.t) else np.inf
        m = max(m, need)
    m = min(m, rule.portion_margin_max_s)
    limit = edge - walk[0] if side < 0 else walk[1] - edge
    return max(min(m, limit), 0.0)


def list_portions(stretches, line, walk, rule=PortionRule()):
    """The portions of a walk before any fit (design D1): [dict(n, range, span, margins, stretches (numbers), to_fit, reason,
    pass_share, memory_gb, note)] in the order of the walk, ranges disjoint. `stretches` as read_stretches, `line` the start's
    walked line, `walk` = (t0, t1) the walk between the rests."""
    if not stretches:
        return []
    S = {s["n"]: s for s in stretches}
    parent = {n: n for n in S}

    def root(n):
        while parent[n] != n:
            parent[n] = parent[parent[n]]
            n = parent[n]
        return n
    ns = sorted(S)
    for i, a in enumerate(ns):
        for b in ns[i + 1:]:
            together, _ = same_place(line, S[a], S[b], rule)
            if together:
                parent[root(b)] = root(a)
    groups = {}
    for n in ns:
        groups.setdefault(root(n), []).append(n)
    ports = [dict(stretches=sorted(g, key=lambda n: S[n]["t0"]), notes=[]) for g in groups.values()]

    def span(p):
        return min(S[n]["t0"] for n in p["stretches"]), max(S[n]["t1"] for n in p["stretches"])

    def merge(p, q, why):
        p["stretches"] = sorted(set(p["stretches"]) | set(q["stretches"]), key=lambda n: S[n]["t0"])
        p["notes"] += q["notes"] + [why]
        ports.remove(q)

    while True:   # ranges whose stretches share a time are one portion (A, B, A, B)
        ports.sort(key=lambda p: span(p)[0])
        pair = next(((p, q) for p, q in zip(ports, ports[1:]) if span(p)[1] > span(q)[0]), None)
        if pair is None:
            break
        merge(*pair, "stretches share a time: joined")
    while True:
        for p in ports:
            p["span"] = span(p)
            p["margins"] = [margin_s(line, p["span"][0], -1, rule, walk), margin_s(line, p["span"][1], +1, rule, walk)]
            p["range"] = [p["span"][0] - p["margins"][0], p["span"][1] + p["margins"][1]]
            p["cuts"] = []
        ports.sort(key=lambda p: p["span"][0])
        joined = False
        for p, q in zip(ports, ports[1:]):
            if p["range"][1] > q["range"][0]:   # only the margins overlap: the spans are disjoint
                gap = q["span"][0] - p["span"][1]
                if gap < 2 * rule.end_handle_s:
                    merge(p, q, f"only {gap:.1f} s of sound walk between two places: joined")
                    joined = True
                    break
                mid = 0.5 * (p["span"][1] + q["span"][0])
                p["range"][1] = q["range"][0] = mid
                p["margins"][1], q["margins"][0] = mid - p["span"][1], q["span"][0] - mid
                for x in (p, q):
                    x["cuts"].append(f"cut at {mid:.1f} s, the middle of {gap:.1f} s of sound walk")
        if not joined:
            break
    for k, p in enumerate(ports, 1):
        p["n"] = k
        r0, r1 = p["range"]
        tr, pr = line.dense(r0, r1, rule.path_step_m)
        flags = []
        for n in p["stretches"]:
            ts, ps = line.samples(S[n]["t0"], S[n]["t1"], rule.path_step_m)
            flags.append(near_places(ts, ps, tr, pr, rule, min_dt=rule.visit_gap_s, line=line))
        p["pass_share"] = float(np.concatenate(flags).mean())
        p["to_fit"] = p["pass_share"] >= rule.same_place_share
        p["reason"] = "to be fitted" if p["to_fit"] else "one pass: not fitted"
        p["memory_gb"] = (r1 - r0) * rule.memory_gb_per_s * rule.memory_factor
        p["notes"] = list(dict.fromkeys(p["notes"] + p["cuts"]))
    return ports


def portions_rows(ports):
    return [[p["n"], f"{p['range'][0]:.3f}", f"{p['range'][1]:.3f}", f"{p['span'][0]:.3f}", f"{p['span'][1]:.3f}",
             f"{p['margins'][0]:.3f}", f"{p['margins'][1]:.3f}", " ".join(str(n) for n in p["stretches"]),
             "yes" if p["to_fit"] else "no", p["reason"], f"{p['pass_share']:.3f}", f"{p['memory_gb']:.2f}", "; ".join(p["notes"])]
            for p in ports]


def portions_text(ports, free_gb=None):
    """the log lines of the list: one per portion, and the summary"""
    if not ports:
        return ["no blind stretch: no portion, nothing is fitted; the trajectory stays the stations'"]
    out = []
    for p in ports:
        free = f" (free {free_gb:.1f} GB)" if free_gb is not None else ""
        out.append(f"portion {p['n']}: range {p['range'][0]:.1f}-{p['range'][1]:.1f} s ({p['range'][1] - p['range'][0]:.1f} s), stretches "
                   f"{' '.join(str(n) for n in p['stretches'])} ({p['span'][0]:.1f}-{p['span'][1]:.1f} s), margins "
                   f"{p['margins'][0]:.1f} / {p['margins'][1]:.1f} s, {p['reason']} (share of path with another visit "
                   f"{p['pass_share']:.2f}), memory about {p['memory_gb']:.1f} GB{free}" + (f"; {'; '.join(p['notes'])}" if p["notes"] else ""))
    fitted = sum(p["to_fit"] for p in ports)
    out.append(f"{len(ports)} portion(s), {fitted} to be fitted, {len(ports) - fitted} not fitted (one pass)")
    return out


# ---------------------------------------------------------------- what each step makes, from what (R14)

# a unit: one output of a step, stamped on its own; UNIT_NEEDS: the units whose outputs it is made from
UNITS = ("rests", "imu", "odometry", "capture", "stations", "fit_coarse", "fit_settle", "fit", "cloud_fit", "cloud_stations")
UNIT_STEP = dict(rests="rests", imu="imu", odometry="odometry", capture="capture", stations="stations", fit_coarse="fit",
                 fit_settle="fit", fit="fit", cloud_fit="cloud", cloud_stations="cloud")
UNIT_NEEDS = dict(rests=(), imu=("rests",), odometry=("imu",), capture=("odometry", "imu"), stations=("capture",),
                  fit_coarse=("stations",), fit_settle=("fit_coarse",), fit=("fit_settle",), cloud_fit=("fit", "stations"),
                  cloud_stations=("stations",))


def dependents(unit):
    """the units made, directly or not, from `unit`'s outputs"""
    out, todo = [], [unit]
    while todo:
        u = todo.pop()
        for v in UNITS:
            if u in UNIT_NEEDS[v] and v not in out:
                out.append(v)
                todo.append(v)
    return [u for u in UNITS if u in out]


def file_key(p):
    """a file's size and time; a folder's files' (top level: dMapper's cache and preview folders below a recording are
    not inputs); 'missing'"""
    p = Path(p)
    if not p.exists():
        return "missing"
    if p.is_dir():
        return sorted([x.name, x.stat().st_size, x.stat().st_mtime_ns] for x in p.iterdir() if x.is_file())
    st = p.stat()
    return [st.st_size, st.st_mtime_ns]


def content_key(p):
    p = Path(p)
    return hashlib.sha256(p.read_bytes()).hexdigest() if p.is_file() else "missing"


def partial_of(p):
    """the temporary name an output is written under (a cloud keeps its .laz ending: the writer compresses by it)"""
    p = Path(p)
    return p.with_name(p.stem + ".partial.laz") if p.suffix == ".laz" else p.with_name(p.name + ".partial")


def replace_path(tmp, dst):
    """the finished output `tmp` renamed to `dst` (a stale `dst` removed first)"""
    dst = Path(dst)
    if dst.is_dir():
        shutil.rmtree(dst)
    elif dst.exists():
        dst.unlink()
    os.replace(tmp, dst)


# ---------------------------------------------------------------- the steps

class Chain:
    def __init__(self, rec, work, args):
        self.rec, self.work, self.args = Path(rec).resolve(), Path(work).resolve(), args
        if not self.rec.is_dir():
            raise SystemExit(f"the recording {self.rec} does not exist")
        self.imu_files = sorted(self.rec.glob("imu*.csv"))
        self.laz_files = sorted(self.rec.glob("lidar*.la[sz]"))
        if len(self.imu_files) != 1 or not self.laz_files:
            raise SystemExit(f"{self.rec}: expected one imu*.csv and its lidar files (found {len(self.imu_files)} IMU files, "
                             f"{len(self.laz_files)} lidar files); a recording of several files is not handled yet")
        self.exe = Path(getattr(args, "exe", None) or EXE)
        self.work.mkdir(parents=True, exist_ok=True)
        self.corrected = self.work / "recording_two_rest"
        self.odometry = self.work / "odometry"
        self.capture = self.work / "capture"
        self.stations = self.work / "stations"
        self.fit_coarse = self.work / "fit_coarse"
        self.fit_settle = self.work / "fit_settle"
        self.fit = self.work / "fit"
        self.report = []
        self.build_unchecked = {}   # unit -> the note: kept although dMapper's executable was missing (check_kept)

    def preflight(self, steps):
        """what the chosen steps need, before the first step: the repo tools, and dMapper when a dMapper step will run"""
        missing = [str(TOOLS / x) for x in NEEDED_TOOLS if not (TOOLS / x).exists()]
        if missing:
            raise SystemExit("missing repo tools: " + ", ".join(missing))
        runs_exe = ("odometry" in steps and not (self.odometry / "odometry_snapshot.bin").exists()) or \
                   ("capture" in steps and not (self.capture / "loop_closure_capture.bin").exists())
        if runs_exe and not self.exe.is_file():
            raise SystemExit(f"dMapper's executable {self.exe} does not exist (build x64-Release, or give --exe)")
        derived = not (self.args.settings and self.args.settings_lc)
        for flag, path in (("--settings", self.args.settings), ("--settings-lc", self.args.settings_lc),
                           ("--sensor-settings", (self.args.sensor_settings or SENSOR_SETTINGS) if derived else None)):
            if path and not Path(path).is_file():
                raise SystemExit(f"{flag} {path} does not exist")

    def settings_files(self):
        """the odometry and capture settings: derived into the work folder (design D2), or the overrides"""
        out, lines = {}, []
        for role, given in (("odometry", self.args.settings), ("capture", self.args.settings_lc)):
            if given:
                out[role] = Path(given).resolve()
                lines.append(f"{role} settings: {out[role]} (override, not derived)")
                continue
            sensor = Path(self.args.sensor_settings or SENSOR_SETTINGS).resolve()
            text = derive_settings(sensor, role)
            path = self.work / SETTINGS_FILES[role]
            if path.exists() and path.read_text(encoding="utf-8") != text:
                raise SystemExit(f"{path} exists and differs from the settings derived now from {sensor}: the kept steps were "
                                 "made with other settings (delete it and the steps after it to derive again)")
            if not path.exists():
                path.write_text(text, encoding="utf-8")
            out[role] = path
            lines.append(f"{role} settings: {path} (derived from {sensor})")
        lines.append("the chain's changes to the sensor settings: " + changes_text())
        self.settings, self.settings_lc = out["odometry"], out["capture"]
        return lines

    def log(self, text):
        print(text, flush=True)
        with open(self.work / "chain.log", "a", encoding="utf-8") as f:
            f.write(text + "\n")

    def run(self, cmd, logfile, cwd=None, env=None, ok=(0,), mode="w"):
        t0 = time.time()
        with open(self.work / logfile, mode, encoding="utf-8") as f:
            r = subprocess.run([str(c) for c in cmd], stdout=f, stderr=subprocess.STDOUT, cwd=cwd, env=env)
        if r.returncode not in ok:
            raise SystemExit(f"step failed (exit {r.returncode}): see {self.work / logfile}")
        return time.time() - t0

    @staticmethod
    def kept(output):
        return f"kept: {Path(output).name} exists"

    # ------------------------------------------------ what each step makes, from what (R14)

    def outputs(self, unit):
        """the outputs whose presence means the unit was done"""
        w = self.work
        return {"rests": [w / "rests.csv"],
                "imu": [self.corrected / x.name for x in self.laz_files] + [self.corrected / self.imu_files[0].name],
                "odometry": [self.odometry / "odometry_snapshot.bin"],
                "capture": [self.capture / "loop_closure_capture.bin"],
                "stations": [self.stations / "trajectory"],
                "fit_coarse": [self.fit_coarse / "revisit_state.npz"],
                "fit_settle": [self.fit_settle / "revisit_state.npz"],
                "fit": [self.fit / "trajectory"],
                "cloud_fit": [self.fit / "trajectory_whole", w / "scan_fit.laz"],
                "cloud_stations": [w / "scan_stations.laz"]}[unit]

    def capture_tag(self):
        """the capture's identity (its size and time), for the stations' face cache (R13)"""
        k = file_key(self.capture / "loop_closure_capture.bin")
        return hashlib.sha1(json.dumps(k).encode()).hexdigest()[:12]

    def stations_cmd(self):
        partial = partial_of(self.stations)
        return [sys.executable, "-B", TOOLS / "passage_stations.py", self.capture / "loop_closure_capture.bin", self.corrected,
                "--cache", partial / f"faces_{self.capture_tag()}.pkl", "--out", partial, "--trajectory"]

    def fit_cmds(self):
        """{stage: command}: the schedule of the accepted result (rec9 fit_overlap, fit_settle, fit_d29): every level 4
        updates taken whole, the finest level `--level5-whole` more taken whole, then `--level5` with a reversing update
        shortened (design D29). Shortening at the coarse levels left them short of the start's error (2026-12-01: level
        1 moved 1.2 m of 1.9 m, a moment of the return stayed 1.5 m off and drew the far stair and a recess twice)"""
        t0, t1 = self.fit_range()
        common = [sys.executable, "-u", "-B", TOOLS / "revisit_fit.py", "fit", self.capture / "loop_closure_capture.bin", self.corrected,
                  "--range", f"{t0:.1f}", f"{t1:.1f}", "--stations", self.stations, "--set", "free_space_round=0", "--set", "tie_reach_m=0",
                  "--set", "stay_from_stations=1"]   # the start along believed only as well as the stations state it (passage-bridge-placed-first D3)
        for x in self.args.fit_set:   # more constants of the fit's rule, for every stage
            common += ["--set", x]
        whole = ["--set", "reversal_damping=0"]
        local = ["--set", f"local_cap_s={self.args.local_cap_s:g}"]   # the fine stages only
        return {"fit_coarse": common + whole + ["--set", "max_iterations=4", "--out", partial_of(self.fit_coarse)],
                "fit_settle": common + whole + local + ["--set", f"max_iterations={self.args.level5_whole}", "--resume",
                                                        self.fit_coarse / "revisit_state.npz", "--first-level", "5", "--out", partial_of(self.fit_settle)],
                "fit": common + local + ["--set", f"max_iterations={self.args.level5}", "--resume", self.fit_settle / "revisit_state.npz",
                                         "--first-level", "5", "--out", partial_of(self.fit)]}

    def cloud_cmds(self):
        tool = TOOLS / "cloud_from_trajectory.py"
        return {"cloud_fit": [sys.executable, "-B", tool, self.capture, self.fit / "trajectory_whole", partial_of(self.work / "scan_fit.laz")],
                "cloud_stations": [sys.executable, "-B", tool, self.capture, self.stations / "trajectory", partial_of(self.work / "scan_stations.laz")]}

    def stamp(self, unit):
        """the unit's inputs (each file's size and time, a folder's files', a settings file's content; for a dMapper run
        also the executable's size and time: a rebuild makes the kept output another program's) and arguments"""
        cap, rec = file_key(self.capture / "loop_closure_capture.bin"), file_key(self.corrected)
        args = lambda cmd: [str(c) for c in cmd[1:]]  # noqa: E731  (the Python interpreter is not an input)
        if unit == "rests":
            s = dict(inputs=dict(imu=file_key(self.imu_files[0])), args=[REST_GYRO_DEG_S, REST_FORCE_SHARE, REST_MIN_S, REST_EDGE_S])
        elif unit == "imu":
            s = dict(inputs=dict(imu=file_key(self.imu_files[0]), rests=file_key(self.work / "rests.csv"),
                                 lidar=[file_key(x) for x in self.laz_files]), args=[])
        elif unit == "odometry":
            s = dict(inputs=dict(recording=rec, settings=content_key(self.settings), dMapper=file_key(self.exe)),
                     args=[str(self.exe)])
        elif unit == "capture":
            s = dict(inputs=dict(recording=rec, settings=content_key(self.settings_lc), dMapper=file_key(self.exe),
                                 snapshot=file_key(self.odometry / "odometry_snapshot.bin")), args=[str(self.exe)])
        elif unit == "stations":
            s = dict(inputs=dict(capture=cap, recording=rec), args=args(self.stations_cmd()))
        elif unit in ("fit_coarse", "fit_settle", "fit"):
            inputs = dict(capture=cap, recording=rec, stations=file_key(self.stations / "trajectory"))
            if unit != "fit_coarse":
                inputs["resume"] = file_key((self.fit_coarse if unit == "fit_settle" else self.fit_settle) / "revisit_state.npz")
            s = dict(inputs=inputs, args=args(self.fit_cmds()[unit]))
        elif unit == "cloud_fit":
            s = dict(inputs=dict(capture=cap, fit=file_key(self.fit / "trajectory"), stations=file_key(self.stations / "trajectory")),
                     args=[f"{x:.1f}" for x in self.fit_range()] + args(self.cloud_cmds()[unit]))
        elif unit == "cloud_stations":
            s = dict(inputs=dict(capture=cap, stations=file_key(self.stations / "trajectory")), args=args(self.cloud_cmds()[unit]))
        else:
            raise ValueError(unit)
        return json.loads(json.dumps(s))

    def stamp_file(self, unit):
        return self.work / "stamps" / f"{unit}.json"

    def write_stamp(self, unit, stamp):
        f = self.stamp_file(unit)
        f.parent.mkdir(exist_ok=True)
        tmp = partial_of(f)
        tmp.write_text(json.dumps(stamp, indent=1), encoding="utf-8")
        os.replace(tmp, f)

    def refuse(self, unit, why):
        """stop, naming what to delete: the unit's folder where it writes one (the stations' face cache goes with it)"""
        folder = dict(imu=self.corrected, odometry=self.odometry, capture=self.capture, stations=self.stations,
                      fit_coarse=self.fit_coarse, fit_settle=self.fit_settle, fit=self.fit).get(unit)
        paths = str(folder) if folder is not None else ", ".join(str(p) for p in self.outputs(unit) if p.exists())
        raise SystemExit(f"{unit} ({UNIT_STEP[unit]} step): {why}: delete {paths} to redo it (and the kept steps after it)")

    def check_kept(self, steps):
        """before any step (R14): a unit to be (re)done refuses the kept units after it; a kept unit (all its outputs
        there) whose stamp differs from its inputs and arguments now is refused"""
        present = {u: [p.exists() for p in self.outputs(u)] for u in UNITS}
        redo = [u for u in UNITS if (u == "rests" or UNIT_STEP[u] in steps) and not all(present[u])]
        for u in redo:
            for later in dependents(u):
                if any(present[later]):
                    self.refuse(later, f"made from the outputs of {u}, which is to be redone")
        if not all(present["rests"]):
            return
        self.load_rests()
        for u in UNITS:
            if not all(present[u]):
                continue
            f = self.stamp_file(u)
            got = json.loads(f.read_text(encoding="utf-8")) if f.exists() else None
            want = self.stamp(u)
            if got is None:
                self.refuse(u, f"kept without a stamp ({f} missing: a crashed run or a work folder of an earlier chain)")
            if u in ("odometry", "capture") and not self.exe.is_file():
                # the user's decision (2026-12-04): with no executable to compare, the build is not checked (said in the
                # step's report); everything else in the stamp is. A step that must run dMapper still stops (preflight).
                got, want = ({**s, "inputs": {k: v for k, v in s["inputs"].items() if k != "dMapper"}} for s in (got, want))
                self.build_unchecked[u] = f"dMapper's build not checked (executable missing: {self.exe})"
            if got != want:
                diff = [f"input {k}" for k in sorted(set(got["inputs"]) | set(want["inputs"])) if got["inputs"].get(k) != want["inputs"].get(k)]
                diff += ["arguments"] if got["args"] != want["args"] else []
                self.refuse(u, "kept, but made from other " + ", ".join(diff) + " than now")

    def unit(self, unit, make):
        """the unit kept (all outputs there, its stamp checked in check_kept) or made by `make` and stamped -> make's text"""
        if all(p.exists() for p in self.outputs(unit)):
            return None
        stamp = self.stamp(unit)
        text = make()
        missing = [str(p) for p in self.outputs(unit) if not p.exists()]
        if missing:
            raise SystemExit(f"{unit}: the step ended without writing {', '.join(missing)}")
        self.write_stamp(unit, stamp)
        return text

    # ------------------------------------------------ the steps

    def load_rests(self):
        row = read_rows(self.work / "rests.csv")[0]
        pair = lambda a_, b_: (float(row[a_]), float(row[b_])) if row[a_] else None  # noqa: E731
        self.rest = (pair("start_t0", "start_t1"), pair("end_t0", "end_t1"))
        self.length = float(row["length_s"])

    def rests(self):
        out = self.work / "rests.csv"
        if out.exists():
            self.load_rests()
            return f"{self.kept(out)}; {self.rest_text()}"

        def make():
            _, _, _, g, a, t = read_imu(self.imu_files[0])
            t = t - t[0]
            self.length = float(t[-1])
            try:
                self.rest = find_rests(g, a, t)
            except ValueError as e:
                raise SystemExit(f"rests: {e}; the chain needs a short rest at the start or the end of the walk")
            tmp = partial_of(out)
            with open(tmp, "w", newline="") as f:
                w = csv.writer(f)
                w.writerow(["start_t0", "start_t1", "end_t0", "end_t1", "length_s"])
                f1 = lambda r, k: f"{r[k]:.1f}" if r else ""  # noqa: E731
                w.writerow([f1(self.rest[0], 0), f1(self.rest[0], 1), f1(self.rest[1], 0), f1(self.rest[1], 1), f"{t[-1]:.1f}"])
            os.replace(tmp, out)
            return self.rest_text()
        return self.unit("rests", make)

    def clocks(self):
        """R18: the chain's times (the rests, the fitted range) are seconds from the first IMU sample, and are used as
        the recorder's clock (the capture's node times). Refused when the first IMU stamp and the first point time
        differ beyond CLOCK_LIMIT_S, or when the IMU starts beyond it from that clock's zero. (The first node time is
        not the measure: on recording 9 it is 0.63 s, the first window's start, with the IMU at 1.4 ms.)"""
        import laspy
        with open(self.imu_files[0]) as f:
            head = f.readline().split()
            first = next(x for x in f if x.strip()).split()
        imu_t0 = int(first[head.index("timestamp")]) * 1e-9
        try:
            with laspy.open(self.laz_files[0]) as r:
                gt = np.asarray(next(r.chunk_iterator(1_000_000)).gps_time, float)
        except Exception as e:
            raise SystemExit(f"clocks: the point times of {self.laz_files[0]} cannot be read ({e})")
        gt = gt[gt > 0]   # dMapper leaves out points stamped 0
        if not len(gt):
            raise SystemExit(f"clocks: {self.laz_files[0]} has no point time above 0 in its first million points")
        laz_t0 = float(gt.min())
        txt = f"first IMU stamp {imu_t0:.4f} s, first point time {laz_t0:.4f} s"
        if abs(imu_t0 - laz_t0) > CLOCK_LIMIT_S:
            raise SystemExit(f"clocks: {txt}: they differ by {abs(imu_t0 - laz_t0):.3f} s, beyond {CLOCK_LIMIT_S:g} s; the chain "
                             "reads the IMU's times as the recorder's (a recorder whose clocks do not start together is not handled)")
        if abs(imu_t0) > CLOCK_LIMIT_S:
            raise SystemExit(f"clocks: {txt}: the IMU starts {imu_t0:.3f} s from the clock's zero, beyond {CLOCK_LIMIT_S:g} s; the "
                             "chain's times are counted from its first sample and would be shifted by that much")
        return txt

    def rest_text(self):
        txt = lambda r: f"{r[0]:.1f}-{r[1]:.1f} s" if r else "NONE"  # noqa: E731
        one = "" if all(self.rest) else " (one rest only: the gyro bias of that rest, held constant)"
        return f"start {txt(self.rest[0])}, end {txt(self.rest[1])} of {self.length:.1f} s{one}"

    def imu(self):
        def make():
            """the point files linked first (each under a temporary name), the IMU copy last: its presence means the
            copy is whole (R14)"""
            self.corrected.mkdir(parents=True, exist_ok=True)
            for laz in self.laz_files:
                target = self.corrected / laz.name
                tmp = partial_of(target)
                tmp.unlink(missing_ok=True)
                try:
                    os.link(laz, tmp)
                except OSError:
                    shutil.copy2(laz, tmp)
                os.replace(tmp, target)
            dst = self.corrected / self.imu_files[0].name
            head, rows, col, g, a, t = read_imu(self.imu_files[0])
            fixed, means = corrected_gyro(g, t - t[0], self.rest)
            gc = [col["gyroX"], col["gyroY"], col["gyroZ"]]
            tmp = partial_of(dst)
            with open(tmp, "w", newline="\n") as f:
                f.write(head + "\n")
                for r, v in zip(rows, fixed):
                    r = list(r)
                    for k, c in enumerate(gc):
                        r[c] = f"{v[k]:.17f}"
                    f.write(" ".join(r) + "\n")
            os.replace(tmp, dst)
            return "gyro bias at the rests " + " / ".join(np.array2string(np.degrees(m), precision=3) for m in means) + " deg/s"
        return self.unit("imu", make) or self.kept(self.corrected / self.imu_files[0].name)

    def odometry_step(self):
        """dMapper writes into its output folder itself; the snapshot is the step's output, the stamp written after"""
        out = self.odometry / "odometry_snapshot.bin"
        return self.unit("odometry", lambda: f"{self.run([self.exe, self.corrected, self.settings, self.odometry], 'odometry.log') / 60:.0f} min") \
            or self.kept(out)

    def capture_step(self):
        out = self.capture / "loop_closure_capture.bin"
        return self.unit("capture", lambda: f"{self.run([self.exe, self.corrected, self.settings_lc, self.capture, '--from-snapshot', self.odometry / 'odometry_snapshot.bin'], 'capture.log') / 60:.0f} min") \
            or self.kept(out)

    def stations_step(self):
        def make():
            """into stations.partial, renamed on success. The face cache lies there, keyed by the capture (R13): a
            crashed stations run on the same capture reuses it, deleting stations/ removes it, another capture never
            reads it. The rest of a crashed run's partial folder is cleared first."""
            partial = partial_of(self.stations)
            if partial.exists():
                for x in partial.iterdir():
                    if not x.name.startswith(f"faces_{self.capture_tag()}.pkl"):
                        shutil.rmtree(x) if x.is_dir() else x.unlink()
            # passage_stations.py writes its face cache before it creates its output folder, so the folder the cache
            # lies in has to exist first (the gate run of 2026-12-03 stopped on this)
            partial.mkdir(parents=True, exist_ok=True)
            s = self.run(self.stations_cmd(), "stations.log")
            replace_path(partial, self.stations)
            joins = sum(1 for x in (self.work / "stations.log").read_text(encoding="utf-8").splitlines() if x.strip().startswith("join view"))
            return f"{joins} joins, {s / 60:.0f} min"
        return self.unit("stations", make) or self.kept(self.stations / "trajectory")

    def walked_line(self):
        """the start of any fit: the stations' trajectory as a walked line"""
        import cloud_from_trajectory as cft
        t, _, pos = cft.load(str(self.stations / "trajectory"))
        return Line(t, pos)

    def portion_rule(self):
        """PortionRule with the --portion-set values"""
        names = {f.name: f for f in fields(PortionRule)}
        changes = {}
        for x in self.args.portion_set:
            name, _, value = x.partition("=")
            if name not in names or not value:
                raise SystemExit(f"--portion-set {x}: NAME=VALUE with NAME one of {', '.join(names)}")
            try:
                changes[name] = float(value)
            except ValueError:
                raise SystemExit(f"--portion-set {x}: {value!r} is not a number")
        return replace(PortionRule(), **changes)

    def portions_step(self):
        """design D7: the list of the portions, before any fit: portions.csv and the log; no fit yet (group 3)"""
        if not (self.stations / "trajectory").exists():
            raise SystemExit(f"portions: the stations' result {self.stations / 'trajectory'} is missing (run the stations step)")
        try:
            stretches = read_stretches(self.stations)
        except ValueError as e:
            raise SystemExit(f"portions: {e}: the stations were made before they wrote stretches.csv, or did not finish: "
                             f"delete {self.stations} to redo them (and the kept steps after them)")
        rule = self.portion_rule()
        if self.args.portion_set:
            self.log("  portion constants changed: " + ", ".join(self.args.portion_set))
        ports = list_portions(stretches, self.walked_line(), self.fit_range(), rule)
        out = self.work / "portions.csv"
        tmp = partial_of(out)
        with open(tmp, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(PORTION_COLUMNS)
            w.writerows(portions_rows(ports))
        os.replace(tmp, out)
        for x in portions_text(ports, self.free_memory_gb()):
            self.log("  " + x)
        return (f"{len(stretches)} stretch(es), {len(ports)} portion(s), {sum(p['to_fit'] for p in ports)} to be fitted: "
                f"{out.name}")

    def fit_range(self):
        t0 = self.rest[0][1] + FIT_AFTER_REST_S if self.rest[0] else FIT_AFTER_REST_S
        t1 = self.rest[1][0] - FIT_BEFORE_REST_S if self.rest[1] else self.length - FIT_BEFORE_REST_S
        return t0, t1

    def free_memory_gb(self):
        try:
            return kit_lib.free_memory_bytes() / 2 ** 30
        except Exception:
            return None

    def fit_step(self):
        if all(p.exists() for p in self.outputs("fit")):
            return self.kept(self.fit / "trajectory")
        free = self.free_memory_gb()
        if free is not None and free < FREE_MEMORY_GB and not self.args.force_memory:
            raise SystemExit(f"fit: {free:.1f} GB free; it needs up to 7.5 GB, refused below {FREE_MEMORY_GB:g} GB "
                             "(close other programs, or --force-memory)")
        t0, t1 = self.fit_range()
        env = dict(os.environ, OMP_NUM_THREADS="4")
        took = [0.0]
        for stage, folder in (("fit_coarse", self.fit_coarse), ("fit_settle", self.fit_settle), ("fit", self.fit)):
            def make(stage=stage, folder=folder):
                """each stage into <stage>.partial (cleared first), renamed on success (R14)"""
                partial = partial_of(folder)
                if partial.exists():
                    shutil.rmtree(partial)
                took[0] += self.run(self.fit_cmds()[stage], f"{stage}.log", cwd=REPO, env=env)
                replace_path(partial, folder)
                return stage
            self.unit(stage, make)
        return f"{t0:.1f}-{t1:.1f} s, {took[0] / 60:.0f} min"

    def carry_and_write(self, t0, t1, folder):
        """the fitted trajectory with its ends carried (design D4) into `folder`; -> log lines"""
        import loop_fine_time as ft
        import revisit_fit as rf
        cap = self.capture / "loop_closure_capture.bin"
        fit = rf.load_track(str(cap), self.fit / "trajectory")
        start = rf.load_track(str(cap), self.stations / "trajectory")
        P, lines = carry_ends(fit.t, fit.pose, start.pose, t0, t1)

        class _D:
            pass
        _D.cap = fit.cap
        ft.write_trajectory(_D, P, folder)
        return lines

    def cloud_step(self):
        t0, t1 = self.fit_range()
        cmds = self.cloud_cmds()

        def make_fit():
            whole = self.fit / "trajectory_whole"
            partial = partial_of(whole)
            if partial.exists():
                shutil.rmtree(partial)
            lines = self.carry_and_write(t0, t1, partial)
            replace_path(partial, whole)
            (self.work / "cloud_fit.log").write_text("\n".join(lines) + "\n", encoding="utf-8")
            partial_of(self.work / "scan_fit.laz").unlink(missing_ok=True)   # a crashed run's: the cloud tool refuses an existing output
            self.run(cmds["cloud_fit"], "cloud_fit.log", mode="a")
            os.replace(partial_of(self.work / "scan_fit.laz"), self.work / "scan_fit.laz")
            return "scan_fit.laz"

        def make_stations():
            partial_of(self.work / "scan_stations.laz").unlink(missing_ok=True)   # a crashed run's, as above
            self.run(cmds["cloud_stations"], "cloud_stations.log")
            os.replace(partial_of(self.work / "scan_stations.laz"), self.work / "scan_stations.laz")
            return "scan_stations.laz"
        done = [x for x in (self.unit("cloud_fit", make_fit), self.unit("cloud_stations", make_stations)) if x]
        return ", ".join(done) if done else self.kept(self.work / "scan_fit.laz") + ", scan_stations.laz exists"

    def run_health(self):
        """run_health on the odometry log -> (its output lines, None) for a verdict, or (lines, the error). Its exit code
        0/1/2 is a verdict only with its closing 'result:' line and no traceback (R20): a crash also exits 1."""
        log, out = self.work / "odometry.log", self.work / "run_health.out"
        if not log.exists():
            return [], f"run_health not run: {log.name} missing"
        with open(out, "w", encoding="utf-8") as f:
            r = subprocess.run([str(c) for c in (sys.executable, "-B", TOOLS / "run_health.py", log, "--toml", self.settings)],
                               stdout=f, stderr=subprocess.STDOUT, cwd=REPO)
        lines = out.read_text(encoding="utf-8").splitlines()
        last = next((x for x in reversed(lines) if x.strip()), "")
        if r.returncode in (0, 1, 2) and last.startswith("result: ") and not any(x.startswith("Traceback") for x in lines):
            return lines, None
        return lines, f"run_health failed (exit {r.returncode}, no result line): see {out}"

    def measure_step(self):
        lines, error = self.run_health()
        health = lines if error is None else lines + [f"ERROR: {error}; this is not a verdict on the run"]
        self.write_summary(self.fit / "trajectory_whole", health)
        return "summary.md" + (f"; ERROR: {error}" if error else "")

    def write_summary(self, ref, health=None):
        import cloud_from_trajectory as cft
        dep = rec9.walk_departure(cft.load(str(ref)))
        t0, t1 = self.fit_range()
        if health is not None:
            rh = health
        else:
            rh = (self.work / "run_health.out").read_text(encoding="utf-8").splitlines() if (self.work / "run_health.out").exists() else ["NOT MEASURED"]
        levels = []
        for stage in (self.fit_coarse, self.fit_settle, self.fit):
            n = updates_count(stage)
            levels.append(f"{stage.name}: " + (f"{n} updates" if n is not None else "updates NOT MEASURED (revisit_updates.csv missing)"))
            levels += ["  " + x for x in levels_text(stage)]
        check = (f"python tools/passage_check_rec9.py <subcommand> ... with the reference trajectory {ref} and the clouds "
                 f"{self.work / 'scan_stations.laz'}, {self.work / 'scan_fit.laz'}")
        lines = [f"# {self.rec.name}: the chain and its general measures", "",
                 f"Recording `{self.rec}`, work folder `{self.work}`, {time.strftime('%Y-%m-%d %H:%M')}.", "",
                 f"- Rests: {self.rest_text()}; fitted {t0:.1f}-{t1:.1f} s.",
                 f"- Settings: odometry `{self.settings}`, capture `{self.settings_lc}`.",
                 f"- {departure_text(dep)}",
                 "", "## Steps", ""] + [f"- {x}" for x in self.report] + [
                 "", "## The stations", "", "```"] + stations_text(self.work / "stations.log") + ["```", "",
                 "## The fit: updates and the motion reading per level", "", "```"] + levels + ["```", "",
                 "## The fit: what the points did not hold, and the walk not judged", "", "```"] + fit_text(self.work / "fit.log", self.fit / "revisit_check.csv") + ["```", "",
                 "## The odometry's run health", "", "```"] + rh[-25:] + ["```", "",
                 "## Recording 9 only", "",
                 "The walls in plan, the yardstick along per moment, the four places, the stairs, the report card and the frame of "
                 "fixed places assume one straight passage and recording 9's places: `tools/passage_check_rec9.py` (it refuses a "
                 f"walked line beyond {rec9.STRAIGHT_LIMIT_M:g} m from its axis). For recording 9: {check}.", "",
                 "Known limits (revisit-joint-fit design D34): a stretch without relief is not held along; the length came out 0.6 % short on "
                 "recording 9; the ends outside the fitted times are carried rigidly (anchored joins: stage D)."]
        (self.work / "summary.md").write_text("\n".join(lines) + "\n", encoding="utf-8")


def parse(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("recording")
    ap.add_argument("work")
    ap.add_argument("--exe", help=f"dMapper's executable (default {EXE})")
    ap.add_argument("--sensor-settings", help=f"the sensor settings file the two settings files are derived from (default {SENSOR_SETTINGS})")
    ap.add_argument("--settings", help="the odometry run's settings instead of the derived ones (an experiment; logged)")
    ap.add_argument("--settings-lc", help="the capture run's settings instead of the derived ones (an experiment; logged)")
    ap.add_argument("--fit-set", action="append", default=[], metavar="NAME=VALUE",
                    help="another constant of the fit's rule for every stage (tools/revisit_fit.py --set), e.g. local_cap_s=1")
    ap.add_argument("--local-cap-s", type=float, default=1.0,
                    help="the fine stages: each knot's update capped on its own, the cap tapered over this many seconds (default 1; 0: one divisor)")
    ap.add_argument("--level5-whole", type=int, default=12, help="more updates at the finest level after the first 4, taken whole (default 12)")
    ap.add_argument("--level5", type=int, default=30, help="updates at the finest level after those, a reversing one shortened (default 30: 46 in all)")
    ap.add_argument("--steps", default=",".join(STEPS))
    ap.add_argument("--force-memory", action="store_true")
    ap.add_argument("--portions", action="store_true",
                    help="list the portions (the stretches of one place with their ranges) after the stations, before any fit; "
                         "the fit per portion is not built yet, so the chain stops after the list")
    ap.add_argument("--portion-set", action="append", default=[], metavar="NAME=VALUE",
                    help="another value for a constant of the listing (PortionRule), e.g. portion_margin_s=5")
    return ap.parse_args(argv)


def main(argv=None):
    a = parse(argv)
    if a.portions and a.steps == ",".join(STEPS):
        a.steps = ",".join(STEPS_PORTIONS)   # the default steps with portions: up to the list
    allowed = STEPS_PORTIONS if a.portions else STEPS
    steps = a.steps.split(",")
    for s in steps:
        if s not in allowed:
            raise SystemExit(f"unknown step {s}; steps: {','.join(allowed)}"
                             + ("; the fit per portion is not built yet (passage-fit-portions group 3), so --portions "
                                "stops after the list" if a.portions and s in STEPS else ""))
    if a.portion_set and not a.portions:
        raise SystemExit("--portion-set needs --portions")
    ch = Chain(a.recording, a.work, a)
    ch.preflight(steps)
    ch.log(f"== {time.strftime('%Y-%m-%d %H:%M:%S')} {ch.rec} -> {ch.work}, steps {a.steps}, dMapper {ch.exe}")
    for x in ch.settings_files():
        ch.log("  " + x)
    ch.report.append(f"clocks: {ch.clocks()}")  # always: every time the chain hands on is counted from the first IMU sample
    ch.log("  " + ch.report[-1])
    ch.check_kept(steps)   # R14: before any step, the kept outputs against their stamps
    for u, note in ch.build_unchecked.items():
        if u not in steps:   # a kept unit whose step is not run this time: its note still reaches the report
            ch.report.append(f"{u}: kept; {note}")
            ch.log("  " + ch.report[-1])
    ch.report.append(f"rests: {ch.rests()}")  # always: the later steps need the rests
    ch.log("  " + ch.report[-1])
    run = dict(imu=ch.imu, odometry=ch.odometry_step, capture=ch.capture_step, stations=ch.stations_step, fit=ch.fit_step,
               cloud=ch.cloud_step, measure=ch.measure_step, portions=ch.portions_step)
    for s in (allowed[1:]):
        if s in steps:
            ch.log(f"{time.strftime('%H:%M:%S')} {s} ...")
            r = run[s]()
            if s in ch.build_unchecked:
                r = f"{r}; {ch.build_unchecked[s]}"
            ch.report.append(f"{s}: {r}")
            ch.log("  " + ch.report[-1])
    if a.portions:
        ch.log("  the fit per portion is not built yet (change passage-fit-portions, group 3): the chain stops after the list of "
               "the portions; no fit, no cloud, no measures were made")
    ch.log(f"== done {time.strftime('%H:%M:%S')}")


if __name__ == "__main__":
    main()
