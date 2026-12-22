"""Finding the place again after a short section in which the scans held nothing (OpenSpec change place-after-lost-hold,
design D1-D3): the reference of the C++ and the test with known shifts.

    python tools/place_after_lost_hold.py section <result folder> <from s> <to s>
        the section without hold <from>-<to> (seconds of the recording's clock): what the windows after it answer
    python tools/place_after_lost_hold.py planted <result folder> <from s> <to s> --count 40 --seed 1 --out rows.csv
        at random times the later windows are moved by a known 0.2-1.5 m; the answer has to bring them back

The points are taken from the result's clouds and placed with the odometry's own poses (the window record's nodes), so
the later stages do not hide a slip. Needs numpy, scipy and laspy."""
import argparse
import csv
import glob
import os
import struct
import sys
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass

import numpy as np
from scipy.spatial import cKDTree

import trajectory_seams


@dataclass(frozen=True)
class Rule:
    range_m: tuple = (1.0, 14.0)
    under_sensor_m: float = 0.6     # lower points are ground: they fit at every place
    kept_s: float = 4.0             # of the walk before the section
    window_s: float = 0.36
    waits_s: float = 3.0            # windows after the section that are asked
    old_cell_m: float = 0.06
    new_cell_m: float = 0.10
    fits_within_m: float = 0.08
    min_new: int = 200
    min_old: int = 500
    max_new: int = 1500             # more are thinned evenly
    reach_m: float = 2.0
    step_m: float = 0.10
    better_by: float = 0.15         # share of the points
    next_best: float = 1.5          # times the best fit at a place more than next_apart_m away
    next_apart_m: float = 0.25
    min_shift_m: float = 0.12
    agree_m: float = 0.10


@dataclass
class Answer:
    shift: np.ndarray               # level, moves the new points onto the old ones
    stays: float = 0.0              # share of the new points that fit where the path stands
    fits: float = 0.0               # at the shift
    next_place: float = 0.0
    points: int = 0
    why_not: str = ""               # empty: it counts


def thin(p, cell):
    return p[np.unique(np.floor(p / cell).astype(np.int64), axis=0, return_index=True)[1]] if len(p) else p


def compare(old, new, rule=Rule()):
    """The place of `new` against `old` (n x 3 each, above the ground)."""
    old, new = thin(old, rule.old_cell_m), thin(new, rule.new_cell_m)
    if len(new) < rule.min_new or len(old) < rule.min_old:
        return Answer(np.zeros(2), points=len(new), why_not="too few points")
    tree = cKDTree(old)
    reach = rule.reach_m + rule.step_m
    new = new[tree.query(new, distance_upper_bound=reach)[0] < reach]
    if len(new) < rule.min_new:
        return Answer(np.zeros(2), points=len(new), why_not="too few points")
    count = len(new)
    new = new[np.linspace(0, count - 1, min(count, rule.max_new)).astype(int)]

    def fit(x, y):
        return float((tree.query(new + (x, y, 0.0), distance_upper_bound=rule.fits_within_m)[0] < rule.fits_within_m).mean())

    n = round(rule.reach_m / rule.step_m)
    axis = np.arange(-n, n + 1) * rule.step_m
    places = np.array([(x, y) for x in axis for y in axis])
    fits = np.array([fit(x, y) for x, y in places])
    c = places[fits.argmax()]
    fine = [(fit(c[0] + dx, c[1] + dy), c[0] + dx, c[1] + dy) for dx in (-.05, -.025, 0, .025, .05) for dy in (-.05, -.025, 0, .025, .05)]
    best = max(fine)
    shift = np.array(best[1:])
    a = Answer(shift, fit(0.0, 0.0), best[0], float(fits[np.linalg.norm(places - shift, axis=1) > rule.next_apart_m].max()), count)
    if np.abs(shift).max() > rule.reach_m - 0.6 * rule.step_m:
        a.why_not = "at the edge of the search"
    elif np.linalg.norm(shift) <= rule.min_shift_m:
        a.why_not = "the path stands right"
    elif a.fits - a.stays < rule.better_by:
        a.why_not = "not clearly better than where the path stands"
    elif a.fits < rule.next_best * a.next_place:
        a.why_not = "another place fits nearly as well"
    return a


def find_place(old, windows, rule=Rule()):
    """(shift or None, answers): the first two windows in a row that count and agree."""
    answers = []
    for w in windows:
        answers.append(compare(old, w, rule))
        if len(answers) > 1 and not answers[-1].why_not and not answers[-2].why_not:
            if np.linalg.norm(answers[-1].shift - answers[-2].shift) <= rule.agree_m:
                return 0.5 * (answers[-1].shift + answers[-2].shift), answers
    return None, answers


# -- a saved result

def odometry_nodes(result):
    """(n x 3 x 4) of the window record's nodes: the path as the odometry left it, in time order."""
    found = glob.glob(os.path.join(glob.escape(result), "record_*", "window_record_nodes.bin"))
    if len(found) != 1:
        raise SystemExit(f"{result}: {len(found)} window records, one expected")
    b = open(found[0], "rb").read()
    windows, p, out = struct.unpack_from("<I", b, 12)[0], 20, []
    for _ in range(windows):
        n = struct.unpack_from("<II", b, p)[1]
        v = np.frombuffer(b, "<f8", 12 * n, p + 8).reshape(n, 12)
        out.append(np.concatenate([v[:, 3:].reshape(n, 3, 3), v[:, :3, None]], 2))
        p += 8 + 96 * n
    if p != len(b):
        raise SystemExit(f"{found[0]}: {len(b) - p} bytes left over")
    return np.concatenate(out)


def saved_nodes(result):
    t, pose = [], []
    for name, m in trajectory_seams.chunk_poses(result):
        v, m = np.loadtxt(os.path.join(result, name), skiprows=1, usecols=range(13)), np.array(m)
        local = v[:, 1:].reshape(-1, 3, 4)
        t.append(v[:, 0] * 1e-9)
        pose.append(np.concatenate([m[:3, :3] @ local[:, :, :3], m[:3, :3] @ local[:, :, 3:] + m[:3, 3:4]], 2))
    t = np.concatenate(t)
    order = np.argsort(t, kind="stable")
    return t[order], np.concatenate(pose)[order]


class Walk:
    """The points above the ground of a stretch of time, placed with the odometry's poses."""

    def __init__(self, result, t0, t1, rule=Rule()):
        import laspy
        t, final = saved_nodes(result)
        odo = odometry_nodes(result)
        if len(odo) != len(t):
            raise SystemExit(f"{result}: {len(odo)} nodes in the record, {len(t)} in the trajectories")
        if np.abs(np.einsum("nij,nkj->nik", odo[::997, :, :3], odo[::997, :, :3]) - np.eye(3)).max() > 1e-6:
            raise SystemExit("the record's rotations are none")

        def chunk(item):
            name, m = item
            first = np.loadtxt(os.path.join(result, name), skiprows=1, usecols=0)[[0, -1]] * 1e-9
            if first[1] < t0 or first[0] > t1:
                return np.empty((0, 4))
            q = laspy.read(os.path.join(result, name.replace("trajectory_lio_", "scan_lio_").replace(".csv", ".laz")))
            s, r = np.asarray(q.gps_time) * 1e-9, np.asarray(q.range_m)
            k = (s >= t0) & (s <= t1) & (r > rule.range_m[0]) & (r < rule.range_m[1])
            m = np.array(m)
            p, s = np.c_[q.x[k], q.y[k], q.z[k]] @ m[:3, :3].T + m[:3, 3], s[k]
            i = np.clip(np.searchsorted(t, s, "right") - 1, 0, len(t) - 1)
            local = np.einsum("nji,nj->ni", final[i, :, :3], p - final[i, :, 3])
            w = np.einsum("nij,nj->ni", odo[i, :, :3], local) + odo[i, :, 3]
            return np.c_[s, w][w[:, 2] > odo[i, 2, 3] - rule.under_sensor_m]

        with ThreadPoolExecutor(4) as pool:
            p = np.vstack(list(pool.map(chunk, trajectory_seams.chunk_poses(result))))
        p = p[np.argsort(p[:, 0], kind="stable")]
        self.t, self.p, self.rule = p[:, 0], p[:, 1:], rule

    def between(self, a, b):
        return self.p[np.searchsorted(self.t, a):np.searchsorted(self.t, b)]

    def ask(self, lost, regained, moved=(0.0, 0.0)):
        r = self.rule
        old = self.between(lost - r.kept_s, lost)
        starts = regained + np.arange(int(r.waits_s / r.window_s)) * r.window_s
        return find_place(old, (self.between(a, a + r.window_s) + (*moved, 0.0) for a in starts), r)


def planted(walk, t0, t1, count, seed):
    rng = np.random.default_rng(seed)
    jobs = []
    for _ in range(count):
        gap, size, turn = rng.choice([1.0, 2.0, 4.0]), rng.uniform(0.2, 1.5), rng.uniform(0, 2 * np.pi)
        jobs.append((rng.uniform(t0, t1), gap, size * np.array([np.cos(turn), np.sin(turn)])))

    def one(job):
        t, gap, moved = job
        shift, answers = walk.ask(t - gap, t, moved)
        last = answers[-1]
        off = float(np.linalg.norm(shift + moved)) if shift is not None else float("nan")
        return dict(t=round(t, 2), gap=gap, moved_x=round(moved[0], 3), moved_y=round(moved[1], 3), found=int(shift is not None), off_m=round(off, 4),
                    windows=len(answers), stays=round(last.stays, 3), fits=round(last.fits, 3), next_place=round(last.next_place, 3), points=last.points,
                    why_not=last.why_not if shift is None else "")

    with ThreadPoolExecutor(4) as pool:
        return list(pool.map(one, jobs))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("action", choices=("section", "planted"))
    ap.add_argument("result")
    ap.add_argument("t0", type=float)
    ap.add_argument("t1", type=float)
    ap.add_argument("--count", type=int, default=40)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--out")
    a = ap.parse_args()
    if a.action == "section":
        shift, answers = Walk(a.result, a.t0 - 5, a.t1 + 4).ask(a.t0, a.t1)
        for k, r in enumerate(answers):
            print(f"window {k + 1}: {r.points} points, fit {100 * r.stays:.0f} -> {100 * r.fits:.0f} %, next place {100 * r.next_place:.0f} %, "
                  f"shift {100 * r.shift[0]:.0f} {100 * r.shift[1]:.0f} cm {'counts' if not r.why_not else r.why_not}")
        print("not moved" if shift is None else f"moved by x {100 * shift[0]:.1f} y {100 * shift[1]:.1f} cm")
        return
    rows = planted(Walk(a.result, a.t0 - 9, a.t1 + 4), a.t0, a.t1, a.count, a.seed)
    if a.out:
        with open(a.out, "w", newline="", encoding="utf-8") as f:
            w = csv.DictWriter(f, list(rows[0]))
            w.writeheader()
            w.writerows(rows)
    got = [r for r in rows if r["found"]]
    print(f"{len(rows)} planted, {len(got)} found, {sum(r['off_m'] > 0.10 for r in got)} of them wrong by more than 10 cm")


if __name__ == "__main__":
    sys.exit(main())
