"""Where two dMapper results of the same recording disagree (pure Python, no numpy).

Usage:
  python tools/trajectory_seams.py <reference_result> <result> [<result> ...] [--thresholds 0.05 0.2 0.5]
                                   [--window T0 T1 [--window T0 T1 ...]]

Each folder holds trajectory_lio_<n>.csv (one per chunk, relative to the chunk: the first row is the identity) and
session_poses.mrp (the chunk poses: a count, then per chunk the laz file name and a 4x4 matrix). The positions
compared are WORLD positions: each chunk's rows are transformed by that chunk's matrix from session_poses.mrp
(comparing the chunk-relative rows would hide every difference that sits in the chunk poses, as loop closure
makes them). The poses of a result are the chunks' rows in time order; two results are compared pose by pose, so
they must come from the same recording and settings. A result that is a ghost wall away from the reference shows
up as a stretch where the position difference is large: the seam measure eval_odometry.py does not have (it looks
at yaw only).

Reported per result:
  max diff    largest position difference [m], its time [s from the first pose] and the reference position there
  first >     for each threshold the first time the difference exceeds it
  stretch     the longest run of consecutive poses above the first threshold: start, end [s], and its largest value
  route       length of the result's path [m] (reference's in the header)

With --window T0 T1 (passage-fit-portions D9; repeatable, seconds on the clock of the stamps as they are, the chain's
clock, NOT seconds from the first pose) every result also gets the largest 3-D position distance inside the windows
(T0 <= stamp <= T1, the union of the windows) and outside them, each with the number of nodes compared, its stamp and
the reference position; a part with no node is NOT MEASURED. Without the option the output is the one above, unchanged.

Strict: timestamps are read exactly, as Decimal nanoseconds from the CSV text, and a result is compared only when it
has the reference's number of poses with the same timestamps, strictly increasing, and every value finite.
Anything else is refused (ValueError; the CLI prints "refused" and exits 2) instead of compared approximately.
The same timestamp: less than half a nanosecond apart (STAMP_TOLERANCE_NS). The recorder's clock counts whole
nanoseconds, so a smaller difference is how a writer printed the number (1001548909.9999998808 for 1001548910, one
step of a double at that size), not another node; one whole nanosecond is still refused.
"""
import argparse
import math
import os
import sys
from decimal import Decimal, InvalidOperation

STAMP_TOLERANCE_NS = Decimal("0.5")


def chunk_poses(folder):
    """[(chunk trajectory file, 4x4 matrix as 4 rows)] from session_poses.mrp, in file order."""
    fn = os.path.join(folder, "session_poses.mrp")
    if not os.path.isfile(fn):
        raise SystemExit(f"no session_poses.mrp in {folder}")
    with open(fn) as f:
        lines = [ln.strip() for ln in f if ln.strip()]
    count = int(lines[0])
    if len(lines) < 1 + 5 * count:
        raise SystemExit(f"{fn}: {count} chunks announced, only {(len(lines) - 1) // 5} found")
    chunks = []
    for k in range(count):
        name = lines[1 + 5 * k]
        matrix = [[float(x) for x in lines[2 + 5 * k + r].split()] for r in range(4)]
        chunks.append((name.replace("scan_lio_", "trajectory_lio_").rsplit(".", 1)[0] + ".csv", matrix))
    return chunks


def load(folder, stage="final"):
    """The result's final poses as (Decimal nanosecond timestamp, x, y, z) in world coordinates, in time order.

    The timestamp is the CSV's text read exactly; a malformed row, a duplicate or a non-finite value is refused."""
    if stage != "final":
        raise ValueError(f"unknown stage {stage!r}: a result folder holds the final poses only")
    rows = []
    for name, m in chunk_poses(folder):
        fn = os.path.join(folder, name)
        if not os.path.isfile(fn):
            raise SystemExit(f"{folder}: session_poses.mrp lists {name}, which is missing")
        with open(fn) as f:
            f.readline()
            for number, line in enumerate(f, 2):
                v = line.split()
                if not v:
                    continue
                if len(v) < 13:
                    raise ValueError(f"{fn}, line {number}: {len(v)} fields, 13 expected")
                try:
                    t = Decimal(v[0])
                    x, y, z = float(v[4]), float(v[8]), float(v[12])
                except (InvalidOperation, ValueError):
                    raise ValueError(f"{fn}, line {number}: not a number") from None
                rows.append((t,
                             m[0][0] * x + m[0][1] * y + m[0][2] * z + m[0][3],
                             m[1][0] * x + m[1][1] * y + m[1][2] * z + m[1][3],
                             m[2][0] * x + m[2][1] * y + m[2][2] * z + m[2][3]))
    rows.sort(key=lambda r: r[0])
    validate(rows)
    return rows


def validate(rows):
    """Refuses (ValueError) poses that cannot be compared exactly: none, not (timestamp, x, y, z), a timestamp that is
    not an exact finite number (Decimal or int), timestamps not strictly increasing, a non-finite position."""
    if not rows:
        raise ValueError("no poses")
    previous = None
    for i, row in enumerate(rows):
        if len(row) != 4:
            raise ValueError(f"pose {i}: {len(row)} values, (timestamp, x, y, z) expected")
        t = row[0]
        if isinstance(t, bool) or not isinstance(t, (Decimal, int)):
            raise ValueError(f"pose {i}: timestamp {t!r} is not exact (Decimal or int nanoseconds)")
        if isinstance(t, Decimal) and not t.is_finite():
            raise ValueError(f"pose {i}: timestamp {t} is not finite")
        if not all(isinstance(c, (int, float)) and math.isfinite(c) for c in row[1:]):
            raise ValueError(f"pose {i}: position {row[1:]} is not finite")
        if previous is not None and not t > previous:
            raise ValueError(f"pose {i}: timestamp {t} does not follow {previous}")
        previous = t
    return rows


def threshold_key(thr):
    """'seconds_above_005' for 0.05 m: the threshold in centimetres, three digits ('p' for a decimal point)."""
    cm = Decimal(str(thr)) * 100
    return "seconds_above_" + (f"{int(cm):03d}" if cm == cm.to_integral_value() else str(cm.normalize()).replace(".", "p"))


def route(rows):
    return sum(math.dist(rows[i][1:], rows[i + 1][1:]) for i in range(len(rows) - 1))


def seconds_of(stamp):
    """a stamp (Decimal or int nanoseconds) as seconds on the stamps' own clock"""
    return float(Decimal(stamp) / Decimal(1_000_000_000))


def window_bounds(windows):
    """[(low, high)] as exact Decimal nanoseconds from windows given in seconds (int, float, Decimal or text); ValueError for
    a window that is not two finite numbers with low <= high"""
    out = []
    for w in windows:
        if len(w) != 2:
            raise ValueError(f"a window is (T0, T1): {w!r}")
        lo, hi = (Decimal(str(x)) for x in w)
        if not (lo.is_finite() and hi.is_finite()) or lo > hi:
            raise ValueError(f"window {w!r}: T0 and T1 must be finite with T0 <= T1")
        out.append((lo * 1_000_000_000, hi * 1_000_000_000))
    if not out:
        raise ValueError("no window given")
    return out


def window_report(ref, diff, windows):
    """{'inside': part, 'outside': part}: the part is None (no node) or dict(count, max_diff_m, max_stamp_s, max_ref_position):
    the largest 3-D distance of the nodes whose stamp lies in one of the windows (inclusive) and of the others, on the
    stamps as they are"""
    bounds = window_bounds(windows)
    inside = [i for i in range(len(ref)) if any(lo <= Decimal(ref[i][0]) <= hi for lo, hi in bounds)]
    taken = set(inside)
    outside = [i for i in range(len(ref)) if i not in taken]

    def part(ix):
        if not ix:
            return None
        k = max(ix, key=lambda i: diff[i])
        return {"count": len(ix), "max_diff_m": diff[k], "max_stamp_s": seconds_of(ref[k][0]), "max_ref_position": ref[k][1:]}
    return {"inside": part(inside), "outside": part(outside)}


def compare(ref, res, thresholds, windows=None):
    """Pose-by-pose world position difference of res against ref. Both are validated, and they must have the same
    number of poses with the same timestamps (less than STAMP_TOLERANCE_NS apart); otherwise ValueError. Thresholds in metres, finite, positive.
    Besides the fields printed by the CLI: seconds_above_<cm> per threshold, the summed duration of the stretches
    above it (from the first to the last pose of each run of consecutive poses above)."""
    validate(ref)
    validate(res)
    if not thresholds or not all(isinstance(t, (int, float)) and math.isfinite(t) and t > 0 for t in thresholds):
        raise ValueError(f"thresholds must be finite and positive: {thresholds}")
    if len(ref) != len(res):
        raise ValueError(f"{len(res)} poses, the reference has {len(ref)}")
    for i, (a, b) in enumerate(zip(ref, res)):
        if abs(a[0] - b[0]) >= STAMP_TOLERANCE_NS:
            raise ValueError(f"pose {i}: timestamp {b[0]}, the reference's is {a[0]}")
    n = len(ref)
    diff = [math.dist(ref[i][1:], res[i][1:]) for i in range(n)]
    t0 = ref[0][0]
    sec = lambda i: float(Decimal(ref[i][0] - t0) / Decimal(1_000_000_000))
    k = max(range(n), key=lambda i: diff[i])
    out = {"count": n, "max_diff_m": diff[k], "max_time_s": sec(k), "max_ref_position": ref[k][1:], "route_m": route(res)}
    out["first_above_s"] = {}
    for thr in thresholds:
        i = next((j for j in range(n) if diff[j] > thr), None)
        out["first_above_s"][thr] = None if i is None else sec(i)
    for thr in thresholds:
        nanoseconds = sum(ref[i + 1][0] - ref[i][0] for i in range(n - 1) if diff[i] > thr and diff[i + 1] > thr)
        out[threshold_key(thr)] = float(Decimal(nanoseconds) / Decimal(1_000_000_000))
    # the longest stretch above the first threshold
    best = (0, 0, 0.0)
    start = None
    for i in range(n + 1):
        above = i < n and diff[i] > thresholds[0]
        if above and start is None:
            start = i
        if not above and start is not None:
            if i - start > best[1] - best[0]:
                best = (start, i, max(diff[start:i]))
            start = None
    out["stretch"] = None if best[1] == best[0] else (sec(best[0]), sec(best[1] - 1), best[2])
    if windows is not None:
        out["windows"] = window_report(ref, diff, windows)
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("reference")
    ap.add_argument("results", nargs="+")
    ap.add_argument("--thresholds", type=float, nargs="+", default=[0.05, 0.2, 0.5])
    ap.add_argument("--window", type=Decimal, nargs=2, action="append", metavar=("T0", "T1"),
                    help="seconds on the stamps' own clock (not from the first pose); the largest 3-D distance inside the "
                         "windows and outside them is printed with the number of nodes; repeatable")
    a = ap.parse_args()
    try:
        ref = load(a.reference)
    except ValueError as error:
        print(f"reference {a.reference} refused: {error}")
        return 2
    print(f"reference {a.reference}: {len(ref)} poses, route {route(ref):.2f} m")
    refused = 0
    for folder in a.results:
        try:
            res = load(folder)
            r = compare(ref, res, a.thresholds, a.window)
        except ValueError as error:
            print(f"{folder}: refused: {error}")
            refused += 1
            continue
        print(f"{folder}: route {r['route_m']:.2f} m")
        p = r["max_ref_position"]
        print(f"  max diff {r['max_diff_m']:.3f} m at t = {r['max_time_s']:.1f} s (reference position {p[0]:.1f} {p[1]:.1f} {p[2]:.1f})")
        print("  first >  " + "   ".join(f"{thr * 100:g} cm: " + ("never" if t is None else f"{t:.1f} s") for thr, t in r["first_above_s"].items()))
        if r["stretch"]:
            s, e, m = r["stretch"]
            print(f"  longest stretch above {a.thresholds[0] * 100:g} cm: {s:.1f} .. {e:.1f} s, largest {m:.3f} m")
        else:
            print(f"  nowhere above {a.thresholds[0] * 100:g} cm")
        if a.window:
            label = " ".join(f"{lo.normalize():f}..{hi.normalize():f}" for lo, hi in a.window)
            for name, text in (("inside", f"inside {label} s"), ("outside", "outside those times")):
                w = r["windows"][name]
                if w is None:
                    print(f"  {text} (stamps as they are): no node: NOT MEASURED")
                else:
                    q = w["max_ref_position"]
                    print(f"  {text} (stamps as they are): {w['count']} nodes, largest 3-D distance {w['max_diff_m']:.3f} m at stamp "
                          f"{w['max_stamp_s']:.3f} s (reference position {q[0]:.1f} {q[1]:.1f} {q[2]:.1f})")
    return 2 if refused else 0


if __name__ == "__main__":
    sys.exit(main())
