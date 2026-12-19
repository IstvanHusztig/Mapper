#!/usr/bin/env python3
"""What a window's stop rule would do, from the iteration table of one run (change window-stop-rule).

A run or a replay with log_iteration_convergence writes window_iterations.csv: every iteration's step and how far the
window still was from its final result. For each limit of window_settled_step_m this counts where each window would have
stopped (two steps in a row below it, as SettledSteps in src/domain/settled_steps.h) and what it would have left out.

    python tools/stop_rule_table.py <window_iterations.csv> [--limits-mm 0.1,0.03] [--weak <window_features.csv>]

The numbers are per window, each judged from the run's own start: what the windows after it would make of the difference
is not in them; only a run with the limit shows that. --weak names the run's window_features.csv: the error along the
travel is then summed, with its sign, over every run of consecutive windows whose information ratio is below
--weak-ratio, where nothing pulls the sum back.
"""
import argparse
import csv
import math
import sys

TURN_ARM_M = 10.0  # as step_length_m in src/domain/settled_steps.cpp
LIMITS_MM = "0.1,0.03,0.01,0.003,0.001"


def length_m(m, rad, mps, duration_s):
    return max(m, rad * TURN_ARM_M, mps * duration_s)


def read_windows(path):
    """{window: [(step length or inf, length to go, way to go along), ...]} in the order of the iterations."""
    windows = {}
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            d = float(r["duration_s"])
            step = length_m(float(r["step_m"]), float(r["step_rad"]), float(r["step_mps"]), d) if r["step_m"] else math.inf
            to_go = length_m(float(r["to_go_m"]), float(r["to_go_rad"]), float(r["to_go_mps"]), d)
            windows.setdefault(int(r["window"]), []).append((step, to_go, float(r["to_go_along_m"])))
    return windows


def stop_index(rows, limit_m):
    """Index of the iteration the rule ends at; None when no two steps in a row are below the limit."""
    small = 0
    for i, row in enumerate(rows):
        small = small + 1 if row[0] < limit_m else 0
        if small == 2:
            return i
    return None


def percentile(values, pct):
    values = sorted(values)
    return values[max(0, math.ceil(pct / 100.0 * len(values)) - 1)]


def weak_runs(path, ratio):
    """Runs of consecutive windows whose information ratio is below ratio, as lists of window numbers."""
    runs, last = [], None
    with open(path, newline="", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            if not float(r["information_ratio"]) < ratio:
                continue
            w = int(r["window"])
            if last is not None and w == last + 1:
                runs[-1].append(w)
            else:
                runs.append([w])
            last = w
    return runs


def row_of(windows, limit_m, runs):
    ends = {w: stop_index(rows, limit_m) for w, rows in windows.items()}
    at = {w: rows[ends[w] if ends[w] is not None else -1] for w, rows in windows.items()}
    counts = [(ends[w] + 1 if ends[w] is not None else len(rows)) for w, rows in windows.items()]
    errors = [at[w][1] * 1000.0 for w in windows]
    sums = [abs(sum(at[w][2] for w in run if w in at)) * 1000.0 for run in runs]
    return {
        "limit_mm": limit_m * 1000.0,
        "mean": sum(counts) / len(counts),
        "p95": percentile(counts, 95),
        "never": sum(e is None for e in ends.values()),
        "median_mm": percentile(errors, 50),
        "p95_mm": percentile(errors, 95),
        "largest_mm": max(errors),
        "weak_mm": max(sums) if sums else None,
    }


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("table")
    p.add_argument("--limits-mm", default=LIMITS_MM)
    p.add_argument("--weak", help="the run's window_features.csv")
    p.add_argument("--weak-ratio", type=float, default=0.05)
    a = p.parse_args(argv)
    windows = read_windows(a.table)
    if not windows:
        print(f"{a.table}: no rows", file=sys.stderr)
        return 1
    runs = weak_runs(a.weak, a.weak_ratio) if a.weak else []
    ran = sum(len(r) for r in windows.values()) / len(windows)
    print(f"{len(windows)} windows, {ran:.1f} iterations each as run; weak runs: {len(runs) if a.weak else 'NOT MEASURED'}")
    print("limit mm | iterations mean  p95 | never settled | left out mm: median     p95  largest | largest sum in a weak run mm")
    for limit in a.limits_mm.split(","):
        r = row_of(windows, float(limit) / 1000.0, runs)
        weak = "NOT MEASURED" if r["weak_mm"] is None else f"{r['weak_mm']:.4f}"
        print(f"{r['limit_mm']:8g} | {r['mean']:15.1f} {r['p95']:4d} | {r['never']:13d} | {r['median_mm']:19.4f} {r['p95_mm']:7.4f} {r['largest_mm']:8.4f} | {weak}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
