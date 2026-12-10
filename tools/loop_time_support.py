#!/usr/bin/env python3
"""Prototype of the loop closure's time-support limit (OpenSpec change `loop-edge-time-support-limit`, design D1 to D4).

A kept loop edge whose source segment lies in a weak run of the readings rule is read at the times of its registration's
information along the run's axis: the time-support residual rho, as dMapper's `loop_edge_time_support`. The rule: among
the edges with |rho| above their limit sigma_a x loop_closure_max_residual_m / loop_closure_edge_sigma_m take out the one
with the largest |rho| / limit, solve the pose graph again, read again, until none is beyond its limit. The pose graph's
odometry steps take their uncertainty from the readings, as `loop_odometry_step_information`.

  loop_time_support.py <capture> <replay folder or edge list> [--out folder] [--json file] [--rule-off]

The edges are the kept ones (after dMapper's pruning and match check). Prints every reading with the rule off, what each
round takes out, and the readings left; --out writes the trajectory folder after the rule (--rule-off: before it). No
registration, pruning, fine-time step or consistency: dMapper's solution for the edges left, not a statement about the map.
An edge read by its target segment only is not read. A capture without per-window information is refused.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import loop_fine_time as lft  # noqa: E402
import loop_graph as lg  # noqa: E402
import wall_pairs as wp  # noqa: E402


def readings_runs(capture):
    """The readings rule's weak runs of a capture, with its own settings (dMapper's defaults where an old one has none)."""
    if capture.readings is None:
        raise ValueError("the capture has no window readings (format 1)")
    return lft.weak_runs(capture.readings, capture.setting("loop_closure_odometry_weak_ratio", 0.05),
                         capture.setting("loop_closure_odometry_axis_tolerance_deg", 30.0),
                         capture.setting("loop_closure_odometry_accelerometer_error_mps2", 0.05))


def odometry_information(capture):
    """(n-1, 6, 6) information of the odometry steps from the readings, as `loop_odometry_step_information`."""
    segs = capture.segments
    steps = len(segs) - 1
    cov = np.tile(np.eye(3) * capture.setting("loop_closure_odometry_sigma_m", 0.1) ** 2, (steps, 1, 1))
    for r in readings_runs(capture):
        for k in range(steps):
            lo, hi = max(r["first"], segs[k]["first"]), min(r["last"], segs[k]["last"])
            if lo > hi:
                continue
            share = float(capture.readings["dur"][lo:hi + 1].sum()) / r["T"]
            along = segs[k]["pose"][:3, :3].T @ r["axis"]
            cov[k] += r["sigma"] ** 2 * share * np.outer(along, along)
    omega = np.zeros((steps, 6, 6))
    omega[:, :3, :3] = np.linalg.inv(cov)
    omega[:, 3:, 3:] = np.eye(3) / np.deg2rad(capture.setting("loop_closure_odometry_sigma_deg", 0.5)) ** 2
    return omega


def build(capture, edges):
    """The pose graph of the kept edges, its odometry steps weighted as the capture's settings say."""
    from_readings = capture.settings.get("loop_closure_odometry_from_readings") == "true"
    return lg.LoopGraph(capture, edges, odo_omega=odometry_information(capture) if from_readings else None)


def readings(graph, sol, edges):
    """One row per (edge, weak run its source segment touches) with information along the run's axis: rho, sigma_a, limit."""
    c = graph.cap
    P = graph.node_poses(sol)
    tr = wp.Trajectory("graph", np.rint(c.node_t * 1e9).astype(np.int64), P[:, :3, :3], P[:, :3, 3])
    data = lft.Data(c, tr, None)
    scale = c.setting("loop_closure_max_residual_m", 0.15) / c.setting("loop_closure_edge_sigma_m", 0.05)
    runs = lft.find_stretches(data)
    rows = []
    for e in edges:
        s = c.segments[e[1]]
        for r in runs:
            if s["first"] > r["last"] or r["first"] > s["last"]:
                continue
            Hw = c.tries[e].get("Hw")
            if Hw is None:
                raise ValueError(f"edge {lft.edge_name(e)}: the capture has no per-window information (format 1 or 2)")
            wins = np.arange(s["first"], s["last"] + 1)
            if len(Hw) != len(wins):
                continue
            first_pose, rho, _, shares = lft.read_edge(data, e, r, wins, Hw, data.P1[:, :3, 3], lambda n: data.P1[n] @ lg.inv(data.P0[n]))
            if shares is None:
                continue
            sigma_a, _ = lft.edge_sigma_along(data, e, r["a0"])
            rows.append(dict(edge=lg.edge_label(e), run=[r["first"], r["last"]], run_sigma_m=r["sigma"], first_pose_m=first_pose, rho_m=rho,
                             sigma_a_m=float(sigma_a), limit_m=float(sigma_a * scale)))
    return rows


def apply_rule(graph):
    """The rule of design D1. Returns (solution, kept edges, taken out, rows before, rows after)."""
    kept, out, before = list(graph.edges), [], None
    sol = graph.solve()
    while True:
        rows = readings(graph, sol, kept)
        before = rows if before is None else before
        beyond = [r for r in rows if abs(r["rho_m"]) > r["limit_m"]]
        if not beyond:
            return sol, kept, out, before, rows
        worst = max(beyond, key=lambda r: abs(r["rho_m"]) / r["limit_m"])
        kept.remove(lg.parse_edge(worst["edge"]))
        out.append(dict(round=len(out) + 1, beyond=len(beyond), **worst))
        sol = graph.solve(mask=graph.mask_without(*[lg.parse_edge(o["edge"]) for o in out]))


def line(r):
    mark = "  BEYOND" if abs(r["rho_m"]) > r["limit_m"] else ""
    return (f"  edge {r['edge']:>9}  run {r['run'][0]}-{r['run'][1]} (sigma {r['run_sigma_m']:.2f} m)  first pose {r['first_pose_m']:+.3f} m  "
            f"rho {r['rho_m']:+.3f} m  limit {r['limit_m']:.3f} m{mark}")


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("capture")
    p.add_argument("edges", help="replay folder (loop_closure_edges.json), json or text edge list: the kept loop edges")
    p.add_argument("--out", help="write the trajectory folder here")
    p.add_argument("--json", help="write the readings and the edges taken out here")
    p.add_argument("--rule-off", action="store_true", help="the trajectory of --out with every kept edge")
    a = p.parse_args(argv)
    graph = build(lg.read_capture(a.capture), lg.load_edges(a.edges))
    sol, kept, out, before, after = apply_rule(graph)
    print(f"{len(graph.edges)} kept edges, {len(before)} readings with the rule off:")
    print("\n".join(line(r) for r in before) or "  none")
    print(f"taken out: {len(out)}")
    for o in out:
        print(f"  round {o['round']} ({o['beyond']} beyond):" + line(o))
    print("readings left:")
    print("\n".join(line(r) for r in after) or "  none")
    moved = np.linalg.norm(graph.node_poses(sol)[:, :3, 3] - graph.node_poses(graph.solve())[:, :3, 3], axis=1)
    print(f"largest node move by the rule {moved.max():.3f} m")
    if a.out:
        graph.write_trajectory(graph.solve() if a.rule_off else sol, a.out)
    if a.json:
        Path(a.json).write_text(json.dumps(dict(before=before, taken_out=out, after=after, kept=[lg.edge_label(e) for e in kept],
                                                largest_move_m=float(moved.max())), indent=1))
    return 0


if __name__ == "__main__":
    sys.exit(main())
