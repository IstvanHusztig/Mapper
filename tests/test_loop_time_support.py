"""Tests of tools/loop_time_support.py on a made-up walk with a stall; no recorded data or mapper runs required."""
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import loop_graph as lg
import loop_time_support as lts

WINDOWS, NODES, STEP = 4, 3, 0.4     # windows per segment, nodes per window, seconds (and metres, at 1 m/s) per window
SEGMENTS = 6
STALL = (14, 15)                     # the last two windows of segment 3: the odometry stands while the walk goes on 0.8 m


def shift(x):
    m = np.eye(4)
    m[0, 3] = x
    return m


def stall_capture(tries, without_blocks=False):
    """A walk along x at 1 m/s whose odometry stands during the windows STALL (weak along x). tries: {(i, j): (shift of the
    registration along x, the source window its information lies in, counted in the segment)}."""
    pose, t, first, x = [], [], [0], 0.0
    n_win = SEGMENTS * WINDOWS
    move = np.zeros((n_win, 3))
    for w in range(n_win):
        v = 0.0 if w in STALL else 1.0
        for k in range(NODES):
            pose.append(shift(x + v * STEP * k / NODES))
            t.append((w + k / NODES) * STEP)
        x += v * STEP
        move[w, 0] = v * STEP
        first.append(len(pose))
    pose, t = np.array(pose), np.array(t)
    segs = [dict(first=s * WINDOWS, last=(s + 1) * WINDOWS - 1, pose=pose[first[s * WINDOWS]], center=np.zeros(3), path_begin=0.0, path_end=0.0,
                 t_begin=t[first[s * WINDOWS]], t_end=(s + 1) * WINDOWS * STEP) for s in range(SEGMENTS)]
    weak = np.isin(np.arange(n_win), STALL)
    rd = dict(W=n_win, t=np.arange(n_win) * STEP, dur=np.full(n_win, STEP), ratio=np.where(weak, 0.01, 0.5), rest=np.zeros(n_win, bool),
              weak=np.tile([1.0, 0.0, 0.0], (n_win, 1)), move=move, present=np.ones(n_win, bool))
    held = {}
    for (i, j), (dx, window) in tries.items():
        Hw = np.zeros((WINDOWS, 3, 3))
        Hw[window] = np.eye(3)
        held[(i, j, False)] = dict(C=shift(dx), H=np.eye(6))
        if not without_blocks:
            held[(i, j, False)]["Hw"] = Hw
    cfg = {"loop_closure_edge_sigma_m": "0.05", "loop_closure_edge_sigma_deg": "0.3", "loop_closure_odometry_sigma_m": "0.1",
           "loop_closure_odometry_sigma_deg": "0.5", "loop_closure_max_residual_m": "0.15", "loop_closure_odometry_from_readings": "true"}
    return lg.Capture(cfg, segs, np.array(first), pose, t, 1.7e9 + t, held, rd)


# the true registrations: the first segments where the odometry puts them, the last 0.8 m further on
RIGHT = {(0, 2): (0.0, 0), (0, 5): (0.8, 0)}


class LoopTimeSupportTest(unittest.TestCase):
    def rule(self, tries):
        graph = lts.build(stall_capture(tries), [(i, j, False) for i, j in tries])
        return (graph,) + lts.apply_rule(graph)

    def test_the_stall_is_one_weak_run_and_loosens_its_step_along_x(self):
        c = stall_capture(RIGHT)
        runs = lts.readings_runs(c)
        self.assertEqual([(r["first"], r["last"]) for r in runs], [STALL])
        self.assertAlmostEqual(runs[0]["s2"], 0.8, places=9)
        omega = lts.odometry_information(c)
        self.assertAlmostEqual(omega[3, 0, 0], 1.0 / (0.1 ** 2 + runs[0]["sigma"] ** 2), places=9)
        self.assertAlmostEqual(omega[3, 1, 1], 100.0, places=9)
        for k in (0, 1, 2, 4):
            self.assertAlmostEqual(omega[k, 0, 0], 100.0, places=9)

    def test_an_edge_wrong_inside_its_source_segment_is_taken_out_and_the_others_kept(self):
        # 1 -> 3 registers segment 3 where the odometry has it, read in its last window, after the stall: wrong there by 0.7 m
        tries = dict(RIGHT)
        tries[(1, 3)] = (0.0, 3)
        graph, sol, kept, out, before, after = self.rule(tries)
        self.assertEqual([o["edge"] for o in out], ["1-3"])
        self.assertEqual(kept, [(0, 2, False), (0, 5, False)])
        self.assertGreater(out[0]["rho_m"], 0.5)
        self.assertAlmostEqual(out[0]["limit_m"], 0.15, places=6)
        self.assertLess(abs(out[0]["first_pose_m"]), 0.1)   # right at the first node: the pruning's residual does not see it
        self.assertEqual(after, [])
        # the solution is the one of the edges left
        rest = lts.build(stall_capture(RIGHT), list(kept)).solve()
        np.testing.assert_allclose(sol.poses, rest.poses, atol=1e-9)

    def test_an_edge_right_where_its_information_lies_is_kept(self):
        for dx, window in ((0.0, 0), (0.7, 3)):   # read before the stall, and after it with what the stall lost
            with self.subTest(dx=dx):
                tries = dict(RIGHT)
                tries[(0, 1)] = (0.0, 0)
                tries[(1, 3)] = (dx, window)
                _, _, kept, out, before, _ = self.rule(tries)
                self.assertEqual(out, [])
                self.assertEqual(len(kept), 4)
                self.assertEqual([r["edge"] for r in before], ["1-3"])   # the others touch no weak run: no reading

    def test_an_edge_right_where_its_information_lies_is_taken_out_when_its_target_gives_way(self):
        # the rule's known cost (design, Risks): a segment is rigid in the graph, so the right edge asks segment 3 for the 0.7 m
        # that only its last window has lost; with nothing holding segment 1 the pull moves that one, and the edge reads wrong
        tries = dict(RIGHT)
        tries[(1, 3)] = (0.7, 3)
        _, _, _, out, _, _ = self.rule(tries)
        self.assertEqual([o["edge"] for o in out], ["1-3"])

    def test_an_edge_without_information_along_the_axis_is_kept(self):
        tries = dict(RIGHT)
        tries[(1, 3)] = (0.0, 3)
        c = stall_capture(tries)
        c.tries[(1, 3, False)]["Hw"][3] = np.diag([0.0, 1.0, 1.0])
        _, kept, out, before, _ = lts.apply_rule(lts.build(c, [(i, j, False) for i, j in tries]))
        self.assertEqual((len(kept), out, before), (3, [], []))

    def test_a_capture_without_per_window_information_is_refused(self):
        tries = dict(RIGHT)
        tries[(1, 3)] = (0.0, 3)
        graph = lts.build(stall_capture(tries, without_blocks=True), [(i, j, False) for i, j in tries])
        with self.assertRaises(ValueError):
            lts.apply_rule(graph)


if __name__ == "__main__":
    unittest.main()
