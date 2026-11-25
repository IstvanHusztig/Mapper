"""Tests of tools/passage_stations.py on made-up readings, points and faces; no recorded data or mapper runs required."""
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import passage_stations as ps

D = np.array([1.0, 0.0, 0.0])
RULE = ps.Rule()


def readings(ratio, axes=None, rest=None, dur=0.36):
    n = len(ratio)
    axes = np.tile(D, (n, 1)) if axes is None else np.asarray(axes, float)
    return dict(W=n, present=np.ones(n, bool), rest=np.zeros(n, bool) if rest is None else np.asarray(rest, bool),
                ratio=np.asarray(ratio, float), weak=axes, dur=np.full(n, dur)), np.arange(n) * dur, (np.arange(n) + 1) * dur


def view(faces, seen=0.0, blocking=()):
    return [dict(p=float(p), seen=[seen], n=3, blocking=p in blocking) for p in faces]


def group(t, faces, seen=0.0, blocking=()):
    return dict(t=(t, t + 1.0), faces=view(faces, seen, blocking), epochs=[dict(t=t)], offsets=[0.0])


class Stretches(unittest.TestCase):
    def test_a_straight_blind_run(self):
        rd, a, b = readings([0.5] * 5 + [0.01] * 30 + [0.5] * 5)
        s = ps.blind_stretches(rd, a, b, RULE)
        self.assertEqual([(x["first"], x["last"]) for x in s], [(5, 34)])
        self.assertAlmostEqual(abs(s[0]["direction"] @ D), 1.0)

    def test_a_look_along_the_passage_stays_inside(self):
        rd, a, b = readings([0.01] * 20 + [0.5] * 5 + [0.01] * 20)
        self.assertEqual([(x["first"], x["last"]) for x in ps.blind_stretches(rd, a, b, RULE)], [(0, 44)])

    def test_a_bend_ends_a_stretch(self):
        turned = np.array([np.cos(np.radians(60)), np.sin(np.radians(60)), 0.0])
        rd, a, b = readings([0.01] * 40, axes=[D] * 20 + [turned] * 20)
        self.assertEqual([(x["first"], x["last"]) for x in ps.blind_stretches(rd, a, b, RULE)], [(0, 19), (20, 39)])

    def test_short_or_mostly_seeing_runs_are_not_stretches(self):
        rd, a, b = readings([0.01] * 8)  # under 5 s of weak windows
        self.assertEqual(ps.blind_stretches(rd, a, b, RULE), [])
        rd, a, b = readings(([0.01] * 3 + [0.5] * 12) * 5)  # weak for a fifth of its windows
        self.assertEqual(ps.blind_stretches(rd, a, b, RULE), [])

    def test_rest_is_never_weak(self):
        rd, a, b = readings([0.01] * 30, rest=[True] * 30)
        self.assertEqual(ps.blind_stretches(rd, a, b, RULE), [])


class Faces(unittest.TestCase):
    def tube(self, rng, n=6000, half_w=0.5, length=30.0):
        # the side walls and floor of a passage along x, seen from the origin
        x = rng.uniform(0.3, length, n)
        y = np.where(rng.random(n) < 0.5, -half_w, half_w)
        z = rng.uniform(-1.2, 1.1, n)
        return np.column_stack([x, y, z])

    def test_an_end_wall_far_away(self):
        rng = np.random.default_rng(1)
        wall = np.column_stack([np.full(60, 25.0) + rng.normal(0, 0.01, 60), rng.uniform(-0.5, 0.5, 60), rng.uniform(-1.2, 1.1, 60)])
        f = ps.far_faces(np.vstack([self.tube(rng, length=24.0), wall]), D, RULE)
        self.assertEqual(len(f), 1)
        self.assertAlmostEqual(f[0]["d"], 25.0, delta=0.05)

    def test_side_walls_cut_at_a_range_limit_are_not_a_face(self):
        rng = np.random.default_rng(2)
        x = self.tube(rng, n=20000, length=60.0)
        x = x[np.linalg.norm(x, axis=1) <= 40.0]
        self.assertEqual(ps.far_faces(x, D, RULE), [])

    def test_a_wall_close_by_is_found_by_its_normal(self):
        rng = np.random.default_rng(3)
        wall = np.column_stack([np.full(4000, 2.5) + rng.normal(0, 0.003, 4000), rng.uniform(-0.5, 0.5, 4000), rng.uniform(-1.2, 1.1, 4000)])
        side = self.tube(rng, n=4000, length=2.5)
        f = ps.near_faces(np.vstack([side, wall]), D, RULE)
        self.assertEqual(len(f), 1)
        self.assertAlmostEqual(f[0]["d"], 2.5, delta=0.05)
        self.assertEqual(ps.near_faces(side, D, RULE), [])


class Joins(unittest.TestCase):
    def test_four_faces_seen_from_both_ends(self):
        a = group(0.0, [10.0, 13.0, 17.5, 30.0])
        b = group(40.0, [4.0, 7.0, 11.5, 24.0])  # the sensor 6 m further on
        comp, origin, joins, refused, _ = ps.build_map([a, b], RULE)
        self.assertEqual(len(joins), 1)
        self.assertAlmostEqual(joins[0]["shift"], 6.0, places=6)
        self.assertEqual(comp[0], comp[1])

    def test_identical_doors_at_even_spacing_are_not_joined(self):
        # doors every 3 m; B is truly 4 m further on and sees one door A did not: a shift of 1 m fits four doors, the
        # true 4 m only three
        a = group(0.0, [3.0, 6.0, 9.0, 12.0])
        b = group(40.0, [2.0, 5.0, 8.0, 11.0])
        comp, origin, joins, refused, _ = ps.build_map([a, b], RULE)
        self.assertEqual(joins, [])
        self.assertEqual(len(refused), 1)

    def test_two_competing_shifts_are_not_joined(self):
        a = group(0.0, [5.0, 9.0, 20.0, 24.0])
        b = group(60.0, [2.0, 6.0, 12.0, 16.0])  # +3 fits two faces, +8 fits two others
        self.assertEqual(ps.build_map([a, b], RULE)[2], [])

    def test_a_shift_that_hides_a_seen_wall_is_impossible(self):
        # A saw an end wall at 30 (blocking). B's end wall at 10: the shift that would put it at 25, in front of A's
        # wall, competes with the true one (20) on face count; it is discarded, the true one is taken
        a = group(0.0, [12.0, 15.0, 30.0], blocking=(30.0,))
        b = group(60.0, [-8.0, 0.0, 10.0], seen=0.0, blocking=(10.0,))
        best, runner = ps.best_shift(a["faces"], b["faces"], RULE)
        self.assertAlmostEqual(best["shift"], 20.0, places=6)
        n, bad, _, _ = ps.score_shift(a["faces"], b["faces"], 15.0, RULE)
        self.assertGreater(bad, 0)

    def test_a_join_beyond_a_walkers_reach_is_refused(self):
        a = group(0.0, [10.0, 13.0, 17.5, 30.0])
        b = group(2.0, [4.0 - 34.0, 7.0 - 34.0, 11.5 - 34.0, 24.0 - 34.0])  # 40 m in 2 s
        self.assertEqual(ps.build_map([a, b], RULE)[2], [])

    def test_one_near_face_links_two_epochs_only_at_its_own_speed(self):
        f = lambda d, v: dict(d=d, speed=v, far=False)
        a, b = dict(t=10.0, faces=[f(2.0, 1.0)]), dict(t=10.5, faces=[f(1.5, 1.0)])
        self.assertTrue(ps.continuous(a, b, ps.tie(a, b, RULE, min_faces=1), RULE))
        b2 = dict(t=10.5, faces=[f(3.2, 1.0)])  # another face 1.2 m further: not the same one
        self.assertFalse(ps.continuous(a, b2, ps.tie(a, b2, RULE, min_faces=1), RULE))


class Placement(unittest.TestCase):
    def test_a_walk_between_two_stations_is_one_walk(self):
        grid = np.arange(0.0, 30.0, 0.1)
        kind = np.array(["held"] * 20 + ["walk"] * 260 + ["held"] * 19)
        x, sig, res = ps.place(grid, kind, np.zeros(len(grid) - 1), [(1.0, 29.0, 20.0, 0.05)], 0.0, RULE)
        self.assertAlmostEqual(x[290] - x[10], 20.0, delta=0.05)
        self.assertTrue(np.all(np.diff(x) > -1e-3))            # no reversal
        self.assertGreater(sig[150], 10 * sig[290])              # the middle is the least sure

    def test_standing_is_held_and_no_station_means_a_large_sigma(self):
        grid = np.arange(0.0, 20.0, 0.1)
        kind = np.array(["held"] * 20 + ["standing"] * 50 + ["walk"] * 129)
        x, sig, _ = ps.place(grid, kind, np.zeros(len(grid) - 1), [], 0.0, RULE)
        self.assertLess(abs(x[70] - x[20]), 1e-6)
        self.assertGreater(sig[-1], 1.0)


if __name__ == "__main__":
    unittest.main()
