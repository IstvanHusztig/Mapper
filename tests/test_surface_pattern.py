"""Tests of tools/surface_pattern.py on made-up scenes (design surface-pattern-hold D2-D4, task 1.1); no recorded data
or mapper runs required."""
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import surface_pattern as sp

CELL, SEARCH = 0.10, 0.8
LOG_E0 = 20.0
FLOOR = 0.015


def pattern(xyz, scale=0.3, seed=3):
    """A reflectivity pattern fixed in space: smooth random blobs of about `scale` metres."""
    rng = np.random.default_rng(seed)
    k = rng.normal(0.0, 1.0 / scale, (12, 3))
    ph = rng.uniform(0, 2 * np.pi, 12)
    return 50.0 + 20.0 * np.sin(xyz @ k.T + ph).sum(axis=1)


def floor_and_wall(n, seed):
    """Points on a floor (z = 0.04, 6 x 6 m) and a wall (y = 3.03, 6 m long, 3 m high), each 1 cm thick (range noise),
    off the cells' boundaries as a real surface is."""
    rng = np.random.default_rng(seed)
    f = np.column_stack([rng.uniform(-3, 3, n), rng.uniform(-3, 3, n), 0.04 + rng.normal(0, 0.01, n)])
    w = np.column_stack([rng.uniform(-3, 3, n), 3.03 + rng.normal(0, 0.01, n), rng.uniform(0, 3, n)])
    return np.vstack([f, w])


def answer(scan, scan_v, ref, ref_v, planted):
    n, rho, _ = sp.search(scan + planted, scan_v, ref, ref_v, np.array([0.0, 0.0, 1.0]), CELL, SEARCH)
    return sp.read(n, rho, CELL, SEARCH, FLOOR, LOG_E0)


class PatternedScene(unittest.TestCase):
    def test_a_known_shift_is_found_in_all_three_directions(self):
        ref = floor_and_wall(60000, 1)
        scan = floor_and_wall(20000, 2)
        planted = np.array([0.23, -0.31, 0.17])
        r = answer(scan, pattern(scan), ref, pattern(ref), planted)
        err = r["place"] + planted
        self.assertLess(np.max(np.abs(err)), 0.03, err)
        self.assertGreater(r["q"], 0.99)
        for u in np.eye(3):
            self.assertLess(sp.sigma_along(r["info"]["full"], u), 0.05)

    # known failure (2026-12-21): the count of common cells falls at the wall's ends, so D3-D4's reading claims about
    # 3 cm along the stripes from the wall's extent alone; for the stop of task 1.6
    @unittest.expectedFailure
    def test_stripes_along_a_wall_give_no_information_along_them(self):
        rng = np.random.default_rng(4)
        wall = lambda n: np.column_stack([rng.uniform(-3, 3, n), 3.03 + rng.normal(0, 0.01, n), rng.uniform(0, 3, n)])
        stripes = lambda x: 50.0 + 20.0 * np.sin(x[:, 2] * 25.0)       # varies with height only
        ref, scan = wall(60000), wall(20000)
        r = answer(scan, stripes(scan), ref, stripes(ref), np.array([0.2, 0.0, 0.05]))
        self.assertEqual(sp.sigma_along(r["info"]["full"], np.array([1.0, 0.0, 0.0])), float("inf"))

    def test_a_scene_without_pattern_gives_no_information(self):
        rng = np.random.default_rng(5)
        ref, scan = floor_and_wall(60000, 1), floor_and_wall(20000, 2)
        r = answer(scan, 50.0 + rng.normal(0, 5, len(scan)), ref, 50.0 + rng.normal(0, 5, len(ref)),
                   np.array([0.1, 0.1, 0.0]))
        self.assertLess(np.trace(r["info"]["full"]), 1.0)

    # known failure (2026-12-21): the true peak lies beyond the box's edge, the mass near the edge is cut only in part
    # by the edge rule (D4), and about sigma 3 cm is claimed; for the stop of task 1.6
    @unittest.expectedFailure
    def test_a_shift_outside_the_box_gives_no_information(self):
        ref = floor_and_wall(60000, 1)
        scan = floor_and_wall(20000, 2)
        r = answer(scan, pattern(scan), ref, pattern(ref), np.array([1.2, 0.1, 0.0]))
        self.assertLess(sp.sigma_along(r["info"]["full"], np.array([1.0, 0.0, 0.0])) ** -2, 1.0)


class Reading(unittest.TestCase):
    def test_v_is_one_for_unrelated_values_of_independent_cells(self):
        rng = np.random.default_rng(6)
        n = np.full(4913, 2000)
        rho = rng.normal(0, 1 / np.sqrt(2000), 4913).astype(np.float32)
        _, V = sp.likelihood(n, rho)
        self.assertAlmostEqual(V, 1.0, delta=0.1)


if __name__ == "__main__":
    unittest.main()
