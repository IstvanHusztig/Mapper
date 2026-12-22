"""Tests of tools/surface_pattern.py on made-up scenes (design surface-pattern-hold D2-D4, task 1.1); no recorded data
or mapper runs required."""
import sys
import unittest
from pathlib import Path

import numpy as np
from scipy import ndimage

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import surface_pattern as sp

CELL, SEARCH = 0.10, 0.8
LOG_E0 = 20.0
FLOOR = 0.015


_NOISE = {}


def pattern(xyz, scale=0.3, seed=3):
    """A reflectivity pattern fixed in space: random blobs of about `scale` metres that nowhere repeat (a sum of a few
    waves does, and the rival rule then rightly widens the claim)."""
    if (scale, seed) not in _NOISE:
        g = ndimage.gaussian_filter(np.random.default_rng(seed).normal(0.0, 1.0, (200, 200, 120)), scale / 0.05 / 2.5)
        _NOISE[scale, seed] = 50.0 + 20.0 * g / g.std()
    return ndimage.map_coordinates(_NOISE[scale, seed], (xyz + np.array([5.0, 5.0, 2.0])).T / 0.05, order=1, mode="nearest")


def floor_and_wall(n, seed):
    """Points on a floor (z = 0.04, 6 x 6 m) and a wall (y = 3.03, 6 m long, 3 m high), each 1 cm thick (range noise),
    off the cells' boundaries as a real surface is."""
    rng = np.random.default_rng(seed)
    f = np.column_stack([rng.uniform(-3, 3, n), rng.uniform(-3, 3, n), 0.04 + rng.normal(0, 0.01, n)])
    w = np.column_stack([rng.uniform(-3, 3, n), 3.03 + rng.normal(0, 0.01, n), rng.uniform(0, 3, n)])
    return np.vstack([f, w])


def answer(scan, scan_v, ref, ref_v, planted):
    middle = np.array([0.0, 0.0, 1.0])
    n, rho, _ = sp.search(scan + planted, scan_v, ref, ref_v, middle, CELL, SEARCH)
    fine = sp.refine(scan + planted, scan_v, ref, ref_v, middle, n, rho, CELL, SEARCH)
    return sp.read(n, rho, CELL, SEARCH, FLOOR, LOG_E0, fine)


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
            self.assertLess(sp.sigma_along(r["info"]["rivals"], u), 0.05)

    def test_a_slightly_wrong_speed_does_not_widen_the_claim(self):
        """The reference as 8 windows each placed 0.15 m/s x 0.36 s further off: its peak is wider, still one place. The
        best place's own flank between the cells is no rival (counted as one: 17 cm claimed, crosscheck 2026-12-22)."""
        scan = floor_and_wall(20000, 2)
        parts = [floor_and_wall(8000, 10 + i) for i in range(8)]
        ref = np.vstack([p - np.array([0.15 * 0.36 * (i + 1), 0.0, 0.0]) for i, p in enumerate(parts)])
        ref_v = np.concatenate([pattern(p, 0.45) for p in parts])
        r = answer(scan, pattern(scan, 0.45), ref, ref_v, np.zeros(3))
        self.assertLess(sp.sigma_along(r["info"]["rivals"], np.array([1.0, 0.0, 0.0])), 0.05)

    def test_stripes_along_a_wall_hold_nothing_along_them(self):
        """Every place along the stripes fits as well: the claim along them is wide, across them sharp."""
        rng = np.random.default_rng(4)
        wall = lambda n: np.column_stack([rng.uniform(-3, 3, n), 3.03 + rng.normal(0, 0.01, n), rng.uniform(0, 3, n)])
        stripes = lambda x: 50.0 + 20.0 * np.sin(x[:, 2] * 9.0)        # varies with height only, 0.7 m apart
        ref, scan = wall(60000), wall(20000)
        r = answer(scan, stripes(scan), ref, stripes(ref), np.array([0.2, 0.0, 0.05]))
        self.assertGreater(sp.sigma_along(r["info"]["rivals"], np.array([1.0, 0.0, 0.0])), 0.20)

    def test_beams_that_repeat_hold_nothing_along_the_walk(self):
        """Dark beams 0.75 m apart across the walk: shifted by one beam the scan fits again (Livox 4 at 114 s)."""
        rng = np.random.default_rng(7)
        roof = lambda n: np.column_stack([rng.uniform(-3, 3, n), rng.uniform(-2, 2, n), 3.03 + rng.normal(0, 0.01, n)])
        beams = lambda x: np.where(np.mod(x[:, 0], 0.75) < 0.15, 15.0, 70.0) + rng.normal(0, 3, len(x))
        ref, scan = roof(60000), roof(20000)
        r = answer(scan, beams(scan), ref, beams(ref), np.array([0.1, 0.0, 0.05]))
        self.assertGreater(sp.sigma_along(r["info"]["rivals"], np.array([1.0, 0.0, 0.0])), 0.20)

    def test_a_scene_without_pattern_gives_no_information(self):
        rng = np.random.default_rng(5)
        ref, scan = floor_and_wall(60000, 1), floor_and_wall(20000, 2)
        r = answer(scan, 50.0 + rng.normal(0, 5, len(scan)), ref, 50.0 + rng.normal(0, 5, len(ref)),
                   np.array([0.1, 0.1, 0.0]))
        self.assertLess(np.trace(r["info"]["rivals"]), 1.0)

    def test_a_shift_outside_the_box_gives_no_information(self):
        ref = floor_and_wall(60000, 1)
        scan = floor_and_wall(20000, 2)
        r = answer(scan, pattern(scan), ref, pattern(ref), np.array([1.2, 0.1, 0.0]))
        # 1 m is what sigma_along gives where nothing is claimed
        self.assertGreater(sp.sigma_along(r["info"]["rivals"], np.array([1.0, 0.0, 0.0])), 0.5)


class Reading(unittest.TestCase):
    def test_v_is_one_for_unrelated_values_of_independent_cells(self):
        rng = np.random.default_rng(6)
        n = np.full(4913, 2000)
        rho = rng.normal(0, 1 / np.sqrt(2000), 4913).astype(np.float32)
        _, V = sp.likelihood(n, rho)
        self.assertAlmostEqual(V, 1.0, delta=0.1)


if __name__ == "__main__":
    unittest.main()
