"""Tests of tools/place_after_lost_hold.py on made-up scenes (change place-after-lost-hold, D1-D3, G4); no recorded data."""
import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools"))
import place_after_lost_hold as pl


def post(rng, x, y, n, r=0.12):
    a = rng.uniform(0, 2 * np.pi, n)
    return np.column_stack([x + r * np.cos(a), y + r * np.sin(a), rng.uniform(0.8, 3.0, n)]) + rng.normal(0, 0.01, (n, 3))


def seen(places, seed, n=400):
    rng = np.random.default_rng(seed)
    return np.vstack([post(rng, x, y, n) for x, y in places])


TREES = [(-4.1, 1.3), (-2.7, -3.2), (0.4, 4.4), (1.9, -1.7), (3.6, 2.2), (5.2, -3.9), (-5.5, -0.8), (2.3, 5.8)]
ROW = [(0.75 * k, 2.0) for k in range(-9, 10)]


class PlaceFoundAgain(unittest.TestCase):
    def test_a_slip_of_half_a_metre_is_brought_back(self):
        moved = np.array([0.08, 0.50])
        shift, answers = pl.find_place(seen(TREES, 1), [seen(TREES, s) + (*moved, 0) for s in (2, 3)])
        self.assertIsNotNone(shift, [a.why_not for a in answers])
        self.assertLess(np.linalg.norm(shift + moved), 0.05)

    def test_one_window_alone_is_not_enough(self):
        self.assertIsNone(pl.find_place(seen(TREES, 1), [seen(TREES, 2) + (0, 0.5, 0)])[0])

    def test_two_windows_that_disagree_do_not_count(self):
        self.assertIsNone(pl.find_place(seen(TREES, 1), [seen(TREES, 2) + (0, 0.5, 0), seen(TREES, 3) + (0, 0.9, 0)])[0])

    def test_a_path_that_stands_right_is_not_moved(self):
        a = pl.compare(seen(TREES, 1), seen(TREES, 2))
        self.assertEqual(a.why_not, "the path stands right")

    def test_equal_pillars_in_a_row_give_no_place(self):
        for off in (0.2, 0.35, 0.5):
            a = pl.compare(seen(ROW, 1), seen(ROW, 2) + (off, 0, 0))
            self.assertNotEqual(a.why_not, "", off)

    def test_a_slip_beyond_the_search_does_not_count(self):
        self.assertIsNone(pl.find_place(seen(TREES, 1), [seen(TREES, s) + (0, 2.4, 0) for s in (2, 3)])[0])

    def test_other_surroundings_give_no_place(self):
        rng = np.random.default_rng(9)
        other = [tuple(p) for p in rng.uniform(-6, 6, (8, 2))]
        self.assertIsNone(pl.find_place(seen(TREES, 1), [seen(other, s) for s in (2, 3)])[0])

    def test_too_few_points_say_so(self):
        self.assertEqual(pl.compare(seen(TREES, 1), seen(TREES[:1], 2, 20)).why_not, "too few points")


if __name__ == "__main__":
    unittest.main()
