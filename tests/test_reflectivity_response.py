"""Tests of tools/reflectivity_response.py (change reflectivity-fitted-response, task 1.1) on made-up surfaces with a
planted response: no files, no recorded data."""
import math
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import reflectivity_response as rr  # noqa: E402

SAT = 5000
NEAR, FAR = 0.4, 8.0          # the ranges the made-up surfaces are seen from
STEP_M, STEP = 1.5, 0.22      # the planted step: values below 1.5 m are multiplied by 0.22


def step_law(r):
    return np.where(r < STEP_M, STEP, 1.0)


def flat_law(r):
    return np.ones_like(r)


def angle_law(a):
    return np.cos(np.radians(a)) ** 0.6


def even_ranges(rng, n, lo=NEAR, hi=FAR):
    """ranges that fill every bin between lo and hi alike"""
    bins = np.flatnonzero((rr.RANGE_EDGES[:-1] >= lo) & (rr.RANGE_EDGES[1:] <= hi))
    b = rng.choice(bins, n)
    return rr.RANGE_EDGES[b] + rng.random(n) * (rr.RANGE_EDGES[b + 1] - rr.RANGE_EDGES[b])


class Surfaces:
    """`pieces` bits of surface, each in a 5 cm voxel of its own, each seen `views` times; raw = round(level x
    range law x angle law x noise)"""

    def __init__(self, pieces, views=12, range_law=step_law, angle_law=angle_law, levels=(40.0, 200.0), ranges=None,
                 noise=0.15, seed=1, first=0, chunk=0):
        rng = np.random.default_rng(seed)
        n = pieces * views
        self.piece = np.repeat(np.arange(pieces), views)
        self.level = np.exp(rng.uniform(math.log(levels[0]), math.log(levels[1]), pieces))
        self.range_m = even_ranges(rng, n) if ranges is None else ranges(rng, self.piece, self.level)
        self.incidence_deg = rng.uniform(0.0, 80.0, n)
        value = self.level[self.piece] * range_law(self.range_m) * angle_law(self.incidence_deg) * np.exp(noise * rng.standard_normal(n))
        self.raw = np.rint(value).astype(np.uint16)
        cell = first + self.piece
        centre = np.column_stack([cell % 1000, cell // 1000, np.zeros(n)]) * rr.PIECE_M + rr.PIECE_M / 2.0
        self.xyz = centre + rng.uniform(-0.01, 0.01, (n, 3))
        self.chunk = chunk

    def add_to(self, samples, order=None):
        o = np.arange(len(self.raw)) if order is None else order
        samples.add(self.chunk, self.xyz[o], self.raw[o], self.range_m[o], self.incidence_deg[o])


def measure(*surfaces, **kw):
    s = rr.Samples(sum(len(x.raw) for x in surfaces), SAT)
    for x in surfaces:
        x.add_to(s)
    return rr.fit(s, **kw)


def worst_range_error(r, law):
    """the largest relative error of a measured range factor against the planted law (1 within 2-2.5 m)"""
    centres = (rr.RANGE_EDGES[:-1] + rr.RANGE_EDGES[1:]) / 2.0
    k = np.flatnonzero(r.range_measured)
    return float(np.max(np.abs(np.exp(r.f[k]) / law(centres[k]) - 1.0)))


def worst_angle_error(r, law):
    centres = (rr.ANGLE_EDGES[:-1] + rr.ANGLE_EDGES[1:]) / 2.0
    k = np.flatnonzero(r.angle_measured)
    return float(np.max(np.abs(np.exp(r.g[k]) / (law(centres[k]) / law(centres[0])) - 1.0)))


def both_sides(r, s):
    """per piece the corrected values' mean far of the step over that near of it; the median over the pieces"""
    v = s.raw / np.exp(r.log_factor(s.range_m, s.incidence_deg))
    near, far = s.range_m < STEP_M - rr.RANGE_FINE_BIN_M, s.range_m > STEP_M + rr.RANGE_FINE_BIN_M
    pieces = int(s.piece.max()) + 1
    n_near, n_far = np.bincount(s.piece[near], minlength=pieces), np.bincount(s.piece[far], minlength=pieces)
    ok = (n_near >= 2) & (n_far >= 2)
    ratio = (np.bincount(s.piece[far], v[far], pieces)[ok] / n_far[ok]) / (np.bincount(s.piece[near], v[near], pieces)[ok] / n_near[ok])
    return float(np.median(ratio))


class PlantedResponse(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.scene = Surfaces(50_000)
        cls.response = measure(cls.scene)

    def test_planted_step_found_on_both_sides(self):
        r = self.response
        centres = (rr.RANGE_EDGES[:-1] + rr.RANGE_EDGES[1:]) / 2.0
        self.assertGreater(np.count_nonzero(r.range_measured & (centres < STEP_M)), 40)
        self.assertGreater(np.count_nonzero(r.range_measured & (centres > STEP_M)), 60)
        self.assertLess(worst_range_error(r, step_law), 0.05)
        self.assertLess(worst_angle_error(r, angle_law), 0.05)
        self.assertLess(abs(both_sides(r, self.scene) - 1.0), 0.05)
        self.assertFalse(r.use_cosine)
        self.assertEqual(r.range_reference, "2-2.5 m")
        self.assertEqual(r.angle_reference, "0-2.5 deg")
        self.assertLess(r.scatter_corrected, r.scatter_recorded)
        self.assertLess(r.last_round_moved, 0.01)

    def test_planted_fault_without_the_range_part_the_step_is_missed(self):
        r = measure(self.scene, range_part=False)
        self.assertFalse(np.any(r.range_measured))
        self.assertTrue(np.all(r.f == 0.0))
        self.assertGreater(abs(both_sides(r, self.scene) - 1.0), 0.5)
        self.assertTrue(r.use_cosine)

    def test_material_is_not_taken_for_range(self):
        def ranges(rng, piece, level):
            """the dark material mostly from near, the bright one mostly from far"""
            dark = (level < 80.0)[piece]
            near = rng.random(len(piece)) < np.where(dark, 0.85, 0.15)
            return np.where(near, even_ranges(rng, len(piece), NEAR, STEP_M), even_ranges(rng, len(piece), STEP_M, FAR))
        s = Surfaces(60_000, range_law=step_law, ranges=ranges, seed=2)
        s.level[:] = np.where(s.level < 89.4, 40.0, 160.0)     # two materials, a factor of 4 apart
        rng = np.random.default_rng(3)
        s.range_m = ranges(rng, s.piece, s.level)
        value = s.level[s.piece] * step_law(s.range_m) * angle_law(s.incidence_deg) * np.exp(0.15 * rng.standard_normal(len(s.piece)))
        s.raw = np.rint(value).astype(np.uint16)
        r = measure(s)
        self.assertLess(worst_range_error(r, step_law), 0.05)
        self.assertLess(worst_angle_error(r, angle_law), 0.05)
        v = s.raw / np.exp(r.log_factor(s.range_m, s.incidence_deg))
        dark = (s.level == 40.0)[s.piece]
        self.assertLess(abs(np.median(v[~dark]) / np.median(v[dark]) / 4.0 - 1.0), 0.05)
        # the trend of all points against range would have taken the materials for range
        self.assertGreater(np.median(s.raw[s.range_m > STEP_M]) / np.median(s.raw[s.range_m < STEP_M]) * STEP, 1.5)

    def test_range_and_angle_going_together_are_still_told_apart(self):
        """a floor seen from two constant heights: range = height / cos(angle). The angle's law (the cosine here) must
        come out as the angle's, not shared with the range bins (a value per angle bin gave 0.57 for 0.47 at 62 deg)"""
        s = Surfaces(60_000, range_law=flat_law, angle_law=lambda a: np.cos(np.radians(a)), seed=12)
        rng = np.random.default_rng(13)
        s.range_m = rng.choice([1.5, 1.7], len(s.piece)) / np.cos(np.radians(s.incidence_deg))
        value = s.level[s.piece] * np.cos(np.radians(s.incidence_deg)) * np.exp(0.15 * rng.standard_normal(len(s.piece)))
        s.raw = np.rint(value).astype(np.uint16)
        r = measure(s)
        self.assertGreater(np.count_nonzero(r.angle_measured), 24)
        self.assertLess(worst_angle_error(r, lambda a: np.cos(np.radians(a))), 0.03)
        self.assertGreater(np.count_nonzero(r.range_measured), 20)
        self.assertLess(np.max(np.abs(np.exp(r.f[r.range_measured]) - 1.0)), 0.03)

    def test_nothing_to_correct(self):
        r = measure(Surfaces(50_000, range_law=flat_law, angle_law=lambda a: np.ones_like(a), seed=4))
        self.assertGreater(np.count_nonzero(r.range_measured), 100)
        self.assertEqual(np.count_nonzero(r.angle_measured), rr.NA)
        self.assertLess(np.max(np.abs(np.exp(r.f[r.range_measured]) - 1.0)), 0.03)
        self.assertLess(np.max(np.abs(np.exp(r.g) - 1.0)), 0.03)

    def test_a_bin_no_surface_connects_is_not_measured(self):
        far_only = Surfaces(20_000, range_law=lambda r: np.full_like(r, 0.5), seed=5, first=100_000,
                            ranges=lambda rng, piece, level: even_ranges(rng, len(piece), 11.0, 13.5))
        near = Surfaces(50_000, range_law=flat_law, ranges=lambda rng, piece, level: even_ranges(rng, len(piece), NEAR, 6.0), seed=6)
        r = measure(near, far_only)
        k = int(rr.bins_of([12.0], rr.RANGE_EDGES)[0])
        self.assertGreater(r.range_fit_points[k], rr.MIN_BIN_POINTS)       # points enough, but no surface seen from nearer too
        self.assertFalse(r.range_measured[k])
        self.assertTrue(math.isnan(r.f_se[k]))
        last = int(np.flatnonzero(r.range_measured)[-1])
        self.assertLess(rr.RANGE_EDGES[last + 1], 6.01)
        self.assertEqual(r.f[k], r.f[last])                               # the nearest measured bin's, not the planted 0.5
        self.assertLess(abs(math.exp(r.f[k]) - 1.0), 0.05)
        row = [x for x in r.csv_lines() if x.startswith(f"range_m,{rr.RANGE_EDGES[k]:.6g},")][0]
        self.assertIn(",nearest,fitted", row)
        empty = int(rr.bins_of([30.0], rr.RANGE_EDGES)[0])                   # and a bin without any point
        self.assertEqual(r.range_points[empty], 0)
        self.assertEqual(r.f[empty], r.f[last])

    def test_too_little_overlap_falls_back_to_the_cosine(self):
        def one_range_each(rng, piece, level):
            """every surface seen from one range bin only"""
            b = rng.choice(np.flatnonzero((rr.RANGE_EDGES[:-1] >= NEAR) & (rr.RANGE_EDGES[1:] <= FAR)), int(piece.max()) + 1)[piece]
            return rr.RANGE_EDGES[b] + rng.random(len(piece)) * (rr.RANGE_EDGES[b + 1] - rr.RANGE_EDGES[b])
        r = measure(Surfaces(50_000, ranges=one_range_each, seed=7))
        self.assertLessEqual(np.count_nonzero(r.range_measured), 1)        # the anchor alone
        self.assertLess(r.measured_share, 0.05)
        self.assertTrue(r.use_cosine)
        self.assertIn("too few surfaces were seen from two ranges", r.reason)
        self.assertTrue(any("NOT USED" in line for line in r.summary()))
        self.assertTrue(all(line.endswith(",cosine") for line in r.csv_lines()[1:]))

    def test_no_points_at_all(self):
        r = rr.fit(rr.Samples(0, SAT))
        self.assertTrue(r.use_cosine)
        self.assertEqual(r.fit_points, 0)
        self.assertTrue(np.all(r.log_factor(np.array([1.0, 5.0]), np.array([10.0, math.nan])) == 0.0))


class Drawing(unittest.TestCase):
    def test_the_cap_draws_whole_pieces_the_same_ones_in_any_order(self):
        s = Surfaces(40_000, seed=8)
        n = len(s.raw)

        def fitted(order_blocks):
            samples = rr.Samples(n, SAT, cap=n // 4)
            for o in order_blocks:
                s.add_to(samples, o)
            return rr.fit(samples)
        whole = fitted([np.arange(n)])
        perm = np.random.default_rng(9).permutation(n)
        mixed = fitted([perm[: n // 3], perm[n // 3:]])
        self.assertAlmostEqual(whole.share, 0.25)
        self.assertEqual(whole.fit_points, mixed.fit_points)
        self.assertEqual(whole.pieces, mixed.pieces)
        self.assertEqual(whole.fit_points, whole.pieces * 12)             # whole pieces: all 12 views of each one drawn
        self.assertLess(abs(whole.pieces / 40_000 - 0.25), 0.02)
        self.assertTrue(np.array_equal(whole.range_measured, mixed.range_measured))
        self.assertLess(np.max(np.abs(whole.f - mixed.f)), 1e-9)
        self.assertEqual(whole.points, n)

    def test_another_chunk_is_another_piece(self):
        keys = rr.piece_keys(np.zeros((1000, 3)) + np.arange(1000)[:, None] * rr.PIECE_M)
        a, b = rr.drawn(0, keys, 0.5), rr.drawn(1, keys, 0.5)
        self.assertGreater(np.count_nonzero(a != b), 300)
        self.assertTrue(np.array_equal(a, rr.drawn(np.zeros(1000, np.int32), keys, 0.5)))

    def test_points_not_used(self):
        s = rr.Samples(8, 150)
        xyz = np.zeros((8, 3)) + 0.01
        raw = np.array([10, 10, 10, 10, 10, 10, 0, 150])
        s.add(0, xyz, raw, np.array([1.0, 1.0, 0.2, 70.0, 1.0, 1.0, 1.0, 1.0]),
              np.array([10.0, math.nan, 10.0, 10.0, 85.0, 10.0, 10.0, 10.0]))
        self.assertEqual(sum(len(p[0]) for p in s.parts), 2)   # no angle, too near, too far, too grazing, 0 and saturated left out
        self.assertEqual(s.points, 8)
        self.assertEqual(int(s.range_points.sum()), 6)         # of all points: the ranges inside 0.3-60 m


class Lookup(unittest.TestCase):
    def response(self):
        r = rr.Response()
        centres = (rr.RANGE_EDGES[:-1] + rr.RANGE_EDGES[1:]) / 2.0
        r.f = -0.3 * np.log(centres / 2.25)
        r.g = np.log(angle_law((rr.ANGLE_EDGES[:-1] + rr.ANGLE_EDGES[1:]) / 2.0))
        return r

    def test_no_jump_at_a_bin_edge_and_held_beyond_the_ends(self):
        r = self.response()
        e = rr.RANGE_EDGES[1:-1]
        nan = np.full(len(e), math.nan)
        self.assertLess(np.max(np.abs(r.log_factor(e - 1e-9, nan) - r.log_factor(e + 1e-9, nan))), 1e-6)
        nan = np.array([math.nan])
        self.assertEqual(r.log_factor(np.array([0.05]), nan)[0], r.f[0])
        self.assertEqual(r.log_factor(np.array([200.0]), nan)[0], r.f[-1])
        at = lambda deg: r.log_factor(np.array([2.25]), np.array([deg]))[0] - r.log_factor(np.array([2.25]), nan)[0]
        self.assertAlmostEqual(at(78.75), r.g[-1])                          # a centre: its value
        self.assertAlmostEqual(at(40.0), (r.g[15] + r.g[16]) / 2.0)         # between two centres: the line
        self.assertAlmostEqual(at(80.0), r.g[-1] + 0.5 * (r.g[-1] - r.g[-2]))   # the line goes on to 80 deg
        self.assertEqual(at(89.0), at(80.0))                                # and is held beyond
        self.assertAlmostEqual(at(0.0), r.g[0] - 0.5 * (r.g[1] - r.g[0]))

    def test_written_values(self):
        r = rr.Response()
        r.f[:] = math.log(0.25)
        got = r.corrected(np.array([3, 4, 150, 151, 60000]), np.full(5, 0.8), np.full(5, math.nan), 151)
        self.assertEqual(got.tolist(), [12, 16, 600, 151, 60000])          # saturated: as recorded; 60000 is above 151 too
        r.f[:] = math.log(0.001)
        self.assertEqual(r.corrected(np.array([100]), np.array([1.0]), np.array([math.nan]), 151).tolist(), [65535])
        r.f[:] = math.log(8.0)
        self.assertEqual(r.corrected(np.array([4, 12]), np.full(2, 1.0), np.full(2, math.nan), 151).tolist(), [1, 2])  # 0.5 and 1.5 up


if __name__ == "__main__":
    unittest.main()
