"""Known answers of tools/along_check.py (revisit-joint-fit D26, task 2.32) on made-up scenes; no recorded data."""
import sys
import unittest
from unittest import mock
from dataclasses import replace
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import along_check as ac  # noqa: E402

AXIS = np.array([1.0, 0.0, 0.0])
RULE = replace(ac.Rule(), nuisance_step_m=0.1)   # the profile a little coarser, to keep the tests short


def rect(p0, u, v, density, rng):
    p0, u, v = (np.asarray(x, float) for x in (p0, u, v))
    n = max(int(density * np.linalg.norm(np.cross(u, v))), 1)
    r = rng.random((n, 2))
    return p0 + r[:, :1] * u + r[:, 1:] * v


def corridor(rng, x0=-20.0, x1=50.0, density=600, features=True, period=None):
    """A passage along x, 1.6 m wide and 2.4 m high, of rectangles; with features: a step of 0.4 m at x = 12, a niche
    in the left wall at 5.3-6.0 m, a block on the right at 26-26.4 m, an oblique slab in the ceiling at 19-20.5 m.
    period: identical ribs on both walls every `period` metres instead."""
    L = x1 - x0
    parts = [rect([x0, 0.8, 0], [L, 0, 0], [0, 0, 2.4], density, rng),
             rect([x0, -0.8, 0], [L, 0, 0], [0, 0, 2.4], density, rng)]
    if features:
        parts += [rect([x0, -0.8, 0.0], [12 - x0, 0, 0], [0, 1.6, 0], density, rng),
                  rect([12, -0.8, 0.4], [x1 - 12, 0, 0], [0, 1.6, 0], density, rng),
                  rect([12, -0.8, 0.0], [0, 1.6, 0], [0, 0, 0.4], density, rng),
                  rect([x0, -0.8, 2.4], [L, 0, 0], [0, 1.6, 0], density, rng),
                  rect([5.3, 0.55, 0.5], [0, 0.25, 0], [0, 0, 1.0], density, rng),
                  rect([6.0, 0.55, 0.5], [0, 0.25, 0], [0, 0, 1.0], density, rng),
                  rect([5.3, 0.55, 0.5], [0.7, 0, 0], [0, 0, 1.0], density, rng),
                  rect([26.0, -0.8, 0.0], [0, 0.3, 0], [0, 0, 0.8], density, rng),
                  rect([26.4, -0.8, 0.0], [0, 0.3, 0], [0, 0, 0.8], density, rng),
                  rect([26.0, -0.5, 0.0], [0.4, 0, 0], [0, 0, 0.8], density, rng),
                  rect([19.0, -0.8, 2.4], [1.5, 0, -0.4], [0, 1.6, 0], density, rng)]
    else:
        parts += [rect([x0, -0.8, 0.0], [L, 0, 0], [0, 1.6, 0], density, rng),
                  rect([x0, -0.8, 2.4], [L, 0, 0], [0, 1.6, 0], density, rng)]
    if period:
        for x in np.arange(np.ceil((x0 - 0.3) / period) * period + 0.3, x1, period):
            for y, s in ((0.8, -1), (-0.8, 1)):
                parts += [rect([x, y, 0], [0, s * 0.25, 0], [0, 0, 2.4], density, rng),
                          rect([x + 0.15, y, 0], [0, s * 0.25, 0], [0, 0, 2.4], density, rng)]
    return np.concatenate(parts)


def views(xs, ts, per_view, rng, reach=12.0, noise=0.01, **kw):
    """Each sensor place samples the scene on its own (no return shared with another view): about per_view returns
    within `reach` along x. -> (points, times, sensors)"""
    P, T, S = [], [], []
    for x, t in zip(xs, ts):
        p = corridor(rng, x0=x - reach, x1=x + reach, density=per_view / (2 * reach * 8.0), **kw)
        p = p[np.abs(p[:, 0] - x) < reach]
        P.append(p + rng.normal(0.0, noise, p.shape))
        T.append(np.full(len(p), t))
        S.append(np.tile([x, 0.0, 1.2], (len(p), 1)))
    return np.concatenate(P), np.concatenate(T), np.concatenate(S)


def scene(seed=1, planted=0.0, **kw):
    """Two reference visits (out over 0-10 s, back over 40-50 s) and a query at 25-27 s at x = 15, planted along x."""
    rng = np.random.default_rng(seed)
    r1 = views(np.linspace(0, 35, 21), np.linspace(0, 10, 21), 6000, rng, **kw)
    r2 = views(np.linspace(35, 0, 21), np.linspace(40, 50, 21), 6000, rng, **kw)
    q = views(np.linspace(14.5, 15.5, 6), np.linspace(25, 26.9, 6), 8000, rng, **kw)
    Pq = q[0] + [planted, 0.0, 0.0]
    return Pq, q[1], np.concatenate([r1[0], r2[0]]), np.concatenate([r1[1], r2[1]]), np.array([15.0 + planted, 0, 1.2])


def run(Pq, tq, Pr, tr, center, rule=RULE):
    return ac.measure_block(Pq, tq, Pr, tr, AXIS, center, rule)


class KnownAnswers(unittest.TestCase):
    def test_planted_shifts_are_found_with_their_interval(self):
        # the query draws every feature it saw where it was put, also 3.4 m from the true place: nothing is cut away
        for d in (0.0, 0.5, 1.6, 3.4):
            r = run(*scene(planted=d))
            self.assertEqual(r["status"], "resolved", (d, r["status"], r["candidates"]))
            self.assertAlmostEqual(r["correction"], -d, delta=0.06)
            self.assertLessEqual(r["interval"][0], -d + 1e-9)
            self.assertGreaterEqual(r["interval"][1], -d - 1e-9)
            self.assertEqual(r["n_query"], RULE.query_points)   # all of it, thinned evenly, none cut by place

    def test_a_tilt_is_not_turned_into_a_shift(self):
        Pq, tq, Pr, tr, c = scene(planted=1.0)
        R = ac.rot(1, 0.8)  # 0.8 degrees about the horizontal across the axis, at the sensor
        Pq = (Pq - c) @ R.T + c
        r = run(Pq, tq, Pr, tr, c)
        self.assertEqual(r["status"], "resolved")
        self.assertAlmostEqual(r["correction"], -1.0, delta=0.08)

    def test_a_repeating_passage_gives_several_candidates(self):
        r = run(*scene(planted=1.28, features=False, period=1.6))
        self.assertEqual(r["status"], "several candidates", r["candidates"])
        self.assertIsNone(r["correction"])
        self.assertGreaterEqual(len(r["candidates"]), 2)

    def test_a_featureless_passage_gives_no_feature(self):
        r = run(*scene(planted=0.7, features=False))
        self.assertEqual(r["status"], "no feature")
        self.assertIsNone(r["correction"])

    def test_an_empty_query_gives_no_overlap(self):
        Pq, tq, Pr, tr, c = scene()
        r = run(Pq[:0], tq[:0], Pr, tr, c)
        self.assertEqual(r["status"], "no overlap")
        self.assertIsNone(r["correction"])

    def test_a_shift_at_the_end_of_the_search(self):
        Pq, tq, Pr, tr, c = scene(planted=4.0)
        r = run(Pq, tq, Pr, tr, c, replace(RULE, search_m=4.0))
        self.assertEqual(r["status"], "search edge reached", (r["status"], r["candidates"]))
        self.assertIsNone(r["correction"])
        r = run(Pq, tq, Pr, tr, c, replace(RULE, search_m=6.0))
        self.assertEqual(r["status"], "resolved")
        self.assertAlmostEqual(r["correction"], -4.0, delta=0.06)

    def test_a_shift_that_changes_within_the_block(self):
        Pq, tq, Pr, tr, c = scene()
        Pq = Pq.copy()
        Pq[tq >= 26.0] += [1.5, 0.0, 0.0]
        r = run(Pq, tq, Pr, tr, c)
        self.assertEqual(r["status"], "motion changes within the block", (r["status"], r["halves"]))
        self.assertIsNone(r["correction"])

    def test_an_error_shared_by_part_of_the_reference_is_not_read_as_zero(self):
        Pq, tq, Pr, tr, c = scene(planted=2.0)
        Pr = Pr.copy()
        Pr[tr < 20] += [2.0, 0.0, 0.0]       # the first visit carries the query's error
        r = run(Pq, tq, Pr, tr, c)
        self.assertNotEqual(r["status"], "resolved", r)
        self.assertIsNone(r["correction"])

    def test_an_answer_that_depends_on_the_grid_is_not_resolved(self):
        # the variant with the grid moved by half a cell answers otherwise (68 s of recording 9's fit: -3.86 m, the
        # variant +3.14 m): the block is not resolved, and both answers are candidates
        core = ac.measure_core

        def other_on_the_moved_grid(Q, R, center, rule=ac.Rule(), phase=0.0, grids=None, own=None):
            r = core(Q, R, center, rule, phase, grids, own)
            if phase and r["status"] == "resolved":
                r["correction"] += 1.0
            return r

        Pq, tq, Pr, tr, c = scene(planted=0.5)
        with mock.patch.object(ac, "measure_core", other_on_the_moved_grid):
            r = run(Pq, tq, Pr, tr, c)
        self.assertEqual(r["status"], "several candidates")
        self.assertIsNone(r["correction"])
        self.assertEqual(sorted(round(s, 1) for s, _ in r["candidates"]), [-0.5, 0.5])

    def test_the_same_answer_whatever_the_order_density_and_grid(self):
        Pq, tq, Pr, tr, c = scene(planted=1.6)
        base = run(Pq, tq, Pr, tr, c)["correction"]
        swapped = run(Pq, tq, Pr, np.where(tr < 20, tr + 40, tr - 40), c)["correction"]
        half = run(Pq[::2], tq[::2], Pr[::2], tr[::2], c)["correction"]
        moved = run(Pq + [0.03, 0.02, 0.01], tq, Pr + [0.03, 0.02, 0.01], tr, c + [0.03, 0.02, 0.01])["correction"]
        for v in (swapped, half, moved):
            self.assertIsNotNone(v)
            self.assertAlmostEqual(v, base, delta=0.04)


class BlockAxis(unittest.TestCase):
    """R16: the block's axis is the weak axis of its weak windows only (present, not at rest, information ratio below the
    stations' weak_ratio), signs aligned; a block without a weak window is not measured"""

    @staticmethod
    def track(ratio, weak, rest=None, present=None):
        n = len(ratio)
        rd = dict(ratio=np.asarray(ratio, float), weak=np.asarray(weak, float),
                  rest=np.zeros(n, bool) if rest is None else np.asarray(rest, bool),
                  present=np.ones(n, bool) if present is None else np.asarray(present, bool))
        cap = type("Cap", (), {"readings": rd})()
        # windows of 1 s, 10 nodes each
        return type("Track", (), {"cap": cap, "t": np.arange(0.0, n + 0.05, 0.1), "first": np.arange(0, 10 * n + 1, 10)})()

    def test_a_well_held_window_does_not_turn_the_axis(self):
        tr = self.track([0.01, 0.9], [[1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
        np.testing.assert_allclose(ac.block_axis(tr, 0.0, 2.0, np.array([1.0, 0.0, 0.0])), [1.0, 0.0, 0.0], atol=1e-12)

    def test_resting_and_missing_windows_are_left_out_and_signs_are_aligned(self):
        tr = self.track([0.01, 0.02, 0.01, 0.01], [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [-1.0, 0.0, 0.0]],
                        rest=[False, True, False, False], present=[True, True, False, True])
        np.testing.assert_allclose(ac.block_axis(tr, 0.0, 4.0, np.array([-1.0, 0.0, 0.0])), [-1.0, 0.0, 0.0], atol=1e-12)

    def test_a_block_without_a_weak_window_is_not_measured(self):
        tr = self.track([0.9, float("nan")], [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0]])
        self.assertIsNone(ac.block_axis(tr, 0.0, 2.0, np.array([1.0, 0.0, 0.0])))


if __name__ == "__main__":
    unittest.main()
