"""Tests of tools/blind_passage.py on synthetic clouds and series; no recorded data required."""
import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import blind_passage as bp

D = bp.Definition()
RNG = np.random.default_rng(7)


def tube(n=40000, radius=1.5, half_length=15.0, axis=np.array([1.0, 0.0, 0.0])):
    """Points on a smooth tube around `axis` through the origin (the sensor), noise 5 mm."""
    s = RNG.uniform(-half_length, half_length, n)
    phi = RNG.uniform(0, 2 * np.pi, n)
    a = axis / np.linalg.norm(axis)
    u = np.cross(a, [0.0, 0.0, 1.0]) if abs(a[2]) < 0.9 else np.cross(a, [0.0, 1.0, 0.0])
    u /= np.linalg.norm(u)
    v = np.cross(a, u)
    p = s[:, None] * a + radius * (np.cos(phi)[:, None] * u + np.sin(phi)[:, None] * v)
    return p + RNG.normal(0, 0.005, p.shape)


def wall_across(n=15000, x=6.0, radius=1.5):
    r = radius * np.sqrt(RNG.uniform(0, 1, n))
    phi = RNG.uniform(0, 2 * np.pi, n)
    return np.column_stack([np.full(n, x), r * np.cos(phi), r * np.sin(phi)]) + RNG.normal(0, 0.005, (n, 3))


def reading(points):
    normals, _ = bp.surface_pieces(points, D)
    return bp.window_reading(normals, D)


def series(ratios, dt=1.0):
    return [{"t_begin": i * dt, "t_end": (i + 1) * dt, "ratio": "" if r is None else r,
             "weak_x": 1.0, "weak_y": 0.0, "weak_z": 0.0} for i, r in enumerate(ratios)]


class Windows(unittest.TestCase):
    def test_straight_tube_is_blind_along_its_axis(self):
        for axis in (np.array([1.0, 0.0, 0.0]), np.array([1.0, 1.0, 0.2])):
            r = reading(tube(axis=axis))
            self.assertIsNotNone(r)
            ratio, _, weak = r
            self.assertLess(ratio, bp.EventRule().ratio_on)
            angle = np.degrees(np.arccos(abs(weak @ axis / np.linalg.norm(axis))))
            self.assertLess(angle, 5.0)

    def test_wall_across_clears(self):
        """A wall across the tube lifts the reading far above the tube's own. The ratio shrinks as more tube comes into
        range (it is relative to the tube's wall area); the smallest eigenvalue, about the pieces facing along, does
        not: the reason for --reading l_min."""
        bare_ratio, bare_w, _ = reading(tube())
        mins = []
        for half_length, n in ((5.0, 13000), (15.0, 40000)):
            ratio, w, _ = reading(np.vstack([tube(n=n, half_length=half_length), wall_across(x=4.5)]))
            self.assertGreater(ratio, 100 * bare_ratio)
            self.assertGreater(ratio, bp.EventRule().ratio_on)
            mins.append(w[0])
        self.assertGreater(min(mins), 100 * bare_w[0])
        self.assertLess(abs(mins[0] - mins[1]) / max(mins), 0.1)

    def test_room_is_not_blind(self):
        n = 8000
        faces = []
        for k in range(3):
            for side in (-3.0, 3.0):
                q = RNG.uniform(-3, 3, (n, 3))
                q[:, k] = side
                faces.append(q)
        ratio, _, _ = reading(np.vstack(faces))
        self.assertGreater(ratio, 0.3)

    def test_too_few_points_has_no_reading(self):
        rows = bp.windows_rows([(np.array([0.1, 0.2, 0.3]), np.array([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]))], D)
        self.assertEqual(len(rows), 1)
        self.assertEqual(rows[0]["ratio"], "")
        self.assertEqual(rows[0]["no_reading"], "too few points")
        self.assertEqual(bp.events_from_windows(rows, bp.EventRule()), [])

    def test_windows_follow_time_and_gaps(self):
        p = tube(20000)
        t = np.r_[RNG.uniform(0, 1, 10000), RNG.uniform(3, 4, 10000)]
        rows = bp.windows_rows([(t, p)], D)
        self.assertEqual([r["window"] for r in rows], [0, 1, 2, 3])
        self.assertEqual(rows[1]["no_reading"], "too few points")

    def test_range_limits(self):
        far = tube() * 20.0  # every point beyond max_range
        normals, voxels = bp.surface_pieces(far, D)
        self.assertEqual(len(normals), 0)
        self.assertEqual(voxels, 0)


class Events(unittest.TestCase):
    rule = bp.EventRule(ratio_on=0.05, ratio_off=0.10, persist=3.0)

    def test_short_dip_gives_no_event(self):
        self.assertEqual(bp.events_from_windows(series([0.3, 0.01, 0.01, 0.3, 0.3]), self.rule), [])

    def test_stretch_start_end_and_times(self):
        ev = bp.events_from_windows(series([0.3, 0.01, 0.01, 0.01, 0.01, 0.3, 0.3, 0.3, 0.3]), self.rule)
        self.assertEqual([e["event"] for e in ev], ["blind_start", "blind_end"])
        self.assertEqual(ev[0]["t"], 1.0)
        self.assertEqual(ev[0]["t_decision"], 4.0)
        self.assertEqual(ev[1]["t"], 5.0)
        self.assertEqual(ev[1]["t_decision"], 8.0)
        self.assertEqual(ev[1]["duration"], 4.0)

    def test_flicker_inside_a_stretch_continues(self):
        ev = bp.events_from_windows(series([0.01] * 4 + [0.07, 0.01, 0.07, 0.12, 0.01] + [0.3] * 3), self.rule)
        self.assertEqual([e["event"] for e in ev], ["blind_start", "blind_end"])
        self.assertEqual(ev[1]["t"], 9.0)

    def test_unread_windows_neither_start_nor_interrupt(self):
        ev = bp.events_from_windows(series([0.01, None, 0.01, None, 0.01, 0.3]), self.rule)
        self.assertEqual(ev[0]["event"], "blind_start")
        self.assertEqual(ev[0]["t"], 0.0)
        self.assertEqual(ev[0]["t_decision"], 5.0)
        self.assertEqual(bp.events_from_windows(series([None] * 6), self.rule), [])

    def test_open_stretch_closed_at_recording_end(self):
        ev = bp.events_from_windows(series([0.01] * 5), self.rule)
        self.assertEqual(ev[-1]["note"], "recording end")

    def test_events_on_the_along_count(self):
        rows = series([None] * 6)
        for r, v in zip(rows, [500.0, 3.0, 2.0, 4.0, 500.0, 600.0]):
            r["ratio"], r["l_min"] = 0.5, v  # the ratio says clear, the along count says blind
        rule = bp.EventRule(ratio_on=50.0, ratio_off=200.0, persist=2.0, reading="l_min")
        ev = bp.events_from_windows(rows, rule)
        self.assertEqual([e["event"] for e in ev], ["blind_start", "blind_end"])
        self.assertEqual((ev[0]["t"], ev[1]["t"]), (1.0, 4.0))
        with self.assertRaises(ValueError):
            bp.events_from_windows(rows, bp.EventRule(reading="pieces"))

    def test_limit_ends_the_warning_and_mutes_until_the_reading_is_back(self):
        rule = bp.EventRule(ratio_on=0.05, ratio_off=0.10, persist=3.0, limit=5.0)
        # blind from 0 s, shown at 3 s, so the limit ends it at 8 s; still blind until 12 s: nothing new starts
        ev = bp.events_from_windows(series([0.01] * 12 + [0.3] * 4 + [0.01] * 4 + [0.3] * 3), rule)
        self.assertEqual([(e["event"], e["note"]) for e in ev],
                         [("blind_start", ""), ("blind_end", "limit"), ("blind_start", ""), ("blind_end", "")])
        self.assertEqual((ev[0]["t"], ev[0]["t_decision"]), (0.0, 3.0))
        self.assertEqual((ev[1]["t"], ev[1]["t_decision"], ev[1]["duration"]), (8.0, 8.0, 8.0))
        # the reading is back from 12 s for 3 s: armed again at 15 s; blind again from 16 s
        self.assertEqual((ev[2]["t"], ev[2]["t_decision"]), (16.0, 19.0))
        self.assertEqual(ev[3]["t"], 20.0)

    def test_limit_muted_to_the_recording_end_and_untouched_short_stretches(self):
        rule = bp.EventRule(ratio_on=0.05, ratio_off=0.10, persist=3.0, limit=5.0)
        ev = bp.events_from_windows(series([0.01] * 30), rule)
        self.assertEqual([(e["event"], e["note"]) for e in ev], [("blind_start", ""), ("blind_end", "limit")])
        # a recovery shorter than the persistence does not arm the rule again
        ev = bp.events_from_windows(series([0.01] * 10 + [0.3] * 2 + [0.01] * 10), rule)
        self.assertEqual(len(ev), 2)
        short = series([0.3, 0.01, 0.01, 0.01, 0.01, 0.3, 0.3, 0.3, 0.3])
        self.assertEqual(bp.events_from_windows(short, rule), bp.events_from_windows(short, self.rule))
        with self.assertRaises(ValueError):
            bp.events_from_windows(short, bp.EventRule(limit=-1.0))

    def test_thresholds_must_be_ordered(self):
        with self.assertRaises(ValueError):
            bp.events_from_windows(series([0.01]), bp.EventRule(ratio_on=0.1, ratio_off=0.1))


class Compare(unittest.TestCase):
    def capture(self, t0, t1):
        n = 50
        return SimpleNamespace(node_t=np.linspace(t0, t1, n), node_pose=np.tile(np.eye(4), (n, 1, 1)), readings=None)

    def test_mismatched_times_are_refused(self):
        rows = series([0.3] * 100)
        with self.assertRaises(ValueError):
            bp.compare(rows, [], self.capture(0.4, 250.0), [(10.0, 20.0)])

    def test_coverage_and_false_alarm(self):
        rows = series([0.3] * 100)
        events = [{"event": "blind_start", "t": 12.0}, {"event": "blind_end", "t": 22.0},
                  {"event": "blind_start", "t": 50.0}, {"event": "blind_end", "t": 53.0}]
        res = bp.compare(rows, events, self.capture(0.4, 99.5), [(10.0, 20.0)])
        self.assertAlmostEqual(res["dmapper"][0]["covered"], 0.8)
        self.assertAlmostEqual(res["dmapper"][0]["start_delay"], 2.0)
        self.assertAlmostEqual(res["false_blind_s"], 5.0)
        self.assertEqual(res["false_stretches"], 1)


if __name__ == "__main__":
    unittest.main()
