"""Tests of tools/gait.py on made-up IMU signals; no recorded data or mapper runs required."""
import sys
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import gait

FS = 500.0


def imu(duration_s, vertical, gyro_deg_s=1.0, seed=1, noise_g=0.008):
    """A sensor held level (gravity along body z): vertical(t) [g] added to 1 g on z, white noise on all axes, a
    constant turn rate about z."""
    rng = np.random.default_rng(seed)
    t = np.arange(0.0, duration_s, 1.0 / FS)
    acc = rng.normal(0.0, noise_g, (len(t), 3))
    acc[:, 2] += 1.0 + vertical(t)
    gyro = np.zeros((len(t), 3))
    gyro[:, 2] = np.radians(gyro_deg_s)
    return dict(t=t, unix_ns=1.7e18 + t * 1e9, gyro=gyro, acc=acc)


def states(rows, t0=None, t1=None):
    return [r["state"] for r in rows if (t0 is None or r["t"] >= t0) and (t1 is None or r["t"] <= t1)]


class Detection(unittest.TestCase):
    def test_walk_at_two_hertz(self):
        rows = gait.detect(imu(20, lambda t: 0.08 * np.sin(2 * np.pi * 2.0 * t)))
        self.assertTrue(all(s == "walking" for s in states(rows)))
        rates = [r["rate"] for r in rows]
        self.assertLess(max(abs(np.array(rates) - 2.0)), 0.1)

    def test_standing_while_turning(self):
        # the sensor turned at 30 deg/s on the arm, the body still: small vertical motion, no step peak
        rows = gait.detect(imu(20, lambda t: 0.01 * np.sin(2 * np.pi * 0.3 * t), gyro_deg_s=30.0))
        self.assertTrue(all(s == "standing" for s in states(rows)))

    def test_travel_without_steps_is_not_standing(self):
        # irregular accelerations of walking size and no step rate (a crawl, a scramble)
        rng = np.random.default_rng(7)
        knots = rng.normal(0.0, 0.08, 200)
        rows = gait.detect(imu(20, lambda t: np.interp(t, np.linspace(0, 20, 200), knots), seed=3))
        s = states(rows)
        self.assertNotIn("standing", s)
        self.assertLess(s.count("walking"), len(s) // 4)

    def test_a_stride_peak_alone_is_not_walking(self):
        # a peak at 1.0 Hz (one foot) and nothing at the step rate: the band starts at 1.2 Hz
        rows = gait.detect(imu(20, lambda t: 0.08 * np.sin(2 * np.pi * 1.0 * t)))
        self.assertNotIn("walking", states(rows))

    def test_a_change_of_state(self):
        walk_then_stand = lambda t: np.where(t < 15, 0.08 * np.sin(2 * np.pi * 1.6 * t), 0.0)
        rows = gait.detect(imu(30, walk_then_stand))
        self.assertTrue(all(s == "walking" for s in states(rows, 3, 12)))
        self.assertTrue(all(s == "standing" for s in states(rows, 18, 27)))
        self.assertTrue(all(s != "walking" for s in states(rows, 17, 30)))

    def test_rest(self):
        rows = gait.detect(imu(10, lambda t: 0.0 * t))
        self.assertTrue(all(s == "standing" for s in states(rows)))


class StepModel(unittest.TestCase):
    def test_fit_recovers_constants(self):
        rng = np.random.default_rng(2)
        rate = rng.uniform(1.3, 2.2, 400)
        speed = rate * (0.65 + 0.2 * (rate - gait.RATE_REF)) * (1 + rng.normal(0, 0.05, 400))
        L0, slope, rel = gait.fit_step_model([(r, s, 0.0) for r, s in zip(rate, speed)])
        self.assertAlmostEqual(L0, 0.65, delta=0.01)
        self.assertAlmostEqual(slope, 0.2, delta=0.05)
        self.assertAlmostEqual(float(np.sqrt(np.mean(rel ** 2))), 0.05, delta=0.01)

    def test_stretches_merge_equal_states(self):
        rows = [dict(t=i * 0.36, state=s, rate=1.5) for i, s in enumerate(["walking", "walking", "standing", "walking"])]
        st = gait.stretches(rows)
        self.assertEqual([s["state"] for s in st], ["walking", "standing", "walking"])
        self.assertAlmostEqual(st[0]["end"], 0.36)


if __name__ == "__main__":
    unittest.main()
