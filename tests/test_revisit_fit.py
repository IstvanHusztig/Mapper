"""Tests of tools/revisit_fit.py on made-up passages; no recorded data or mapper runs required."""
import sys
import unittest
from dataclasses import replace
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import revisit_fit as rf

RULE = replace(rf.Rule(), voxel_m=0.2)  # the made-up scenes are thinner than a recording: 0.2 m voxels
QUIET = lambda *a: None


def passage(rng, visits, width=1.2, height=2.0, step_x=None, step_h=0.3, bumps=0.0, pilasters=False, layer=None,
            rate=100.0, per_node=400, reach=2.0, noise=0.004):
    """A made-up passage along x and a sensor walked through it. visits: [(t0, t1, x0, x1)], straight walks 1.2 m above
    z = 0 on the passage's middle line. Surfaces: ground (a step up of step_h at step_x, bumps of that amplitude),
    ceiling, two walls, the step's riser, optional pilasters on both walls every 1.5 m (faces across x, each seen only
    from its own side), an optional second layer under the ground: layer = (x0, x1, depth, share per visit of the
    ground's points that fall through). Points are drawn where the sensor is (within `reach` along), per node.
    -> (track with the true poses, node, xyz in the node's frame, point times)"""
    tn, px, visit = [], [], []
    for k, (t0, t1, x0, x1) in enumerate(visits):
        t = np.arange(t0, t1, 1.0 / rate)
        tn.append(t)
        px.append(x0 + (x1 - x0) * (t - t0) / (t1 - t0))
        visit.append(np.full(len(t), k))
    tn, px, visit = np.concatenate(tn), np.concatenate(px), np.concatenate(visit)
    N = len(tn)
    pose = np.tile(np.eye(4), (N, 1, 1))
    pose[:, 0, 3] = px
    pose[:, 2, 3] = 1.2

    def ground(x, y):
        z = np.zeros_like(x) if step_x is None else step_h * (x >= step_x)
        return z + bumps * (np.sin(2 * np.pi * x / 1.1 + 0.3) + 0.5 * np.sin(2 * np.pi * y / 0.9 + 1.0) + np.sin(2 * np.pi * (x + y) / 1.7)) / 2.5

    node = np.repeat(np.arange(N), per_node)
    n = len(node)
    sx = px[node]
    area = np.array([2 * reach * width, 2 * reach * width, 2 * reach * height, 2 * reach * height,
                     width * step_h if step_x is not None else 0.0, 4 * 0.25 * height * (2 * reach / 1.5) if pilasters else 0.0])
    which = rng.choice(len(area), size=n, p=area / area.sum())
    x = sx + rng.uniform(-reach, reach, n)
    y = rng.uniform(-width / 2, width / 2, n)
    z = rng.uniform(0.0, height, n)
    W = np.zeros((n, 3))
    keep = np.ones(n, bool)
    m = which == 0  # ground
    W[m] = np.column_stack([x[m], y[m], ground(x[m], y[m])])
    if layer is not None:
        lx0, lx1, depth, share = layer
        fall = m & (x >= lx0) & (x < lx1) & (rng.uniform(size=n) < np.asarray(share)[visit[node]])
        W[fall, 2] -= depth
    m = which == 1  # ceiling
    W[m] = np.column_stack([x[m], y[m], np.full(m.sum(), height + (step_h if step_x is not None else 0.0))])
    for wk, yy in ((2, width / 2), (3, -width / 2)):  # walls
        m = which == wk
        W[m] = np.column_stack([x[m], np.full(m.sum(), yy), z[m] + ground(x[m], np.full(m.sum(), yy))])
    m = which == 4  # the riser: seen from the lower side only
    if m.any():
        W[m] = np.column_stack([np.full(m.sum(), step_x), y[m], rng.uniform(0.0, step_h, m.sum())])
        keep &= ~m | ((sx < step_x) & (np.abs(sx - step_x) < reach))
    m = which == 5  # pilasters: a front and a back face, 0.15 m apart, 0.25 m into the passage
    if m.any():
        base = np.round(x[m] / 1.5) * 1.5
        back = rng.uniform(size=m.sum()) < 0.5
        fx = base + np.where(back, 0.15, 0.0)
        side = np.where(rng.uniform(size=m.sum()) < 0.5, 1.0, -1.0)
        W[m] = np.column_stack([fx, side * (width / 2 - rng.uniform(0.0, 0.25, m.sum())), z[m]])
        keep[m] &= np.where(back, sx[m] > fx, sx[m] < fx) & (np.abs(sx[m] - fx) < reach)
    W += rng.normal(0.0, noise, W.shape)
    node, W = node[keep], W[keep]
    xyz = W - pose[node, :3, 3]
    tp = tn[node] + rng.uniform(0.0, 1.0 / rate, len(node))
    track = rf.Track(t=tn, pose=pose, unix=tn * 1e9, first=np.array([0, N]))
    return track, node, xyz, tp


def moved(track, shift, t0=None, t1=None):
    """The track with its poses between t0 and t1 displaced by `shift` (the planted error: the points go with them)."""
    pose = track.pose.copy()
    m = np.ones(len(track.t), bool) if t0 is None else (track.t >= t0) & (track.t < t1)
    pose[m, :3, 3] += np.asarray(shift, float)
    return rf.Track(t=track.t, pose=pose, unix=track.unix, first=track.first)


def row(rows, sep, axis, place="all"):
    return next(r for r in rows if r["place"] == place and r["sep"] == sep and r["axis"] == axis)


OUT_AND_BACK = [(0.0, 5.0, 0.0, 5.0), (20.0, 25.0, 5.0, 0.0)]


class Patches(unittest.TestCase):
    def test_a_plane_gives_one_patch_per_voxel_with_its_normal_toward_the_sensor(self):
        rng = np.random.default_rng(1)
        X = np.column_stack([rng.uniform(0, 2, 20000), rng.uniform(0, 1, 20000), rng.normal(0.07, 0.003, 20000)])
        S = np.tile([1.0, 0.5, 1.2], (len(X), 1))
        P = rf.form_patches(X, S, np.full(len(X), 0.05), RULE)
        self.assertEqual(int(P["ok"].sum()), 50)  # 10 x 5 voxels of 0.2 m, one block
        self.assertTrue(np.all(P["n"][P["ok"]][:, 2] > 0.99))
        self.assertLess(np.abs(P["c"][P["ok"]][:, 2] - 0.07).max(), 0.003)

    def test_a_voxel_with_two_surfaces_gives_no_patch(self):
        rng = np.random.default_rng(2)
        z = np.where(rng.uniform(size=20000) < 0.5, 0.03, 0.15) + rng.normal(0.0, 0.003, 20000)
        X = np.column_stack([rng.uniform(0, 2, 20000), rng.uniform(0, 1, 20000), z])
        P = rf.form_patches(X, np.tile([1.0, 0.5, 1.2], (len(X), 1)), np.full(len(X), 0.05), RULE)
        self.assertEqual(int(P["ok"].sum()), 0)

    def test_a_patch_is_never_compared_within_the_gap(self):
        rng = np.random.default_rng(3)
        X = np.column_stack([rng.uniform(0, 2, 40000), rng.uniform(0, 1, 40000), rng.normal(0.07, 0.003, 40000)])
        S = np.tile([1.0, 0.5, 1.2], (len(X), 1))
        near = rf.form_patches(X, S, np.where(np.arange(len(X)) % 2 == 0, 0.1, 0.3), RULE)   # two blocks 0.2 s apart
        self.assertEqual(len(rf.find_pairs(near, RULE)["a"]), 0)
        apart = rf.form_patches(X, S, np.where(np.arange(len(X)) % 2 == 0, 0.1, 1.3), RULE)  # 1.2 s apart
        pr = rf.find_pairs(apart, RULE)
        self.assertEqual(len(pr["a"]), 50)
        self.assertTrue(np.all(pr["sep"] == 0))


class Check(unittest.TestCase):
    def test_a_planted_height_offset_of_the_second_visit(self):
        track, node, xyz, t = passage(np.random.default_rng(4), OUT_AND_BACK)
        out = rf.check(moved(track, [0, 0, 0.20], 20.0, 25.0), node, xyz, t, RULE, log=QUIET)
        other = row(out["rows"], 1, 0)
        self.assertAlmostEqual(other["signed"], 0.20, delta=0.01)
        self.assertLess(abs(row(out["rows"], 0, 0)["signed"]), 0.005)
        vec = next(v for v in out["vectors"] if v["place"] == "all" and v["sep"] == 1)
        self.assertAlmostEqual(vec["comp"][0], 0.20, delta=0.01)
        self.assertLess(abs(vec["comp"][2]), 0.01)

    def test_no_surface_facing_the_travel_is_not_measured(self):
        track, node, xyz, t = passage(np.random.default_rng(5), OUT_AND_BACK)
        out = rf.check(moved(track, [0.30, 0, 0], 20.0, 25.0), node, xyz, t, RULE, log=QUIET)
        along = row(out["rows"], 1, 1)
        self.assertLess(along["n"], RULE.min_pairs)
        self.assertTrue(np.isnan(along["signed"]))
        vec = next(v for v in out["vectors"] if v["place"] == "all" and v["sep"] == 1)
        self.assertTrue(np.isnan(vec["comp"][1]))          # along: not held by any patch
        self.assertLess(abs(vec["comp"][0]), 0.01)         # the vertical and sideways agreement is still measured

    def test_a_planted_offset_along_is_seen_on_faces_across_the_travel(self):
        track, node, xyz, t = passage(np.random.default_rng(6), OUT_AND_BACK, pilasters=True, step_x=2.6)
        out = rf.check(moved(track, [0.25, 0, 0], 20.0, 25.0), node, xyz, t, RULE, log=QUIET)
        along = row(out["rows"], 1, 1)
        self.assertGreaterEqual(along["n"], RULE.min_pairs)
        self.assertAlmostEqual(along["signed"], 0.25, delta=0.02)   # the later visit lies further along the first's travel
        self.assertLess(abs(row(out["rows"], 0, 1)["signed"]), 0.01)

    def test_a_displaced_withheld_block_is_reported(self):
        track, node, xyz, t = passage(np.random.default_rng(7), OUT_AND_BACK)
        out = rf.check(moved(track, [0, 0, 0.30], 2.0, 3.0), node, xyz, t, RULE, holds=[(2.0, 3.0)], log=QUIET)
        self.assertAlmostEqual(row(out["held_rows"], 1, 0)["signed"], 0.30, delta=0.015)
        self.assertAlmostEqual(row(out["held_rows"], 0, 0)["signed"], 0.30, delta=0.015)

    def test_thickness_grows_when_two_visits_lie_apart_inside_a_voxel(self):
        track, node, xyz, t = passage(np.random.default_rng(8), OUT_AND_BACK)
        same = rf.check(track, node, xyz, t, RULE, log=QUIET)["thickness"][0]
        apart = rf.check(moved(track, [0, 0, 0.06], 20.0, 25.0), node, xyz, t, RULE, log=QUIET)["thickness"][0]
        self.assertLess(same["median"], 0.006)
        self.assertGreater(apart["median"], 0.02)


class Gyro(unittest.TestCase):
    def test_a_gyro_bias_shows_as_a_constant_rate(self):
        t = np.arange(0.0, 4.0, 0.002)
        pose = np.tile(np.eye(4), (len(t), 1, 1))
        pose[:, :3, :3] = rf.rot_exp(np.column_stack([np.zeros(len(t)), np.zeros(len(t)), 0.5 * t]))
        track = rf.Track(t=t, pose=pose, unix=t * 1e9, first=np.array([0, len(t)]))
        imu = dict(unix_ns=t * 1e9, gyro=np.tile([0.0, 0.0, 0.5 + 0.01], (len(t), 1)))
        g = rf.rotation_against_gyro(track, imu, [(0.0, 4.0)], RULE)
        self.assertAlmostEqual(g["raw"][0], np.degrees(0.01 * 0.5), delta=0.01)   # 0.29 deg per 0.5 s
        self.assertAlmostEqual(g["rate"][2], -np.degrees(0.01), delta=0.005)      # the trajectory turns slower than the gyro says
        self.assertLess(g["left"][2], 0.01)

    def test_exp_and_log_are_inverse(self):
        v = np.random.default_rng(9).normal(0.0, 0.8, (50, 3))
        self.assertLess(np.abs(rf.rot_log(rf.rot_exp(v)) - v).max(), 1e-9)


if __name__ == "__main__":
    unittest.main()
